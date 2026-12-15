"""Decides what the car should do: combines lane info, camera obstacles, lidar
and wheel telemetry.

Lane changes come from the Left and Right buttons, or from an orange
obstacle in this lane (AUTO_AVOID). CHANGE_LANE has two phases, both at the
slow speed. Shift aims one lane width off the lane the car is leaving.
Relock starts when the measured center jumps onto the new pair: the target
goes back to 0 and the follower is told to drop its smoothed offset. Once
the new lane stays centered, the car follows it and keeps the new lane
index.

Avoiding: when the camera puts an obstacle in this lane closer than
AVOID_DISTANCE_CM, the planner picks the free neighbour (away from the side
of the lane the obstacle sits on when both are free) and changes lanes.
It remembers the lane it left and the odometer reading where the obstacle
was; once the car has driven AVOID_RETURN_MARGIN_CM past that point and the
old lane is clear again, it changes back. If no neighbour is free the
obstacle is treated like anything else ahead: SLOW, then STOP.

The lane index also follows the camera: when both boundaries of the lane
are seen, their colors say which lane it is (see lane_detector), and that
overrides the count kept here.
"""

import math
import time
from copy import copy

import config
import lanepath

IDLE = "IDLE"
FOLLOW_LANE = "FOLLOW_LANE"
SLOW = "SLOW"
CHANGE_LANE = "CHANGE_LANE"
STOP = "STOP"
TURN_PHASES = ("turn_out", "straight", "turn_back")   # the sharp pass, see lanepath.TurnPath

INF = float("inf")


def _half_car_width():
    return max(config.CAR_WIDTH_CM, config.WHEEL_BASE_CM + config.CAR_WHEEL_WIDTH_CM) / 2



def mapped_obstacle_lanes(obj):
    """Lane centers whose planned wheel corridor overlaps this confirmed box."""
    left, right, _, _ = obj.map_box
    width = _half_car_width() + config.AVOID_CLEARANCE_CM
    return {i for i in range(config.LANE_COUNT)
            if left <= (i + 0.5) * config.LANE_WIDTH_TRUE_CM + width
            and right >= (i + 0.5) * config.LANE_WIDTH_TRUE_CM - width}


def _mapped_front(obj, pose):
    """Check the car footprint swept straight ahead from the current pose."""
    left, right, front, _ = obj.map_box
    s, c = math.sin(pose.heading), math.cos(pose.heading)
    axle_x, axle_z, _ = lanepath.wheel_section(pose.x, pose.z, s, c)
    box = PassObstacle(obj, pose.heading, 0)
    box.center, box.remaining = (left + right) / 2, front
    sweep = config.AVOID_BLOCKED_STOP_CM
    # The normal avoidance margin is used to select a lane. Here the
    # measured wheel envelope and contact margin protect an already tight pass.
    if any(not box._rectangle_clear(cx + sweep / 2 * s, cz + sweep / 2 * c, s, c,
                                    length + sweep / 2, width, 0.25)
           for cx, cz, length, width in _footprint(axle_x, axle_z, s, c)):
        return max(0.0, front - pose.z)
    return INF


def _gap_target(objects, pose, lane_index):
    """Center a straight pass between overlapping, confirmed side obstacles."""
    center = (lane_index + 0.5) * config.LANE_WIDTH_TRUE_CM
    around = [o.map_box for o in objects if o.map_box[3] >= pose.z - config.CAR_LENGTH_CM
              and o.map_box[2] <= pose.z + config.SLOW_DISTANCE_CM]
    left = [b for b in around if b[1] <= center]
    right = [b for b in around if b[0] >= center]
    if not left or not right:
        return 0.0
    a = max(left, key=lambda b: b[1])
    b = min(right, key=lambda b: b[0])
    if min(a[3], b[3]) < max(a[2], b[2]):
        return 0.0
    gap = b[0] - a[1]
    if not 2 * (_half_car_width() + 0.25) <= gap <= config.LANE_WIDTH_TRUE_CM + 4:
        return 0.0
    offset = 0.5 * (a[1] + b[0]) - center
    return offset * lanepath.lane_scale() if abs(offset) >= 0.75 else 0.0

def _footprint(axle_x, axle_z, sin_h, cos_h):
    """The car as two rectangles (centre x, centre z, half length, half width): the strip between
    the outer wheel edges, including tire length, and the narrower chassis for rear swing."""
    back = config.CORNER_CAMERA_TO_AXLE_CM - config.CAR_LENGTH_CM / 2
    half_wheels = (config.WHEEL_BASE_CM + config.CAR_WHEEL_WIDTH_CM) / 2
    return ((axle_x, axle_z, config.CAR_WHEEL_DIAMETER_CM / 2, half_wheels),
            (axle_x + back*sin_h, axle_z + back*cos_h, config.CAR_LENGTH_CM / 2, config.CAR_WIDTH_CM / 2))


CENTER_UPDATE_HEADING = 0.1   # rad; the box's centre is refined only while the car points this straight


class PassObstacle:
    """Remember the obstacle's edges across the track and its distance along the lane."""

    def __init__(self, obj, heading, wheel_cm):
        self.center = obj.lane_pos * config.LANE_WIDTH_TRUE_CM
        self.half_width = obj.half_width_cm
        self.remaining = self._along_lane(obj, heading)
        self.wheel_cm = wheel_cm
        self.map_z = None
        self.last_progress = time.monotonic()
        self.side_clear_frames = 0
        self.passed = False
        self.being_passed = False     # set while it is the box the car is going round

    @staticmethod
    def _along_lane(obj, heading):
        return obj.forward_cm * math.cos(heading) - obj.lateral_cm * math.sin(heading)

    def matches(self, across, along):
        """Whether a sighting at (across the track, along the lane) is this box.

        2026-12-13 (replays of runs 183847 and 184550): the gates were a flat LANE_JUMP_CM each way,
        and the box being passed never matched a single sighting during either pass. Sideways, a
        heading error swings a sighting by about its range times the error (10 deg at 50 cm is 9 cm),
        so that gate grows with range, capped short of the next lane. Along the lane, the first sighting
        ranged the box at 116 cm when it stood at about 60 (a tape line hid its foot: a hidden foot
        reads too FAR, never too near), so a nearer sighting is always this box; only a farther one
        is held to the tolerance. Without that the tracker carried a 50 cm error through the whole
        pass, and the real box re-entered the planner as a "second obstacle" beside the car.
        """
        swing = abs(along) * math.sin(config.MERGE_POSE_HEADING_GATE)
        sideways = min(config.LANE_JUMP_CM + self.half_width + swing, 0.75 * config.LANE_WIDTH_TRUE_CM)
        if abs(across - self.center) > sideways:
            return False
        return along - self.remaining <= max(config.LANE_JUMP_CM, 0.15 * abs(self.remaining))

    def update(self, lane, objects, wheel_cm, mapped=None, turn_rates=()):
        # The planner also has an odometer based on commanded speed. Only measured
        # travel can carry this obstacle past the rear of the car.
        step = wheel_cm - self.wheel_cm
        self.wheel_cm = wheel_cm
        located = lane is not None and lane.lane_confirmed and lane.lane_pos is not None
        heading = lane.heading if lane is not None else 0.0
        if mapped is not None:
            heading = mapped.heading
        if abs(step) <= config.CAR_LENGTH_CM:
            forward = step * math.cos(heading)
            if mapped is not None and self.map_z is not None:
                forward = mapped.z - self.map_z
            self.remaining -= forward
            if abs(step) > 0.01:
                self.last_progress = time.monotonic()
        self.map_z = mapped.z if mapped is not None else None
        # Associate by position even if the tape detector changes the object's lane label. With a
        # pose this works on every frame (2026-12-13: waiting for a camera-corrected pose skipped the
        # whole crossing, which is when the box goes by); without one it needs a located lane.
        if mapped is not None or located:
            anchored = mapped is None or mapped.corrected
            # One sighting per frame, the one nearest the prediction: two boxes side by side (run
            # 184550: a small one on the lane line 15 cm short of the big one) both match, and taking
            # every match in turn handed the tracker to whichever came last.
            best = None
            for obj in objects:
                # A clipped blob has no range (its foot is off the image), so it is not used here.
                if obj.forward_cm is None or obj.clipped or (mapped is None and obj.lane_pos is None):
                    continue
                if mapped is not None:
                    across = mapped.x + obj.lateral_cm*math.cos(heading) + obj.forward_cm*math.sin(heading)
                else:
                    across = obj.lane_pos * config.LANE_WIDTH_TRUE_CM
                along = self._along_lane(obj, heading)
                if self.matches(across, along):
                    cost = abs(along-self.remaining) + abs(across-self.center)
                    if best is None or cost < best[0]:
                        best = (cost, obj, across, along)
            if best is not None:
                _, obj, across, along = best
                # The width scales with the range it was measured at, so it follows the sightings
                # (the 116 cm first sighting made a 7.6 cm box 14 cm wide, and the car then read as
                # touching a box it was passing with room to spare).
                self.half_width += 0.35*(obj.half_width_cm-self.half_width)
                # Sideways a sighting carries the heading error (range times the error), so the
                # centre is refined only from a camera-anchored frame with the car near straight.
                # Along the lane a sighting is good on any frame.
                if anchored and abs(heading) <= CENTER_UPDATE_HEADING:
                    self.center += 0.2*(across-self.center)
                self.remaining += 0.35*(along-self.remaining)
                self.last_progress = time.monotonic()

        if time.monotonic() - self.last_progress > config.CAMERA_OBSTACLE_STALE_S:
            # With neither a matching sighting nor wheel travel there is no
            # way to place the obstacle longitudinally after it leaves view.
            return 0.0

        # Project the rectangle from the camera (front) to the rear onto the lane.
        # Include the forward stopping corridor when the nose points back toward the box.
        separated = False
        if mapped is not None:
            separated = self._corridor_clear(mapped.x, heading)
            # Check the rear swing and direction change while countersteering, too.
            arm = config.CORNER_CAMERA_TO_AXLE_CM
            for rate in turn_rates:
                if not separated or rate is None:
                    continue
                for fraction in (0.5, 1.0):
                    predicted = heading - rate * config.AVOID_YAW_PREVIEW_S * fraction
                    x = mapped.x + arm*(math.sin(predicted)-math.sin(heading))
                    z = arm*(math.cos(predicted)-math.cos(heading))
                    if not self._corridor_clear(x, predicted, z):
                        separated = False
                        break
        elif located:
            car_x = lane.lane_pos * config.LANE_WIDTH_TRUE_CM
            sin_h = math.sin(heading)
            rear_x = car_x - config.CAR_LENGTH_CM * sin_h
            ahead_x = car_x + config.AVOID_FORWARD_CLEARANCE_CM * sin_h
            margin = _half_car_width() * abs(math.cos(heading)) + config.AVOID_CLEARANCE_CM
            separated = (max(rear_x, car_x, ahead_x) + margin < self.center - self.half_width
                         or min(rear_x, car_x, ahead_x) - margin > self.center + self.half_width)
        self.side_clear_frames = self.side_clear_frames + 1 if separated else 0
        clear = self.side_clear_frames >= config.LANE_JUMP_FRAMES
        if clear and self.remaining <= -max(config.CAR_LENGTH_CM, config.AVOID_RETURN_MARGIN_CM):
            self.passed = True
        if self.passed or (clear and self.remaining <= config.ESTOP_DISTANCE_CM
                                     + _half_car_width() * abs(math.sin(heading))):
            return INF
        return max(0.0, self.remaining - _half_car_width() * abs(math.sin(heading)))


    def fits_path(self, path, lane_center, nearby, clearance=None):
        # Sample the same curve the follower and overlays will use. Continue
        # straight into the destination lane until the whole car is past the box.
        # clearance: margin round every box (None = AVOID_CLEARANCE_CM).
        end = max(path.length, self.remaining + config.AVOID_RETURN_MARGIN_CM)
        track_width = config.LANE_COUNT * config.LANE_WIDTH_TRUE_CM
        obstacles = (self, *nearby)
        # 2026-12-13 (replay of run 184550): the car sat 4 cm right of the outer lane's centre, its wheels
        # over the red tape, and every path away from there was refused because the car's OWN starting
        # footprint was outside the track. A path may not take the car farther out than it already is,
        # give or take the first centimetres before the curve bites when the nose points outward.
        overhang = 0.0
        slack = config.LANE_JUMP_CM
        for i in range(math.ceil(end) + 1):
            s = path.s0 + i
            x = lane_center + path.offset_at(s) / lanepath.lane_scale()
            h = path.heading_at(s)
            if abs(h) > config.LANE_CHANGE_MAX_PATH_HEADING + 1e-6:
                return False
            sin_h, cos_h = math.sin(h), math.cos(h)
            axle_x, axle_z, _ = lanepath.wheel_section(x, i, sin_h, cos_h)
            for cx, cz, half_length, half_width in _footprint(axle_x, axle_z, sin_h, cos_h):
                extent = half_length*abs(sin_h) + half_width*abs(cos_h)
                outside = max(0.0, extent - cx, cx + extent - track_width)
                if i == 0:
                    overhang = max(overhang, outside)
                elif outside > overhang + slack:
                    return False
                # The extra clearance is for boxes ahead; one within a car length (being passed, beside
                # the car: run 083816, face 1-2 cm ahead of the camera) already sits closer than that and
                # cannot be helped by any curve.
                if any(not o._rectangle_clear(cx, cz, sin_h, cos_h, half_length, half_width,
                                              clearance if (o.remaining > config.CAR_LENGTH_CM
                                                            and not getattr(o, "being_passed", False)) else None)
                       for o in obstacles):
                    return False
        return True

    def clear_of_pose(self, axle_x, axle_z, heading, clearance=None):
        """Is the whole car, with its axle there, clear of this obstacle?"""
        sin_h, cos_h = math.sin(heading), math.cos(heading)
        return all(self._rectangle_clear(cx, cz, sin_h, cos_h, half_length, half_width, clearance)
                   for cx, cz, half_length, half_width in _footprint(axle_x, axle_z, sin_h, cos_h))

    def touching(self, mapped):
        """The car, where it is right now, is about to touch the obstacle."""
        s, c = math.sin(mapped.heading), math.cos(mapped.heading)
        axle_x, axle_z, _ = lanepath.wheel_section(mapped.x, 0.0, s, c)
        return not self.clear_of_pose(axle_x, axle_z, mapped.heading, config.AVOID_TOUCH_CM)

    def _corridor_clear(self, car_x, heading, car_z=0.0):
        """Separating axes of the car swept through the passing clearance along its current heading,
        and the remembered obstacle in the lane frame. Include the entire rear and wheels."""
        s, c = math.sin(heading), math.cos(heading)
        rear = config.CAR_LENGTH_CM
        front = config.AVOID_FORWARD_CLEARANCE_CM
        mid = (front - rear) / 2
        half_length = (front + rear) / 2
        return self._rectangle_clear(car_x + mid*s, car_z + mid*c, s, c,
                                     half_length, _half_car_width())

    def _rectangle_clear(self, cx, cz, s, c, half_length, half_width, clearance=None):
        clearance = config.AVOID_CLEARANCE_CM if clearance is None else clearance
        # How far the obstacle reaches back from the face the camera saw. The camera cannot see its
        # length; OBSTACLE_DEPTH_CM is the longest piece on the course (2026-12-14: mixed barriers).
        depth = max(0., config.AVOID_RETURN_MARGIN_CM - config.CAR_LENGTH_CM,
                    getattr(config, "OBSTACLE_DEPTH_CM", 0.0))
        dx = self.center - cx
        dz = self.remaining + depth/2 - cz
        for ax, az in ((1.,0.), (0.,1.), (c,-s), (s,c)):
            car_extent = half_width*abs(ax*c-az*s) + half_length*abs(ax*s+az*c)
            obj_extent = self.half_width*abs(ax) + depth/2*abs(az)
            if abs(dx*ax+dz*az) > car_extent + obj_extent + clearance:
                return True
        return False


class Planner:
    def __init__(self):
        self.state = IDLE
        self.change_direction = None   # "left" or "right" during CHANGE_LANE
        self.change_lanes = 1          # lanes this change crosses (2: across a blocked lane into a free one)
        self.phase = None              # "shift" or "settle" during CHANGE_LANE
        self.lane_index = config.START_LANE
        self.left_available = False
        self.right_available = False
        self.relock = False            # camera switched to the destination lane
        self.relock_shift = None       # translate the pose for a planned merge
        self.front = INF               # nearest thing ahead in this lane's path (lidar or camera)
        self.approach_distance = INF   # obstacle range for speed control, including a box being passed
        self.avoiding = False          # left the home lane because of an obstacle
        self.home_lane = None          # lane to return to while avoiding
        self.ahead = {}                # lane_index -> (forward_cm, lane_pos) of the nearest camera obstacle
        self._request = None
        self._auto = False             # the pending request came from AUTO_AVOID
        self._phase_t0 = 0.0
        self._settle_since = None
        self._settle_from = None
        self._last_offset = None
        self.short_pass = False
        self.turn = None               # lanepath.TurnPath while turning sharply past an obstacle
        self._turn_odom = None         # (wheel cm, time) at the last sharp-pass step, for its speed
        self.tight = False             # passing on a TurnPath: only actual contact stops the car
        self.gap_target = 0.0
        self.hold_offset = 0.0         # cm from the lane centre to hold until the obstacle is behind
        self.turn_command = 0.0        # rad/s asked for by the sharp pass, + = left
        self.mapped = None
        self._hold = False             # a lane change that did not finish: stay stopped
        self.pass_obstacle = None
        self._next_obstacle = None     # (camera observation, wheel position) in the destination lane
        self._maybe_next = None        # last frame's candidate, waiting for a second sighting
        self._blocked = False          # stopped short of a box with no way round
        self._obstacle_frame = None
        self._second_before = []       # (forward, lateral) of the boxes on the last two camera frames
        self._second_now = []
        self.stop_reason = ""
        self._return_since = None      # when the car first became eligible to return
        self._centred_since = None     # how long the car has sat centred in the new lane
        self._jump_frames = 0          # consecutive frames the centre has read as the new pair
        self._blind_since = None       # when the camera last stopped seeing any tape mid-change
        self._return_blocked = False   # the merge back was refused for a box in the way (printed once)
        self._no_way_said = None       # last 'no plan round the obstacle' reason printed
        self._avoid_hits = 0           # consecutive frames with an obstacle in this lane (first avoidance)
        self._blocked_latch = False    # parked for an obstacle: stay until the way is seen clear
        self._clear_frames = 0
        self._odom = 0.0
        self.path = None               # lanepath.LanePath during a lane change (LANE_CHANGE_PATH)
        self._lane = None              # this frame's LaneInfo
        self.cornering = False         # a corner is being driven: no lane changes

    def start(self):
        self.state = FOLLOW_LANE
        self._blocked_latch = False
        self._clear_frames = 0
        self.short_pass = False
        self.turn = None
        self.tight = False
        self.hold_offset = self.turn_command = 0.0
        self.lane_index = config.START_LANE
        self.change_direction = None
        self.change_lanes = 1
        self.phase = None
        self._hold = False
        self.relock = False
        self._last_offset = None
        self._settle_since = None
        self._settle_from = None
        self.avoiding = False
        self.home_lane = None
        self.pass_obstacle = None
        self._next_obstacle = self._obstacle_frame = self._maybe_next = None
        self.stop_reason = ""
        self._return_since = None
        self._request = None
        self._auto = False
        self.path = None

    def request(self, direction):
        """Ask to change lanes. Ignored unless that side is available."""
        if direction in ("left", "right"):
            self._request = direction
            self._auto = False

    def update(self, lane, obstacles, telemetry, ahead=None, yaw_rate=None, objects=(), wheel_cm=None,
               mapped=None, turn_command=None, obstacle_frame=None):
        """Return (state, drive_level, target_offset) for the controller. drive_level is a fraction of the
        base duty (1 = full, SLOW_FRACTION near an obstacle).

        ahead maps a lane index to (forward_cm, lane_pos) for the nearest
        camera obstacle in that lane (see modes._run_drive); None or {} means
        the camera sees nothing.
        """
        now = time.monotonic()
        self.relock = False
        self.relock_shift = None
        self.mapped = mapped
        self.ahead = ahead or {}
        self._lane = lane
        self._odom = 0.5 * (float(telemetry.get("left_dist", 0.0))
                            + float(telemetry.get("right_dist", 0.0)))
        if (lane is not None and lane.lane_confirmed
                and self.state != CHANGE_LANE and not self.cornering and not self.avoiding
                and 0 <= lane.lane_index < config.LANE_COUNT):
            self.lane_index = lane.lane_index
        self.front = min(obstacles.front, self._camera_front())
        # While the camera sees an object, its actual edges take precedence over
        # a lane label. This also covers a newly seen or as-yet unassigned object.
        corridor = _half_car_width() + config.AVOID_CLEARANCE_CM
        # A blob cut off at a side edge of the image (not the bottom) is 28 deg off-axis with an unknown
        # range; it cannot be dead ahead (2026-12-13 run 193143: a chair off the track read 12 cm).
        # ... unless it is big: a box under the nose fills the lower picture and touches a side edge too
        # (2026-12-14 run 082546: an 80x156 px box at 16 cm was dropped as "clipped", the car saw nothing,
        # released its wait and pushed the box along).
        near_area = getattr(config, "OBSTACLE_NEAR_AREA_PX", 3000)
        remembered = [o for o in objects if o.map_box is not None] if mapped is not None else []
        self.gap_target = (_gap_target(remembered, mapped, self.lane_index)
                           if remembered and self.state != CHANGE_LANE and not self.cornering else 0.0)
        ranged = [o for o in objects if o.map_box is None and o.forward_cm is not None
                  and (not o.clipped or o.clipped_bottom or o.area >= near_area)]
        # 2026-12-14 run 085534: two boxes on the lane lines either side (the gate is 19 cm, the wheels
        # span 16.5) read with their edges 0.05 cm inside the wheel line, widths over-read ~2 cm close
        # up, and parked the car between them. Like the avoidance trigger, allow the camera's lateral
        # error (5 % of the range, at most AVOID_LATERAL_ERR_MAX_CM) before a box counts as in front.
        visible_front = min((o.forward_cm for o in ranged
                             if abs(o.lateral_cm) - o.half_width_cm
                             <= corridor - min(config.AVOID_LATERAL_ERR_FRAC * o.forward_cm,
                                               getattr(config, "AVOID_LATERAL_ERR_MAX_CM", 3.0))), default=INF)
        wheel_cm = self._odom if wheel_cm is None else wheel_cm
        pass_front = INF
        if self.pass_obstacle is not None and not self.pass_obstacle.passed:
            pass_front = self.pass_obstacle.update(lane, objects, wheel_cm, mapped, (yaw_rate, turn_command))
            if self.tight:
                # The path past this box was checked to clear it, and the car is still crossing
                # when it comes within the close-range stop distance. Only a car really about to touch it stops.
                touching = mapped is not None and self.pass_obstacle.touching(mapped)
                pass_front = 0.0 if touching else INF
                # The remembered box is ignored while the path clears it; others are in
                # camera_front by lane. But anything the camera sees dead ahead, inside the
                # car's own width, still stops the car (2026-12-05: a pass that only reached
                # the lane line drove into the box it was ignoring).
                visible_front = min((o.forward_cm for o in ranged
                                     if abs(o.lateral_cm) <= _half_car_width()), default=INF)
        remembered_front = min((_mapped_front(o, mapped) for o in remembered
                                if not (self.tight and self.pass_obstacle is not None
                                        and self.pass_obstacle.matches(
                                            o.lane_pos * config.LANE_WIDTH_TRUE_CM,
                                            self.pass_obstacle._along_lane(o, mapped.heading)))),
                               default=INF)
        self.front = min(self.front, visible_front, pass_front, remembered_front)
        self.approach_distance = self.front
        if (self.pass_obstacle is not None and not self.pass_obstacle.passed
                and self.pass_obstacle.side_clear_frames < config.LANE_JUMP_FRAMES):
            self.approach_distance = min(self.approach_distance, max(0.0, self.pass_obstacle.remaining))
        if self.turn is not None:
            self.front = min(pass_front, remembered_front)  # keep checking other mapped boxes
        self._set_available(lane, obstacles)

        if self._hold:
            self.state = STOP
            return self.state, 0.0, 0.0

        if self.state == IDLE:
            return self.state, 0.0, 0.0

        if self.avoiding or self._next_obstacle is not None:
            secondary = self._secondary_front(objects, corridor, wheel_cm, obstacle_frame)
            self.front = min(self.front, secondary)
            self.approach_distance = min(self.approach_distance, secondary)
            if secondary <= config.ESTOP_DISTANCE_CM:
                self._fail("second obstacle too close during avoidance")
                return self.state, 0.0, 0.0

        if (self.pass_obstacle is not None and not self.pass_obstacle.passed
                and self.front <= config.ESTOP_DISTANCE_CM):
            # 2026-12-13: a camera blob cut off at the image edge cannot give a range (the red tape under
            # the car read as a box 11 cm ahead). Only the lidar, the tracked box and whole blobs stop us here.
            whole_front = min((o.forward_cm for o in ranged if not o.clipped
                               and abs(o.lateral_cm) <= corridor + o.half_width_cm), default=INF)
            if min(obstacles.front, pass_front, whole_front, remembered_front) <= config.ESTOP_DISTANCE_CM:
                self._fail("insufficient obstacle clearance")
                return self.state, 0.0, 0.0

        # Safety first. A missing lane is handled by LaneFollower: it drives
        # straight through short gaps and stops after LANE_LOST_TIMEOUT_S.
        if telemetry.get("estop") or self.front <= (0.0 if self.turn else config.ESTOP_DISTANCE_CM):
            if self.state == CHANGE_LANE and self.avoiding:
                self._fail("obstacle stop during avoidance")
                return self.state, 0.0, 0.0
            self.state = STOP
            self.phase = None
            self.change_direction = None
            self._last_offset = None
            return self.state, 0.0, 0.0

        if self.state == STOP:
            # The obstacle check above already returned if it is still blocked.
            self.state = FOLLOW_LANE

        if self.cornering:
            self._request = None
            self.left_available = self.right_available = False

        if self.state in (FOLLOW_LANE, SLOW) and not self.cornering:
            if (self.pass_obstacle is not None and self.pass_obstacle.passed
                    and (not config.AVOID_RETURN or self.home_lane == self.lane_index)):
                self._finish_avoidance()
            self._consider_avoid(objects, obstacles, wheel_cm, now)
            if self.state in (FOLLOW_LANE, SLOW):
                self._consider_return(lane, now)
                self._consider_request(now, objects)
            if self.state == CHANGE_LANE:
                return self._changing(lane, obstacles, now, yaw_rate)

        # No way round (the other lane is taken too, or no safe path): wait short of the box. The
        # camera loses a box's base below 32 cm, so the 15 cm emergency stop alone cannot do this
        # (2026-12-10: with both lanes blocked the car crept into the box).
        blocked = (self.state in (FOLLOW_LANE, SLOW) and not self.avoiding and not self.cornering
                   and self.front <= config.AVOID_BLOCKED_STOP_CM)
        if blocked and not self._blocked:
            print(f"Waiting: obstacle {self.front:.0f} cm ahead and no free lane to go around it.")
        # 2026-12-14 run 025541: a box dropped 26 cm ahead parked the car, then its foot left the camera's
        # view (below ~30 cm nothing ranges it), the front distance went to infinity, the wait released
        # and the car crept into it, lost the lane and drove on one-line scraps. Once parked for an
        # obstacle, stay parked until the camera has shown a clean lane (both tapes) with nothing in the
        # corridor for BLOCKED_RELEASE_FRAMES frames in a row.
        if blocked:
            self._blocked_latch = True
            self._clear_frames = 0
        elif self._blocked_latch and self.state in (FOLLOW_LANE, SLOW):
            clean = (lane is not None and lane.lane_confirmed and lane.left_lane_exists
                     and lane.right_lane_exists and self.front > config.AVOID_BLOCKED_STOP_CM
                     and visible_front > config.AVOID_BLOCKED_STOP_CM)
            self._clear_frames = self._clear_frames + 1 if clean else 0
            if self._clear_frames >= getattr(config, "BLOCKED_RELEASE_FRAMES", 12):
                self._blocked_latch = False
                print("Way ahead clear again: driving on.")
            else:
                blocked = True
        self._blocked = blocked
        if blocked:
            self.state = STOP
            return self.state, 0.0, 0.0

        if self.state == FOLLOW_LANE:
            if self.front < config.SLOW_DISTANCE_CM:
                self.state = SLOW
            return self.state, 1.0, self._lane_target()

        if self.state == SLOW:
            if self.front >= config.SLOW_DISTANCE_CM:
                self.state = FOLLOW_LANE
            return self.state, config.SLOW_FRACTION, self._lane_target()

        if self.state == CHANGE_LANE:
            return self._changing(lane, obstacles, now, yaw_rate)

        return self.state, 0.0, 0.0

    # ----- camera obstacles -----

    def _path_lane(self):
        """The lane the car is driving into: the destination during a change."""
        if self.state == CHANGE_LANE and self.change_direction:
            return self.lane_index + (-1 if self.change_direction == "left" else 1) * self.change_lanes
        return self.lane_index

    def _camera_front(self):
        hit = self.ahead.get(self._path_lane())
        return hit[0] if hit else INF

    def _secondary_front(self, objects, corridor, wheel_cm, obstacle_frame):
        """Keep a close second obstacle in range even below the camera's view.

        The box being passed is kept out of here by PassObstacle.matches. 2026-12-13: all four false
        "second obstacle" stops that day were that box re-entering because matches() never fired (see
        its docstring); the range and clearance guards below stayed as cheap checks on a stray blob.
        """
        primary = self.pass_obstacle
        lane = self._lane
        pose = self.mapped
        heading = pose.heading if pose is not None else lane.heading if lane is not None else 0.0
        front = INF
        candidate = None
        path_lane = self._path_lane()
        # 2026-12-12 (user): a second box counts once two camera frames in a row show it in about the same place.
        if obstacle_frame is None or obstacle_frame != self._obstacle_frame:
            self._second_before, self._second_now = self._second_now, [
                (o.forward_cm, o.lateral_cm) for o in objects if o.forward_cm is not None and o.lateral_cm is not None]
        for obj in objects:
            if obj.forward_cm is None or obj.lateral_cm is None:
                continue
            if obj.map_box is not None:
                if path_lane not in mapped_obstacle_lanes(obj) and _mapped_front(obj, pose) == INF:
                    continue
            elif obj.lane_index != path_lane and abs(obj.lateral_cm) > corridor + obj.half_width_cm:
                continue
            if primary is not None and not primary.passed:
                if pose is not None:
                    across = pose.x + obj.lateral_cm * math.cos(heading) + obj.forward_cm * math.sin(heading)
                elif obj.lane_pos is not None:
                    across = obj.lane_pos * config.LANE_WIDTH_TRUE_CM
                else:
                    across = INF
                if primary.matches(across, primary._along_lane(obj, heading)):
                    continue
            # 2026-12-13: a blob cut off at the image edge cannot give a range (the box being
            # passed slides to the edge mid-turn and reads as a few cm away); never let it stop us.
            if not obj.clipped and any(
                    abs(f - obj.forward_cm) <= 2 * config.LANE_JUMP_CM and abs(x - obj.lateral_cm) <= 2 * config.LANE_JUMP_CM
                    for f, x in self._second_before):
                front = min(front, obj.forward_cm)
            # 2026-12-13: a box first seen closer than the forward clearance is the one beside us, not a
            # new one (run 184550: it became a phantom 37 cm obstacle that parked the car).
            if (not obj.clipped and obj.lane_index == path_lane
                    and config.AVOID_FORWARD_CLEARANCE_CM <= obj.forward_cm < config.AVOID_DISTANCE_CM
                    and (candidate is None or obj.forward_cm < candidate.forward_cm)):
                candidate = obj

        fresh_frame = obstacle_frame is None or obstacle_frame != self._obstacle_frame
        self._obstacle_frame = obstacle_frame
        if self._next_obstacle is not None and self._next_obstacle[2] != path_lane:
            self._next_obstacle = None
        center = (path_lane + 0.5) * config.LANE_WIDTH_TRUE_CM
        aimed_at_destination = self.phase not in (*TURN_PHASES, "shift") or (
            pose is not None and abs(pose.x - center) < config.LANE_CHANGE_DONE_CM
            and abs(heading) < config.LANE_CHANGE_DONE_HEADING)
        if fresh_frame and candidate is not None and aimed_at_destination:
            # A clipped or repeated camera frame cannot push the box farther away.
            previous = self._next_obstacle
            range_delta = candidate.forward_cm - self._next_distance(wheel_cm)
            if previous is None and not self._seen_before(candidate, wheel_cm, path_lane):
                pass                      # one sighting: wait for a second that agrees
            # 2026-12-13: a remembered box may only come closer by about what the car drove since it was
            # seen. Run 183847: the box being passed was labelled lane 2 for one frame at 20 cm and
            # replaced the real second box (81 cm); the countdown then stopped the car for nothing.
            elif (previous is None or (
                    -2 * config.LANE_JUMP_CM <= range_delta <= config.LANE_JUMP_CM
                    and abs(candidate.lateral_cm - previous[0].lateral_cm) <= 2 * config.LANE_JUMP_CM)):
                self._next_obstacle = (candidate, wheel_cm, path_lane)
        # 2026-12-13: a remembered box that should still be in view (not yet under the camera's edge) but
        # is not where the camera looks this frame is forgotten; the memory is for boxes below the view.
        if fresh_frame and self._next_obstacle is not None:
            remembered = self._next_distance(wheel_cm)
            nearest = min((o.forward_cm for o in objects
                           if o.forward_cm is not None and o.lane_index == path_lane), default=INF)
            if (remembered >= config.AVOID_FORWARD_CLEARANCE_CM
                    and nearest > remembered + 3 * config.LANE_JUMP_CM):
                self._next_obstacle = None
        return min(front, self._next_distance(wheel_cm))

    def _seen_before(self, candidate, wheel_cm, path_lane):
        """Whether the last frame showed this same object: about the same place, allowing for travel."""
        last, self._maybe_next = self._maybe_next, (candidate, wheel_cm, path_lane)
        if last is None or last[2] != path_lane:
            return False
        expected = last[0].forward_cm - max(0.0, wheel_cm - last[1])
        return (abs(candidate.forward_cm - expected) <= config.AVOID_SAME_RANGE_CM
                and abs(candidate.lateral_cm - last[0].lateral_cm) <= config.AVOID_SAME_SIDE_CM)

    def _next_distance(self, wheel_cm):
        if self._next_obstacle is None:
            return INF
        obj, seen_at, _ = self._next_obstacle
        return max(0.0, obj.forward_cm - max(0.0, wheel_cm - seen_at))

    def _lane_clear(self, index):
        """No camera obstacle close ahead in that lane."""
        hit = self.ahead.get(index)
        if hit is None or hit[0] > config.AVOID_LANE_BLOCKED_CM:
            return True
        # 2026-12-13: the box being passed sits a few cm "ahead" beside the car's nose until it leaves
        # view. Once the car is alongside it, it must not keep its own lane blocked (run 183847 could
        # not merge back left although the gap was there). Only a hit within a car length counts as it.
        box = self.pass_obstacle
        return (box is not None and not box.passed and index == self.home_lane
                and box.remaining <= config.CAR_LENGTH_CM
                and hit[0] <= config.CAR_LENGTH_CM + 2 * config.LANE_JUMP_CM)

    def _consider_avoid(self, objects, obstacles, wheel_cm, now):
        """An obstacle in this lane closer than AVOID_DISTANCE_CM: pick a side."""
        if not config.AUTO_AVOID or self._request is not None:
            return
        next_obstacle = self._next_obstacle
        if next_obstacle is not None:
            forward = self._next_distance(wheel_cm)
            obj = next_obstacle[0]
            hit = forward, obj.lane_pos
        elif self.avoiding:
            return
        else:
            hit = self.ahead.get(self.lane_index)
        requested = config.LANE_CHANGE_LENGTH_CM / max(config.MERGE_SHARPNESS, 0.1)
        horizon = max(config.AVOID_DISTANCE_CM, requested + config.AVOID_FORWARD_CLEARANCE_CM)
        if hit is None or hit[0] >= horizon:
            self._avoid_hits = 0
            return
        forward, lane_pos = hit
        if next_obstacle is None:
            # 2026-12-14 run 024403: a box on the line between lanes 1 and 2, 1.2-1.7 m out, flickered
            # into lane 1 for a frame and the car merged away from it. Far out, one pixel is over half a
            # centimetre sideways. Beyond AVOID_DECIDE_CM a box near a lane line is left for later (there
            # is still room to decide at 1.1 m), and the first avoidance needs AVOID_CONFIRM_FRAMES
            # in-lane sightings in a row.
            # How far the box reaches into the strip the car sweeps, against the sideways uncertainty
            # of a sighting at that range (AVOID_LATERAL_ERR_FRAC of the range): a box a hand's width
            # inside the next lane read as straddling the line at 1.2 m.
            seen = next((o for o in objects if o.forward_cm == forward), None)
            if lane_pos is not None and seen is not None:
                across = lane_pos * config.LANE_WIDTH_TRUE_CM
                centre = (self.lane_index + 0.5) * config.LANE_WIDTH_TRUE_CM
                strip = _half_car_width() + config.AVOID_CLEARANCE_CM
                if across >= centre:
                    intrusion = (centre + strip) - (across - seen.half_width_cm)
                else:
                    intrusion = (across + seen.half_width_cm) - (centre - strip)
                if intrusion < getattr(config, "AVOID_LATERAL_ERR_FRAC", 0.03) * forward:
                    self._avoid_hits = 0
                    return
            self._avoid_hits += 1
            if self._avoid_hits < getattr(config, "AVOID_CONFIRM_FRAMES", 3):
                return
        sides = []
        if self.left_available:
            sides.append("left")
        if self.right_available:
            sides.append("right")
        # Choose the destination before constructing the single trajectory.
        # It must also be open alongside and immediately beyond the target.
        # A box in the destination lane must leave room to get past mine and come back:
        # the rear clearing my box plus most of the return curve (the weave, 2026-12-06).
        clear_until = forward + getattr(config, "AVOID_WEAVE_GAP_CM", config.AVOID_RETURN_MARGIN_CM)
        ordinary_sides = sides
        sides = [side for side in ordinary_sides
                 if self.ahead.get(self.lane_index + (-1 if side == "left" else 1), (INF,))[0] > clear_until]
        if next_obstacle is None:
            # The hit may be a box filed under this lane by its width (modes: ahead), so match by range.
            obj = next((o for o in objects if o.forward_cm == forward and o.lane_pos is not None), None)
        if obj is None or obj.lane_pos is None or (self._lane is None and self.mapped is None):
            return
        heading = self._lane.heading if self._lane is not None else self.mapped.heading
        box = PassObstacle(obj, heading, wheel_cm)
        if next_obstacle is not None:
            box.remaining -= obj.forward_cm - forward
        weave_sides = []
        if self.mapped is not None and self._lane is not None and self._lane.lane_confirmed:
            for side, sign, distance in (("left", -1, obstacles.left), ("right", 1, obstacles.right)):
                destination = self.lane_index + sign
                if (side not in sides and 0 <= destination < config.LANE_COUNT and destination in self.ahead
                        and distance > config.SIDE_CLEAR_DISTANCE_CM):
                    weave_sides.append(side)
        # 2026-12-13 (user, run 194052): the next lane blocked beside us but the lane beyond it free. Cross
        # both in one curve, if the sweep clears every known box; the ordinary and weave moves come first.
        double_sides = []
        if self.mapped is not None and self._lane is not None and self._lane.lane_confirmed:
            for side, sign, distance in (("left", -1, obstacles.left), ("right", 1, obstacles.right)):
                far = self.lane_index + 2 * sign
                # Also a fallback for a side that looks open but whose one-lane curve does not fit (two
                # boxes side by side merge into one wide blob labelled the far one's lane).
                if (0 <= far < config.LANE_COUNT
                        and distance > config.SIDE_CLEAR_DISTANCE_CM and self._lane_clear(far)
                        and self.ahead.get(far, (INF,))[0] > clear_until):
                    double_sides.append(side)
        if not sides and not weave_sides and not double_sides:
            self._no_way(f"no free lane beside the obstacle {forward:.0f} cm ahead")
            return
        choices = sides + weave_sides + double_sides
        if len(sides) == 2:
            # Pass on the side the obstacle is not on, when it clearly sits
            # on one side; a box near the lane centre takes the preferred
            # side so the choice does not flip on a centimetre of noise.
            frac = (lane_pos - math.floor(lane_pos)) if lane_pos is not None else 0.5
            margin = getattr(config, "AVOID_SIDE_MARGIN", 0.0)
            if frac >= 0.5 + margin:
                direction = "left"
            elif frac <= 0.5 - margin:
                direction = "right"
            else:
                direction = getattr(config, "AVOID_PREFER_SIDE", "right")
        else:
            direction = choices[0]

        def is_next_box(other):
            """Whether this sighting is the remembered next box itself, not a further obstacle."""
            if next_obstacle is None or other.lane_index != self.lane_index:
                return False
            if abs(other.lateral_cm - obj.lateral_cm) > config.LANE_JUMP_CM:
                return False
            if other.clipped:
                # A clipped blob has no range, so it can only be the next box when that box is close
                # enough to run off the image. 2026-12-13 (replay of run 184550): the box beside the
                # car, clipped at the edge, was taken for a sighting of the box 90 cm ahead and left
                # out of the sweep for the way back.
                return forward <= config.AVOID_FORWARD_CLEARANCE_CM + config.LANE_JUMP_CM
            return abs(other.forward_cm - forward) <= config.LANE_JUMP_CM

        nearby = [PassObstacle(other, heading, wheel_cm) for other in objects
                  if other.lane_pos is not None and other.forward_cm is not None and other is not obj
                  and not is_next_box(other)]
        if self.pass_obstacle is not None and not self.pass_obstacle.passed:
            # The box being passed is beside the car already; the sweep only keeps the tail out of it
            # (2026-12-14 run 084424: tracked a few cm ahead live, it got the two-lane extra clearance
            # and the crossing was refused by a hair, so the sharp one-lane pass went instead).
            self.pass_obstacle.being_passed = True
            nearby.append(self.pass_obstacle)
        # Recheck the first box as well when a new avoidance starts before it is fully behind.
        # One side can carry several plans (a weave into the next lane and a two-lane crossing past it);
        # the preferred side's plans come first, in the order ordinary, weave, two lanes.
        # 2026-12-14 run 083816: the sharp one-lane pass was taken past a box on the lane line, aiming at
        # the far edge of the next lane, and under-delivered by 11 cm; the two-lane crossing was the clean
        # answer. Order: gentle one-lane curve, weave, two-lane crossing, and only then the sharp pass.
        plans = ([(side, "change") for side in sides] + [(side, "weave") for side in weave_sides]
                 + [(side, "double") for side in double_sides] + [(side, "sharp") for side in sides])
        plans = [p for p in plans if p[0] == direction] + [p for p in plans if p[0] != direction]
        lanes = 1
        chosen = None
        for side, mode in plans:
            if mode == "weave":
                path = None
                turn = self._plan_weave(side, box, nearby)
            elif mode == "double":
                path = self._plan_change(side, box, nearby, lanes=2)
                turn = None
            elif mode == "sharp":
                path = None
                turn = self._plan_turn(side, box, nearby)
            else:
                path = self._plan_change(side, box, nearby)
                turn = None
            if path is not None or turn is not None:
                direction = side
                chosen = mode
                lanes = 2 if mode == "double" else 1
                break
        else:
            self._no_way(f"cannot pass the obstacle {box.remaining:.0f} cm ahead: "
                         + ("no gyro pose" if self.mapped is None else f"no clear path on the {direction}"))
            return

        if self.home_lane is None:
            self.home_lane = self.lane_index
        self.avoiding = True
        self.pass_obstacle = box
        self._next_obstacle = None
        if chosen == "weave":
            destination = self.lane_index + int(turn.side)
            next_box = min((other for other in objects if other.lane_index == destination
                            and other.forward_cm is not None and not other.clipped),
                           key=lambda other: other.forward_cm, default=None)
            if next_box is not None:
                self._next_obstacle = next_box, wheel_cm, destination
        self._centred_since = None
        self._return_since = None
        self.path = path if turn is None else turn
        self.turn = turn
        self.tight = True
        self.short_pass = turn is not None
        self.hold_offset = self.turn_command = 0.0
        shape = f"sharp turn of {math.degrees(turn.angle):.0f} deg" if turn else f"{path.length:.0f} cm path"
        if lanes == 2:
            shape += " across two lanes"
        print(f"Avoiding {direction}: {shape}, obstacle {box.remaining:.0f} cm ahead")
        self._begin_change(now, direction, lanes)

    def _no_way(self, reason):
        """No plan round the obstacle this frame. 2026-12-13: this used to stop the car for good
        ("cannot pass ...", a page click to go on) even 100 cm out. Now it is said once and the car
        carries on slowing; AVOID_BLOCKED_STOP_CM parks it short of the box, and every frame from
        there is a fresh chance (a box's range settles, a lane clears, a two-lane crossing fits)."""
        key = "".join(ch for ch in reason if not ch.isdigit())
        if key != self._no_way_said:
            print(f"Waiting for a way round: {reason}")
            self._no_way_said = key

    def _finish_avoidance(self):
        self.avoiding = False
        self.home_lane = None
        self.pass_obstacle = None
        self.tight = False
        self.hold_offset = 0.0

    def _consider_return(self, lane, now):
        """Past the obstacle and settled in the new lane: go back to the home
        lane when it is clear."""
        if not config.AVOID_RETURN or not self.avoiding or self.home_lane is None or self._request is not None:
            return
        # Settled means centred with a small heading for AVOID_RETURN_DWELL_S
        # without a break. Starting the second change while still crabbing
        # from the first one overshoots the home lane.
        if self.pass_obstacle is None or self.home_lane == self.lane_index:
            return
        if self._return_since is None:
            self._return_since = now
        if lane is None or not lane.lane_confirmed or lane.lane_index != self.lane_index:
            self._centred_since = None
            return
        centred = (abs(lane.offset) < config.AVOID_RETURN_CENTRED_CM
                   and abs(lane.heading) < config.AVOID_RETURN_HEADING)
        # Relaxed: offset small for a while but the heading never reads
        # small (an edge lane's pair carries a heading bias). Go anyway.
        # Also when a box is coming up in this lane (the weave): no time to dwell.
        hit = self.ahead.get(self.lane_index)
        urgent = hit is not None and hit[0] < config.SLOW_DISTANCE_CM
        relaxed = (abs(lane.offset) < 1.5 * config.AVOID_RETURN_CENTRED_CM
                   and abs(lane.heading) < config.LANE_CHANGE_DONE_HEADING
                   and (urgent or now - self._return_since > getattr(config, "AVOID_RETURN_RELAXED_S", 1e9)))
        if not centred and not relaxed:
            self._centred_since = None
            return
        if self._centred_since is None:
            self._centred_since = now
        if not relaxed and now - self._centred_since < config.AVOID_RETURN_DWELL_S:
            return
        if not self.pass_obstacle.passed:
            return
        # Room: do not start back when the tape visibly ends just ahead. ahead_cm is the farthest
        # fitted tape sample on the floor, about 80 cm on open track (the fit's ROI), so this only
        # catches an end already in view (2026-12-06: a return begun 77 cm before the end of the
        # test straight ran off the tape mid-merge and spun; see also LANE_CHANGE_BLIND_S).
        if lane.ahead_cm is not None and lane.ahead_cm < getattr(config, "AVOID_RETURN_MIN_TAPE_CM", 0.0):
            return
        direction = "left" if self.home_lane < self.lane_index else "right"
        available = self.left_available if direction == "left" else self.right_available
        if not available or not self._lane_clear(self.home_lane):
            return
        self._request = direction
        self._auto = True

    # ----- lane changes -----

    def _set_available(self, lane, obstacles):
        self.left_available = False
        self.right_available = False
        if self._hold or self.state == CHANGE_LANE:
            return
        # The course is known (LANE_COUNT lanes), so once the camera has
        # confirmed which lane this is, the neighbors exist whether or not
        # their far line is in view. From the middle lane the reds are
        # outside the camera's field of view, so requiring them never offered
        # a change. Seeing the far line still counts when the lane is not
        # confirmed (one line only). A neighbour with a camera obstacle close
        # ahead is not offered either.
        pose = self.mapped
        center = (self.lane_index + 0.5) * config.LANE_WIDTH_TRUE_CM
        known = getattr(lane, "lane_confirmed", False) or (
            self._next_obstacle is not None and pose is not None
            and abs(pose.x - center) < config.LANE_CHANGE_DONE_CM
            and abs(pose.heading) < config.LANE_CHANGE_DONE_HEADING)
        if (self.lane_index - 1 >= 0 and (known or getattr(lane, "neighbor_left", False))
                and obstacles.left > config.SIDE_CLEAR_DISTANCE_CM
                and self._lane_clear(self.lane_index - 1)):
            self.left_available = True
        if (self.lane_index + 1 < config.LANE_COUNT and (known or getattr(lane, "neighbor_right", False))
                and obstacles.right > config.SIDE_CLEAR_DISTANCE_CM
                and self._lane_clear(self.lane_index + 1)):
            self.right_available = True

    def _consider_request(self, now, objects):
        direction = self._request
        if direction is None:
            return
        auto = self._auto
        self._request = None
        self._auto = False
        if direction == "left" and not self.left_available:
            return
        if direction == "right" and not self.right_available:
            return
        if not auto:
            # A button press overrides any avoidance plan.
            self._finish_avoidance()
            self._next_obstacle = None
        self.short_pass = False
        self.path = self.turn = None
        self.tight = False
        self.hold_offset = self.turn_command = 0.0
        if config.LANE_CHANGE_PATH:
            self.path = self._plan_change(direction)
            if auto and self.avoiding and self.path is not None and self._lane is not None:
                # Merging back: the curve, and the straight run after it, must clear every box
                # in view (the one in the lane being left, or one just inside the home lane).
                boxes = [PassObstacle(obj, self._lane.heading, self._odom) for obj in objects
                         if obj.lane_pos is not None and obj.forward_cm is not None]
                center = (self.lane_index + 0.5) * config.LANE_WIDTH_TRUE_CM
                blocked = next((b for b in boxes if not b.fits_path(self.path, center, [o for o in boxes if o is not b])), None)
                if blocked is not None:
                    if not self._return_blocked:
                        print(f"Return {direction} waits: box {blocked.remaining:.0f} cm ahead in the way")
                    self._return_blocked = True
                    self.path = None
                    return
                self._return_blocked = False
        self._begin_change(now, direction)

    def _begin_change(self, now, direction, lanes=1):
        self.state = CHANGE_LANE
        self.change_direction = direction
        self.change_lanes = lanes
        self.phase = "turn_out" if self.turn else "shift"
        self._turn_odom = None
        self._phase_t0 = now
        self._settle_since = None
        self._settle_from = None
        self._last_offset = None
        self._jump_frames = 0
        self._blind_since = None
        self.left_available = False
        self.right_available = False

    def _plan_change(self, direction, obstacle=None, nearby=(), lanes=1):
        sign = -1 if direction == "left" else 1
        # Twice the width at the same peak curvature needs sqrt(2) the length (the curve's bend goes
        # as width over length squared). The two-lane escape takes at least LANE_CHANGE_DOUBLE_SHARPNESS:
        # the gentle one-lane merge (Merge 1.0, 75 cm) made it 106 cm long and it never had the room
        # (2026-12-14 run 021308: a wall across two lanes seen at 105 cm, parked at 40).
        sharpness = max(config.MERGE_SHARPNESS, 0.1)
        if lanes > 1:
            sharpness = max(sharpness, getattr(config, "LANE_CHANGE_DOUBLE_SHARPNESS", sharpness))
        length = config.LANE_CHANGE_LENGTH_CM / sharpness * math.sqrt(lanes)
        lane = self._lane
        x0 = lane.offset if lane is not None else 0.0
        x1 = sign * config.LANE_WIDTH_CM * lanes
        heading = 0.0
        center = (self.lane_index + 0.5) * config.LANE_WIDTH_TRUE_CM
        # 2026-12-10 23:55: the camera's distance to the next lane's middle read 15-20 cm (median 17) on the mat
        # with the measured horizon, against 19.05 real (far lines sit near the image edge), so every curve was
        # planned 2-4 cm short and the car turned in a second time. MERGE_SHIFT_FULL_LANE plans one lane width.
        if lanes == 1 and lane is not None and not getattr(config, "MERGE_SHIFT_FULL_LANE", 0):
            current = lane.lane_map.get(self.lane_index)
            destination = lane.lane_map.get(self.lane_index + sign)
            if current and current.observed and destination and destination.observed:
                distance = destination.center_cm - current.center_cm
                if sign * distance > 0:
                    x1 = distance
        if obstacle:
            if self.mapped is not None:
                position, heading = self.mapped.x, self.mapped.heading
            elif lane is not None and lane.lane_confirmed and lane.lane_pos is not None:
                position, heading = lane.lane_pos * config.LANE_WIDTH_TRUE_CM, lane.heading
            else:
                return None
            x0 = (position - center) * lanepath.lane_scale()
        width = abs(x1-x0) / lanepath.lane_scale()
        normal_length = max(length, 1.875 * width / math.tan(config.LANE_CHANGE_MAX_PATH_HEADING), 5.0)
        if obstacle is None:
            return lanepath.LanePath(self._odom, x0, x1, normal_length)

        # The gentle curve is used at its full length only: it must be across one camera-to-axle
        # length plus clearance before the box. A shortened one is sharper than the pursuit
        # steering can follow, so a closer box gets the sharp turn instead (_plan_turn).
        room = obstacle.remaining - config.CORNER_CAMERA_TO_AXLE_CM - config.AVOID_CLEARANCE_CM
        if room < normal_length:
            return None
        clearance = None
        if lanes > 1:
            # 2026-12-14 run 021755: the 66 cm two-lane S was driven 7-8 cm wide of its plan (heading
            # 35-39 deg) and the car's corner caught the wall's box while leaving the middle lane. Use
            # the room there is, up to the one-lane Merge's gentleness, and sweep with more clearance.
            longest = normal_length * getattr(config, "LANE_CHANGE_DOUBLE_STRETCH", 1.3)
            normal_length = max(normal_length, min(room - config.CAR_LENGTH_CM, longest))
            clearance = getattr(config, "LANE_CHANGE_DOUBLE_CLEARANCE_CM", config.AVOID_CLEARANCE_CM)
        path = lanepath.LanePath(self._odom, x0, x1, normal_length, heading)
        return path if obstacle.fits_path(path, center, nearby, clearance) else None

    def _pass_target(self, direction, obstacle, lane_index=None):
        """Where the car's centre has to end up to pass on this side, in cm across the track
        from its left edge: the next lane's centre, or farther over if the box reaches into
        that lane. None if the track has no room there."""
        sign = -1 if direction == "left" else 1
        half = _half_car_width()
        if lane_index is None:
            lane_index = self.lane_index
        lane = (lane_index + sign + 0.5) * config.LANE_WIDTH_TRUE_CM
        widest = config.LANE_COUNT * config.LANE_WIDTH_TRUE_CM - half
        # The spare margin is a wish, not a requirement: a centred 12.6 cm box in the middle
        # lane needs the car's centre 0.3 cm past the track edge with it, and nothing stops the
        # pass without it (2026-12-06: "no room on the right" at 86 cm, both sides refused).
        for spare in (config.AVOID_SPARE_CM, 0.0):
            edge = obstacle.center + sign * (obstacle.half_width + half + config.AVOID_CLEARANCE_CM + spare)
            target = sign * max(sign * lane, sign * edge)
            if half <= target <= widest:
                return target
        return None

    def _plan_weave(self, direction, obstacle, nearby):
        """Enter an occupied lane only if a second sharp pass also fits the known boxes."""
        turn = self._plan_turn(direction, obstacle, nearby)
        if turn is None:
            return None

        destination = self.lane_index + int(turn.side)
        width = config.LANE_WIDTH_TRUE_CM
        center = (self.lane_index + 0.5) * width
        _, end_z, _ = turn.poses[-1]
        axle_x = center + turn.target
        margin = config.AVOID_TURN_MARGIN_CM
        for d in (0.0, margin / 2, margin):
            if any(not box.clear_of_pose(axle_x, end_z + d, 0.0) for box in (obstacle, *nearby)):
                return None
        end_z += config.CORNER_CAMERA_TO_AXLE_CM + margin
        next_box = min((box for box in nearby if destination * width <= box.center < (destination + 1) * width),
                       key=lambda box: box.remaining, default=None)
        if next_box is None:
            return None

        def from_end(box):
            adjusted = copy(box)
            adjusted.remaining -= end_z
            return adjusted

        blockers = [from_end(box) for box in (obstacle, *nearby) if box is not next_box]
        opposite = "right" if direction == "left" else "left"
        escape = self._plan_turn(opposite, from_end(next_box), blockers, lane_index=destination,
                                 start=(axle_x, 0.0))
        return turn if escape is not None else None

    def _plan_turn(self, direction, obstacle, nearby=(), *, lane_index=None, start=None):
        """Plan a sharp pass, checking whether it can finish beside the box if needed."""
        lane_index = self.lane_index if lane_index is None else lane_index
        target = self._pass_target(direction, obstacle, lane_index)
        if start is None and self.mapped is not None:
            start = self.mapped.x, self.mapped.heading
        if start is None or target is None or obstacle.remaining < config.AVOID_TURN_START_MIN_CM:
            return None
        arm = config.CORNER_CAMERA_TO_AXLE_CM
        x, heading = start
        center = (lane_index + 0.5) * config.LANE_WIDTH_TRUE_CM
        axle = x - arm * math.sin(heading)
        # The farthest any part of the car gets ahead of the axle at any angle.
        reach = max(math.hypot(arm, config.CAR_WIDTH_CM / 2),
                    math.hypot(config.CAR_WHEEL_DIAMETER_CM / 2, _half_car_width()))
        forward = (obstacle.remaining + arm * math.cos(heading) - reach
                   - config.AVOID_CLEARANCE_CM - config.AVOID_TURN_MARGIN_CM)
        forward = min(forward, config.LANE_CHANGE_LENGTH_CM / max(config.MERGE_SHARPNESS, 0.1))
        path = lanepath.TurnPath(self._odom, axle - center, target - center, forward, heading)
        if path.feasible:
            clear = all(o.clear_of_pose(center + x, z, h) for o in nearby for x, z, h in path.poses)
            return path if clear else None

        # The car can finish straightening beside the box if its wheels and
        # body stay clear throughout the turn and the straight run past it.
        path = lanepath.TurnPath(self._odom, axle - center, target - center, None, heading)
        if not path.feasible:
            return None
        track_width = config.LANE_COUNT * config.LANE_WIDTH_TRUE_CM
        margin = config.AVOID_TURN_MARGIN_CM
        end = max(0, math.ceil(obstacle.remaining + config.AVOID_RETURN_MARGIN_CM - path.poses[-1][1]))
        poses = path.poses + [(path.target, path.poses[-1][1] + d, 0.0) for d in range(1, end + 1)]
        for offset, z, angle in poses:
            x = center + offset
            sin_h, cos_h = math.sin(angle), math.cos(angle)
            for cx, _, half_length, half_width in _footprint(x, z, sin_h, cos_h):
                extent = half_length * abs(sin_h) + half_width * abs(cos_h)
                if cx - extent < 0 or cx + extent > track_width:
                    return None
            if not obstacle.clear_of_pose(x, z + margin, angle):
                return None
            if any(not other.clear_of_pose(x, z, angle) for other in nearby):
                return None
        return path

    def _turn_lateral_error(self):
        """Signed axle distance still needed toward the passing side."""
        turn = self.turn
        heading = self.mapped.heading
        center = (self.lane_index + 0.5) * config.LANE_WIDTH_TRUE_CM
        axle = self.mapped.x - config.CORNER_CAMERA_TO_AXLE_CM * math.sin(heading)
        return turn.side * (center + turn.target - axle)

    def _advance_turn(self, yaw_rate):
        """Move the sharp pass on a phase from the gyro pose. True when it is finished.
        Predict actuator lag when starting to unwind. Hand over on measured
        lateral position, heading and rotation once the car has straightened."""
        turn = self.turn
        heading = self.mapped.heading
        angle = turn.side * heading                       # turned toward the passing side
        rate = -turn.side * (yaw_rate or 0.0)             # gyro + = left
        left_to_go = self._turn_lateral_error()
        # The servo answers STEER_DELAY_S late (2026-12-10 21:47: with only the 0.15 s coast lead the
        # car kept full lock 0.2 s too long on the way back and swung into the box it was passing).
        # Switch each phase on where the car will be when the wheels actually answer.
        lead = max(config.CORNER_COAST_S, getattr(config, "STEER_DELAY_S", 0.0))
        now = time.monotonic()
        speed = 0.0
        if self._turn_odom is not None and now > self._turn_odom[1]:
            speed = max(0.0, (self._odom - self._turn_odom[0]) / (now - self._turn_odom[1]))
            speed = min(speed, 2.0 * config.NOMINAL_SPEED_CMPS)
        self._turn_odom = (self._odom, now)
        turning = rate if self.phase != "turn_back" else 0.0
        angle_then = max(0.0, angle + max(0.0, turning) * lead)
        drift = speed * lead * math.sin(max(0.0, 0.5 * (angle + angle_then)))
        # What turning back from that angle will still carry the axle across.
        carry = turn.turn_back_radius * (1.0 - math.cos(angle_then))
        if self.phase != "turn_back" and left_to_go - drift <= carry:
            self.phase = "turn_back"
        elif self.phase == "turn_out" and angle_then >= turn.angle:
            self.phase = "straight"
        return (self.phase == "turn_back" and yaw_rate is not None
                and abs(left_to_go) <= config.AVOID_TURN_DONE_LATERAL_CM
                and abs(angle) <= config.AVOID_TURN_DONE_RAD
                and abs(yaw_rate) <= config.LANE_CHANGE_DONE_YAW_RATE)

    def turn_wheels(self, steer, base_duty, gyro_rate=None, dt=0.05):
        """(left, right) duty while turning sharply past an obstacle, or None when not doing that.
        steer is LaneFollower.steer(kappa, duty)."""
        if self.turn is None or self.state != CHANGE_LANE or self.mapped is None or base_duty <= 0:
            self.turn_command = 0.0
            return None
        turn = self.turn
        duty = min(base_duty, config.AVOID_TURN_DUTY_PCT)
        speed = max(config.NOMINAL_SPEED_CMPS, 1.0)
        if self.phase == "straight":
            error = turn.angle - turn.side * self.mapped.heading
            wanted = -turn.side * config.CORNER_HEADING_GAIN * error
            wanted -= config.HEADING_DAMPING * (gyro_rate or 0.0)
            self.turn_command = max(-config.MAX_OMEGA, min(config.MAX_OMEGA, wanted))
            return steer(self.turn_command / speed, duty)
        if self.phase == "turn_out":
            curve = -turn.side / turn.turn_out_radius
            self.turn_command = curve * speed
            return steer(curve, duty)

        # Keep a small heading into the destination until the axle has
        # crossed far enough. Ramp the return instead of commanding full lock.
        error = self._turn_lateral_error()
        target_heading = math.atan2(error, config.AVOID_TURN_RETURN_LOOKAHEAD_CM)
        target_heading = max(-turn.angle, min(turn.angle, target_heading))
        heading = turn.side * self.mapped.heading
        rate = -turn.side * (gyro_rate or 0.0)
        # Brake the rotation while the servo is still unwinding. With a right
        # turn, for example, a left yaw rate reduces the projected right heading.
        lead = min(0.25, config.STEER_DELAY_S)
        projected_heading = heading + rate * lead
        demand = (config.CORNER_HEADING_GAIN * (projected_heading - target_heading)
                  + config.HEADING_DAMPING * rate)
        heading_error = heading - target_heading
        # As rotation settles, unwind to neutral before asking for the opposite
        # lock on a small predicted overshoot. A real heading error still steers.
        if demand * heading_error <= 0 and abs(heading_error) < config.AVOID_TURN_REVERSAL_RAD:
            demand = 0.0
        demand = max(-speed / turn.turn_out_radius, min(speed / turn.turn_back_radius, demand))
        step = config.AVOID_TURN_RETURN_RATE * min(max(dt, 0.0), 0.1)
        self.turn_command += max(-step, min(step, turn.side * demand - self.turn_command))
        return steer(self.turn_command / speed, duty)

    def _lane_target(self):
        """Stay out at the passing position until the obstacle is behind."""
        passing = self.tight and self.pass_obstacle is not None and not self.pass_obstacle.passed
        return self.hold_offset * lanepath.lane_scale() if passing else self.gap_target

    def _change_speed(self, obstacles):
        """Drive level during a lane change, as a fraction of the base duty: 1 scaled down for a
        sharp merge (Merge slider, MERGE_SLOWDOWN), or SLOW_FRACTION if something is close ahead."""
        # 2026-12-10 (user): no slowing while merging. TURN_KEEP_SPEED 0 = slow near a box as before.
        if not getattr(config, "TURN_KEEP_SPEED", 0) and (self.short_pass or self.front < config.SLOW_DISTANCE_CM):
            return config.SLOW_FRACTION
        merge = max(getattr(config, "MERGE_SHARPNESS", 1.0), 0.1)
        slow = merge ** -getattr(config, "MERGE_SLOWDOWN", 0.0) if merge > 1.0 else 1.0
        return max(config.SLOW_FRACTION, config.LANE_CHANGE_SPEED_FRAC * slow)

    def _changing(self, lane, obstacles, now, yaw_rate):
        direction = self.change_direction
        sign = -1.0 if direction == "left" else 1.0
        if now - self._phase_t0 > config.LANE_CHANGE_TIMEOUT_S:
            self._fail()
            return self.state, 0.0, 0.0
        # Crossing, the camera is ignored on purpose, so the distance is limited instead. Arriving, a
        # reading must be believable (agree with the pose); junk off the course does not count.
        posed = self.mapped is not None and self.path is not None
        crossing = posed and self.phase == "shift"
        if crossing and self._odom > self.path.s_end + config.LANE_CHANGE_OVERRUN_CM:
            self._fail("the lane change did not reach the new lane")
            return self.state, 0.0, 0.0
        seen = self.mapped.corrected if posed else lane is not None
        if self.phase in TURN_PHASES or crossing or seen:
            self._blind_since = None
        elif self._blind_since is None:
            self._blind_since = now
        elif now - self._blind_since > getattr(config, "LANE_CHANGE_BLIND_S", 1.0):
            self._fail("no believable lane reading during the lane change")
            return self.state, 0.0, 0.0

        if self.phase in TURN_PHASES:
            if self.mapped is None:
                self._fail("lost the gyro pose during the avoidance turn")
                return self.state, 0.0, 0.0
            if self._advance_turn(yaw_rate):
                destination = self.lane_index + int(sign)
                center = (destination + 0.5) * config.LANE_WIDTH_TRUE_CM
                arrived = self.lane_index * config.LANE_WIDTH_TRUE_CM + config.LANE_WIDTH_TRUE_CM / 2 + self.turn.target
                self.hold_offset = arrived - center
                self.relock = True
                self.relock_shift = sign * config.LANE_WIDTH_CM
                held = self.hold_offset * lanepath.lane_scale()
                self.path = lanepath.LanePath(self._odom, held, held, 5.0)
                self.path.settling = True
                self.turn = None
                self.turn_command = 0.0
                self._follow_next = False      # a sharp pass settles onto its held position as before
                self.phase = "settle"
                self._phase_t0 = now
                self._settle_since = None
                self._settle_from = None
            return self.state, self._change_speed(obstacles), self._path_target()

        if self.phase == "shift":
            if lane is not None or (self.path is not None and self.mapped is not None):
                # The measured centre jumps onto the new pair of lines. One
                # frame is not enough: mid-change the fit sometimes flips for a
                # single frame (run 2026-11-22 21:04) and relocking on that
                # left the car between lanes. Need LANE_JUMP_FRAMES in a row.
                if self.path is not None:
                    destination = self.lane_index + int(sign) * self.change_lanes
                    if self.mapped is None:
                        destination_seen = lane.lane_confirmed and lane.lane_index == destination
                    else:
                        center = (destination + 0.5) * config.LANE_WIDTH_TRUE_CM
                        if getattr(config, "MERGE_PURSUIT", 0):
                            # 2026-12-10 (user): merging by pure pursuit, the change is done once the
                            # remembered position is near the new middle and the car has turned back straight.
                            near = (abs(self.mapped.x-center) < config.MERGE_PURSUIT_DONE_CM
                                    and abs(self.mapped.heading) < config.MERGE_PURSUIT_DONE_HEADING)
                            # 2026-12-11 00:02 runs: the car came in at a shallow angle 3-5 cm out and was
                            # stopped ("did not reach the new lane"). Past the curve's length, being in the
                            # new lane is enough: lane following takes over, as with the curve.
                            destination_seen = near or (self._odom >= self.path.s_end
                                                        and abs(self.mapped.x-center) < config.LANE_WIDTH_TRUE_CM / 2)
                        elif getattr(config, "MERGE_HANDOVER_AT_PATH_END", 0):
                            # 2026-12-10 (user: "one direct motion"): follow the planned curve to its
                            # end, which is the new lane's centre, pointing along it. Handing over 5 cm
                            # short left the rest to one-line camera readings and slow settling.
                            destination_seen = (self._odom >= self.path.s_end
                                                and abs(self.mapped.x-center) < config.LANE_WIDTH_TRUE_CM / 2)
                        else:
                            destination_seen = abs(self.mapped.x-center) < config.LANE_WIDTH_TRUE_CM * config.MERGE_HANDOVER_FRACTION
                else:
                    destination_seen = (self._last_offset is not None
                                        and abs(lane.offset - self._last_offset) > config.LANE_WIDTH_CM * 0.5)
                if destination_seen:
                    self._jump_frames += 1
                else:
                    self._jump_frames = 0
                jumped = self._jump_frames >= getattr(config, "LANE_JUMP_FRAMES", 2)
                if jumped:
                    self._jump_frames = 0
                    self.phase = "settle"
                    self._phase_t0 = now
                    self._settle_since = None
                    self._settle_from = None
                    self.relock = True
                    self._last_offset = lane.offset if lane is not None else None
                    if self.path is not None:
                        self.relock_shift = self.path.x1
                        self.path.recenter()
                        self.path.settling = True
                    # 2026-12-10 (user: "the moment the car turns back from merging it should start lane
                    # following"): with MERGE_FOLLOW_AT_CURVE_END the change ends on the next frame, once the
                    # relock above has put the steering in the new lane's frame. No settling to the middle.
                    self._follow_next = (self.path is not None
                                         and bool(getattr(config, "MERGE_FOLLOW_AT_CURVE_END", 0)))
                    return self.state, self._change_speed(obstacles), self._path_target()
            else:
                self._jump_frames = 0
            side = obstacles.left if direction == "left" else obstacles.right
            if side <= config.SIDE_CLEAR_DISTANCE_CM:
                if self.avoiding:
                    self._fail("side clearance lost during avoidance")
                    return self.state, 0.0, 0.0
                return self._cancel(lane, obstacles)
            if lane is not None and self._jump_frames == 0:
                self._last_offset = lane.offset
            if self.path is not None:
                return self.state, self._change_speed(obstacles), self._path_target()
            ramp_s = config.LANE_CHANGE_RAMP_S / max(getattr(config, "MERGE_SHARPNESS", 1.0), 0.1)
            ramp = min(1.0, (now - self._phase_t0) / max(ramp_s, 1e-3))
            return self.state, self._change_speed(obstacles), sign * config.LANE_WIDTH_CM * ramp

        destination = self.lane_index + int(sign) * self.change_lanes
        offset = 0.0
        # 2026-12-10 (user: after a merge the wheel on the side it came from rides on the yellow, every
        # time): the car is ~16.5 cm across the wheels in a 19 cm lane, so "done" within 5-6 cm left a wheel
        # on the line. A change that ends in a lane's middle now settles until within MERGE_CENTRE_CM.
        centre_cm = getattr(config, "MERGE_CENTRE_CM", 0.0) if abs(self.hold_offset) < 0.5 else 0.0
        done_cm = centre_cm or config.LANE_CHANGE_DONE_CM
        done_camera_cm = centre_cm or config.LANE_CHANGE_DONE_CAMERA_CM
        if self.mapped is not None:
            offset = self.mapped.x - (destination + 0.5) * config.LANE_WIDTH_TRUE_CM - self.hold_offset
            centered = abs(offset) < done_cm and abs(self.mapped.heading) < config.LANE_CHANGE_DONE_HEADING
            # 2026-12-06: the pose alone declared a left merge done with the car still on the
            # yellow boundary (slipping inside wheel ran the odometer ahead); the follower then
            # centred on whichever pair the camera fitted, sometimes the lane just left. When the
            # camera has a confirmed lane it must agree: destination lane, and centred in it.
            if centered and self.mapped.corrected and lane is not None and lane.lane_confirmed:
                centered = (lane.lane_index == destination
                            and abs(lane.offset) < done_camera_cm)
        else:
            centered = (lane is not None and lane.lane_confirmed and lane.lane_index == destination
                        and abs(lane.offset) < done_cm
                        and abs(lane.heading) < config.LANE_CHANGE_DONE_HEADING)
        camera_confirmed = (lane is not None and lane.lane_confirmed and lane.lane_index == destination
                            and lane.left_lane_exists and lane.right_lane_exists
                            and (self.mapped is None or self.mapped.corrected))
        path_complete = self.path is None or self._odom >= self.path.s_end
        # The next box can use this lane as its starting point as soon as the car is in it.
        # Its planner will check the previous box's footprint even if it has not passed yet.
        handoff = (self.avoiding and self._next_obstacle is not None and self.mapped is not None
                   and abs(self.mapped.x - (destination + 0.5) * config.LANE_WIDTH_TRUE_CM)
                   < config.LANE_CHANGE_DONE_CM)
        settled = False
        if (centered and (path_complete or camera_confirmed)
                and yaw_rate is not None and abs(yaw_rate) < config.LANE_CHANGE_DONE_YAW_RATE):
            if self._settle_since is None:
                self._settle_since = now
            settled = handoff or now - self._settle_since >= config.LANE_CHANGE_SETTLE_S
        else:
            self._settle_since = None
        # 2026-12-10: settling holds the course the change started on, so on a bend it never gets
        # "centred" and drives straight across the lines. Once the car has been in the new lane for a
        # while by a camera-backed position, lane following takes over and centres it round the bend.
        if self._settle_from is None:
            self._settle_from = self._odom
        in_lane = (lane is not None and self.mapped is not None and self.mapped.corrected
                   and abs(offset) < config.LANE_WIDTH_TRUE_CM / 2)
        # Not centred yet: keep settling. Hand over off centre only after MERGE_SETTLE_MAX_CM (a bend, where
        # settling never centres; 30 cm handed over 5-10 cm off on the straight mat).
        if getattr(self, "_follow_next", False):
            self._follow_next = False
            settled = True
        handover_cm = config.LANE_CHANGE_HANDOVER_CM
        if centre_cm:
            handover_cm = max(handover_cm, getattr(config, "MERGE_SETTLE_MAX_CM", handover_cm))
        if settled or (path_complete and in_lane
                       and self._odom - self._settle_from >= handover_cm):
            self.lane_index += int(sign) * self.change_lanes
            self.change_lanes = 1
            self.change_direction = None
            self.phase = None
            self._last_offset = None
            self.path = None
            if (self.avoiding and self.lane_index == self.home_lane
                    and self.pass_obstacle is not None and self.pass_obstacle.passed):
                self._finish_avoidance()
            self._return_since = None
            self._centred_since = None
            return self._resume(lane, obstacles)
        return self.state, self._change_speed(obstacles), self._path_target()

    def merge_steering_blend(self):
        if self.state != CHANGE_LANE:
            return 0.0
        if self.path is None:
            return 1.0 if self.phase == "shift" else 0.0
        return self.path.steering_blend(self._odom)

    def merge_tracking_lane(self):
        if self.state == CHANGE_LANE and self.path is not None:
            return self._path_lane() if self.phase == "settle" else self.lane_index
        return None

    def camera_rule(self):
        """What the camera may do to the position estimate (see motionmap.LaneMapPose.update)."""
        if self.state != CHANGE_LANE:
            return None
        if self.phase == "settle":
            return "check"
        # 2026-12-10: past the middle of a smooth crossing, two-line readings may correct the position,
        # so the curve keeps steering until the car is really in the new lane (MERGE_CAMERA_LATE_SHIFT).
        if (getattr(config, "MERGE_CAMERA_LATE_SHIFT", 0) and self.phase == "shift"
                and isinstance(self.path, lanepath.LanePath) and self.mapped is not None
                and self.change_direction is not None):
            sign = -1 if self.change_direction == "left" else 1
            start = (self.lane_index + 0.5) * config.LANE_WIDTH_TRUE_CM
            if sign * (self.mapped.x - start) > self.change_lanes * config.LANE_WIDTH_TRUE_CM / 2:
                return "check2"
        return "off"

    def follow_path(self):
        """(curve, distance along the road) while a lane change has a smooth curve to follow, else None.
        The curve is in the same lane's coordinates as merge_tracking_lane()."""
        if self.state != CHANGE_LANE or not isinstance(self.path, lanepath.LanePath):
            return None
        return self.path, self._odom

    def _path_target(self):
        """The point on the planned curve one lookahead ahead of the car (the
        controller's target offset), or 0 when there is no curve."""
        if self.path is None:
            return 0.0
        look_true = config.PURE_PURSUIT_LOOKAHEAD_CM / lanepath.lane_scale()
        return self.path.offset_at(self._odom + look_true)

    def _cancel(self, lane, obstacles):
        """The destination closed up. Stay in this lane."""
        self.change_direction = None
        self.phase = None
        self._last_offset = None
        self.path = None
        return self._resume(lane, obstacles)

    def _resume(self, lane, obstacles):
        self.front = min(self.front, obstacles.front, self._camera_front())
        if self.front < config.SLOW_DISTANCE_CM:
            self.state = SLOW
            speed = config.SLOW_FRACTION
        else:
            self.state = FOLLOW_LANE
            speed = 1.0
        self._set_available(lane, obstacles)
        return self.state, speed, self._lane_target()

    def _fail(self, reason="lane change timed out"):
        self.turn = None
        self.turn_command = 0.0
        self.stop_reason = reason
        self._hold = True
        self.state = STOP
        self.phase = None
        self.change_direction = None
        self.change_lanes = 1
        self._last_offset = None
        self.path = None
