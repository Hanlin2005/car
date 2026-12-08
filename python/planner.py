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


def _footprint(axle_x, axle_z, sin_h, cos_h):
    """The car as two rectangles (centre x, centre z, half length, half width): the strip between
    the outer wheel edges, including tire length, and the narrower chassis for rear swing."""
    back = config.CORNER_CAMERA_TO_AXLE_CM - config.CAR_LENGTH_CM / 2
    half_wheels = (config.WHEEL_BASE_CM + config.CAR_WHEEL_WIDTH_CM) / 2
    return ((axle_x, axle_z, config.CAR_WHEEL_DIAMETER_CM / 2, half_wheels),
            (axle_x + back*sin_h, axle_z + back*cos_h, config.CAR_LENGTH_CM / 2, config.CAR_WIDTH_CM / 2))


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

    @staticmethod
    def _along_lane(obj, heading):
        return obj.forward_cm * math.cos(heading) - obj.lateral_cm * math.sin(heading)

    def matches(self, across, along):
        return (abs(across - self.center) <= config.LANE_JUMP_CM
                and abs(along - self.remaining) <= max(config.LANE_JUMP_CM, 0.15 * abs(self.remaining)))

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
        if located and (mapped is None or mapped.corrected):
            # Associate by position even if the tape detector changes the object's lane label.
            # A clipped or unrelated blob must not move the remembered obstacle farther away.
            for obj in objects:
                if obj.lane_pos is None or obj.forward_cm is None or obj.clipped:
                    continue
                across = obj.lane_pos * config.LANE_WIDTH_TRUE_CM
                if mapped is not None:
                    across = mapped.x + obj.lateral_cm*math.cos(heading) + obj.forward_cm*math.sin(heading)
                along = self._along_lane(obj, heading)
                if self.matches(across, along):
                    self.half_width = max(self.half_width, obj.half_width_cm)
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


    def fits_path(self, path, lane_center, nearby):
        # Sample the same curve the follower and overlays will use. Continue
        # straight into the destination lane until the whole car is past the box.
        end = max(path.length, self.remaining + config.AVOID_RETURN_MARGIN_CM)
        track_width = config.LANE_COUNT * config.LANE_WIDTH_TRUE_CM
        obstacles = (self, *nearby)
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
                if cx - extent < 0 or cx + extent > track_width:
                    return False
                if any(not o._rectangle_clear(cx, cz, sin_h, cos_h, half_length, half_width)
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
        depth = max(0., config.AVOID_RETURN_MARGIN_CM - config.CAR_LENGTH_CM)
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
        self.phase = None              # "shift" or "settle" during CHANGE_LANE
        self.lane_index = config.START_LANE
        self.left_available = False
        self.right_available = False
        self.relock = False            # camera switched to the destination lane
        self.relock_shift = None       # translate the pose for a planned merge
        self.front = INF               # nearest thing ahead in this lane's path (lidar or camera)
        self.avoiding = False          # left the home lane because of an obstacle
        self.home_lane = None          # lane to return to while avoiding
        self.ahead = {}                # lane_index -> (forward_cm, lane_pos) of the nearest camera obstacle
        self._request = None
        self._auto = False             # the pending request came from AUTO_AVOID
        self._phase_t0 = 0.0
        self._settle_since = None
        self._last_offset = None
        self.short_pass = False
        self.turn = None               # lanepath.TurnPath while turning sharply past an obstacle
        self.tight = False             # passing on a TurnPath: only actual contact stops the car
        self.hold_offset = 0.0         # cm from the lane centre to hold until the obstacle is behind
        self.turn_command = 0.0        # rad/s asked for by the sharp pass, + = left
        self.mapped = None
        self._hold = False             # a lane change that did not finish: stay stopped
        self.pass_obstacle = None
        self.stop_reason = ""
        self._return_since = None      # when the car first became eligible to return
        self._centred_since = None     # how long the car has sat centred in the new lane
        self._jump_frames = 0          # consecutive frames the centre has read as the new pair
        self._blind_since = None       # when the camera last stopped seeing any tape mid-change
        self._return_blocked = False   # the merge back was refused for a box in the way (printed once)
        self._odom = 0.0
        self.path = None               # lanepath.LanePath during a lane change (LANE_CHANGE_PATH)
        self._lane = None              # this frame's LaneInfo
        self.cornering = False         # a corner is being driven: no lane changes

    def start(self):
        self.state = FOLLOW_LANE
        self.short_pass = False
        self.turn = None
        self.tight = False
        self.hold_offset = self.turn_command = 0.0
        self.lane_index = config.START_LANE
        self.change_direction = None
        self.phase = None
        self._hold = False
        self.relock = False
        self._last_offset = None
        self._settle_since = None
        self.avoiding = False
        self.home_lane = None
        self.pass_obstacle = None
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

    def update(self, lane, obstacles, telemetry, ahead=None, yaw_rate=None, objects=(), wheel_cm=None, mapped=None, turn_command=None):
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
        visible_front = min((o.forward_cm for o in objects if o.forward_cm is not None
                             and abs(o.lateral_cm) <= corridor + o.half_width_cm), default=INF)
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
                visible_front = min((o.forward_cm for o in objects if o.forward_cm is not None
                                     and abs(o.lateral_cm) <= _half_car_width()), default=INF)
        self.front = min(self.front, visible_front, pass_front)
        if self.turn is not None:
            self.front = pass_front        # the camera and lidar see the very box being turned around
        self._set_available(lane, obstacles)

        if self._hold:
            self.state = STOP
            return self.state, 0.0, 0.0

        if self.state == IDLE:
            return self.state, 0.0, 0.0

        if self.avoiding:
            secondary = self._secondary_front(objects, corridor)
            self.front = min(self.front, secondary)
            if secondary <= config.ESTOP_DISTANCE_CM:
                self._fail("second obstacle too close during avoidance")
                return self.state, 0.0, 0.0

        if (self.pass_obstacle is not None and not self.pass_obstacle.passed
                and self.front <= config.ESTOP_DISTANCE_CM):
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
            self._consider_avoid(objects, wheel_cm)
            self._consider_return(lane, now)
            self._consider_request(now, objects)
            if self.state == CHANGE_LANE:
                return self._changing(lane, obstacles, now, yaw_rate)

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
            return self.lane_index + (-1 if self.change_direction == "left" else 1)
        return self.lane_index

    def _camera_front(self):
        hit = self.ahead.get(self._path_lane())
        return hit[0] if hit else INF

    def _secondary_front(self, objects, corridor):
        """Nearest object in the path other than the one this maneuver is passing."""
        primary = self.pass_obstacle
        lane = self._lane
        pose = self.mapped
        heading = pose.heading if pose is not None else lane.heading if lane is not None else 0.0
        front = INF
        for obj in objects:
            if obj.forward_cm is None or obj.lateral_cm is None:
                continue
            if (obj.lane_index != self._path_lane()
                    and abs(obj.lateral_cm) > corridor + obj.half_width_cm):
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
            front = min(front, obj.forward_cm)
        return front

    def _lane_clear(self, index):
        """No camera obstacle close ahead in that lane."""
        hit = self.ahead.get(index)
        return hit is None or hit[0] > config.AVOID_LANE_BLOCKED_CM

    def _consider_avoid(self, objects, wheel_cm):
        """An obstacle in this lane closer than AVOID_DISTANCE_CM: pick a side."""
        if not config.AUTO_AVOID or self._request is not None or self.avoiding:
            return
        hit = self.ahead.get(self.lane_index)
        requested = config.LANE_CHANGE_LENGTH_CM / max(config.MERGE_SHARPNESS, 0.1)
        horizon = max(config.AVOID_DISTANCE_CM, requested + config.AVOID_FORWARD_CLEARANCE_CM)
        if hit is None or hit[0] >= horizon:
            return
        forward, lane_pos = hit
        sides = []
        if self.left_available:
            sides.append("left")
        if self.right_available:
            sides.append("right")
        if not sides:
            return                     # boxed in: SLOW / STOP handle it
        # Choose the destination before constructing the single trajectory.
        # It must also be open alongside and immediately beyond the target.
        # A box in the destination lane must leave room to get past mine and come back:
        # the rear clearing my box plus most of the return curve (the weave, 2026-12-06).
        clear_until = forward + getattr(config, "AVOID_WEAVE_GAP_CM", config.AVOID_RETURN_MARGIN_CM)
        sides = [side for side in sides
                 if self.ahead.get(self.lane_index + (-1 if side == "left" else 1), (INF,))[0] > clear_until]
        if not sides:
            self._fail("neighbouring lanes blocked alongside obstacle")
            return
        obj = next((o for o in objects if o.lane_index == self.lane_index
                    and o.forward_cm == forward and o.lane_pos is not None), None)
        if obj is None or self._lane is None:
            return
        box = PassObstacle(obj, self._lane.heading, wheel_cm)
        sides = [side for side in sides if self._pass_target(side, box) is not None] or sides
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
            direction = sides[0]
        self.home_lane = self.lane_index
        self.avoiding = True
        self.pass_obstacle = box
        self._centred_since = None
        self._return_since = None
        self._request = direction
        self._auto = True

    def _consider_return(self, lane, now):
        """Past the obstacle and settled in the new lane: go back to the home
        lane when it is clear."""
        if not self.avoiding or self.home_lane is None or self._request is not None:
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
        if not config.AVOID_RETURN:
            self.avoiding = False
            self.home_lane = None
            self.pass_obstacle = None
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
        if lane is None or self._hold or self.state == CHANGE_LANE:
            return
        # The course is known (LANE_COUNT lanes), so once the camera has
        # confirmed which lane this is, the neighbors exist whether or not
        # their far line is in view. From the middle lane the reds are
        # outside the camera's field of view, so requiring them never offered
        # a change. Seeing the far line still counts when the lane is not
        # confirmed (one line only). A neighbour with a camera obstacle close
        # ahead is not offered either.
        known = getattr(lane, "lane_confirmed", False)
        if (self.lane_index - 1 >= 0 and (known or lane.neighbor_left)
                and obstacles.left > config.SIDE_CLEAR_DISTANCE_CM
                and self._lane_clear(self.lane_index - 1)):
            self.left_available = True
        if (self.lane_index + 1 < config.LANE_COUNT and (known or lane.neighbor_right)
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
            self.avoiding = False
            self.home_lane = None
        self.short_pass = False
        outbound = auto and self.pass_obstacle is not None and not self.pass_obstacle.passed
        self.path = self.turn = None
        self.tight = False
        self.hold_offset = self.turn_command = 0.0
        if outbound:
            target_distance = self.ahead[self.lane_index][0]
            nearby = [PassObstacle(obj, self._lane.heading, self.pass_obstacle.wheel_cm)
                      for obj in objects if obj.lane_pos is not None and obj.forward_cm is not None
                      and (obj.lane_index != self.lane_index or obj.forward_cm != target_distance)]
            self.path = self._plan_change(direction, self.pass_obstacle, nearby)
            if self.path is None:
                # The smooth curve does not fit: take the sharper one.
                self.path = self.turn = self._plan_turn(direction, self.pass_obstacle, nearby)
                self.short_pass = self.turn is not None
            if self.path is None:
                self._fail(f"cannot pass the obstacle {self.pass_obstacle.remaining:.0f} cm ahead: "
                           + ("no gyro pose" if self.mapped is None else f"no clear path on the {direction}"))
                return
            self.tight = True
            shape = (f"sharp turn of {math.degrees(self.turn.angle):.0f} deg" if self.turn
                     else f"{self.path.length:.0f} cm path")
            print(f"Avoiding {direction}: {shape}, "
                  f"obstacle {self.pass_obstacle.remaining:.0f} cm ahead")
        elif config.LANE_CHANGE_PATH:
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
        self.state = CHANGE_LANE
        self.change_direction = direction
        self.phase = "turn_out" if self.turn else "shift"
        self._phase_t0 = now
        self._settle_since = None
        self._last_offset = None
        self._jump_frames = 0
        self._blind_since = None
        self.left_available = False
        self.right_available = False

    def _plan_change(self, direction, obstacle=None, nearby=()):
        sign = -1 if direction == "left" else 1
        length = config.LANE_CHANGE_LENGTH_CM / max(config.MERGE_SHARPNESS, 0.1)
        lane = self._lane
        x0 = lane.offset if lane is not None else 0.0
        x1 = sign * config.LANE_WIDTH_CM
        heading = 0.0
        center = (self.lane_index + 0.5) * config.LANE_WIDTH_TRUE_CM
        if lane is not None:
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
        if obstacle.remaining - config.CORNER_CAMERA_TO_AXLE_CM - config.AVOID_CLEARANCE_CM < normal_length:
            return None
        path = lanepath.LanePath(self._odom, x0, x1, normal_length, heading)
        return path if obstacle.fits_path(path, center, nearby) else None

    def _pass_target(self, direction, obstacle):
        """Where the car's centre has to end up to pass on this side, in cm across the track
        from its left edge: the next lane's centre, or farther over if the box reaches into
        that lane. None if the track has no room there."""
        sign = -1 if direction == "left" else 1
        half = _half_car_width()
        lane = (self.lane_index + sign + 0.5) * config.LANE_WIDTH_TRUE_CM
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

    def _plan_turn(self, direction, obstacle, nearby=()):
        """Plan a sharp pass, checking whether it can finish beside the box if needed."""
        target = self._pass_target(direction, obstacle)
        if (self.mapped is None or target is None
                or obstacle.remaining < config.AVOID_TURN_START_MIN_CM):
            return None
        arm = config.CORNER_CAMERA_TO_AXLE_CM
        heading = self.mapped.heading
        center = (self.lane_index + 0.5) * config.LANE_WIDTH_TRUE_CM
        axle = self.mapped.x - arm * math.sin(heading)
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

    def _advance_turn(self, yaw_rate):
        """Move the sharp pass on a phase from the gyro pose. True when it is finished.
        Each phase ends on the measured angle or position, so wheel speed and slip do not matter."""
        turn = self.turn
        heading = self.mapped.heading
        angle = turn.side * heading                       # turned toward the passing side
        rate = -turn.side * (yaw_rate or 0.0)             # gyro + = left
        center = (self.lane_index + 0.5) * config.LANE_WIDTH_TRUE_CM
        axle = self.mapped.x - config.CORNER_CAMERA_TO_AXLE_CM * math.sin(heading)
        left_to_go = turn.side * (center + turn.target - axle)
        # What turning back from this angle will still carry the axle across.
        carry = turn.radius * (1.0 - math.cos(max(0.0, angle)))
        if self.phase != "turn_back" and left_to_go <= carry:
            self.phase = "turn_back"
        elif self.phase == "turn_out" and angle + max(0.0, rate) * config.CORNER_COAST_S >= turn.angle:
            self.phase = "straight"
        return (self.phase == "turn_back"
                and angle - max(0.0, -rate) * config.CORNER_COAST_S <= config.AVOID_TURN_DONE_RAD)

    def turn_wheels(self, steer, base_duty, gyro_rate=None):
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
        toward = turn.side if self.phase == "turn_out" else -turn.side     # + = turn right
        curve = -toward / turn.radius
        self.turn_command = curve * speed
        return steer(curve, duty)

    def _lane_target(self):
        """Stay out at the passing position until the obstacle is behind."""
        passing = self.tight and self.pass_obstacle is not None and not self.pass_obstacle.passed
        return self.hold_offset * lanepath.lane_scale() if passing else 0.0

    def _change_speed(self, obstacles):
        """Drive level during a lane change, as a fraction of the base duty: 1 scaled down for a
        sharp merge (Merge slider, MERGE_SLOWDOWN), or SLOW_FRACTION if something is close ahead."""
        if self.short_pass or self.front < config.SLOW_DISTANCE_CM:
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
        # No tape at all for a while: the car has left the course (end of a straight), and the
        # pose alone cannot finish the change. The sharp turn phases steer by the gyro on purpose.
        if self.phase in TURN_PHASES or lane is not None:
            self._blind_since = None
        elif self._blind_since is None:
            self._blind_since = now
        elif now - self._blind_since > getattr(config, "LANE_CHANGE_BLIND_S", 1.0):
            self._fail("camera lost the tape during the lane change")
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
                self.turn = None
                self.turn_command = 0.0
                self.short_pass = False        # straight again: full duty steers more smoothly
                self.phase = "settle"
                self._phase_t0 = now
                self._settle_since = None
            return self.state, self._change_speed(obstacles), self._path_target()

        if self.phase == "shift":
            if lane is not None or (self.path is not None and self.mapped is not None):
                # The measured centre jumps onto the new pair of lines. One
                # frame is not enough: mid-change the fit sometimes flips for a
                # single frame (run 2026-11-22 21:04) and relocking on that
                # left the car between lanes. Need LANE_JUMP_FRAMES in a row.
                if self.path is not None:
                    destination = self.lane_index + int(sign)
                    if self.mapped is None:
                        destination_seen = lane.lane_confirmed and lane.lane_index == destination
                    else:
                        center = (destination + 0.5) * config.LANE_WIDTH_TRUE_CM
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
                    self.relock = True
                    self._last_offset = lane.offset if lane is not None else None
                    if self.path is not None:
                        self.relock_shift = self.path.x1
                        self.path.recenter()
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

        destination = self.lane_index + int(sign)
        if self.mapped is not None:
            offset = self.mapped.x - (destination + 0.5) * config.LANE_WIDTH_TRUE_CM - self.hold_offset
            centered = abs(offset) < config.LANE_CHANGE_DONE_CM and abs(self.mapped.heading) < config.LANE_CHANGE_DONE_HEADING
            # 2026-12-06: the pose alone declared a left merge done with the car still on the
            # yellow boundary (slipping inside wheel ran the odometer ahead); the follower then
            # centred on whichever pair the camera fitted, sometimes the lane just left. When the
            # camera has a confirmed lane it must agree: destination lane, and centred in it.
            if centered and lane is not None and lane.lane_confirmed:
                centered = (lane.lane_index == destination
                            and abs(lane.offset) < config.LANE_CHANGE_DONE_CAMERA_CM)
        else:
            centered = (lane is not None and lane.lane_confirmed and lane.lane_index == destination
                        and abs(lane.offset) < config.LANE_CHANGE_DONE_CM
                        and abs(lane.heading) < config.LANE_CHANGE_DONE_HEADING)
        camera_confirmed = (lane is not None and lane.lane_confirmed and lane.lane_index == destination
                            and lane.left_lane_exists and lane.right_lane_exists)
        path_complete = self.path is None or self._odom >= self.path.s_end
        if (centered and (path_complete or camera_confirmed)
                and yaw_rate is not None and abs(yaw_rate) < config.LANE_CHANGE_DONE_YAW_RATE):
            if self._settle_since is None:
                self._settle_since = now
            elif now - self._settle_since >= config.LANE_CHANGE_SETTLE_S:
                self.lane_index += int(sign)
                self.change_direction = None
                self.phase = None
                self._last_offset = None
                self.path = None
                if self.avoiding and self.lane_index == self.home_lane:
                    self.avoiding = False      # merged back
                    self.home_lane = None
                    self.pass_obstacle = None
                self._return_since = None
                self._centred_since = None
                return self._resume(lane, obstacles)
        else:
            self._settle_since = None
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
        self._last_offset = None
        self.path = None
