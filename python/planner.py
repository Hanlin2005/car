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

INF = float("inf")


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
        self._hold = False             # a lane change that did not finish: stay stopped
        self._pass_odom = None         # odometer reading at which the obstacle is behind the car
        self._return_since = None      # when the car first became eligible to return
        self._centred_since = None     # how long the car has sat centred in the new lane
        self._jump_frames = 0          # consecutive frames the centre has read as the new pair
        self._odom = 0.0
        self.path = None               # lanepath.LanePath during a lane change (LANE_CHANGE_PATH)
        self._lane = None              # this frame's LaneInfo
        self.cornering = False         # a corner is being driven: no lane changes

    def start(self):
        self.state = FOLLOW_LANE
        self.lane_index = config.START_LANE
        self.change_direction = None
        self.phase = None
        self._hold = False
        self.relock = False
        self._last_offset = None
        self._settle_since = None
        self.avoiding = False
        self.home_lane = None
        self._pass_odom = None
        self._return_since = None
        self._request = None
        self._auto = False
        self.path = None

    def request(self, direction):
        """Ask to change lanes. Ignored unless that side is available."""
        if direction in ("left", "right"):
            self._request = direction
            self._auto = False

    def update(self, lane, obstacles, telemetry, ahead=None, yaw_rate=None):
        """Return (state, drive_level, target_offset) for the controller. drive_level is a fraction of the
        base duty (1 = full, SLOW_FRACTION near an obstacle).

        ahead maps a lane index to (forward_cm, lane_pos) for the nearest
        camera obstacle in that lane (see modes._run_drive); None or {} means
        the camera sees nothing.
        """
        now = time.monotonic()
        self.relock = False
        self.relock_shift = None
        self.ahead = ahead or {}
        self._lane = lane
        self._odom = 0.5 * (float(telemetry.get("left_dist", 0.0))
                            + float(telemetry.get("right_dist", 0.0)))
        if (lane is not None and lane.lane_confirmed
                and self.state != CHANGE_LANE and not self.cornering
                and 0 <= lane.lane_index < config.LANE_COUNT):
            self.lane_index = lane.lane_index
        self.front = min(obstacles.front, self._camera_front())
        self._set_available(lane, obstacles)

        if self._hold:
            self.state = STOP
            return self.state, 0.0, 0.0

        if self.state == IDLE:
            return self.state, 0.0, 0.0

        # Safety first. A missing lane is handled by LaneFollower: it drives
        # straight through short gaps and stops after LANE_LOST_TIMEOUT_S.
        if telemetry.get("estop") or self.front < config.STOP_DISTANCE_CM:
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
            self._consider_avoid(now)
            self._consider_return(lane, now)
            self._consider_request(now)
            if self.state == CHANGE_LANE:
                return self._changing(lane, obstacles, now, yaw_rate)

        if self.state == FOLLOW_LANE:
            if self.front < config.SLOW_DISTANCE_CM:
                self.state = SLOW
            return self.state, 1.0, 0.0

        if self.state == SLOW:
            if self.front >= config.SLOW_DISTANCE_CM:
                self.state = FOLLOW_LANE
            return self.state, config.SLOW_FRACTION, 0.0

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

    def _lane_clear(self, index):
        """No camera obstacle close ahead in that lane."""
        hit = self.ahead.get(index)
        return hit is None or hit[0] > config.AVOID_LANE_BLOCKED_CM

    def _consider_avoid(self, now):
        """An obstacle in this lane closer than AVOID_DISTANCE_CM: pick a side."""
        if not getattr(config, "AUTO_AVOID", False) or self._request is not None:
            return
        hit = self.ahead.get(self.lane_index)
        if hit is None or hit[0] >= config.AVOID_DISTANCE_CM:
            return
        forward, lane_pos = hit
        sides = []
        if self.left_available:
            sides.append("left")
        if self.right_available:
            sides.append("right")
        if not sides:
            return                     # boxed in: SLOW / STOP handle it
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
        if not self.avoiding:
            self.home_lane = self.lane_index
        self.avoiding = True
        # Odometer reading at which the obstacle is beside/behind the car.
        self._pass_odom = self._odom + forward + config.AVOID_RETURN_MARGIN_CM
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
        if self._pass_odom is not None and self._odom < self._pass_odom:
            self._centred_since = None
            return
        if self._return_since is None:
            self._return_since = now
        centred = (lane is not None
                   and abs(lane.offset) < config.AVOID_RETURN_CENTRED_CM
                   and abs(lane.heading) < config.AVOID_RETURN_HEADING)
        # Relaxed: offset small for a while but the heading never reads
        # small (an edge lane's pair carries a heading bias). Go anyway.
        relaxed = (lane is not None
                   and abs(lane.offset) < 1.5 * config.AVOID_RETURN_CENTRED_CM
                   and now - self._return_since > getattr(config, "AVOID_RETURN_RELAXED_S", 1e9))
        if not centred and not relaxed:
            self._centred_since = None
            return
        if self._centred_since is None:
            self._centred_since = now
        if not relaxed and now - self._centred_since < config.AVOID_RETURN_DWELL_S:
            return
        if not getattr(config, "AVOID_RETURN", True):
            self.avoiding = False
            return
        if self.home_lane == self.lane_index:
            self.avoiding = False      # already there (the camera re-labelled the lane)
            return
        if now - self._return_since > config.AVOID_RETURN_TIMEOUT_S:
            self.avoiding = False      # give up, keep this lane
            self.home_lane = None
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

    def _consider_request(self, now):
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
        self.state = CHANGE_LANE
        self.change_direction = direction
        self.phase = "shift"
        self._phase_t0 = now
        self._settle_since = None
        self._last_offset = None
        self._jump_frames = 0
        self.path = None
        if getattr(config, "LANE_CHANGE_PATH", False):
            # Plan the S-curve now: from where the car is in this lane to the
            # centre of the next one, LANE_CHANGE_LENGTH_CM of track long (the
            # Merge slider shortens it).
            sign = -1.0 if direction == "left" else 1.0
            length = config.LANE_CHANGE_LENGTH_CM / max(getattr(config, "MERGE_SHARPNESS", 1.0), 0.1)
            x0 = self._lane.offset if self._lane is not None else 0.0
            x1 = sign * config.LANE_WIDTH_CM
            if self._lane is not None:
                current = self._lane.lane_map.get(self.lane_index)
                destination = self._lane.lane_map.get(self.lane_index + int(sign))
                if current and current.observed and destination and destination.observed:
                    distance = destination.center_cm - current.center_cm
                    if sign * distance > 0:
                        x1 = distance
            # A quintic's maximum slope is 1.875 times its average slope.
            # Keep the heading shallow even at the highest Merge setting.
            minimum = 1.875 * abs(x1 - x0) / math.tan(config.LANE_CHANGE_MAX_PATH_HEADING) / lanepath.lane_scale()
            self.path = lanepath.LanePath(self._odom, x0, x1, max(length, minimum))
        self.left_available = False
        self.right_available = False

    def _change_speed(self, obstacles):
        """Drive level during a lane change, as a fraction of the base duty: 1 scaled down for a
        sharp merge (Merge slider, MERGE_SLOWDOWN), or SLOW_FRACTION if something is close ahead."""
        if self.front < config.SLOW_DISTANCE_CM:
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

        if self.phase == "shift":
            if lane is not None:
                # The measured centre jumps onto the new pair of lines. One
                # frame is not enough: mid-change the fit sometimes flips for a
                # single frame (run 2026-11-22 21:04) and relocking on that
                # left the car between lanes. Need LANE_JUMP_FRAMES in a row.
                if self.path is not None:
                    destination_seen = lane.lane_confirmed and lane.lane_index == self.lane_index + int(sign)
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
                    self._last_offset = lane.offset
                    if self.path is not None:
                        self.relock_shift = self.path.x1
                        self.path.recenter()
                    return self.state, self._change_speed(obstacles), self._path_target()
            else:
                self._jump_frames = 0
            side = obstacles.left if direction == "left" else obstacles.right
            if side <= config.SIDE_CLEAR_DISTANCE_CM:
                return self._cancel(lane, obstacles)
            if lane is not None and self._jump_frames == 0:
                self._last_offset = lane.offset
            if self.path is not None:
                return self.state, self._change_speed(obstacles), self._path_target()
            ramp_s = config.LANE_CHANGE_RAMP_S / max(getattr(config, "MERGE_SHARPNESS", 1.0), 0.1)
            ramp = min(1.0, (now - self._phase_t0) / max(ramp_s, 1e-3))
            return self.state, self._change_speed(obstacles), sign * config.LANE_WIDTH_CM * ramp

        if (lane is not None and lane.lane_confirmed
                and lane.lane_index == self.lane_index + int(sign)
                and (self.path is None or self._odom >= self.path.s_end)
                and abs(lane.offset) < config.LANE_CHANGE_DONE_CM
                and abs(lane.heading) < config.LANE_CHANGE_DONE_HEADING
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
        self.front = min(obstacles.front, self._camera_front())
        if self.front < config.SLOW_DISTANCE_CM:
            self.state = SLOW
            speed = config.SLOW_FRACTION
        else:
            self.state = FOLLOW_LANE
            speed = 1.0
        self._set_available(lane, obstacles)
        return self.state, speed, 0.0

    def _fail(self):
        self._hold = True
        self.state = STOP
        self.phase = None
        self.change_direction = None
        self._last_offset = None
        self.path = None
