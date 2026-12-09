"""Lane following: a PID on how far the car is from the centre of its lane, steering by pivoting.

  error      = the car's sideways position minus the centre of the lane it is aiming for, in lane widths
               (+ = the car is too far right)
  correction = PID(error)
  correction > 0: turn left  -> right wheel TURN_PWM, left wheel 0
  correction < 0: turn right -> left wheel TURN_PWM, right wheel 0

Only the sign of the correction is used. There is no straight state and no threshold.

The position is the one on the top-down view: each lane line is carried down to the car's front and the
distance from the car to each line gives where the car is on the course (the detector's lane_pos, 0..3 lane
widths from the left yellow line). The lane being aimed for is the one the car was in when the run started,
so drifting over a line pulls the car back. The PID always aims at ONE reference: the centre of that lane while
following, and the S-shaped curve (scurve.py) from where the car is to the centre of the next lane while merging.
No speed, no pose, no wheel model.
"""

import config
from pid import PID
from scurve import SCurve


class LaneFollower:
    def __init__(self, track_lane=False):
        """track_lane=True is the preview shown while stopped: it aims for the lane the car is in now and has no
        I part (nothing is moving, so the integral would only wind up)."""
        self.pid = PID()
        self.track_lane = track_lane
        self.reset()

    def reset(self):
        self.pid.reset()
        self.home = None            # the lane (0, 1, 2) this run aims for
        self.aim_lane = None
        self.error = 0.0
        self.pos = None             # the car's position on the course, lane widths from the left yellow line
        self.target_pos = None      # the centre of the lane being aimed for, same scale
        self.source = ""
        self.left = 0.0
        self.right = 0.0
        self.turning = 0            # +1 turning left, -1 turning right
        self.lost_s = 0.0           # how long the camera has had no lane
        self._last_seen = None
        self._last_time = None
        self.merge_lane = None
        self.curve = None           # the S-curve being followed (scurve.SCurve), only while merging
        self._merge_started = None
        self._merge_elapsed = 0.0
        self._settle_since = None
        self.merge_timed_out = False

    def can_merge(self, step, lane):
        return (step in (-1, 1) and not self.track_lane and self.merge_lane is None and self.home is not None
                and lane is not None and lane.lane_confirmed and lane.lane_pos is not None
                and lane.lane_index == self.home and 0 <= self.home + step < config.LANE_COUNT)

    def request_merge(self, step, lane, now):
        if not self.can_merge(step, lane):
            return False
        self.merge_lane = self.home + step
        # The S starts where the car is now (so the target does not jump) and ends at the next lane's centre.
        self.curve = SCurve(lane.lane_pos, self.merge_lane + 0.5, config.MERGE_RAMP_S / max(config.MERGE_SHARPNESS, 0.1))
        self._merge_started = now
        self._merge_elapsed = 0.0
        self._settle_since = None
        self._last_time = None
        self.pid.reset()
        return True

    def path_ahead(self):
        """The rest of the S-curve being followed, [(seconds from now, target position)], or None when not merging.
        The pages draw it."""
        if self.merge_lane is None or self.curve is None:
            return None
        return self.curve.ahead(self._merge_elapsed)

    def update(self, lane, now):
        """Take the newest camera result (a LaneInfo or None) and its frame time.
        Returns (left_pwm, right_pwm) in percent."""
        merging = self.merge_lane is not None
        if merging and now - self._merge_started >= self.curve.duration + config.MERGE_TIMEOUT_S:
            self.merge_timed_out = True
            self.left = self.right = 0.0
            return self.left, self.right
        if merging and (lane is None or lane.lane_pos is None or not lane.lane_confirmed):
            self._settle_since = None
            self._last_time = None
            self.pid.reset()
            self.lost_s = now - max(self._merge_started, self._last_seen)
            self.left = self.right = 0.0
            self.turning = 0
            return self.left, self.right
        if lane is None:
            if self._last_seen is None:
                self.lost_s = float("inf")
            else:
                self.lost_s = now - self._last_seen
            if self.lost_s > config.LOST_HOLD_S:
                self.pid.reset()
                self._last_time = None
                self.left = self.right = 0.0
                self.turning = 0
            return self.left, self.right      # a few dropped frames: keep the last PWM

        dt = 0.0 if self._last_time is None else now - self._last_time
        self._last_time = now
        self._last_seen = now
        self.lost_s = 0.0

        # Which lane to aim for: the one the run started in (locked on the first confirmed frame).
        if self.home is None and lane.lane_confirmed and not self.track_lane:
            self.home = lane.lane_index
        self.aim_lane = lane.lane_index if (self.track_lane or self.home is None) else self.home
        self.target_pos = self.aim_lane + 0.5
        if merging:
            self.aim_lane = self.merge_lane
            self._merge_elapsed += dt
            self.target_pos = self.curve.at(self._merge_elapsed)
            # Done when the S has ended, the camera says the car is in the new lane, and it has stayed within
            # MERGE_DONE_WIDTHS of that lane's centre for MERGE_SETTLE_S. The heading is not checked: the car
            # steers by switching one wheel on and off, so its heading never stops swinging.
            if (self.curve.done(self._merge_elapsed) and lane.lane_index == self.merge_lane
                    and abs(lane.lane_pos - self.target_pos) <= config.MERGE_DONE_WIDTHS):
                if self._settle_since is None:
                    self._settle_since = now
                elif now - self._settle_since >= config.MERGE_SETTLE_S:
                    self.home = self.merge_lane
                    self.merge_lane = None
                    self.pid.reset()
            else:
                self._settle_since = None
        if lane.lane_pos is not None:
            self.pos = lane.lane_pos
            self.error = lane.lane_pos - self.target_pos
            self.source = "floor"
        else:
            # No floor fit this frame: the offset at the bottom row of the image, moved to the aimed lane.
            self.pos = None
            self.error = lane.offset + (lane.lane_index - self.aim_lane)
            self.source = "image row"
        correction = self.pid.update(
            self.error, dt, config.KP, 0.0 if self.track_lane or merging else config.KI,
            config.KD, config.I_MAX, config.D_FILTER, config.D_JUMP, config.MAX_CORRECTION)
        if correction > 0:
            self.turning = 1                        # too far right: turn left, only the right wheel drives
        elif correction < 0:
            self.turning = -1                       # too far left: turn right, only the left wheel drives
        elif self.turning == 0:
            self.turning = 1                        # exactly 0 on the very first frame: pick left
        if self.turning > 0:
            self.left, self.right = 0.0, config.TURN_PWM
        else:
            self.left, self.right = config.TURN_PWM, 0.0
        return self.left, self.right
