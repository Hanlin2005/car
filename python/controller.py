"""Turns 'go this fast, stay on the lane' into left/right wheel speeds.

LaneFollower tracks a straight lane-center path in 2D:

  1. Wheel encoders update a lane-frame pose (x = right of center, theta =
     heading). See odometry.py.
  2. A good camera reading nudges that pose toward the measured offset and
     heading (not a full rewrite every frame).
  3. Pure pursuit aims PURE_PURSUIT_LOOKAHEAD_CM ahead on the path x = target
     (usually the lane center). Steering uses the fused pose, so between
     camera frames the car still follows the line instead of twitching on
     every noisy image.
  4. If the camera is gone longer than LANE_LOST_TIMEOUT_S, stop. Brief gaps
     keep following on odometry alone.

VISION_CONTROL off drives straight. The page sets that and VISION_GAIN.
"""

import collections
import math
import time

import config
from odometry import LanePose


def _clamp(x, limit):
    return max(-limit, min(limit, x))


def _aim_point(offset, heading, target_offset):
    """The point pure pursuit steers at, in the vehicle frame (x right, z
    ahead of the camera, real cm): the path point one lookahead
    ahead. Path point (target is already removed via err) at (0, ld) in the
    path frame, relative to the car at (err, 0)."""
    err = offset - target_offset
    dead = getattr(config, "PURE_PURSUIT_DEADZONE_CM", 0.0)
    if abs(err) < dead:
        err = 0.0
    ld = config.PURE_PURSUIT_LOOKAHEAD_CM
    cos_h = math.cos(heading)
    sin_h = math.sin(heading)
    return (-err * cos_h - ld * sin_h,
            -err * sin_h + ld * cos_h)


def _curvature(aim):
    """Circle through the car's origin, tangent to its heading, that reaches
    the aim point: kappa = 2x / (x^2 + z^2). + = the point is to the right."""
    x, z = aim
    dist2 = x * x + z * z
    return 0.0 if dist2 < 1e-2 else 2.0 * x / dist2


class YawLearner:
    """How much of an applied turn does the car really make?

    The real turn rate comes from the camera: the lane heading changes as the car yaws
    (the lanes are straight), so rate = -(slope of the heading over the last
    YAW_WINDOW_S). It is paired with the turn that was applied YAW_DELAY_S earlier, and
    gain = real / applied is learned with a normalised LMS update. gain 1 = the car
    turns as asked; 0.3 = it makes 30% of the turn (stiction, caster, slip).
    """

    def __init__(self):
        self.reset()

    def reset(self):
        self.gain = 1.0
        self.rate = None             # real turn rate, rad/s, + = turning left
        self._heads = collections.deque()    # (time, camera heading)
        self._applied = collections.deque()  # (time, applied turn)

    def add_heading(self, now, heading):
        self._heads.append((now, heading))
        while self._heads and now - self._heads[0][0] > config.YAW_WINDOW_S:
            self._heads.popleft()

    def measure(self, now):
        n = len(self._heads)
        if n < 5 or self._heads[-1][0] - self._heads[0][0] < 0.6 * config.YAW_WINDOW_S \
                or now - self._heads[-1][0] > 0.3:
            self.rate = None
            return
        ts = [h[0] for h in self._heads]
        hs = [h[1] for h in self._heads]
        mt, mh = sum(ts) / n, sum(hs) / n
        var = sum((t - mt) ** 2 for t in ts)
        if var < 1e-9:
            self.rate = None
            return
        self.rate = -sum((t - mt) * (h - mh) for t, h in zip(ts, hs)) / var   # heading + = nose right

    def learn(self, now, dt, applied):
        """Call once per control update with the turn that was just applied."""
        self._applied.append((now, applied))
        while len(self._applied) > 1 and now - self._applied[1][0] > config.YAW_DELAY_S + config.YAW_WINDOW_S:
            self._applied.popleft()
        # the turn applied YAW_DELAY_S ago is what the camera sees now (centre of the window)
        target_t = now - config.YAW_DELAY_S - 0.5 * config.YAW_WINDOW_S
        a = None
        for t, w in self._applied:
            if t <= target_t:
                a = w
        if a is not None and self.rate is not None and abs(a) >= config.YAW_LEARN_MIN:
            err = self.rate - self.gain * a
            self.gain += config.YAW_LEARN_RATE * dt * a * err / (a * a + 0.05 ** 2)
        else:
            self.gain += (1.0 - self.gain) * min(1.0, dt / config.YAW_LEAK_S)
        self.gain = _clamp_range(self.gain, config.YAW_GAIN_MIN, 1.3)

    def compensation(self):
        """Multiply the turn command by this."""
        return 1.0 / max(self.gain, config.YAW_GAIN_MIN)


def _clamp_range(x, lo, hi):
    return max(lo, min(hi, x))


class LaneFollower:
    def __init__(self):
        self.reset()

    def reset(self):
        self.pose = LanePose()
        self._omega = 0.0
        self._last_seen = None
        self._last_time = None
        self._rejects = 0
        self.rejected = 0
        self.lane_lost = False
        self.omega = 0.0
        self.omega_applied = 0.0   # the turn actually sent to the wheels (after the learned compensation)
        self.yaw = YawLearner()
        self._yaw_i = 0.0          # integral part of the inner turn-rate loop (rad/s)
        self.yaw_u = 0.0           # what the inner loop is adding to the applied turn (rad/s)
        # What pure pursuit is steering at, for the page: the target offset
        # (after trim), the aim point (x, z) and the curvature to reach it.
        self.target = 0.0
        self.aim = None
        self.kappa = 0.0
        # Last accepted camera offset, for rejecting one-frame jumps.
        self._offset = None
        self._seen_odom = None     # odometer reading at the last accepted camera frame
        self.trim = 0.0            # integral trim applied to the target offset (see TRIM_KI)
        self._last_target = None
        # Filtered rate of change of the fused heading, for damping.
        self._prev_theta = None
        self._theta_rate = 0.0

    def update(self, lane, speed, target_offset, telemetry=None, now=None, relock=False,
               gain_scale=1.0):
        """Return (left, right) wheel speeds in cm/s.

        telemetry is car_link.telemetry (encoder distances). relock clears the
        pose so the next good camera frame re-locks the lane path. gain_scale
        multiplies the steering gain for this update (lane changes use
        MERGE_SHARPNESS).
        """
        now = time.monotonic() if now is None else now
        dt = 0.05 if self._last_time is None else min(max(now - self._last_time, 0.001), 0.5)
        self._last_time = now

        if speed == 0.0:
            self.reset()
            self._last_time = now
            return 0.0, 0.0

        if relock:
            self.pose.reset()
            self._rejects = 0
            self._offset = None
            self.trim = 0.0
        # A new lane-change target: start the trim over.
        if self._last_target is not None and abs(target_offset - self._last_target) > config.LANE_WIDTH_CM / 6:      # cm (a sixth of a lane)
            self.trim = 0.0
        self._last_target = target_offset

        if telemetry is not None and config.POSE_FROM_ENCODERS:
            if self.pose.locked:
                self.pose.predict(telemetry)
            else:
                # Seed encoder baselines so the first lock does not get a huge Δ.
                self.pose.capture_baseline(telemetry)

        if not config.VISION_CONTROL:
            self._omega = self.omega = 0.0
            self.lane_lost = False
            return speed, speed

        if lane is not None:
            heading = _clamp(lane.heading, config.LANE_MAX_HEADING)
            accept = True
            if self._offset is not None and \
                    abs(lane.offset - self._offset) > config.LANE_JUMP_CM:
                self._rejects += 1
                if self._rejects < config.LANE_JUMP_CONFIRM:
                    accept = False
                    self.rejected += 1
                else:
                    self._offset = None
            if accept:
                self._rejects = 0
                self._offset = lane.offset
                both = lane.left_lane_exists and lane.right_lane_exists
                blend = config.ODOM_CAMERA_BLEND if both else 0.5 * config.ODOM_CAMERA_BLEND
                # One line only, and the car is sitting on it (mid lane change):
                # the line runs under the camera and its slope is not a heading.
                # Take the offset, keep the odometry heading.
                on_line = (not both and abs(abs(lane.offset) - config.LANE_WIDTH_CM / 2)
                           < getattr(config, "SINGLE_LINE_HEADING_BAND_CM", 0.0))
                heading_blend = 0.0 if on_line else None
                if not on_line:
                    self.yaw.add_heading(now, heading)    # a usable heading: feeds the real turn-rate estimate
                if not self.pose.locked:
                    self.pose.lock(lane.offset, 0.0 if on_line else heading)
                else:
                    self.pose.correct(lane.offset, heading, blend, heading_blend=heading_blend)
            self._last_seen = now
            self.lane_lost = False
            if telemetry is not None:
                self._seen_odom = 0.5 * (float(telemetry.get("left_dist", 0.0))
                                         + float(telemetry.get("right_dist", 0.0)))

        cam_age = None if self._last_seen is None else now - self._last_seen
        # Blind distance: how far the wheels have rolled since the camera last
        # saw the lane. Stops the car the same distance past the end of the
        # tape whatever the speed.
        blind_cm = 0.0
        if telemetry is not None and self._seen_odom is not None:
            blind_cm = abs(0.5 * (float(telemetry.get("left_dist", 0.0))
                                 + float(telemetry.get("right_dist", 0.0))) - self._seen_odom)
        if not self.pose.locked or cam_age is None or \
                cam_age > config.ODOM_BLIND_TIMEOUT_S or \
                blind_cm > getattr(config, "ODOM_BLIND_DISTANCE_CM", float("inf")):
            self.lane_lost = True
            self._omega = self.omega = 0.0
            self.aim = None
            return 0.0, 0.0

        # Follow x = target_offset using the fused pose (encoders bridge camera gaps).
        self.lane_lost = cam_age > config.LANE_LOST_TIMEOUT_S
        # Integral trim: a small error that persists shifts the target the
        # other way until the car actually sits on it. Only inside TRIM_BAND_CM
        # (not while crossing lanes) and only on a fresh camera frame, so
        # odometry-only stretches do not wind it up.
        ki = getattr(config, "TRIM_KI", 0.0)
        if ki > 0 and lane is not None:
            err = self.pose.x - target_offset
            if abs(err) < getattr(config, "TRIM_BAND_CM", 10):
                lim = getattr(config, "TRIM_MAX_CM", 5)
                self.trim = _clamp(self.trim + ki * err * dt, lim)
        self.target = target_offset - self.trim
        self.aim = _aim_point(self.pose.x, self.pose.theta, self.target)
        self.kappa = _curvature(self.aim)
        target_omega = -config.VISION_GAIN * config.PURSUIT_GAIN_SCALE * gain_scale * speed * self.kappa
        # Damping: oppose the heading's rate of change. theta + is nose right;
        # omega + turns left (theta down). A swing to the right (rate > 0)
        # gets a left turn added, which also softens the controller's own turns.
        if self._prev_theta is not None:
            raw_rate = (self.pose.theta - self._prev_theta) / dt
            a = config.HEADING_RATE_FILTER
            self._theta_rate = (1.0 - a) * self._theta_rate + a * raw_rate
            target_omega += config.HEADING_DAMPING * self._theta_rate
        self._prev_theta = self.pose.theta
        target_omega = _clamp(target_omega, config.MAX_OMEGA)
        step = config.MAX_OMEGA_RATE * dt
        self._omega += _clamp(target_omega - self._omega, step)
        self.omega = self._omega

        # The car does not make all of a commanded turn (stiction, caster, slip). Scale the
        # command by what the camera says it really makes, then add a minimum wheel-speed
        # difference to beat stiction if one is set.
        applied = self._omega
        if config.YAW_LEARN:
            applied = _clamp(applied * self.yaw.compensation(), config.MAX_OMEGA)
        if config.YAW_LEARN or config.YAW_PI:
            self.yaw.measure(now)                 # the real turn rate, from the camera heading
        if config.YAW_PI:
            if self.yaw.rate is not None:
                e = self._omega - self.yaw.rate   # wanted minus real turn rate
                saturated = abs(applied + self._yaw_i) >= config.MAX_OMEGA and e * applied > 0
                if not saturated:
                    self._yaw_i = _clamp(self._yaw_i + config.YAW_KI * e * dt, config.YAW_I_MAX)
                self.yaw_u = config.YAW_KP * e + self._yaw_i
            else:
                self.yaw_u = self._yaw_i          # no measurement this frame: hold the integral part
            if abs(self._omega) < 0.02:
                self._yaw_i *= max(0.0, 1.0 - dt / config.YAW_I_LEAK_S)
                self.yaw_u = self._yaw_i
            applied = _clamp(applied + self.yaw_u, config.MAX_OMEGA)
        if config.MIN_TURN_DIFF_CMPS > 0 and abs(applied) > config.MIN_TURN_ABOVE:
            diff = abs(applied) * config.WHEEL_BASE_CM + config.MIN_TURN_DIFF_CMPS
            applied = math.copysign(diff / config.WHEEL_BASE_CM, applied)
        if config.YAW_LEARN:
            self.yaw.learn(now, dt, applied)
        self.omega_applied = applied

        turn = abs(applied) / max(config.MAX_OMEGA, 1e-3)
        v = speed * (1.0 - config.TURN_SLOWDOWN * turn)

        half_base = config.WHEEL_BASE_CM / 2
        return v - applied * half_base, v + applied * half_base
