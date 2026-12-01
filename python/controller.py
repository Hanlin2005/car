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

During a lane change the turn is not steered by speeds from a wheel model (the caster
wheel makes any wheel speed -> turn rate map unreliable). The inner wheel is slowed and
the outer wheel stays fast, and a PI on the turn rate MEASURED BY THE CAMERA (the lane
heading changing frame to frame) sets how far the inner wheel is slowed.

VISION_CONTROL off drives straight. The page sets that and VISION_GAIN.
"""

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
        # Turn rate seen by the camera (rad/s, + = turning left), from the lane heading of
        # consecutive frames that both saw both lines. See _camera_turn_rate.
        self._cam_theta = None
        self._cam_t = None
        self._cam_rate = 0.0
        self._cam_rate_t = None
        # Lane-change turn PI (see _change_wheels).
        self._was_changing = False
        self._pi_i = 0.0          # integral part, cm/s of wheel-speed difference
        self._pi_out = 0.0        # P + I as last computed on a fresh camera rate
        self.turn_target = 0.0    # rad/s the lane change asks for (+ = left)
        self.turn_meas = None     # rad/s the camera measured this tick, None = no usable reading
        self.turn_diff = 0.0      # right wheel minus left wheel, cm/s

    @staticmethod
    def _pivot_diff(omega, v):
        """Right wheel minus left wheel for a turn demand omega (+ = left): the wheel on the
        inside of the turn is slowed ALL the way (to CHANGE_INNER_MIN_CMPS, 0 = stopped) once the
        demand reaches TURN_FULL_OMEGA, and in proportion below that; the outside wheel stays at v."""
        limit = max(v - config.CHANGE_INNER_MIN_CMPS, 0.0)
        return limit * _clamp(omega / max(config.TURN_FULL_OMEGA, 1e-3), 1.0)

    def _camera_turn_rate(self, lane, usable, now):
        """Update the camera's turn rate. usable: this frame's heading is a real heading
        (both lines seen, not sitting on a line). The rate is the change in heading
        between two consecutive usable frames; one unusable frame breaks the chain."""
        if lane is None or not usable:
            self._cam_t = None
            return
        theta = _clamp(lane.heading, config.LANE_MAX_HEADING)
        if self._cam_t is not None:
            gap = now - self._cam_t
            step = theta - self._cam_theta
            if 0.005 < gap <= config.CAM_RATE_MAX_GAP_S and abs(step) <= config.CAM_RATE_MAX_STEP:
                raw = -step / gap              # theta + = nose right, so turning left = theta falling
                a = config.CAM_RATE_FILTER
                self._cam_rate = (1.0 - a) * self._cam_rate + a * raw
                self._cam_rate_t = now
        self._cam_theta, self._cam_t = theta, now

    def _change_wheels(self, target_omega, speed, dt, now):
        """Lane-change wheel speeds. Turn left: the left wheel slows, the right stays fast
        (and the other way round). How much the inner wheel slows is a start guess from
        the wheel base plus a PI on (wanted turn rate - turn rate the camera sees)."""
        v = speed * (1.0 - config.CHANGE_TURN_SLOWDOWN)               # the outer wheel
        limit = max(v - config.CHANGE_INNER_MIN_CMPS, 0.0)           # most the inner wheel can fall behind
        tgt = _clamp(target_omega, config.CHANGE_MAX_OMEGA)
        self.turn_target = tgt
        fresh = self._cam_rate_t is not None and now - self._cam_rate_t <= config.CAM_RATE_MAX_GAP_S
        self.turn_meas = self._cam_rate if fresh else None
        ff = self._pivot_diff(tgt, v)       # start guess: the inner wheel (nearly) stopped
        if fresh:
            err = tgt - self._cam_rate
            out = config.CHANGE_KP * err + self._pi_i
            # anti-windup: do not integrate while the wheels are already at their limit
            # and the error would push further
            at_limit = abs(ff + out) >= limit and (ff + out) * err > 0
            if not at_limit:
                self._pi_i = _clamp(self._pi_i + config.CHANGE_KI * err * dt, limit)
            self._pi_out = config.CHANGE_KP * err + self._pi_i
        diff = _clamp(ff + self._pi_out, limit)        # right minus left, cm/s
        self.turn_diff = diff
        left, right = (v - diff, v) if diff >= 0 else (v, v + diff)
        # An asked-for turn the car cannot make is not worth a blind integral: keep the
        # follower's own turn rate in step so lane following takes over smoothly.
        self._omega = self.omega = _clamp(tgt, config.MAX_OMEGA)
        return left, right

    def update(self, lane, speed, target_offset, telemetry=None, now=None, relock=False,
               gain_scale=1.0, changing=False):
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

        usable = False          # this frame's heading is a real heading (see _camera_turn_rate)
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
                usable = both and not on_line
                if not self.pose.locked:
                    self.pose.lock(lane.offset, 0.0 if on_line else heading)
                else:
                    self.pose.correct(lane.offset, heading, blend, heading_blend=heading_blend)
            self._last_seen = now
            self.lane_lost = False
            if telemetry is not None:
                self._seen_odom = 0.5 * (float(telemetry.get("left_dist", 0.0))
                                         + float(telemetry.get("right_dist", 0.0)))

        self._camera_turn_rate(lane, usable, now)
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
        if changing:
            # Hard lane change: one wheel slow, the other fast, and a PI on the turn rate
            # the camera sees decides how slow (see _change_wheels).
            if not self._was_changing:
                self._pi_i = self._pi_out = 0.0
                self._was_changing = True
            wanted = target_omega * config.CHANGE_GAIN
            left, right = self._change_wheels(wanted, speed, dt, now)
            # Below the stall speed the wheel would not move anyway: send 0 (coast).
            stall = config.WHEEL_STALL_CMPS
            left = 0.0 if abs(left) < stall else left
            right = 0.0 if abs(right) < stall else right
            return left, right
        self._was_changing = False
        self.turn_meas = None
        target_omega = _clamp(target_omega, config.MAX_OMEGA)
        step = config.MAX_OMEGA_RATE * dt
        self._omega += _clamp(target_omega - self._omega, step)
        self.omega = self._omega

        # Turning is done with one wheel: the outside wheel stays at speed, the inside wheel
        # barely turns (see _pivot_diff), however small or large the turn.
        diff = self._pivot_diff(self._omega, speed)
        self.turn_diff = diff
        left, right = (speed - diff, speed) if diff >= 0 else (speed, speed + diff)
        stall = config.WHEEL_STALL_CMPS
        return (0.0 if abs(left) < stall else left), (0.0 if abs(right) < stall else right)
