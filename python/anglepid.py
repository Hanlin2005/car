"""Lane following with a PID on the camera's heading angle, writing raw wheel PWM.

No pure pursuit, no turn-rate model, no wheel-speed difference formula, no encoders.

  measured angle  the lane heading the camera reads (nose right = +), lightly smoothed
  target angle    from how far off the lane centre the camera says the car is:
                      target = -clamp(PID_OFFSET_TO_ANGLE * offset_error, PID_MAX_ANGLE)
                  (car right of centre -> aim the nose a little left), 0 when centred
  error           target angle - measured angle
  PID             u = KP*error + KI*integral(error) + KD*d(error)/dt        [PWM percent]

The wheels get   left PWM = base + LEFT_EXTRA + u/2,   right PWM = base - u/2
where base is the PWM for the wanted speed from the measured speed line (config.FF_*).
A positive error (the nose must turn right) speeds the left wheel and slows the right one.
The PWM goes straight to the motor driver (car_link.set_duty), so what the PID asks for
is exactly what the wheels get.

Same interface as controller.LaneFollower, so the planner, the overlays and the logs
work unchanged; update() returns (left_pwm, right_pwm) in percent.
"""

import time

import config
from odometry import LanePose


def _clamp(x, limit):
    return max(-limit, min(limit, x))


def speed_to_pwm(speed):
    """PWM percent (right wheel) that gives this speed on the measured line."""
    if speed <= 0:
        return 0.0
    return (speed - config.FF_INTERCEPT_CMPS) / config.FF_CMPS_PER_PCT


def pwm_to_speed(pwm):
    """Speed (cm/s) the measured line gives at this PWM percent (0 below the line's zero)."""
    return max(0.0, config.FF_CMPS_PER_PCT * pwm + config.FF_INTERCEPT_CMPS)


class _NoYaw:
    """Stands in for the turn-rate estimator the logs and overlays look at."""
    rate = None
    gain = 1.0


class AnglePID:
    duty_mode = True            # update() returns PWM percent, not wheel speeds

    def __init__(self):
        self.reset()

    def reset(self):
        self.pose = LanePose()
        self.lane_lost = False
        self.rejected = 0
        self._rejects = 0
        self._offset = None
        self._last_seen = None
        self._seen_odom = None
        self._last_time = None
        self._i = 0.0                 # integral part, PWM percent
        self._prev_e = None
        self._d = 0.0                 # filtered derivative of the error, rad/s
        # What the overlays and logs read (same names as LaneFollower).
        self.target = 0.0
        self.trim = 0.0
        self.aim = None
        self.kappa = 0.0
        self.omega = 0.0              # the steering, as an equivalent turn rate (rad/s, left +)
        self.omega_applied = 0.0
        self.yaw = _NoYaw()
        self.yaw_u = 0.0
        # The PID's own numbers, for the page.
        self.angle_target = 0.0
        self.angle_error = 0.0
        self.u = 0.0

    def update(self, lane, speed, target_offset, telemetry=None, now=None, relock=False,
               gain_scale=1.0, angle_ff=0.0):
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
            self._i = 0.0
            self._prev_e = None

        if lane is not None:
            heading = _clamp(lane.heading, config.LANE_MAX_HEADING)
            accept = True
            if self._offset is not None and abs(lane.offset - self._offset) > config.LANE_JUMP_CM:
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
                # One line only and the car sitting on it: its slope is not a heading.
                on_line = (not both and abs(abs(lane.offset) - config.LANE_WIDTH_CM / 2)
                           < config.SINGLE_LINE_HEADING_BAND_CM)
                if not self.pose.locked:
                    self.pose.lock(lane.offset, 0.0 if on_line else heading)
                else:
                    self.pose.correct(lane.offset, heading, blend,
                                      heading_blend=0.0 if on_line else None)
            self._last_seen = now
            self.lane_lost = False
            if telemetry is not None:
                self._seen_odom = 0.5 * (float(telemetry.get("left_dist", 0.0))
                                         + float(telemetry.get("right_dist", 0.0)))

        # Stop when the camera has lost the lane for too long (or too far was driven blind).
        cam_age = None if self._last_seen is None else now - self._last_seen
        blind_cm = 0.0
        if telemetry is not None and self._seen_odom is not None:
            blind_cm = abs(0.5 * (float(telemetry.get("left_dist", 0.0))
                                  + float(telemetry.get("right_dist", 0.0))) - self._seen_odom)
        if not self.pose.locked or cam_age is None or cam_age > config.ODOM_BLIND_TIMEOUT_S \
                or blind_cm > config.ODOM_BLIND_DISTANCE_CM:
            self.lane_lost = True
            self._i = 0.0
            self._prev_e = None
            self.omega = self.omega_applied = 0.0
            return 0.0, 0.0
        self.lane_lost = cam_age > config.LANE_LOST_TIMEOUT_S

        # ---- the PID on the heading angle
        x_err = self.pose.x - target_offset
        self.target = target_offset
        self.angle_target = -_clamp(config.PID_OFFSET_TO_ANGLE * x_err, config.PID_MAX_ANGLE)
        if config.PID_PATH_ANGLE_FF:
            # a lane change: also point along the planned curve
            self.angle_target = _clamp(self.angle_target + angle_ff, config.PID_MAX_TOTAL_ANGLE)
        e = self.angle_target - self.pose.theta          # + = the nose must turn right
        if self._prev_e is not None:
            a = config.PID_D_FILTER
            self._d = (1.0 - a) * self._d + a * (e - self._prev_e) / dt
        self._prev_e = e
        self._i = _clamp(self._i + config.PID_KI * e * dt, config.PID_I_MAX)
        u = config.PID_KP * gain_scale * e + self._i + config.PID_KD * self._d
        u = _clamp(u, config.PID_MAX_DIFF)
        # anti-windup: do not keep integrating into a saturated output
        if abs(u) >= config.PID_MAX_DIFF and self._i * e > 0:
            self._i -= config.PID_KI * e * dt
        self.angle_error, self.u = e, u

        # ---- raw PWM: the wanted speed's base PWM, split by the PID output
        slow = 1.0 - config.TURN_SLOWDOWN * min(1.0, abs(u) / max(config.PID_MAX_DIFF, 1e-3))
        base = speed_to_pwm(speed * slow)
        left = base + config.LEFT_EXTRA_PCT + 0.5 * u
        right = base - 0.5 * u
        left = max(0.0, min(100.0, left))
        right = max(0.0, min(100.0, right))
        # an equivalent turn rate, so the steering indicator and the logs mean the same thing
        self.omega = -config.FF_CMPS_PER_PCT * u / max(config.WHEEL_BASE_CM, 1e-3)
        self.omega_applied = self.omega
        return left, right
