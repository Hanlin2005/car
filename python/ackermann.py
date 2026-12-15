"""Front-wheel (Ackermann) steering: what the car can turn, and what to tell it.

The planning code asks for a speed and a curvature kappa = 1 / turn radius, in 1/cm, + = left,
measured at the middle of the rear axle. Here that becomes a front wheel angle (+ = left, degrees)
and the servo pulse for it, from the calibration in steering.py. The car cannot turn tighter than
tan(max angle) / wheelbase, and the limit differs left and right.
"""

import math

import config
import steering


def max_angle(left):
    """The largest wheel angle to that side, degrees."""
    return steering.MAX_STEER_LEFT_DEG if left else steering.MAX_STEER_RIGHT_DEG


def max_kappa(left):
    return math.tan(math.radians(max_angle(left))) / steering.WHEELBASE_CM


def min_radius(left):
    """The tightest turn to that side, cm."""
    return 1.0 / max_kappa(left)


def clamp_kappa(kappa):
    return max(-max_kappa(False), min(max_kappa(True), kappa))


def clamp_angle(angle):
    return max(-max_angle(False), min(max_angle(True), angle))


def angle_for_kappa(kappa):
    """steering_angle = atan(wheelbase * kappa), within what the car can do. Degrees."""
    return math.degrees(math.atan(steering.WHEELBASE_CM * clamp_kappa(kappa)))


def kappa_for_angle(angle):
    return math.tan(math.radians(angle)) / steering.WHEELBASE_CM


def angle_for_fraction(turn_left):
    """-1 (full right) .. +1 (full left), for manual driving and the tests."""
    turn_left = max(-1.0, min(1.0, turn_left))
    return turn_left * max_angle(turn_left >= 0)


def us_for_angle(angle):
    """The servo pulse for a wheel angle: the calibration table read backwards, pushed past the
    servo's dead zone around centre (2026-12-14, measured with the wheels free: no movement
    within ~50 us left / ~70 us right of centre, so 3-5 deg requests did nothing and the car
    drifted 6 cm before any correction). The offset tapers in over the first degree."""
    us = _table_us(angle)
    dead_left = getattr(steering, "STEER_DEADBAND_LEFT_US", 0.0)
    dead_right = getattr(steering, "STEER_DEADBAND_RIGHT_US", 0.0)
    if angle > 0:                      # left = lower pulse on this car
        us -= dead_left * min(1.0, angle / 1.0)
    elif angle < 0:
        us += dead_right * min(1.0, -angle / 1.0)
    # Never past the calibrated locks: with the offset a full-lock request reached the linkage's
    # mechanical stop (1700) and the stalled servo jammed the car at a standstill (run 031646).
    us = max(steering.SERVO_LEFT_US, min(steering.SERVO_RIGHT_US, us))
    return steering.clamp_us(us)


def _table_us(angle):
    angle = clamp_angle(angle)
    points = steering.WHEEL_ANGLE_POINTS          # pulse rising, angle falling
    if angle >= points[0][1]:
        return points[0][0]
    if angle <= -max_angle(False):
        # The right-lock measurements share an angle. Use the calibrated end pulse.
        return steering.clamp_us(steering.SERVO_RIGHT_US)
    for (u0, a0), (u1, a1) in zip(points, points[1:]):
        if angle >= a1:
            us = u0 if a0 == a1 else u0 + (a0 - angle) / (a0 - a1) * (u1 - u0)
            return steering.clamp_us(us)
    return steering.clamp_us(points[-1][0])


class GyroTrim:
    """A small correction to the steering angle from the gyro. The car should be yawing at
    speed * kappa; a PID on (expected - measured) nudges the wheels, never by more than
    GYRO_TRIM_MAX_DEG. Off below GYRO_TRIM_MIN_SPEED_CMPS, without a gyro, or with GYRO_TRIM 0."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.integral = 0.0
        self.output = 0.0
        self._previous = None
        self._direction = 0

    def angle(self, speed, kappa, measured, dt):
        """Apply gyro rate feedback to a curvature request from any drive phase."""
        return clamp_angle(angle_for_kappa(kappa) + self.update(speed, kappa, measured, dt))

    def update(self, speed, kappa, measured, dt):
        """speed cm/s, kappa 1/cm, measured yaw rate rad/s (+ = left) or None. Returns degrees."""
        if not config.GYRO_TRIM or measured is None or speed < config.GYRO_TRIM_MIN_SPEED_CMPS:
            self.reset()
            return 0.0
        limit = config.GYRO_TRIM_MAX_DEG
        wanted = speed * clamp_kappa(kappa)
        direction = 1 if wanted > 0.05 else -1 if wanted < -0.05 else 0
        if direction and self._direction and direction != self._direction:
            self.integral = 0.0
            self._previous = None
        if direction:
            self._direction = direction
        error = wanted - measured
        slope = 0.0
        if self._previous is not None and dt > 0:
            slope = -(measured - self._previous) / dt
        self._previous = measured
        base = angle_for_kappa(kappa)
        low, high = max(-limit, -max_angle(False) - base), min(limit, max_angle(True) - base)
        pd = config.GYRO_TRIM_KP * error + config.GYRO_TRIM_KD * slope
        command = pd + self.integral
        if not (command >= high and error > 0 or command <= low and error < 0):
            self.integral = max(-limit, min(limit, self.integral + config.GYRO_TRIM_KI * error * dt))
        self.output = max(low, min(high, pd + self.integral))
        return self.output
