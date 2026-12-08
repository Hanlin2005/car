"""Servo steering for the car (hybrid build: the Pi drives the servo on GPIO18 hardware PWM, the Uno R3 drives the wheels): the front servo turns the car, both rear wheels drive at one speed.

The driving code still asks for a left and a right wheel speed (a turn is "the right wheel
faster than the left"). This module turns that difference into a servo position, so the same
lane following, merging and corner code now steers the servo instead of slowing a wheel.

SERVO SAFETY. The linkage can only travel a limited way, so:
  - the servo gets no signal at all until the first driving command arrives (Run on the page, or
    manual driving), and its pin is not even claimed before that;
  - it never leaves SERVO_MIN_US .. SERVO_MAX_US, whatever the driving code asks;
  - when a mode stops (back to idle) the signal stops and the servo goes slack where it is.
"""

import math
from pathlib import Path


# Servo positions in microseconds: the linkage's range, set by hand on the bench.
SERVO_MIN_US = 700
SERVO_MAX_US = 1700
SERVO_CENTER_US = 1310      # wheels straight. Driven on the floor 2026-12-08 (1375 pulled right 20 cm in 103 cm)
SERVO_LEFT_US = 720         # full left lock. A LOWER pulse turns left on this car; travel is free down to 700 (2026-12-08).
SERVO_RIGHT_US = 1680       # full right lock; the linkage hits its stop at about 1700 (2026-12-08)

# Lane following, corners and obstacle passing: the turn-rate PID (controller.py, gyro feedback)
# drives the servo directly. This is the PID output that means full lock. With TURN_KP = 50 a
# turn-rate error of 0.6 rad/s alone reaches it. Smaller = steers harder. Not tuned on the floor.
PID_FULL_LOCK = 20.0        # 2026-12-08: 30 left the car driving straight into a right bend (servo at 8 % of lock with a
                            # 10 deg heading error); 20 gives 1.5x the wheel angle per unit of turn-rate error

# Everything else that still asks for two wheel values (manual driving and the tests): this much
# difference between the wheels means full lock, as speed (cm/s) or duty (percent).
STEER_FULL_DIFF_CMPS = 20.0
STEER_FULL_DIFF_PCT = 30.0

SERVO_PWM_CHIP = 0          # hardware PWM: /sys/class/pwm/pwmchip<N>, channel 0 = GPIO18 (needs the
SERVO_PWM_CHANNEL = 0       # dtoverlay=pwm,pin=18,func=2 line in /boot/firmware/config.txt)
SERVO_PIN = 18


# ---------- Electronic differential ----------
# In a turn the inside rear wheel rolls a smaller circle than the outside one. The wheel speeds
# are split to match the servo angle, and the encoders correct the split until it is real.
DIFFERENTIAL = True         # hybrid (Pi + Uno R3 over serial): applied in hardware._steer_on_pi() before the wheel
                            # values go to the Uno. Speed commands get the geometric split (the Uno's own PI holds each
                            # wheel); duty commands get Differential.split with the encoder PI on top.
TRACK_CM = 13.97            # rear tyre centre to rear tyre centre. OLD chassis value: measure.
WHEELBASE_CM = 16.5         # front axle to rear axle, measured 2026-12-08 (6.5 in)
MAX_STEER_LEFT_DEG = 30.0   # wheel angle at SERVO_LEFT_US (720): 655 us of travel. ESTIMATE: measure.
MAX_STEER_RIGHT_DEG = 15.0  # wheel angle at SERVO_RIGHT_US (1680): only 305 us of travel. ESTIMATE: measure.
CORNER_SERVO_KFB = 0.4      # corners: extra servo fraction per rad/s the gyro is short of the wanted rate
# Rough motor line (old car), used only for the first guess of the split: the encoders correct it.
LINE_CMPS_PER_PCT = 0.95
LINE_INTERCEPT_CMPS = -26.8
DIFF_KP = 0.3               # percent duty per cm/s of wheel-difference error
DIFF_KI = 0.8               # percent duty per cm/s per second
DIFF_I_MAX = 15.0           # percent
DIFF_CORRECTION_MAX = 20.0  # percent: the encoders can never move a wheel further than this
MOVING_CMPS = 2.0           # both encoders must read at least this before they are believed
MIN_WHEEL_PCT = 45.0        # the inner wheel is not taken below this (or below the base, if lower)


# Front wheel angle (degrees, + = left) at a servo pulse, worked out from circles driven on
# 2026-12-08 (outer rear tyre, TRACK_CM and WHEELBASE_CM above). 1600 and 1680 gave 21.2 and 19.6:
# the same within measuring error, so both use the average.
WHEEL_ANGLE_POINTS = ((720, 26.1), (1000, 14.4), (1310, 0.0), (1375, -3.5), (1600, -20.4), (1680, -20.4))


def wheel_angle(servo_us):
    """Straight lines between the measured points, held at the end values beyond them."""
    points = WHEEL_ANGLE_POINTS
    if servo_us <= points[0][0]:
        return points[0][1]
    for (u0, a0), (u1, a1) in zip(points, points[1:]):
        if servo_us <= u1:
            return a0 + (a1 - a0) * (servo_us - u0) / (u1 - u0)
    return points[-1][1]


def wheel_spread(servo_us):
    """How much faster the right wheel, and slower the left, should be (fraction of the mean).
    + for a left turn."""
    return (TRACK_CM / 2.0) * math.tan(math.radians(wheel_angle(servo_us))) / WHEELBASE_CM


class Differential:
    """Splits one drive command into left and right wheel power (-255..255).

    The split starts from the geometry and the rough motor line. A PI on the DIFFERENCE between
    the two encoder speeds then corrects it, so the overall speed is still set by the command and
    the distance-per-tick number does not need to be right. Straight ahead it holds both wheels
    at the same speed. Encoder sign does not matter (speeds are used as magnitudes). If either
    encoder reads nothing, only the geometry's first guess is used.
    """

    def __init__(self):
        self.reset()
        self._silent = 0.0
        self._warned = False

    def reset(self):
        self.integral = 0.0

    def split(self, left_power, right_power, servo_us, speed_left, speed_right, dt):
        if left_power * right_power <= 0:       # stopped, or not both driving the same way
            self.reset()
            return left_power, right_power
        sign = 1 if left_power > 0 else -1
        left = abs(left_power) / 2.55           # percent
        right = abs(right_power) / 2.55
        mean = (left + right) / 2.0
        spread = wheel_spread(servo_us)
        speed_guess = max(0.0, LINE_CMPS_PER_PCT * mean + LINE_INTERCEPT_CMPS)
        shift = speed_guess * spread / LINE_CMPS_PER_PCT        # percent, + = right wheel faster

        measured_left, measured_right = abs(speed_left), abs(speed_right)
        if measured_left >= MOVING_CMPS and measured_right >= MOVING_CMPS:
            self._silent = 0.0
            wanted = 2.0 * spread * (measured_left + measured_right) / 2.0     # right - left, cm/s
            error = wanted - (measured_right - measured_left)
            self.integral = max(-DIFF_I_MAX, min(DIFF_I_MAX, self.integral + DIFF_KI * error * dt))
            correction = DIFF_KP * error + self.integral
            shift += max(-DIFF_CORRECTION_MAX, min(DIFF_CORRECTION_MAX, correction))
        else:
            self.reset()
            self._silent += dt
            if self._silent > 2.0 and not self._warned:
                self._warned = True
                print(f"Differential: an encoder reads nothing while driving (left {measured_left:.0f}, "
                      f"right {measured_right:.0f} cm/s). Using the geometry only.")

        left, right = left - shift, right + shift
        floor = min(mean, MIN_WHEEL_PCT)
        left, right = max(left, floor), max(right, floor)
        over = max(left, right) - 100.0
        if over > 0:                            # keep the difference when a wheel tops out
            left, right = left - over, right - over
        left, right = max(0.0, left), max(0.0, right)
        return int(round(sign * left * 2.55)), int(round(sign * right * 2.55))


def clamp_us(us):
    return int(max(SERVO_MIN_US, min(SERVO_MAX_US, round(us))))


SERVO_DEADBAND_US = 85      # linkage play: pulses closer than this to centre do not move the wheels on the floor
                            # (2026-12-08 sweep: nothing at 100 us either side, slight movement at 125). Commands
                            # start from here so small corrections reach the wheels.
SERVO_DEADBAND_MIN = 0.05   # requests below this fraction of lock are treated as straight (no dither at centre)


def servo_us_for(turn_left):
    """turn_left: -1 (full right) .. +1 (full left). Returns the servo pulse in microseconds."""
    turn_left = max(-1.0, min(1.0, turn_left))
    if abs(turn_left) < SERVO_DEADBAND_MIN:
        return clamp_us(SERVO_CENTER_US)
    end = SERVO_LEFT_US if turn_left >= 0 else SERVO_RIGHT_US
    span = abs(end - SERVO_CENTER_US)
    dead = min(SERVO_DEADBAND_US, 0.5 * span)
    sign = 1 if end > SERVO_CENTER_US else -1
    return clamp_us(SERVO_CENTER_US + sign * (dead + abs(turn_left) * (span - dead)))


class HardwareServo:
    """Hardware PWM through /sys/class/pwm: the chip times the pulse, no software jitter."""

    PERIOD_NS = 20_000_000

    def __init__(self):
        self.root = Path(f"/sys/class/pwm/pwmchip{SERVO_PWM_CHIP}")
        self.dir = self.root / f"pwm{SERVO_PWM_CHANNEL}"

    @staticmethod
    def available():
        return Path(f"/sys/class/pwm/pwmchip{SERVO_PWM_CHIP}").exists()

    def _write(self, name, value):
        (self.dir / name).write_text(str(value))

    def enable(self, us):
        import time
        if not self.dir.exists():
            (self.root / "export").write_text(str(SERVO_PWM_CHANNEL))
            for _ in range(50):             # udev gives the new files to the user a moment later
                try:
                    self._write("period", self.PERIOD_NS)
                    break
                except PermissionError:
                    time.sleep(0.05)
        self._write("period", self.PERIOD_NS)
        self._write("duty_cycle", us * 1000)
        self._write("enable", 1)

    def move(self, us):
        self._write("duty_cycle", us * 1000)

    def release(self):
        try:
            self._write("enable", 0)
        except OSError:
            pass


class SoftwareServo:
    """lgpio times the pulse in software. Can jitter a little: hardware PWM is steadier."""

    def __init__(self, handle):
        self.h = handle
        self.claimed = False

    def enable(self, us):
        import lgpio
        if not self.claimed:
            lgpio.gpio_claim_output(self.h, SERVO_PIN, 0)
            self.claimed = True
        lgpio.tx_servo(self.h, SERVO_PIN, us, 50)

    def move(self, us):
        import lgpio
        lgpio.tx_servo(self.h, SERVO_PIN, us, 50)

    def release(self):
        if self.claimed:
            import lgpio
            lgpio.tx_servo(self.h, SERVO_PIN, 0)
            lgpio.gpio_write(self.h, SERVO_PIN, 0)


class Steering:
    """The servo, started only by a driving command and stopped when the mode ends."""

    def __init__(self, gpio_handle):
        self.output = HardwareServo() if HardwareServo.available() else SoftwareServo(gpio_handle)
        self.kind = "hardware PWM" if isinstance(self.output, HardwareServo) else "software timing"
        self.on = False
        self.us = 0

    def set_turn_left(self, turn_left):
        """-1 (right) .. +1 (left). The first call starts the signal."""
        us = servo_us_for(turn_left)
        if not self.on:
            self.output.enable(us)
            self.on = True
            self.us = us
            print(f"Steering servo on GPIO{SERVO_PIN} started ({self.kind}) at {us} us.")
        elif us != self.us:
            self.output.move(us)
            self.us = us

    def release(self):
        if self.on:
            self.output.release()
            self.on = False
            print("Steering servo released: no signal.")
