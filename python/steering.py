"""The steering servo, wired to the Pi (GPIO18), and its calibration.

ackermann.py turns a curvature into a wheel angle and a pulse; the Arduino splits the rear wheel
speeds from the same angle. Measurements: pi/STEERING_CALIBRATION.md; to redo them: pi/steer_cal.py.
"""

from pathlib import Path


# Servo positions in microseconds: the linkage's range, set by hand on the bench.
SERVO_MIN_US = 700
SERVO_MAX_US = 1700
SERVO_CENTER_US = 1310      # wheels straight. Driven on the floor 2026-12-08 (1375 pulled right 20 cm in 103 cm)
SERVO_LEFT_US = 720         # full left lock. A LOWER pulse turns left on this car; travel is free down to 700 (2026-12-08).
SERVO_RIGHT_US = 1600       # 2026-12-14: the new camera print sits in the wheel's way beyond this; the table reaches full right angle (-20.4 deg) at 1600 anyway. Was 1680 (stop at ~1700, 2026-12-08)

SERVO_PIN = 18
# Hardware PWM (needs the dtoverlay=pwm,pin=18,func=2 line in /boot/firmware/config.txt). GPIO18 is on
# a different channel on each board, and a Pi 5 has other PWM chips too (its fan), so the chip is
# found by its hardware address: {end of the device name: channel that reaches GPIO18}.
SERVO_PWM_CHANNELS = {"fe20c000.pwm": 0,        # Pi 4
                      "1f00098000.pwm": 2}      # Pi 5 (channel 0 there is GPIO12)
PWM_ROOT = Path("/sys/class/pwm")


def find_servo_pwm():
    """(pwmchip folder, channel) that drives GPIO18 on this board, or None."""
    for chip in sorted(PWM_ROOT.glob("pwmchip*")):
        channel = SERVO_PWM_CHANNELS.get((chip / "device").resolve().name)
        if channel is not None:
            return chip, channel
    return None


# ---------- Calibration ----------
WHEELBASE_CM = 16.5         # front axle to rear axle, measured 2026-12-08 (6.5 in). Also in the sketch.
TRACK_CM = 13.97            # rear tyre centre to centre. OLD chassis value: measure. Also in the sketch.
MAX_STEER_LEFT_DEG = 26.1   # wheel angle at full left lock, from driven circles
MAX_STEER_RIGHT_DEG = 20.4  # wheel angle at full right lock
STEER_RATE_DEG_PER_S = 150.0  # the commanded angle changes no faster than this
STEER_DEADBAND_LEFT_US = 40.0   # 2026-12-14: the wheels do not move within this much of SERVO_CENTER_US (left = lower pulse): a request is pushed past it (ackermann.us_for_angle)
STEER_DEADBAND_RIGHT_US = 55.0  # same, right (higher pulse). Measured with the wheels free, new camera mount.

# Manual driving and the tests give two wheel values: this much difference is full lock.
STEER_FULL_DIFF_CMPS = 20.0
STEER_FULL_DIFF_PCT = 30.0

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


def clamp_us(us):
    return int(max(SERVO_MIN_US, min(SERVO_MAX_US, round(us))))


class HardwareServo:
    """Hardware PWM through /sys/class/pwm: the chip times the pulse, no software jitter."""

    PERIOD_NS = 20_000_000

    def __init__(self):
        self.root, self.channel = find_servo_pwm()
        self.dir = self.root / f"pwm{self.channel}"

    @staticmethod
    def available():
        return find_servo_pwm() is not None

    def _write(self, name, value):
        (self.dir / name).write_text(str(value))

    def enable(self, us):
        import time
        if not self.dir.exists():
            (self.root / "export").write_text(str(self.channel))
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

    def set_us(self, us):
        """The first call starts the signal."""
        us = clamp_us(us)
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
