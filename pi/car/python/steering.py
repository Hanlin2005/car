"""Servo steering for the car: the front servo turns the car, both rear wheels drive at one speed.

The driving code still asks for a left and a right wheel speed (a turn is "the right wheel
faster than the left"). This module turns that difference into a servo position, so the same
lane following, merging and corner code now steers the servo instead of slowing a wheel.

SERVO SAFETY. The linkage can only travel a limited way, so:
  - the servo gets no signal at all until the first driving command arrives (Run on the page, or
    manual driving), and its pin is not even claimed before that;
  - it never leaves SERVO_MIN_US .. SERVO_MAX_US, whatever the driving code asks;
  - when a mode stops (back to idle) the signal stops and the servo goes slack where it is.
"""

from pathlib import Path

import pins

STEERING_SERVO = True       # False: turn with the wheel speeds, as on the Uno Q

# Servo positions in microseconds. The linkage's free range is 1090 to 1660 for now (set by hand
# on the bench): do not widen it until the linkage is free.
SERVO_MIN_US = 1090
SERVO_MAX_US = 1660
SERVO_CENTER_US = 1375      # wheels straight
SERVO_LEFT_US = 1660        # full left lock. Swap LEFT and RIGHT if the car turns the wrong way.
SERVO_RIGHT_US = 1090       # full right lock

# Lane following, corners and obstacle passing: the turn-rate PID (controller.py, gyro feedback)
# drives the servo directly. This is the PID output that means full lock. With TURN_KP = 50 a
# turn-rate error of 0.6 rad/s alone reaches it. Smaller = steers harder. Not tuned on the floor.
PID_FULL_LOCK = 30.0

# Everything else that still asks for two wheel values (manual driving and the tests): this much
# difference between the wheels means full lock, as speed (cm/s) or duty (percent).
STEER_FULL_DIFF_CMPS = 20.0
STEER_FULL_DIFF_PCT = 30.0

SERVO_PWM_CHIP = 0          # hardware PWM: /sys/class/pwm/pwmchip<N>, channel 0 = GPIO18 (needs the
SERVO_PWM_CHANNEL = 0       # dtoverlay=pwm,pin=18,func=2 line in /boot/firmware/config.txt)
SERVO_PIN = 18


def clamp_us(us):
    return int(max(SERVO_MIN_US, min(SERVO_MAX_US, round(us))))


def servo_us_for(turn_left):
    """turn_left: -1 (full right) .. +1 (full left). Returns the servo pulse in microseconds."""
    turn_left = max(-1.0, min(1.0, turn_left))
    end = SERVO_LEFT_US if turn_left >= 0 else SERVO_RIGHT_US
    return clamp_us(SERVO_CENTER_US + abs(turn_left) * (end - SERVO_CENTER_US))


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
