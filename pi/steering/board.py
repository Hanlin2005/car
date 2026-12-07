"""The Raspberry Pi's side of the Servo Car Test: two drive motors, the steering servo and the lamps.

It takes the same four commands the Uno Q sketch did (set_drive, servo_enable, servo_move,
servo_release) and keeps its safety rules:
  - no servo signal at all after power-up, until servo_enable arrives. The servo pin is not even
    claimed before that;
  - once enabled, the pulse width only changes when asked, and goes straight to the new value;
  - losing the page changes nothing: the servo holds where it was last put;
  - the motors stop if set_drive stops arriving.
"""

import math
import threading
import time
from pathlib import Path

import lgpio

import pins

SERVO_MIN_US = 500        # the whole span a servo understands. Narrower limits are set on the page.
SERVO_MAX_US = 2500
SERVO_FRAME_S = 0.02      # 50 Hz
DRIVE_TIMEOUT_S = 0.3     # motors coast if the page goes quiet
REPORT_PERIOD_S = 0.1


def _open_chip():
    for number in (0, 4, 1, 2, 3):
        try:
            handle = lgpio.gpiochip_open(number)
        except Exception:
            continue
        try:
            label = str(lgpio.gpio_get_chip_info(handle)[3]).lower()
        except Exception:
            label = ""
        if not label or "bcm" in label or "rp1" in label:
            return handle
        lgpio.gpiochip_close(handle)
    raise RuntimeError("No GPIO chip found")


class HardwareServo:
    """Hardware PWM through /sys/class/pwm: the chip times the pulse, no software jitter."""

    PERIOD_NS = 20_000_000

    def __init__(self, chip, channel):
        self.root = Path(f"/sys/class/pwm/pwmchip{chip}")
        self.channel = channel
        self.dir = self.root / f"pwm{channel}"

    @staticmethod
    def available(chip):
        return Path(f"/sys/class/pwm/pwmchip{chip}").exists()

    def _write(self, name, value):
        (self.dir / name).write_text(str(value))

    def enable(self, us):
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
    """lgpio times the pulse in software."""

    def __init__(self, handle, pin):
        self.h, self.pin = handle, pin
        self.claimed = False

    def enable(self, us):
        if not self.claimed:
            lgpio.gpio_claim_output(self.h, self.pin, 0)
            self.claimed = True
        lgpio.tx_servo(self.h, self.pin, us, 50)

    def move(self, us):
        lgpio.tx_servo(self.h, self.pin, us, 50)

    def release(self):
        if self.claimed:
            lgpio.tx_servo(self.h, self.pin, 0)
            lgpio.gpio_write(self.h, self.pin, 0)


class Board:
    def __init__(self, on_state):
        self.on_state = on_state
        self.h = _open_chip()
        self.lock = threading.Lock()
        self.servo_enabled = False
        self.servo_us = 0                     # 0 = never set since start
        self.drive_pct = 0
        self.applied = (0, 0)                 # left, right duty now on the motors
        self.differential = False
        self.last_drive = 0.0
        self.stop_flag = threading.Event()

        self.motor_pins = (pins.LEFT_IN1, pins.LEFT_IN2, pins.RIGHT_IN1, pins.RIGHT_IN2)
        for pin in self.motor_pins:
            lgpio.gpio_claim_output(self.h, pin, 0)
        if pins.LAMPS_ON:
            for pin in (pins.REAR_LIGHT_1, pins.REAR_LIGHT_2, pins.HEADLIGHTS):
                lgpio.gpio_claim_output(self.h, pin, 1)

        if HardwareServo.available(pins.SERVO_PWM_CHIP):
            self.servo = HardwareServo(pins.SERVO_PWM_CHIP, pins.SERVO_PWM_CHANNEL)
            self.servo_kind = "hardware PWM"
        else:
            self.servo = SoftwareServo(self.h, pins.SERVO_PIN)
            self.servo_kind = "software timing (see pins.py to turn on hardware PWM)"
        print(f"Servo on GPIO{pins.SERVO_PIN} uses {self.servo_kind}. It gets no signal until enabled.")

    # ---------- Motors ----------
    def _pwm(self, pin, duty_pct):
        if duty_pct <= 0:
            lgpio.tx_pwm(self.h, pin, pins.PWM_HZ, 0)
            lgpio.gpio_write(self.h, pin, 0)
        elif duty_pct >= 100:
            lgpio.tx_pwm(self.h, pin, pins.PWM_HZ, 0)
            lgpio.gpio_write(self.h, pin, 1)
        else:
            lgpio.tx_pwm(self.h, pin, pins.PWM_HZ, duty_pct)

    def _drive_motors(self, left_pct, right_pct):
        """Each motor on its own duty. Fast decay: PWM on IN1 forward, on IN2 backward."""
        for pct, (in1, in2) in ((left_pct, (pins.LEFT_IN1, pins.LEFT_IN2)),
                                (right_pct, (pins.RIGHT_IN1, pins.RIGHT_IN2))):
            duty = abs(pct)
            self._pwm(in1, duty if pct > 0 else 0)
            self._pwm(in2, duty if pct < 0 else 0)

    def wheel_duties(self):
        """Left and right duty for the commanded drive. With the differential off both are the
        same. On, the inside wheel of a turn runs slower and the outside wheel faster, as the
        steering angle says they would roll if neither slipped (Ackermann geometry)."""
        pct = self.drive_pct
        if not self.differential or not self.servo_enabled or pct == 0:
            return pct, pct
        delta = math.radians((self.servo_us - pins.SERVO_CENTER_US) * pins.STEER_DEG_PER_US
                             * pins.STEER_DIRECTION)       # + = turning left
        spread = (pins.TRACK_CM / 2.0) * math.tan(delta) / pins.WHEELBASE_CM
        left, right = 1.0 - spread, 1.0 + spread
        left, right = max(left, 0.0), max(right, 0.0)
        biggest = max(left, right, 1.0)                    # never ask more than the commanded duty
        return int(round(pct * left / biggest)), int(round(pct * right / biggest))

    def set_differential(self, on):
        self.differential = bool(on)

    # ---------- Commands (same names as the Uno Q sketch's Bridge handlers) ----------
    def set_drive(self, pct):
        self.drive_pct = max(-100, min(100, int(pct)))
        self.last_drive = time.monotonic()

    def servo_enable(self, us):
        # The first pulse sends the servo straight to this position: it cannot say where it is.
        with self.lock:
            if self.servo_enabled:
                return
            self.servo_us = max(SERVO_MIN_US, min(SERVO_MAX_US, int(us)))
            self.servo.enable(self.servo_us)
            self.servo_enabled = True

    def servo_move(self, us):
        with self.lock:
            if self.servo_enabled:
                self.servo_us = max(SERVO_MIN_US, min(SERVO_MAX_US, int(us)))
                self.servo.move(self.servo_us)

    def servo_release(self):
        with self.lock:
            self.servo_enabled = False
            self.servo.release()

    def notify(self, method, *args):
        """Same call as the Uno Q's Bridge.notify, so main.py reads the same."""
        getattr(self, method)(*args)

    # ---------- Loop ----------
    def run(self):
        last_report = 0.0
        while not self.stop_flag.is_set():
            now = time.monotonic()
            if self.drive_pct != 0 and now - self.last_drive > DRIVE_TIMEOUT_S:
                self.drive_pct = 0
            duties = self.wheel_duties()
            if duties != self.applied:
                self.applied = duties
                self._drive_motors(*duties)
            if now - last_report >= REPORT_PERIOD_S:
                last_report = now
                self.on_state(self.servo_enabled, self.servo_us, self.servo_us, self.drive_pct,
                              self.applied, self.differential)
            time.sleep(0.005)
        self._drive_motors(0, 0)

    def start(self):
        threading.Thread(target=self.run, name="board", daemon=True).start()

    def close(self):
        self.stop_flag.set()
        time.sleep(0.05)
        self._drive_motors(0, 0)
        self.servo_release()
        lgpio.gpiochip_close(self.h)
