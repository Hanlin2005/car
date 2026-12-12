#!/usr/bin/env python3
"""Test the steering servo (on the Pi, GPIO18) and the motors (on the Arduino, over USB).

    python3 hwtest.py            servo, then motors
    python3 hwtest.py servo
    python3 hwtest.py motors

PUT THE CAR ON A BLOCK, WHEELS OFF THE GROUND. Nothing moves until you press Enter, and
Ctrl-C stops everything. Stop the car app first.
"""

import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
PORT = "/dev/ttyACM0"

# Servo pulse widths in microseconds. 700..1700 is the linkage's range; the test only goes
# part of the way so a wrong centre cannot jam it.
CENTER_US = 1375     # straight, as measured on the car; a LOWER pulse turns left
STEP_US = 200
MIN_US, MAX_US = 700, 1700

POWER = 150          # of 255
RUN_S = 1.5


def ask(what):
    input(f"\n>> {what}  [Enter = go, Ctrl-C = quit] ")


class Servo:
    """Hardware PWM on GPIO18 (needs dtoverlay=pwm,pin=18,func=2 in config.txt)."""

    ROOT = Path("/sys/class/pwm/pwmchip0")

    def __init__(self):
        self.dir = self.ROOT / "pwm0"
        self.us = None

    def move(self, us):
        us = max(MIN_US, min(MAX_US, us))
        if not self.dir.exists():
            (self.ROOT / "export").write_text("0")
        if self.us is None:
            for _ in range(50):          # the new files take a moment to become writable
                try:
                    (self.dir / "period").write_text("20000000")
                    break
                except PermissionError:
                    time.sleep(0.05)
            (self.dir / "duty_cycle").write_text(str(us * 1000))
            (self.dir / "enable").write_text("1")
        else:                            # glide, do not jump
            step = 10 if us > self.us else -10
            for value in range(self.us, us, step):
                (self.dir / "duty_cycle").write_text(str(value * 1000))
                time.sleep(0.01)
            (self.dir / "duty_cycle").write_text(str(us * 1000))
        self.us = us

    def release(self):
        if self.us is not None:
            (self.dir / "enable").write_text("0")
            self.us = None


def test_servo():
    servo = Servo()
    try:
        for label, us in (("Centre the servo", CENTER_US),
                          ("Steer LEFT", CENTER_US - STEP_US),
                          ("Steer RIGHT", CENTER_US + STEP_US),
                          ("Back to centre", CENTER_US)):
            ask(f"{label}: {us} us")
            servo.move(us)
            time.sleep(0.8)
        print("Servo done.")
    finally:
        servo.release()


def upload():
    hex_file = HERE / "motor_test.hex"
    ask("Upload the motor test program to the Arduino (replaces what is on it)")
    subprocess.run(["avrdude", "-p", "atmega328p", "-c", "arduino", "-P", PORT, "-b", "115200",
                    "-D", "-U", f"flash:w:{hex_file}:i"], check=True)


def run_motors(link, left, right):
    """Drive for RUN_S seconds. Returns how far each encoder counted."""
    first = last = None
    end = time.monotonic() + RUN_S
    link.reset_input_buffer()
    try:
        while time.monotonic() < end:
            link.write(f"M {left} {right}\n".encode())
            parts = link.readline().decode(errors="ignore").split()
            if len(parts) == 3 and parts[0] == "E":
                try:
                    last = (int(parts[1]), int(parts[2]))
                except ValueError:
                    continue
                first = first or last
    finally:
        link.write(b"M 0 0\n")
        link.flush()
    if first is None:
        return None
    return last[0] - first[0], last[1] - first[1]


def test_motors():
    import serial

    upload()
    with serial.Serial(PORT, 115200, timeout=0.05) as link:
        time.sleep(2.0)                  # opening the port restarts the Arduino
        for label, left, right in (("LEFT motor forward", POWER, 0),
                                   ("LEFT motor backward", -POWER, 0),
                                   ("RIGHT motor forward", 0, POWER),
                                   ("RIGHT motor backward", 0, -POWER),
                                   ("BOTH forward", POWER, POWER)):
            ask(f"{label} for {RUN_S} s")
            ticks = run_motors(link, left, right)
            if ticks is None:
                print("No answer from the Arduino.")
            else:
                print(f"encoder counts: left {ticks[0]}, right {ticks[1]}")
        print("Motors done.")


def main():
    which = sys.argv[1] if len(sys.argv) > 1 else "all"
    if which not in ("all", "servo", "motors"):
        sys.exit(__doc__)
    print("Wheels OFF the ground before you continue.")
    try:
        if which in ("all", "servo"):
            test_servo()
        if which in ("all", "motors"):
            test_motors()
    except KeyboardInterrupt:
        print("\nStopped.")


if __name__ == "__main__":
    main()
