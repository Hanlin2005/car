"""Direct DRV8833 control and wheel odometry on the Raspberry Pi."""

import math
import threading
import time
from collections import deque
from pathlib import Path

import config
import steering

# BCM numbers. Match the wiring table in pi/README.md.
MOTOR_INPUTS = ((17, 27), (22, 25))  # forward, reverse
ENCODER_INPUTS = ((5, 6, 1), (13, 19, -1))  # A, B, direction
PWM_HZ = 1000
PWM_CYCLES = 150  # finite burst, so a stalled pump stops refreshing drive
FEEDFORWARD_SLOPE = 0.95
FEEDFORWARD_INTERCEPT = -26.8


def clip(value, limit):
    return max(-limit, min(limit, value))


def gpio_chip(gpio):
    for device in sorted(Path("/dev").glob("gpiochip*")):
        number = int(device.name.removeprefix("gpiochip"))
        try:
            handle = gpio.gpiochip_open(number)
        except gpio.error:
            continue
        try:
            _, _, _, label = gpio.gpio_get_chip_info(handle)
            if label in ("pinctrl-rp1", "pinctrl-bcm2711", "pinctrl-bcm2835"):
                return number
        finally:
            gpio.gpiochip_close(handle)
    raise RuntimeError("Cannot find the Raspberry Pi GPIO header controller")


class PiDrive:
    def __init__(self, gpio, chip):
        self.gpio = gpio
        self.handle = gpio.gpiochip_open(chip)
        self.callbacks = []
        self.lock = threading.Lock()
        self.ticks = [0, 0]
        self.phase = [0, 0]
        self.samples = deque(maxlen=4)
        self.last_time = time.monotonic()
        self.last_ticks = (0, 0)
        self.speeds = (0, 0)
        self.distances = (0, 0)
        self.diff_integral = 0
        self.speed_integral = [0, 0]
        self.straight_ref = None
        self.active_pins = [None, None]
        try:
            for pair in MOTOR_INPUTS:
                for pin in pair:
                    gpio.gpio_claim_output(self.handle, pin, 0)
            if config.WHEEL_ENCODERS_ENABLED:
                for index, (a, b, direction) in enumerate(ENCODER_INPUTS):
                    self._encoder(index, a, b, direction)
        except BaseException:
            self.close()
            raise

    def _encoder(self, index, a, b, direction):
        gpio = self.gpio
        gpio.gpio_claim_alert(self.handle, b, gpio.BOTH_EDGES, gpio.SET_PULL_UP)
        gpio.gpio_claim_alert(self.handle, a, gpio.RISING_EDGE, gpio.SET_PULL_UP)
        self.phase[index] = gpio.gpio_read(self.handle, b)

        def edge(chip, pin, level, timestamp):
            if level not in (0, 1):
                return
            with self.lock:
                if pin == b:
                    self.phase[index] = level
                elif level == 1:
                    self.ticks[index] += direction if self.phase[index] else -direction

        self.callbacks.append(gpio.callback(self.handle, b, gpio.BOTH_EDGES, edge))
        self.callbacks.append(gpio.callback(self.handle, a, gpio.RISING_EDGE, edge))

    def sample(self, now):
        with self.lock:
            ticks = tuple(self.ticks)
        dt = max(0.001, now - self.last_time)
        self.samples.append((dt, ticks[0] - self.last_ticks[0], ticks[1] - self.last_ticks[1]))
        self.last_time, self.last_ticks = now, ticks
        distance_per_tick = config.CM_PER_TICK
        elapsed = sum(sample[0] for sample in self.samples)
        self.distances = tuple(count * distance_per_tick for count in ticks)
        self.speeds = tuple(sum(sample[i] for sample in self.samples) * distance_per_tick / elapsed
                            for i in (1, 2))
        return dt

    def power(self, kind, value, angle, dt, speed_control, straight_hold):
        if kind != "duty":
            self.diff_integral = 0
        if kind != "speed":
            self.speed_integral = [0, 0]
        if kind != "speed" or not straight_hold or angle != 0:
            self.straight_ref = None
        if kind == "raw":
            return value, angle
        if kind == "stop" or value == 0:
            return 0, 0

        spread = 0.5 * steering.TRACK_CM * math.tan(math.radians(angle)) / steering.WHEELBASE_CM
        if kind == "speed":
            left, right = value * (1 - spread), value * (1 + spread)
            if straight_hold and angle == 0:
                drift = self.distances[0] - self.distances[1]
                if self.straight_ref is None:
                    self.straight_ref = drift
                trim = clip(4 * (drift - self.straight_ref), 0.5 * abs(value))
                left, right = left - trim, right + trim
            return tuple(self._speed_power(i, target, dt, speed_control)
                         for i, target in enumerate((left, right)))

        mean = min(100, abs(value))
        speed_guess = max(0, FEEDFORWARD_SLOPE * mean + FEEDFORWARD_INTERCEPT)
        shift = speed_guess * spread / FEEDFORWARD_SLOPE
        left_speed, right_speed = map(abs, self.speeds)
        if config.WHEEL_ENCODERS_ENABLED and min(left_speed, right_speed) >= 2:
            error = spread * (left_speed + right_speed) - (right_speed - left_speed)
            self.diff_integral = clip(self.diff_integral + 0.8 * error * dt, 15)
            shift += clip(0.3 * error + self.diff_integral, 20)
        else:
            self.diff_integral = 0
        floor = min(mean, 45)
        left, right = max(floor, mean - shift), max(floor, mean + shift)
        excess = max(0, max(left, right) - 100)
        return math.copysign(max(0, left - excess), value), math.copysign(max(0, right - excess), value)

    def _speed_power(self, index, target, dt, enabled):
        if target == 0:
            self.speed_integral[index] = 0
            return 0
        power = min(100, (abs(target) - FEEDFORWARD_INTERCEPT) / FEEDFORWARD_SLOPE
                    + (8 if index == 0 else 0))
        if enabled:
            error = target - self.speeds[index]
            if abs(error) < 8:
                self.speed_integral[index] = clip(self.speed_integral[index] + 2.5 * error * dt, 50)
            power += math.copysign(1, target) * (3 * error + self.speed_integral[index]) / 2.55
        else:
            self.speed_integral[index] = 0
        return math.copysign(max(0, power), target)

    def output(self, left, right):
        for index, duty in enumerate((left, right)):
            old = self.active_pins[index]
            if old is not None:
                # Clear the previous burst before refreshing or changing direction.
                self.gpio.tx_pulse(self.handle, old, 0, 0)
                self.gpio.gpio_write(self.handle, old, 0)
                self.active_pins[index] = None
            if math.isfinite(duty) and duty:
                pin = MOTOR_INPUTS[index][duty < 0]
                self.active_pins[index] = pin
                # Keep a low part of each cycle even at full duty so a burst ends low.
                self.gpio.tx_pwm(self.handle, pin, PWM_HZ, min(abs(duty), 98), 0, PWM_CYCLES)

    def close(self):
        try:
            self.output(0, 0)
        finally:
            try:
                for callback in self.callbacks:
                    callback.cancel()
            finally:
                self.gpio.gpiochip_close(self.handle)
