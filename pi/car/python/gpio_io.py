"""Raspberry Pi pins for the car: DRV8833 motor inputs, wheel encoders and lamps.

Uses lgpio (installed with Raspberry Pi OS). Motor PWM is software-timed by lgpio.
"""

import threading
import time

import lgpio

import pins


def _open_chip():
    """The chip with the header pins: gpiochip0 on a Pi 4, gpiochip4 on a Pi 5."""
    last_error = None
    for number in (0, 4, 1, 2, 3):
        try:
            handle = lgpio.gpiochip_open(number)
        except Exception as error:      # chip number does not exist
            last_error = error
            continue
        try:
            label = lgpio.gpio_get_chip_info(handle)[3] if hasattr(lgpio, "gpio_get_chip_info") else ""
        except Exception:
            label = ""
        label = str(label).lower()
        if not label or "bcm" in label or "rp1" in label:
            return handle
        lgpio.gpiochip_close(handle)
    raise RuntimeError(f"No GPIO chip found: {last_error}")


class Gpio:
    """One open GPIO chip shared by everything in the program."""

    def __init__(self):
        self.h = _open_chip()
        self.claimed = set()

    def output(self, pin, level=0):
        lgpio.gpio_claim_output(self.h, pin, level)
        self.claimed.add(pin)

    def write(self, pin, level):
        lgpio.gpio_write(self.h, pin, 1 if level else 0)

    def read(self, pin):
        return lgpio.gpio_read(self.h, pin)

    def close(self):
        for pin in list(self.claimed):
            try:
                lgpio.gpio_write(self.h, pin, 0)
            except Exception:
                pass
        try:
            lgpio.gpiochip_close(self.h)
        except Exception:
            pass


class PwmPin:
    """One motor input: value 0..255, like analogWrite()."""

    def __init__(self, gpio, pin, hz):
        self.gpio, self.pin, self.hz = gpio, pin, hz
        self.value = None
        gpio.output(pin, 0)
        self.set(0)

    def set(self, value):
        value = max(0, min(255, int(value)))
        if value == self.value:
            return
        self.value = value
        if value == 0:
            lgpio.tx_pwm(self.gpio.h, self.pin, self.hz, 0)
            self.gpio.write(self.pin, 0)
        elif value == 255:
            lgpio.tx_pwm(self.gpio.h, self.pin, self.hz, 0)
            self.gpio.write(self.pin, 1)
        else:
            lgpio.tx_pwm(self.gpio.h, self.pin, self.hz, value * 100.0 / 255.0)


class Encoder:
    """Counts ticks and times the edges of one wheel's quadrature encoder.

    B's level at A's rising edge tells which way the wheel turns. Edge times come from the
    kernel's timestamps (nanoseconds), so they are exact whatever Python is busy with.
    The timing numbers are the same as the sketch's:
      pd  = time between A rising edges (period)
      off = time from an A rising edge to the next B rising edge
    """

    MAX_PERIOD_US = 100000       # ignore gaps longer than this (wheel was stopped)

    def __init__(self, gpio, pin_a, pin_b, invert):
        self.gpio, self.invert = gpio, invert
        self._lock = threading.Lock()
        self.ticks = 0
        self._last_a = None          # microseconds
        self._pd_sum = self._pd_count = 0.0
        self._off_sum = self._off_count = 0.0
        for pin in (pin_a, pin_b):
            lgpio.gpio_claim_alert(gpio.h, pin, lgpio.BOTH_EDGES, lgpio.SET_PULL_UP)
        self._b_level = lgpio.gpio_read(gpio.h, pin_b)
        self._pin_a, self._pin_b = pin_a, pin_b
        self._callbacks = [
            lgpio.callback(gpio.h, pin_a, lgpio.BOTH_EDGES, self._on_a),
            lgpio.callback(gpio.h, pin_b, lgpio.BOTH_EDGES, self._on_b),
        ]

    def _on_a(self, chip, gpio, level, timestamp_ns):
        if level != 1:
            return
        now = timestamp_ns / 1000.0
        direction = 1 if self._b_level else -1
        if self.invert:
            direction = -direction
        with self._lock:
            self.ticks += direction
            if self._last_a is not None and now - self._last_a < self.MAX_PERIOD_US:
                self._pd_sum += now - self._last_a
                self._pd_count += 1
            self._last_a = now

    def _on_b(self, chip, gpio, level, timestamp_ns):
        if level not in (0, 1):
            return
        self._b_level = level
        if level != 1:
            return
        now = timestamp_ns / 1000.0
        with self._lock:
            if self._last_a is not None and now - self._last_a < self.MAX_PERIOD_US:
                self._off_sum += now - self._last_a
                self._off_count += 1

    def take_ticks(self):
        """Ticks since the last call."""
        with self._lock:
            ticks, self.ticks = self.ticks, 0
        return ticks

    def take_timing(self):
        """Average pd and off, in ms, since the last call; 0 if no edges were seen."""
        with self._lock:
            pd = self._pd_sum / 1000.0 / self._pd_count if self._pd_count else 0.0
            off = self._off_sum / 1000.0 / self._off_count if self._off_count else 0.0
            self._pd_sum = self._pd_count = self._off_sum = self._off_count = 0.0
        return pd, off

    def close(self):
        for callback in self._callbacks:
            try:
                callback.cancel()
            except Exception:
                pass


class Motors:
    """Both wheels' DRV8833 inputs.

      IN1  IN2   result
      1    0     forward drive
      0    1     backward drive
      0    0     coast
      1    1     brake
    Fast decay: forward is PWM on IN1 with IN2 low, backward is PWM on IN2 with IN1 low; the
    motor coasts between pulses. Idle and timeouts coast; only the emergency stop brakes.
    """

    def __init__(self, gpio):
        hz = pins.PWM_HZ
        self.left = (PwmPin(gpio, pins.LEFT_IN1, hz), PwmPin(gpio, pins.LEFT_IN2, hz))
        self.right = (PwmPin(gpio, pins.RIGHT_IN1, hz), PwmPin(gpio, pins.RIGHT_IN2, hz))

    @staticmethod
    def _drive(pair, power):
        power = max(-255, min(255, int(power)))
        duty = abs(power)
        pair[0].set(duty if power > 0 else 0)
        pair[1].set(duty if power < 0 else 0)

    def drive_left(self, power):
        self._drive(self.left, power)

    def drive_right(self, power):
        self._drive(self.right, power)

    def coast(self):
        self._drive(self.left, 0)
        self._drive(self.right, 0)

    def brake(self):
        for pin in (*self.left, *self.right):
            pin.set(255)


class Lamps:
    def __init__(self, gpio):
        self.pins = (pins.REAR_LIGHT_1, pins.REAR_LIGHT_2, pins.HEADLIGHTS)
        self.gpio = gpio
        for pin in self.pins:
            gpio.output(pin, 0)

    def set(self, rear1, rear2, head):
        for pin, on in zip(self.pins, (rear1, rear2, head)):
            self.gpio.write(pin, on)


def monotonic_ms():
    return time.monotonic() * 1000.0
