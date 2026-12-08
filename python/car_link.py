"""Wheel commands and encoder readings.

hardware.py talks to the Uno Q microcontroller. This is the small API the
rest of the program uses: set a speed, set a raw duty cycle, or read telemetry.
"""

import config
import hardware

# Latest wheel data. Speeds are cm/s, distances are cm since startup.
telemetry = hardware.telemetry


def trusted_wheels():
    """Telemetry keys of the encoders config.ODOM_WHEELS says to believe."""
    choice = str(getattr(config, "ODOM_WHEELS", "both")).lower()
    return {"left": ("left_dist",), "right": ("right_dist",), "none": ()}.get(choice, ("left_dist", "right_dist"))


def wheel_cm(tel=None):
    """Distance driven in cm from the trusted encoder(s) (0.0 when none is trusted)."""
    tel = telemetry if tel is None else tel
    keys = trusted_wheels()
    if not keys:
        return 0.0
    return sum(float(tel.get(k, 0.0)) for k in keys) / len(keys)


def set_wheel_speeds(left, right):
    hardware.set_wheel_speeds(left, right)


def set_speed_control(enabled):
    """Turn the per-wheel encoder speed controller on or off."""
    hardware.set_speed_control(enabled)


def speed_control_enabled():
    return hardware.speed_control_enabled()


def set_straight_hold(enabled):
    """Turn encoder-difference straightening on or off while driving straight."""
    hardware.set_straight_hold(enabled)


def straight_hold_enabled():
    return hardware.straight_hold_enabled()


def set_duty(left_pct, right_pct):
    """Raw PWM duty cycle in percent (-100..100), no speed control. For testing."""
    hardware.set_duty(left_pct, right_pct)


def drive(duty_pct, angle_deg):
    """Drive at a duty percent with the front wheels at angle_deg (+ = left)."""
    hardware.drive(duty_pct, angle_deg)


def set_wheels_raw(left_pct, right_pct):
    """Each motor on its own, for the motor tests."""
    hardware.set_wheels_raw(left_pct, right_pct)


def stop():
    hardware.stop()
