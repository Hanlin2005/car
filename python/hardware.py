"""Link to the Uno Q microcontroller (sketch/sketch.ino) over the Bridge.

The sketch drives the DRV8833 motors from a raw duty cycle per wheel, brakes when the
VL53L1X or the lidar sees something close in front, and switches the lamps. This module
keeps the latest command. pump() sends it every 50 ms (main.py runs it on the App thread),
so the page and the drive thread only set what they want.
"""

import threading

telemetry = {"front_cm": float("inf"), "estop": False}
sensors = {"tof_cm": -1.0, "lux": -1.0, "lights_on": False}   # -1 = no reading

_lock = threading.Lock()
_pending = {"left": 0.0, "right": 0.0, "mode": "manual", "all_lights": False}
_Bridge = None


def _on_telemetry(front_cm, estop):
    telemetry["front_cm"] = float(front_cm)
    telemetry["estop"] = bool(estop)


def _on_sensors(tof_cm, lux, lights_on):
    sensors["tof_cm"] = float(tof_cm)
    sensors["lux"] = float(lux)
    sensors["lights_on"] = bool(lights_on)


def start():
    """Register the messages the sketch sends up. Call before App.run()."""
    global _Bridge
    if _Bridge is not None:
        return
    try:
        from arduino.app_utils import Bridge
    except ImportError:
        raise SystemExit("This folder runs on the Arduino Uno Q, inside Arduino App Lab.")
    _Bridge = Bridge
    Bridge.provide("telemetry", _on_telemetry)
    Bridge.provide("sensors", _on_sensors)
    print("Uno Q: waiting for the microcontroller (pin numbers are in sketch/pins.h).")


def pump():
    """Send the latest command to the sketch. Call this from the App loop."""
    if _Bridge is None:
        return
    with _lock:
        left, right = _pending["left"], _pending["right"]
        mode, lights = _pending["mode"], _pending["all_lights"]
    _Bridge.notify("set_mode", mode)
    _Bridge.notify("set_all_lights", bool(lights))
    if left == 0.0 and right == 0.0:
        _Bridge.notify("stop")
    else:
        _Bridge.notify("set_duty", float(left), float(right))


def set_duty(left_pct, right_pct):
    """Raw PWM duty cycle in percent (-100..100) for each wheel."""
    with _lock:
        _pending["left"] = max(-100.0, min(100.0, float(left_pct)))
        _pending["right"] = max(-100.0, min(100.0, float(right_pct)))


def stop():
    set_duty(0.0, 0.0)


def set_mode(mode):
    """"follow": the sketch brakes for anything close ahead. "manual": it only blocks forward."""
    with _lock:
        _pending["mode"] = "follow" if mode == "follow" else "manual"


def set_all_lights(enabled):
    with _lock:
        _pending["all_lights"] = bool(enabled)


def all_lights_enabled():
    with _lock:
        return _pending["all_lights"]


def shutdown():
    stop()
    set_mode("manual")
    pump()
