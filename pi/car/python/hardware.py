"""Link to the car's hardware on a Raspberry Pi.

On the Uno Q a microcontroller sketch drove the DRV8833, read the encoders and decoded the lidar,
and this module talked to it over the Bridge. On the Pi that sketch is mcu.py, a thread in this
program, and bridge.py hands the same commands and telemetry across. Everything else in this
module is unchanged: the rest of the program uses the same commands and telemetry as before.
Bridge calls happen from pump(), which main.py runs on the main thread, so the web page and
the mode threads can request speeds safely.
"""

import threading
import time

import config
from motionmap import inertial

telemetry = {
    "left_speed": 0.0,
    "right_speed": 0.0,
    "left_dist": 0.0,
    "right_dist": 0.0,
    "tof_front": 0.0,        # front distance, cm
    "estop": False,
    "left_pd": 0.0,
    "left_ab": 0.0,
    "right_pd": 0.0,
    "right_ab": 0.0,
}

sensors = {
    "tof_cm": -1.0,          # VL53L1X distance, cm; -1 if there is no reading
    "lux": -1.0,             # BH1750; -1 if there is no reading
    "lights_on": False,
}

# The BNO085 gyroscope, read by the sketch. Rates are rad/s about the sensor's own axes; t is the
# monotonic time this reading arrived here (None = never). ok False = the sensor was not found.
imu = {"ok": False, "gx": 0.0, "gy": 0.0, "gz": 0.0, "qw": 1.0, "qx": 0.0, "qy": 0.0, "qz": 0.0,
       "t": None, "count": 0,
       "heard": None}            # t: last fresh reading. heard: last message from the sketch

lidar_stats = {
    "front": float("inf"),
    "back": float("inf"),
    "left": float("inf"),
    "right": float("inf"),
    "good": 0,
    "bad": 0,
    "bytes": 0,
    "updates": 0,
    "error": "",
}

_lock = threading.Lock()
_pending = {
    "kind": "stop",          # "stop" | "speed" | "duty"
    "left": 0.0,
    "right": 0.0,
    "steer": 0.0,            # servo steering for kind "steered", -1 (right) .. +1 (left)
    "mode": "idle",
    "speed_control": False,  # encoder PI on top of the measured PWM line, web page toggle
    "straight_hold": False,  # encoder-difference straightening, web page toggle
    "all_lights": False,
    "rear1": False,
    "rear2": False,
    "head": False,
}
_started = False
_Bridge = None
_controller = {"mcu": None}


def _on_telemetry(left_speed, right_speed, left_dist, right_dist, front, estop):
    telemetry["left_speed"] = float(left_speed)
    telemetry["right_speed"] = float(right_speed)
    telemetry["left_dist"] = float(left_dist)
    telemetry["right_dist"] = float(right_dist)
    telemetry["tof_front"] = float(front)
    telemetry["estop"] = bool(estop)
    telemetry["t"] = time.monotonic()


def _on_timing(left_pd, left_ab, right_pd, right_ab):
    telemetry["left_pd"] = float(left_pd)
    telemetry["left_ab"] = float(left_ab)
    telemetry["right_pd"] = float(right_pd)
    telemetry["right_ab"] = float(right_ab)


def _on_sensors(tof_cm, lux, lights_on):
    sensors["tof_cm"] = float(tof_cm)
    sensors["lux"] = float(lux)
    sensors["lights_on"] = bool(lights_on)


def _on_imu(ok, gx, gy, gz, qw, qx, qy, qz, count):
    imu["heard"] = time.monotonic()      # the sketch is talking, whatever the sensor is doing
    imu["ok"] = bool(ok)
    imu["gx"] = float(gx)
    imu["gy"] = float(gy)
    imu["gz"] = float(gz)
    imu["qw"], imu["qx"], imu["qy"], imu["qz"] = float(qw), float(qx), float(qy), float(qz)
    # The sketch repeats its last values 50 times a second whether or not the sensor said anything
    # new. Only a rising report count makes them fresh; a silent sensor must go stale.
    if int(count) != imu["count"]:
        imu["count"] = int(count)
        imu["t"] = time.monotonic()


def _on_lidar(front, back, left, right, good, bad, nbytes):
    def cm(value):
        value = float(value)
        return value if value >= 0 else float("inf")

    lidar_stats["front"] = cm(front)
    lidar_stats["back"] = cm(back)
    lidar_stats["left"] = cm(left)
    lidar_stats["right"] = cm(right)
    lidar_stats["good"] = int(good)
    lidar_stats["bad"] = int(bad)
    lidar_stats["bytes"] = int(nbytes)
    lidar_stats["updates"] += 1
    lidar_stats["error"] = ""


def start():
    """Register the messages the sketch sends up. Call before App.run()."""
    global _started, _Bridge
    if _started:
        return
    try:
        import bridge as Bridge
        import mcu
    except ImportError as error:
        raise SystemExit(f"This folder runs on a Raspberry Pi with lgpio installed: {error}")
    _Bridge = Bridge
    Bridge.provide("telemetry", _on_telemetry)
    Bridge.provide("encoder_timing", _on_timing)
    Bridge.provide("lidar", _on_lidar)
    Bridge.provide("sensors", _on_sensors)
    Bridge.provide("imu", _on_imu)
    Bridge.provide("inertial", inertial.sample)
    with _lock:
        _pending["mode"] = config.MODE if config.MODE in (
            "web", "drive", "heading_align", "turn_test", "straight_test", "duty_test",
            "motor_test", "lidar_test", "light_test", "sensor_test",
            "motor1_test", "motor2_test",
        ) else "idle"
    _controller["mcu"] = mcu.Controller()
    _controller["mcu"].start()
    _started = True
    print("Raspberry Pi: motors, encoders and sensors started (pin numbers are in pins.py).")


def pump(camera_brightness=None):
    """Forward the latest command to the sketch. Call this from the App loop."""
    if _Bridge is None:
        return
    with _lock:
        kind = _pending["kind"]
        left = _pending["left"]
        right = _pending["right"]
        steer = _pending["steer"]
        mode = _pending["mode"]
        speed_control = _pending["speed_control"]
        straight_hold = _pending["straight_hold"]
        all_lights = _pending["all_lights"]
        rear1 = _pending["rear1"]
        rear2 = _pending["rear2"]
        head = _pending["head"]
    _Bridge.notify("set_mode", mode)
    _Bridge.notify("set_speed_control", bool(speed_control))
    _Bridge.notify("set_straight_hold", bool(straight_hold))
    _Bridge.notify("set_all_lights", all_lights)
    _Bridge.notify("set_camera_light", float(-1 if camera_brightness is None else camera_brightness),
                   float(config.CAMERA_LIGHT_THRESHOLD))
    _Bridge.notify("set_lamps", bool(rear1), bool(rear2), bool(head))
    if kind == "speed":
        _Bridge.notify("set_wheel_speeds", float(left), float(right))
    elif kind == "duty":
        _Bridge.notify("set_duty", float(left), float(right))
    elif kind == "steered":
        _Bridge.notify("set_steered_duty", float(left), float(right), float(steer))
    else:
        _Bridge.notify("stop")


def set_mode(name):
    with _lock:
        name = str(name)
        _pending["mode"] = name
        if name != "light_test":
            _pending["rear1"] = False
            _pending["rear2"] = False
            _pending["head"] = False


def set_lamps(rear1, rear2, head):
    """Drive the three lamp pins. The sketch applies this only in light test."""
    with _lock:
        _pending["rear1"] = bool(rear1)
        _pending["rear2"] = bool(rear2)
        _pending["head"] = bool(head)


def set_all_lights(enabled):
    with _lock:
        _pending["all_lights"] = enabled


def all_lights_enabled():
    with _lock:
        return _pending["all_lights"]


def lamp_state():
    with _lock:
        return {
            "rear1": bool(_pending["rear1"]),
            "rear2": bool(_pending["rear2"]),
            "head": bool(_pending["head"]),
        }


def set_speed_control(enabled):
    """Turn the per-wheel encoder speed controller on or off. All driving modes."""
    with _lock:
        _pending["speed_control"] = bool(enabled)


def speed_control_enabled():
    with _lock:
        return bool(_pending["speed_control"])


def set_straight_hold(enabled):
    """Turn encoder-difference straightening on or off. Manual driving only."""
    with _lock:
        _pending["straight_hold"] = bool(enabled)


def straight_hold_enabled():
    with _lock:
        return bool(_pending["straight_hold"])


def set_wheel_speeds(left, right):
    with _lock:
        _pending["kind"] = "speed"
        _pending["left"] = float(left)
        _pending["right"] = float(right)


def set_duty(left_pct, right_pct):
    """Raw PWM duty cycle in percent (-100..100), no speed control. For testing."""
    with _lock:
        _pending["kind"] = "duty"
        _pending["left"] = float(left_pct)
        _pending["right"] = float(right_pct)


def set_steered_duty(left_pct, right_pct, turn_left):
    """Raw duty for the wheels with the steering servo set directly (-1 right .. +1 left)."""
    with _lock:
        _pending["kind"] = "steered"
        _pending["left"] = float(left_pct)
        _pending["right"] = float(right_pct)
        _pending["steer"] = float(turn_left)


def pending_command():
    """What is being sent to the wheels now: (kind, left, right). kind is "duty" (percent),
    "speed" (cm/s) or "stop"."""
    with _lock:
        kind = "duty" if _pending["kind"] == "steered" else _pending["kind"]
        return kind, _pending["left"], _pending["right"]


def stop():
    with _lock:
        _pending["kind"] = "stop"
        _pending["left"] = 0.0
        _pending["right"] = 0.0


def shutdown():
    stop()
    set_mode("idle")
    pump()
    if _controller["mcu"] is not None:
        _controller["mcu"].close()
        _controller["mcu"] = None


def _wait(seconds, stop_event):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if stop_event is not None and stop_event.is_set():
            return False
        time.sleep(0.05)
    return True


def _hold_duty(left_pct, right_pct, seconds, stop_event):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if stop_event is not None and stop_event.is_set():
            return False
        set_duty(left_pct, right_pct)
        time.sleep(0.05)
    return True


def motor_test(stop_event=None):
    """Spin each motor both ways, full power then 60%. Wheels must be off the ground."""
    print("Motor test starts in 3 s. Prop the car up so the wheels are in the air.")
    if not _wait(3.0, stop_event):
        stop()
        return
    steps = (
        ("LEFT  forward  (full)", 100, 0),
        ("LEFT  backward (full)", -100, 0),
        ("RIGHT forward  (full)", 0, 100),
        ("RIGHT backward (full)", 0, -100),
        ("LEFT  forward  (60%)", 60, 0),
        ("LEFT  backward (60%)", -60, 0),
        ("RIGHT forward  (60%)", 0, 60),
        ("RIGHT backward (60%)", 0, -60),
    )
    while stop_event is None or not stop_event.is_set():
        for label, left, right in steps:
            if stop_event is not None and stop_event.is_set():
                break
            start_l = telemetry["left_dist"]
            start_r = telemetry["right_dist"]
            print(f"TEST: {label}")
            if not _hold_duty(left, right, 2.0, stop_event):
                break
            stop()
            moved_l = telemetry["left_dist"] - start_l
            moved_r = telemetry["right_dist"] - start_r
            tick = config.CM_PER_TICK or 1
            print(f"  encoder ticks  left={moved_l / tick:.0f}  right={moved_r / tick:.0f}")
            if not _wait(1.0, stop_event):
                break
        else:
            print("TEST: done, repeating in 3 s")
            if _wait(3.0, stop_event):
                continue
        break
    stop()
