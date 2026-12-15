"""Raspberry Pi wheel, steering and telemetry interface."""

import math
import threading
import time

import config
from ackermann import GyroTrim
from turnrate import TurnRate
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

# Optional BNO085 readings. Rates are rad/s about the sensor's axes.
imu = {"ok": False, "gx": 0.0, "gy": 0.0, "gz": 0.0, "qw": 1.0, "qx": 0.0, "qy": 0.0, "qz": 0.0,
       "t": None, "count": 0,
       "heard": None}            # Last fresh sample and last response from the IMU.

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
    "kind": "stop",          # "stop" | "speed" | "duty" | "raw"
    "speed": 0.0,            # cm/s or duty percent, by kind
    "angle": 0.0,            # front wheel angle, degrees, + = left
    "left": 0.0,             # kind "raw" only: duty percent per wheel
    "right": 0.0,
    "stamp": 0.0,            # when the program last set the command
    "mode": "idle",
    "speed_control": False,  # encoder PI on top of the measured PWM line, web page toggle
    "straight_hold": False,  # gyro steering correction during straight manual driving
    "all_lights": False,
    "rear1": False,
    "rear2": False,
    "head": False,
}
_started = False
_drive = None
_steering = None          # steering.Steering on the Pi (GPIO18 hardware PWM); None until the first command
_servo_failed = False
_angle = 0.0              # the wheel angle now commanded, after the rate limit
_last_steer_t = None
_manual_rate = TurnRate()
_manual_trim = GyroTrim()
COMMAND_STALE_S = 0.25     # the program has not refreshed the command this long: stop and centre

def start():
    """Claim the Pi GPIO and start the optional IMU."""
    global _started, _drive
    if _started:
        return
    import lgpio
    from pi_drive import PiDrive, gpio_chip

    drive = PiDrive(lgpio, gpio_chip(lgpio))
    try:
        if config.IMU_SOURCE == "pi":
            import imu as pi_imu
            pi_imu.start(imu, inertial.sample)
    except BaseException:
        drive.close()
        raise
    _drive = drive
    set_mode(config.MODE)
    _started = True
    print(f"Pi GPIO drive ready. Wheel encoders: {config.WHEEL_ENCODERS_ENABLED}.")


def pump(camera_brightness=None):
    """Refresh motor PWM and publish encoder telemetry from the main loop."""
    if _drive is None:
        return
    with _lock:
        mode = _pending["mode"]
        speed_control = _pending["speed_control"]
    now = time.monotonic()
    try:
        dt = _drive.sample(now)
        telemetry.update(left_speed=_drive.speeds[0], right_speed=_drive.speeds[1],
                         left_dist=_drive.distances[0], right_dist=_drive.distances[1], t=now)
        kind, a, b = _next_command(now, mode)
        _drive.output(*_drive.power(kind, a, b, dt, speed_control))
    except BaseException:
        _drive.output(0, 0)
        raise


def _servo():
    """The steering servo, made on first use. None on a machine without PWM."""
    global _steering, _servo_failed
    if _steering is None and not _servo_failed:
        import steering
        try:
            _steering = steering.Steering(_drive.handle)
        except Exception as error:
            print(f"Steering servo unavailable ({error}); the car will not drive itself.")
            _servo_failed = True
    return _steering


def _next_command(now, mode):
    """Rate-limit steering and return the current motor command."""
    global _angle, _last_steer_t
    import ackermann
    import steering
    with _lock:
        kind, speed, target = _pending["kind"], _pending["speed"], _pending["angle"]
        left, right, stamp = _pending["left"], _pending["right"], _pending["stamp"]
        straight_hold = mode == "web" and _pending["straight_hold"]
    dt = min(0.2, now - _last_steer_t) if _last_steer_t is not None else 0.05
    _last_steer_t = now
    if mode == "idle":
        if _steering is not None:
            _steering.release()
        _angle = 0.0
        return "stop", 0.0, 0.0
    if kind != "stop" and now - stamp > COMMAND_STALE_S:
        kind = "stop"
    if kind == "raw":
        _manual_trim.reset()
        return kind, left, right
    if straight_hold:
        rate = _manual_rate.update(imu, None, kind == "stop" or speed == 0, now, compare=False)
    else:
        rate = None
    if kind == "speed" and target == 0 and straight_hold:
        correction = _manual_trim.update(abs(speed), 0.0, rate, dt)
        target += correction if speed >= 0 else -correction
    else:
        _manual_trim.reset()
    if kind == "stop" or speed == 0.0:
        target = 0.0
        if _steering is None or not _steering.on:     # never start the servo just to say stop
            _angle = 0.0
            return "stop", 0.0, 0.0
    servo = _servo()
    if servo is None:
        return "stop", 0.0, 0.0
    step = steering.STEER_RATE_DEG_PER_S * dt
    _angle += max(-step, min(step, ackermann.clamp_angle(target) - _angle))
    servo.set_us(ackermann.us_for_angle(_angle))
    if kind == "stop" or speed == 0.0:
        return "stop", 0.0, _angle
    return kind, speed, _angle


def set_mode(name):
    with _lock:
        name = str(name)
        _pending["mode"] = name
        if name != "light_test":
            _pending["rear1"] = False
            _pending["rear2"] = False
            _pending["head"] = False


def set_lamps(rear1, rear2, head):
    """Retain the page state for optional lamps."""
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
    """Enable shared PWM correction from average encoder speed in speed mode."""
    with _lock:
        _pending["speed_control"] = bool(enabled) and config.WHEEL_ENCODERS_ENABLED


def speed_control_enabled():
    with _lock:
        return bool(_pending["speed_control"])


def set_straight_hold(enabled):
    """Enable gyro steering correction during straight manual driving."""
    with _lock:
        _pending["straight_hold"] = bool(enabled)


def straight_hold_enabled():
    with _lock:
        return bool(_pending["straight_hold"])


def _command(kind, speed=0.0, angle=0.0, left=0.0, right=0.0):
    speed, angle, left, right = map(float, (speed, angle, left, right))
    if not all(map(math.isfinite, (speed, angle, left, right))):
        kind, speed, angle, left, right = "stop", 0, 0, 0, 0
    with _lock:
        _pending.update(kind=kind, speed=speed, angle=angle, left=left,
                        right=right, stamp=time.monotonic())


def drive(duty_pct, angle_deg):
    """Drive at a duty percent with the front wheels at angle_deg (+ = left)."""
    _command("duty", duty_pct, angle_deg)


def drive_speed(cmps, angle_deg):
    """Drive at a wheel speed in cm/s with the front wheels at angle_deg (+ = left)."""
    _command("speed", cmps, angle_deg)


def _from_wheels(kind, left, right, full):
    """Two wheel values (manual driving, the tests) as one speed and an angle: the faster value
    drives, and the difference steers (right faster than left = turn left)."""
    import ackermann
    if not left and not right:
        _command("stop")
        return
    _command(kind, left if abs(left) >= abs(right) else right, ackermann.angle_for_fraction((right - left) / full))


def set_wheel_speeds(left, right):
    import steering
    _from_wheels("speed", left, right, steering.STEER_FULL_DIFF_CMPS)


def set_duty(left_pct, right_pct):
    import steering
    _from_wheels("duty", left_pct, right_pct, steering.STEER_FULL_DIFF_PCT)


def set_wheels_raw(left_pct, right_pct):
    """Each motor on its own, for the motor tests. The steering is left where it is."""
    _command("raw", left=left_pct, right=right_pct)


def pending_command():
    """What is being sent now: (kind, left, right) for the page. kind is "duty" (percent),
    "speed" (cm/s) or "stop"."""
    with _lock:
        kind = _pending["kind"]
        if kind == "raw":
            return "duty", _pending["left"], _pending["right"]
        value = 0.0 if kind == "stop" else _pending["speed"]
        return kind, value, value


def stop():
    _command("stop")


def shutdown():
    stop()
    set_mode("idle")
    try:
        if _drive is not None:
            _drive.output(0, 0)
    finally:
        try:
            if _steering is not None:
                _steering.release()
        finally:
            _close_drive()


def _close_drive():
    global _drive, _started, _steering, _servo_failed, _last_steer_t, _angle
    try:
        if _drive is not None:
            _drive.close()
    finally:
        _drive = _steering = _last_steer_t = None
        _started = _servo_failed = False
        _angle = 0.0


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
        set_wheels_raw(left_pct, right_pct)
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
