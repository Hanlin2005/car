"""The link to the microcontroller: an Arduino Uno R3 running sketch_r3/sketch_r3.ino over
USB serial. The Pi drives the steering servo itself (steering.py).

pump() sends one line about 20 times a second (full format at the top of the sketch):

    D,mode,speedCtl,straightHold,allLights,camBright,camThr,rear1,rear2,head,kind,a,b

kind 0 stop; 1: a = speed cm/s, b = front wheel angle in degrees (+ = left); 2: a = duty percent,
b = wheel angle; 3: a, b = left and right duty percent for the motor tests, steering untouched.
The Arduino splits the rear wheel speeds from the angle and stops the motors after 250 ms without
a valid line. The servo is on the Pi, so the Pi centres it when the program stops refreshing.
"""

import glob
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
    "kind": "stop",          # "stop" | "speed" | "duty" | "raw"
    "speed": 0.0,            # cm/s or duty percent, by kind
    "angle": 0.0,            # front wheel angle, degrees, + = left
    "left": 0.0,             # kind "raw" only: duty percent per wheel
    "right": 0.0,
    "stamp": 0.0,            # when the program last set the command
    "mode": "idle",
    "speed_control": False,  # encoder PI on top of the measured PWM line, web page toggle
    "straight_hold": False,  # encoder-difference straightening, web page toggle
    "all_lights": False,
    "rear1": False,
    "rear2": False,
    "head": False,
}
_started = False
_serial = None
_steering = None          # steering.Steering on the Pi (GPIO18 hardware PWM); None until the first command
_servo_failed = False
_angle = 0.0              # the wheel angle now commanded, after the rate limit
_last_steer_t = None
COMMAND_STALE_S = 1.0     # the program has not refreshed the command this long: stop and centre

# Serial protocol mode numbers (must match the enum in sketch_r3/sketch_r3.ino).
MODE_CODES = {"idle": 0, "web": 1, "drive": 2, "straight_test": 4,
              "light_test": 5}
MODE_OTHER = 6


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


def _find_serial_port():
    port = getattr(config, "SERIAL_PORT", None)
    if port:
        return port
    for pattern in ("/dev/ttyACM*", "/dev/ttyUSB*", "/dev/cu.usbmodem*", "/dev/cu.usbserial*"):
        found = sorted(glob.glob(pattern))
        if found:
            return found[0]
    return None


class _SerialLink:
    """USB serial to the Uno R3. A reader thread parses the telemetry lines; send()
    writes one command line. Reconnects on its own if the cable or the board drops."""

    def __init__(self, baud):
        self.baud = baud
        self.port = None
        self._ser = None
        self._lock = threading.Lock()
        self._handlers = {
            "T": (_on_telemetry, 6),
            "S": (_on_sensors, 3),
            "E": (_on_timing, 4),
            "I": (_on_imu, 9),
            "N": (inertial.sample, 8),
        }
        self.lines = 0
        self.bad = 0
        self.error = ""
        threading.Thread(target=self._reader, name="serial", daemon=True).start()

    def _open(self):
        import serial
        port = _find_serial_port()
        if port is None:
            raise OSError("no /dev/ttyACM* or /dev/ttyUSB*: is the Uno plugged into the Pi?")
        ser = serial.Serial(port, self.baud, timeout=1.0)
        # Opening the port resets an Uno R3 (DTR). Give the bootloader a moment.
        time.sleep(2.0)
        ser.reset_input_buffer()
        self.port = port
        return ser

    def _reader(self):
        while True:
            try:
                ser = self._open()
            except Exception as exc:          # pyserial or OS error, both mean "not yet"
                msg = f"Uno R3 serial: {exc}"
                if msg != self.error:
                    print(msg)
                    self.error = msg
                time.sleep(1.0)
                continue
            with self._lock:
                self._ser = ser
            print(f"Uno R3 on {self.port} at {self.baud} baud.")
            self.error = ""
            try:
                while True:
                    raw = ser.readline()
                    if not raw:
                        continue
                    self._dispatch(raw)
            except Exception as exc:
                self.error = f"Uno R3 serial lost: {exc}"
                print(self.error)
            with self._lock:
                self._ser = None
            try:
                ser.close()
            except Exception:
                pass
            imu["ok"] = False
            time.sleep(1.0)

    def _dispatch(self, raw):
        try:
            line = raw.decode("ascii", "replace").strip()
        except Exception:
            self.bad += 1
            return
        if not line:
            return
        if line[0] in "IN" and config.IMU_SOURCE != "mcu":
            return                                # the Pi reads the IMU itself (python/imu.py)
        if line[0] == "#":
            print(f"Uno R3: {line[1:].strip()}")
            return
        parts = line.split(",")
        entry = self._handlers.get(parts[0])
        if entry is None or len(parts) != entry[1] + 1:
            self.bad += 1
            return
        try:
            values = [float(v) for v in parts[1:]]
        except ValueError:
            self.bad += 1
            return
        self.lines += 1
        entry[0](*values)

    def send(self, line):
        with self._lock:
            ser = self._ser
        if ser is None:
            return
        try:
            ser.write((line + "\n").encode("ascii"))
        except Exception as exc:
            self.error = f"Uno R3 serial write failed: {exc}"

    def connected(self):
        with self._lock:
            return self._ser is not None


def start():
    """Open the link to the microcontroller. Call before the main loop."""
    global _started, _serial
    if _started:
        return
    with _lock:
        _pending["mode"] = config.MODE if config.MODE in (
            "web", "drive", "straight_test", "duty_test",
            "motor_test", "lidar_test", "light_test", "sensor_test",
            "motor1_test", "motor2_test",
        ) else "idle"
    try:
        import serial  # noqa: F401  (pyserial)
    except ImportError:
        raise SystemExit("pyserial is missing: sudo apt install python3-serial")
    _serial = _SerialLink(config.SERIAL_BAUD)
    if config.IMU_SOURCE == "pi":
        import imu as pi_imu
        pi_imu.start(imu, inertial.sample)
    _started = True
    print("Uno R3: waiting for the microcontroller on USB serial (pin numbers are in sketch_r3/pins.h).")


def pump(camera_brightness=None):
    """Forward the latest command to the sketch. Call this from the main loop."""
    if _serial is None:
        return
    with _lock:
        mode = _pending["mode"]
        speed_control = _pending["speed_control"]
        straight_hold = _pending["straight_hold"]
        all_lights = _pending["all_lights"]
        rear1 = _pending["rear1"]
        rear2 = _pending["rear2"]
        head = _pending["head"]
    brightness = float(-1 if camera_brightness is None else camera_brightness)
    kind, a, b = _next_command(time.monotonic(), mode)
    kind_code = {"speed": 1, "duty": 2, "raw": 3}.get(kind, 0)
    _serial.send("D,%d,%d,%d,%d,%.1f,%.1f,%d,%d,%d,%d,%.2f,%.2f" % (
        MODE_CODES.get(mode, MODE_OTHER), speed_control, straight_hold, all_lights,
        brightness, config.CAMERA_LIGHT_THRESHOLD, rear1, rear2, head,
        kind_code, a, b))


def _servo():
    """The steering servo, made on first use. None on a machine without PWM."""
    global _steering, _servo_failed
    if _steering is None and not _servo_failed:
        import steering
        try:
            _steering = steering.Steering(None)
        except Exception as error:
            print(f"Steering servo unavailable ({error}); the car will not drive itself.")
            _servo_failed = True
    return _steering


def _next_command(now, mode):
    """Move the servo toward the commanded angle (rate limited) and return (kind, a, b) for the
    Arduino. Idle releases the servo; a stop or a stale command stops the wheels and centres."""
    global _angle, _last_steer_t
    import ackermann
    import steering
    with _lock:
        kind, speed, target = _pending["kind"], _pending["speed"], _pending["angle"]
        left, right, stamp = _pending["left"], _pending["right"], _pending["stamp"]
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
        return kind, left, right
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


def _command(kind, speed=0.0, angle=0.0, left=0.0, right=0.0):
    with _lock:
        _pending.update(kind=kind, speed=float(speed), angle=float(angle), left=float(left),
                        right=float(right), stamp=time.monotonic())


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
    pump()
    if _steering is not None:
        _steering.release()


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
