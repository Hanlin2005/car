"""Link to the microcontroller that drives the DRV8833 and reads the encoders.

Two transports, picked by config.LINK:
  "serial": Arduino Uno R3 running sketch_r3/sketch_r3.ino, over USB serial from a
            Raspberry Pi. One text line per direction (protocol at the top of that sketch).
  "bridge": Arduino Uno Q running sketch/sketch.ino, over the App Lab Bridge.
This module keeps the same commands and telemetry the rest of the program
already uses. Commands go out from pump(), which main.py calls on the main
loop, so the web page and the mode threads can request speeds safely.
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
    "kind": "stop",          # "stop" | "speed" | "duty" | "steered"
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
_serial = None
_steering = None          # steering.Steering on the Pi (GPIO18 hardware PWM); None when STEERING_SERVO is off
_differential = None      # steering.Differential: inner rear wheel slower, outer faster, to match the servo angle
_last_steer_t = None

# Serial protocol mode numbers (must match the enum in sketch_r3/sketch_r3.ino).
MODE_CODES = {"idle": 0, "web": 1, "drive": 2, "heading_align": 3, "straight_test": 4,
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


def link_status():
    """For the page: how the microcontroller link is doing."""
    if _serial is None:
        return {"link": config.LINK, "connected": _Bridge is not None, "port": "", "error": ""}
    return {"link": "serial", "connected": _serial.connected(), "port": _serial.port or "",
            "lines": _serial.lines, "bad": _serial.bad, "error": _serial.error}


def start():
    """Open the link to the microcontroller. Call before the main loop."""
    global _started, _Bridge, _serial
    if _started:
        return
    with _lock:
        _pending["mode"] = config.MODE if config.MODE in (
            "web", "drive", "heading_align", "turn_test", "straight_test", "duty_test",
            "motor_test", "lidar_test", "light_test", "sensor_test",
            "motor1_test", "motor2_test",
        ) else "idle"
    if config.LINK == "serial":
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
        return
    try:
        from arduino.app_utils import Bridge
    except ImportError:
        raise SystemExit(
            "config.LINK = \"bridge\" only runs on the Arduino Uno Q inside Arduino App Lab. "
            "Set LINK = \"serial\" for the Raspberry Pi + Uno R3."
        )
    _Bridge = Bridge
    Bridge.provide("telemetry", _on_telemetry)
    Bridge.provide("encoder_timing", _on_timing)
    Bridge.provide("lidar", _on_lidar)
    Bridge.provide("sensors", _on_sensors)
    Bridge.provide("imu", _on_imu)
    Bridge.provide("inertial", inertial.sample)
    _started = True
    print("Uno Q: waiting for the microcontroller (pin numbers are in sketch/pins.h).")


def pump(camera_brightness=None):
    """Forward the latest command to the sketch. Call this from the main loop."""
    if _Bridge is None and _serial is None:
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
    brightness = float(-1 if camera_brightness is None else camera_brightness)
    if _serial is not None:
        kind, left, right = _steer_on_pi(kind, left, right, steer, mode)
        kind_code = {"speed": 1, "duty": 2}.get(kind, 0)
        _serial.send("C,%d,%d,%d,%d,%.1f,%.1f,%d,%d,%d,%d,%.2f,%.2f" % (
            MODE_CODES.get(mode, MODE_OTHER), speed_control, straight_hold, all_lights,
            brightness, config.CAMERA_LIGHT_THRESHOLD, rear1, rear2, head,
            kind_code, left, right))
        return
    _Bridge.notify("set_mode", mode)
    _Bridge.notify("set_speed_control", bool(speed_control))
    _Bridge.notify("set_straight_hold", bool(straight_hold))
    _Bridge.notify("set_all_lights", all_lights)
    _Bridge.notify("set_camera_light", brightness, float(config.CAMERA_LIGHT_THRESHOLD))
    _Bridge.notify("set_lamps", bool(rear1), bool(rear2), bool(head))
    if kind == "speed":
        _Bridge.notify("set_wheel_speeds", float(left), float(right))
    elif kind in ("duty", "steered"):
        _Bridge.notify("set_duty", float(left), float(right))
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


def _steer_on_pi(kind, left, right, steer, mode):
    """Hybrid build: the Uno R3 drives the wheels, the Pi drives the steering servo (steering.py).
    Mirrors what Hanlin's mcu.py did on the all-Pi build:
      - "steered" (the drive loop's own turn-rate PID): the servo takes turn_left as it is, both
        wheels get their duty;
      - "speed"/"duty" with two different wheel values (manual driving, tests): both wheels get
        the faster value, the difference becomes the servo angle (right faster than left = turn left);
      - idle mode, or stop: the servo signal is released so the servo goes slack.
    Returns the (kind, left, right) to send to the Uno."""
    global _steering, _differential, _last_steer_t
    import steering
    if not steering.STEERING_SERVO:
        return ("duty" if kind == "steered" else kind), left, right
    if _steering is None:
        try:
            _steering = steering.Steering(None)
            _differential = steering.Differential()
        except Exception as error:          # no PWM on this machine: drive like the old car
            print(f"Steering servo unavailable ({error}); turning with the wheels instead.")
            steering.STEERING_SERVO = False
            return ("duty" if kind == "steered" else kind), left, right
    now = time.monotonic()
    dt = min(0.2, now - _last_steer_t) if _last_steer_t is not None else 0.0
    _last_steer_t = now
    if mode == "idle" or kind == "stop":
        _steering.release()
        _differential.reset()
        return kind, left, right
    if kind == "steered":
        if left or right:
            _steering.set_turn_left(steer)
        kind = "duty"
    elif kind in ("speed", "duty") and (left or right):
        full = steering.STEER_FULL_DIFF_CMPS if kind == "speed" else steering.STEER_FULL_DIFF_PCT
        if left != right:
            _steering.set_turn_left((right - left) / full)
        else:
            _steering.set_turn_left(0.0)
        # A steered car need not slow its rear wheels to turn: both run at the faster of the two
        # values (Hanlin's all-Pi build used the mean, which made turns slow and a pivot a stop).
        fast = left if abs(left) >= abs(right) else right
        left = right = fast
    else:
        return kind, left, right
    return kind, *_split_for_turn(kind, left, right, dt)


def _split_for_turn(kind, left, right, dt):
    """Electronic differential (steering.py): in a turn the inner rear wheel runs slower and the
    outer faster, as the servo angle says they would roll. Speed commands (cm/s) get the geometric
    split and the Uno's own PI holds each wheel; duty commands get Differential.split, whose PI on
    the encoder-speed difference corrects the geometry's guess."""
    import steering
    if (not steering.DIFFERENTIAL or _steering is None or not _steering.on
            or left * right <= 0):              # stopped, or the wheels disagree in direction
        if _differential is not None:
            _differential.reset()
        return left, right
    if kind == "speed":
        spread = steering.wheel_spread(_steering.us)     # + = right wheel faster (left turn)
        return left * (1.0 - spread), right * (1.0 + spread)
    l_pow, r_pow = _differential.split(left * 2.55, right * 2.55, _steering.us,
                                       telemetry["left_speed"], telemetry["right_speed"], dt)
    return l_pow / 2.55, r_pow / 2.55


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
