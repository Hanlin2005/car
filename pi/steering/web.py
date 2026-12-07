"""The page and its requests. Nothing here talks to the microcontroller directly:
requests are queued, and main.py sends them from the App thread.
"""

import json
import queue
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import config
import imu

PAGE = Path(__file__).with_name("page.html")
HOLD_TIMEOUT_S = 0.4         # the page repeats "held" every 100 ms; silent this long = released
SERVO_MIN_US, SERVO_MAX_US = 500, 2500       # as in sketch/sketch.ino

servo_commands = queue.Queue()        # (bridge method, args), only ever filled by a user's request
mcu = {"t": None, "servo_enabled": False, "servo_us": 0, "servo_target_us": 0, "drive": 0,
       "left": 0, "right": 0, "differential": False}
camera_state = {"ok": False, "jpeg": None, "seq": 0, "t": 0.0}
frame_ready = threading.Condition()

_lock = threading.Lock()
_drive = {"duty": 0, "t": 0.0, "differential": False}
_last_seq = {}               # (page id, channel) -> newest request seen


def drive_duty():
    """What the motor should be doing now: 0 unless a page is holding the button."""
    with _lock:
        return _drive["duty"] if time.monotonic() - _drive["t"] < HOLD_TIMEOUT_S else 0


def _newer(body, channel):
    """Requests can overtake each other; a late "held" must not undo a release."""
    key, seq = (str(body["page"]), channel), int(body["seq"])
    if seq <= _last_seq.get(key, -1):
        return False
    _last_seq[key] = seq
    return True


def handle_drive(body):
    duty = max(-100, min(100, int(body["duty"])))
    with _lock:
        if _newer(body, "drive"):
            _drive.update(duty=duty, t=time.monotonic())


def differential_on():
    with _lock:
        return _drive["differential"]


def handle_differential(body):
    with _lock:
        if _newer(body, "differential"):
            _drive["differential"] = bool(body["on"])


def handle_servo(body):
    action = body["action"]
    if action not in ("enable", "move", "release"):
        raise ValueError("unknown servo action")
    args = ()
    if action != "release":
        us = int(body["us"])
        if not SERVO_MIN_US <= us <= SERVO_MAX_US:
            raise ValueError("pulse width out of range")
        args = (us,)
    with _lock:
        if _newer(body, "servo"):
            servo_commands.put(("servo_" + action, args))


def status():
    now = time.monotonic()
    state = dict(mcu)
    seen = state.pop("t")
    state["mcu_ok"] = seen is not None and now - seen < 1.0
    state["camera_ok"] = camera_state["ok"] and now - camera_state["t"] < 2.0
    state["imu"] = dict(imu.state)
    return state


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def reply(self, code, data, kind="application/json"):
        if not isinstance(data, bytes):
            data = json.dumps(data).encode()
        self.send_response(code)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        path = self.path.split("?")[0]
        if path == "/":
            self.reply(200, PAGE.read_bytes(), "text/html; charset=utf-8")
        elif path == "/status":
            self.reply(200, status())
        elif path == "/stream.mjpg":
            self.stream()
        else:
            self.reply(404, {"error": "not found"})

    def stream(self):
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        sent = 0
        try:
            while True:
                with frame_ready:
                    frame_ready.wait_for(lambda: camera_state["seq"] != sent, timeout=2.0)
                    sent, jpeg = camera_state["seq"], camera_state["jpeg"]
                if jpeg is not None:
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                     + str(len(jpeg)).encode() + b"\r\n\r\n" + jpeg + b"\r\n")
        except OSError:
            pass                              # the page went away

    def do_POST(self):
        # Only the page itself may command the car: other sites cannot send JSON here.
        if self.headers.get("Content-Type", "").split(";")[0] != "application/json":
            return self.reply(415, {"error": "send JSON"})
        try:
            body = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0))))
            if self.path == "/drive":
                handle_drive(body)
            elif self.path == "/differential":
                handle_differential(body)
            elif self.path == "/servo":
                handle_servo(body)
            else:
                return self.reply(404, {"error": "not found"})
        except (KeyError, TypeError, ValueError) as exc:
            return self.reply(400, {"error": str(exc)})
        self.reply(200, {})


def serve():
    server = ThreadingHTTPServer(("0.0.0.0", config.WEB_PORT), Handler)
    server.daemon_threads = True
    server.serve_forever()
