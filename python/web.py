"""The car's web page. Open http://10.194.91.71:8080 on your computer.

Start and Stop the lane following, change the PID numbers while it runs, drive by hand with the
arrows. The video is the camera with the lane detection and the PID's numbers drawn on it.
"""

import json
import socket
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse

import config
import drive
import hardware
import vision

_PAGE = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Car</title>
<style>
  body { margin: 0; background: #14160f; color: #ece7da; font: 16px/1.4 "Segoe UI", sans-serif; }
  main { max-width: 1500px; margin: 0 auto; padding: 16px; }
  .layout { display: grid; grid-template-columns: minmax(0, 1fr) 340px; gap: 16px; align-items: start; }
  .side { position: sticky; top: 8px; max-height: calc(100vh - 16px); overflow-y: auto; }
  .side h2 { margin-top: 0; }
  .side table.live { width: 100%; font-size: 14px; }
  .side table.live td:last-child { text-align: right; padding-right: 0; }
  .side .row { gap: 8px; margin: 8px 0; }
  .side .note { margin: 6px 0; }
  details { border: 1px solid #3d4130; border-radius: 8px; margin: 8px 0; padding: 0 10px; background: #1a1d14; }
  details[open] { padding-bottom: 6px; }
  summary { cursor: pointer; padding: 8px 0; font-weight: 600; color: #c8c2b2; }
  @media (max-width: 1000px) { .layout { grid-template-columns: 1fr; } .side { position: static; max-height: none; } }
  h1 { font-size: 20px; font-weight: 600; margin: 0 0 12px; }
  h2 { font-size: 15px; font-weight: 600; margin: 18px 0 8px; color: #c8c2b2; }
  .views { display: grid; grid-template-columns: 21fr 10fr; gap: 12px; align-items: start; }
  .views img { display: block; width: 100%; height: auto; background: #000; image-rendering: pixelated; }
  @media (max-width: 760px) { .views { grid-template-columns: 1fr; } }
  button { font: inherit; padding: 10px 18px; border-radius: 8px; border: 2px solid #e0b03a;
           background: #26291e; color: #ece7da; }
  button.go { background: #2f5d2a; border-color: #6fcf63; }
  button.stop { background: #6a2a22; border-color: #ff7a66; }
  .row { display: flex; gap: 10px; align-items: center; flex-wrap: wrap; margin: 10px 0; }
  #msg { font-weight: 600; }
  table { border-collapse: collapse; }
  td { padding: 2px 14px 2px 0; font-variant-numeric: tabular-nums; }
  td:nth-child(odd) { color: #c8c2b2; }
  label { display: inline-flex; flex-direction: column; font-size: 13px; color: #c8c2b2; gap: 2px; }
  input[type=number] { width: 84px; font: inherit; padding: 5px; background: #1d2016; color: #ece7da;
                       border: 1px solid #5a5e49; border-radius: 6px; }
  .pad { display: grid; grid-template-columns: repeat(3, 64px); gap: 6px; }
  .pad button { padding: 14px 0; touch-action: none; }
  .note { font-size: 13px; color: #a8a292; }
  .view { position: relative; background: #000; }
  .lanebtn { position: absolute; top: 50%; transform: translateY(-50%); height: 96px; width: 58px;
             padding: 0; display: flex; flex-direction: column; align-items: center; justify-content: center;
             gap: 4px; font-size: 22px; line-height: 1; background: rgba(38, 41, 30, 0.82);
             border: 2px solid #e0b03a; color: #ece7da; border-radius: 10px; }
  .lanebtn span { font-size: 12px; font-weight: 600; }
  .lanebtn.left { left: 6px; }
  .lanebtn.right { right: 6px; }
  .lanebtn:disabled { opacity: 0.35; border-color: #777; }
  .lanebtn.busy { border-color: #5bd1ff; }
  .hidden { display: none !important; }
  .lanebar { display: flex; align-items: center; gap: 10px; margin: 10px 0 0; }
  .lanebar .title { color: #c8c2b2; font-size: 15px; font-weight: 600; }
  .lanes3 { display: flex; flex: 1; max-width: 320px; height: 34px;
            border-radius: 6px; overflow: hidden; background: #26291e; }
  .lanes3 .tape { width: 5px; flex: none; }
  .lanes3 .tape.yellow { background: #fff500; }
  .lanes3 .tape.pink { background: #ff46b4; }
  .lanes3 .cell { flex: 1; display: flex; align-items: center; justify-content: center;
                  font-size: 13px; color: #9a947f; }
  .lanes3 .cell.here { background: #3d5a1e; color: #ece7da; font-weight: 600; }
  .lanes3 .cell.here.unsure { background: #4d4a1e; }
  .lanes3 .cell.dest { box-shadow: inset 0 0 0 2px #5bd1ff; }
  #lane-text { color: #c8c2b2; font-size: 14px; min-width: 7em; }
  input[type=range] { vertical-align: middle; }
</style>
</head>
<body>
<main>
  <h1>Car</h1>
  <div class="layout">
  <div class="left">
    <div class="views">
      <div class="view">
        <img id="video" alt="camera">
        <button type="button" id="merge-left" class="lanebtn left hidden" disabled title="Merge left">&#9664;<span>Left</span></button>
        <button type="button" id="merge-right" class="lanebtn right hidden" disabled title="Merge right"><span>Right</span>&#9654;</button>
      </div>
      <img id="top" alt="top-down">
    </div>
    <div class="lanebar">
      <span class="title">Lane</span>
      <div class="lanes3" id="lane-diagram" aria-label="Which lane the camera sees">
        <span class="tape yellow"></span><span class="cell" data-lane="0">1</span>
        <span class="tape pink"></span><span class="cell" data-lane="1">2</span>
        <span class="tape pink"></span><span class="cell" data-lane="2">3</span>
        <span class="tape yellow"></span>
      </div>
      <span id="lane-text">No lane</span>
    </div>
    <div id="steer" style="font-size:30px;font-weight:700;margin:12px 0 0;min-height:42px">&nbsp;</div>
    <div class="row">
      <button class="go" id="start">Start</button>
      <button class="stop" id="stop">Stop</button>
      <span id="msg">...</span>
    </div>
  </div>

  <aside class="side">
    <h2>Sensor data</h2>
    <table class="live">
      <tr><td>error (lane widths)</td><td id="v-error">-</td></tr>
      <tr><td>error measured</td><td id="v-src">-</td></tr>
      <tr><td>lane</td><td id="v-lane">-</td></tr>
      <tr><td>aiming for lane</td><td id="v-aim">-</td></tr>
      <tr><td>P part</td><td id="v-p">-</td></tr>
      <tr><td>I part</td><td id="v-i">-</td></tr>
      <tr><td>D part</td><td id="v-d">-</td></tr>
      <tr><td>correction</td><td id="v-corr">-</td></tr>
      <tr><td>left PWM %</td><td id="v-left">-</td></tr>
      <tr><td>right PWM %</td><td id="v-right">-</td></tr>
      <tr><td>front (cm)</td><td id="v-front">-</td></tr>
      <tr><td>light (lux)</td><td id="v-lux">-</td></tr>
    </table>

    <details>
      <summary>PID</summary>
      <div class="row">
        <label>Kp<input id="kp" type="number" step="0.1"></label>
        <label>Ki<input id="ki" type="number" step="0.1"></label>
        <label>Kd<input id="kd" type="number" step="0.5"></label>
        <label>Turn PWM %<input id="turn" type="number" step="1"></label>
        <button id="apply">Apply</button>
      </div>
      <p class="note">Applies right away; goes back to config.py when the app restarts.
        error = where the car's front is against the centre of its lane, in lane widths (+ = too far right).
        correction = Kp&middot;error + Ki&middot;&int;error + Kd&middot;d(error)/dt. Only its sign is used:
        positive = turn left (right wheel at Turn PWM, left wheel 0), negative = turn right (left wheel at Turn PWM, right wheel 0).</p>
    </details>

    <details>
      <summary>Lane change (S-curve)</summary>
      <div class="row">
        <label style="flex-direction:row;align-items:center;gap:8px">Merge
          <input id="merge" type="range" min="0.5" max="3.0" step="0.1" value="1.0">
          <span id="merge-label">1.0&times;</span>
        </label>
      </div>
      <p class="note">While following, press Left or Right on the video. The PID's target moves along an S-shaped curve
        (white line on both views) from where the car is to the centre of the next lane. The curve is in time, not
        distance: it takes <span id="merge-s">%RAMP%</span> s at the current setting (MERGE_RAMP_S &divide; slider). The slider
        makes it quicker or gentler. A greyed button means there is no lane there, the position
        on the floor is not confirmed, or a change is already under way. Use it on an empty course.</p>
    </details>

    <details>
      <summary>Manual driving (hold)</summary>
      <div class="pad">
        <span></span><button data-l="1" data-r="1">&uarr;</button><span></span>
        <button data-l="-1" data-r="1">&larr;</button><button data-l="-1" data-r="-1">&darr;</button><button data-l="1" data-r="-1">&rarr;</button>
      </div>
    </details>

    <details>
      <summary>Exact PWM (hold space)</summary>
      <div class="row">
        <label style="flex-direction:row;align-items:center;gap:8px"><input id="pwm-enable" type="checkbox"> Space runs the motors at these values</label>
      </div>
      <div class="row">
        <label>Left PWM %<input id="pwm-left" type="number" min="-100" max="100" step="1" value="50"></label>
        <label>Right PWM %<input id="pwm-right" type="number" min="-100" max="100" step="1" value="50"></label>
        <button id="pwm-hold" style="touch-action:none">Hold to run</button>
        <span id="pwm-state" class="note">off</span>
      </div>
      <p class="note">While space (or the button) is held, the two wheels get exactly these PWM percentages, read again
        every 0.1 s so you can change them while running. Let go and both stop. Negative runs a wheel backwards.
        Not while the lane following is running: press Stop first.</p>
    </details>

    <details>
      <summary>Lights and colour</summary>
      <div class="row">
        <label style="flex-direction:row;align-items:center;gap:8px"><input id="lights" type="checkbox"> Force all lights on</label>
      </div>
      <div class="row">
        <label style="flex-direction:row;align-items:center;gap:8px"><input id="hue-enabled" type="checkbox" disabled> Shift hue</label>
        <input id="hue-offset" type="range" min="-90" max="90" step="1" value="0" disabled>
        <span id="hue-value">0&deg;</span>
      </div>
      <p class="note" id="hue-status">If the tape colours look wrong under the lights, shift the hue until the lines are found.</p>
    </details>
  </aside>
  </div>
</main>
<script>
const $ = id => document.getElementById(id);
const post = async (url, body) => {
  const r = await fetch(url, {method: "POST", headers: {"Content-Type": "application/json"}, body: JSON.stringify(body || {})});
  if (!r.ok) throw new Error((await r.json().catch(() => ({}))).error || r.status);
  return r.json();
};
$("video").src = "/stream.mjpg";
$("top").src = "/birdseye.mjpg";
const laneCells = Array.from(document.querySelectorAll("#lane-diagram .cell"));
$("start").onclick = () => post("/start");
$("stop").onclick = () => post("/stop");
for (const direction of ["left", "right"]) {
  $("merge-" + direction).onclick = async () => {
    if ($("merge-" + direction).disabled) return;
    try { await post("/merge", {direction}); }
    catch (e) { $("msg").textContent = e.message; }
  };
}
let mergeDragging = false;
const showMerge = () => { $("merge-label").innerHTML = Number($("merge").value).toFixed(1) + "&times;";
  $("merge-s").textContent = (%RAMP% / Number($("merge").value)).toFixed(1); };
const postMerge = () => { showMerge(); post("/merge-sharpness", {value: Number($("merge").value)}).catch(() => {}); };
$("merge").addEventListener("pointerdown", () => { mergeDragging = true; });
$("merge").addEventListener("pointerup", () => { mergeDragging = false; });
$("merge").addEventListener("pointercancel", () => { mergeDragging = false; });
$("merge").addEventListener("input", postMerge);
$("merge").addEventListener("change", () => { mergeDragging = false; postMerge(); });
$("apply").onclick = async () => {
  try {
    await post("/pid", {kp: +$("kp").value, ki: +$("ki").value, kd: +$("kd").value, turn: +$("turn").value});
  } catch (e) { $("msg").textContent = "Not applied: " + e.message; }
};
$("lights").onchange = () => post("/all-lights", {enabled: $("lights").checked});

// manual driving: while a button is held, send its PWM every 150 ms
let hold = null;
const MANUAL = %MANUAL%;
function sendHold() { if (hold) post("/drive", {left: hold.l * MANUAL, right: hold.r * MANUAL}).catch(() => {}); }
document.querySelectorAll(".pad button").forEach(b => {
  b.addEventListener("pointerdown", e => { b.setPointerCapture(e.pointerId); hold = {l: +b.dataset.l, r: +b.dataset.r}; sendHold(); });
  const up = () => { if (hold) { hold = null; post("/drive", {left: 0, right: 0}).catch(() => {}); } };
  b.addEventListener("pointerup", up); b.addEventListener("pointercancel", up);
});
setInterval(sendHold, 150);

// exact PWM: while space (or the button) is held, send the two numbers in the boxes
let exactHeld = false;
const exactValues = () => {
  const clamp = v => Math.max(-100, Math.min(100, Number(v) || 0));
  return {left: clamp($("pwm-left").value), right: clamp($("pwm-right").value)};
};
async function sendExact() {
  if (!exactHeld) return;
  const v = exactValues();
  try { await post("/drive", v); if (exactHeld) $("pwm-state").textContent = `running  L ${v.left}%  R ${v.right}%`; }
  catch (e) { $("pwm-state").textContent = "not sent: " + e.message; }
}
function exactStart() {
  if (exactHeld) return;
  exactHeld = true; sendExact();
}
function exactStop() {
  if (!exactHeld) return;
  exactHeld = false;
  $("pwm-state").textContent = $("pwm-enable").checked ? "stopped (hold space)" : "off";
  post("/drive", {left: 0, right: 0}).catch(() => {});
}
document.addEventListener("keydown", e => {
  if (e.code !== "Space" || !$("pwm-enable").checked) return;
  e.preventDefault();
  if (!e.repeat) exactStart();
});
document.addEventListener("keyup", e => { if (e.code === "Space") { e.preventDefault(); exactStop(); } });
window.addEventListener("blur", exactStop);                       // clicked away: stop
document.addEventListener("visibilitychange", () => { if (document.hidden) exactStop(); });
$("pwm-enable").onchange = () => { exactStop(); $("pwm-state").textContent = $("pwm-enable").checked ? "ready: hold space" : "off"; };
$("pwm-hold").addEventListener("pointerdown", e => { $("pwm-hold").setPointerCapture(e.pointerId); exactStart(); });
$("pwm-hold").addEventListener("pointerup", exactStop);
$("pwm-hold").addEventListener("pointercancel", exactStop);
setInterval(sendExact, 100);

// hue shift
const showHue = s => { $("hue-enabled").checked = s.enabled; $("hue-offset").value = s.offset;
  $("hue-enabled").disabled = false; $("hue-offset").disabled = !s.enabled; $("hue-value").textContent = (2 * s.offset) + "°"; };
async function saveHue() {
  try { showHue(await post("/hue-calibration", {enabled: $("hue-enabled").checked, offset: +$("hue-offset").value}));
        $("hue-status").textContent = "Saved on the car."; }
  catch (e) { $("hue-status").textContent = "Could not save: " + e.message; }
}
$("hue-enabled").onchange = saveHue; $("hue-offset").onchange = saveHue;
$("hue-offset").oninput = () => { $("hue-value").textContent = (2 * +$("hue-offset").value) + "°"; };

let filled = false;
const f = (x, n) => (x === null || x === undefined) ? "-" : Number(x).toFixed(n);
async function poll() {
  try {
    const s = await (await fetch("/status")).json();
    $("msg").textContent = s.message + (s.countdown > 0 ? " " + s.countdown.toFixed(1) + " s" : "");
    const following = s.mode === "following";
    if (s.merge_lane !== null) $("msg").textContent = "Merging into lane " + (s.merge_lane + 1) + ".";
    for (const d of ["left", "right"]) {
      $("merge-" + d).classList.toggle("hidden", !following);
      $("merge-" + d).disabled = !s["merge_" + d];
      $("merge-" + d).classList.toggle("busy", s.merge_lane !== null && s.merge_dir === d);
    }
    laneCells.forEach(cell => {
      const n = Number(cell.dataset.lane);
      cell.classList.toggle("here", !!s.lane && n === s.lane.index);
      cell.classList.toggle("unsure", !!s.lane && n === s.lane.index && !s.lane.confirmed);
      cell.classList.toggle("dest", s.merge_lane === n);
    });
    if (!s.lane) $("lane-text").textContent = "No lane";
    else {
      const frac = typeof s.lane.pos === "number" ? Math.min(1, Math.max(0, s.lane.pos - s.lane.index)) : null;
      $("lane-text").textContent = ["Left", "Middle", "Right"][s.lane.index] + (s.lane.confirmed ? "" : " (unsure)")
        + (frac === null ? "" : " \u00b7 " + Math.round(frac * 100) + "% across");
    }
    const c = s.correction, big = Math.abs(c) >= 0.5, mag = Math.min(1, Math.abs(c) / %MAXCORR%);
    $("steer").textContent = !s.lane ? "no lane" : !big ? "\u2191 STRAIGHT" : c > 0 ? "\u25c0 STEER LEFT" : "STEER RIGHT \u25b6";
    $("steer").style.color = !big ? "#6fcf63" : `rgb(${Math.round(80 + 175 * mag)}, ${Math.round(200 - 130 * mag)}, 60)`;
    $("steer").style.textAlign = !big ? "center" : c > 0 ? "left" : "right";
    $("v-error").textContent = f(s.error, 3); $("v-p").textContent = f(s.p, 1); $("v-i").textContent = f(s.i, 1);
    $("v-d").textContent = f(s.d, 1); $("v-corr").textContent = f(s.correction, 1);
    $("v-left").textContent = f(s.left, 0); $("v-right").textContent = f(s.right, 0);
    $("v-front").textContent = s.front_cm === null ? "-" : f(s.front_cm, 0) + (s.estop ? " STOP" : "");
    $("v-lux").textContent = f(s.lux, 0);
    $("v-aim").textContent = s.aim_lane === null || s.aim_lane === undefined ? "-" : s.aim_lane;
    $("v-src").textContent = s.source === "floor" ? "at the car" : (s.source || "-");
    $("v-lane").textContent = s.lane ? ("lane " + s.lane.index + (s.lane.confirmed ? "" : "?")) : "none";
    if (!filled) {
      filled = true;
      $("kp").value = s.pid.kp; $("ki").value = s.pid.ki; $("kd").value = s.pid.kd; $("turn").value = s.pid.turn;
      $("lights").checked = s.all_lights; if (s.hue) showHue(s.hue);
    }
    if (!mergeDragging && Math.abs(s.merge_sharpness - Number($("merge").value)) > 0.001) {
      $("merge").value = s.merge_sharpness; showMerge();
    }
  } catch (e) { $("msg").textContent = "No connection to the car."; }
}
setInterval(poll, 250); poll();
</script>
</body>
</html>
"""


def _page():
    return (_PAGE.replace("%MANUAL%", str(float(config.MANUAL_PWM)))
            .replace("%RAMP%", str(float(config.MERGE_RAMP_S)))
            .replace("%MAXCORR%", str(float(config.MAX_CORRECTION))))


def _status():
    _frame_id, frame_time, lane, _jpeg = vision.latest()
    fresh = lane is not None and time.monotonic() - frame_time < 1.0
    front = hardware.telemetry["front_cm"]
    state = drive.snapshot()
    state.update({
        "lane": ({"index": lane.lane_index, "confirmed": bool(lane.lane_confirmed), "pos": lane.lane_pos}
                 if fresh else None),
        "merge_sharpness": config.MERGE_SHARPNESS,
        "front_cm": None if front == float("inf") or front >= 1000 else front,
        "estop": hardware.telemetry["estop"],
        "lux": hardware.sensors["lux"] if hardware.sensors["lux"] >= 0 else None,
        "all_lights": hardware.all_lights_enabled(),
        "hue": vision.hue_calibration(),
        "pid": {"kp": config.KP, "ki": config.KI, "kd": config.KD, "turn": config.TURN_PWM},
        "camera_ok": vision.camera_ok(),
    })
    return state


class _Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        if self.path.split("?", 1)[0] in ("/status", "/stream.mjpg", "/birdseye.mjpg", "/drive"):
            return
        super().log_message(fmt, *args)

    def _send(self, code, body, content_type):
        data = body if isinstance(body, bytes) else body.encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def _json(self, code, obj):
        self._send(code, json.dumps(obj), "application/json")

    def do_GET(self):
        path = urlparse(self.path).path
        try:
            if path == "/":
                self._send(200, _page(), "text/html; charset=utf-8")
            elif path == "/status":
                drive.heartbeat()
                self._json(200, _status())
            elif path == "/stream.mjpg":
                self._stream(vision.latest_stream)
            elif path == "/birdseye.mjpg":
                self._stream(vision.latest_birdseye)
            elif path == "/raw.jpg":
                # The camera frame with nothing drawn on it, for colour tuning.
                _fid, frame = vision.latest_frame()
                if frame is None:
                    self._json(503, {"error": "No camera frame yet."})
                    return
                import cv2
                ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), 95])
                self._send(200, buf.tobytes(), "image/jpeg")
            else:
                self._send(404, "Not found\n", "text/plain; charset=utf-8")
        except (BrokenPipeError, ConnectionResetError):
            pass

    def _body(self):
        length = int(self.headers.get("Content-Length", "0"))
        if length < 0 or length > 400:
            raise ValueError("body too large")
        payload = json.loads(self.rfile.read(length) or b"{}")
        if not isinstance(payload, dict):
            raise ValueError("expected an object")
        return payload

    def do_POST(self):
        path = self.path.split("?", 1)[0]
        try:
            body = self._body()
            if path == "/start":
                drive.start()
            elif path == "/stop":
                drive.stop()
            elif path == "/merge":
                direction = body.get("direction")
                if direction not in ("left", "right"):
                    raise ValueError("direction must be left or right")
                if not drive.request_merge(direction):
                    self._json(409, {"error": "That lane change is currently unavailable."})
                    return
            elif path == "/merge-sharpness":
                value = float(body["value"])
                if not 0.5 <= value <= 3.0:
                    raise ValueError("merge sharpness must be 0.5 to 3.0")
                config.MERGE_SHARPNESS = value
            elif path == "/drive":
                left = max(-100.0, min(100.0, float(body.get("left", 0))))
                right = max(-100.0, min(100.0, float(body.get("right", 0))))
                if not drive.manual(left, right):
                    self._json(409, {"error": "Following the lane: press Stop first."})
                    return
            elif path == "/pid":
                values = {k: float(body[k]) for k in ("kp", "ki", "kd", "turn")}
                if not (0 <= values["kp"] <= 1000 and 0 <= values["ki"] <= 1000 and 0 <= values["kd"] <= 1000
                        and 0 <= values["turn"] <= 100):
                    raise ValueError("numbers out of range")
                config.KP, config.KI, config.KD, config.TURN_PWM = (
                    values["kp"], values["ki"], values["kd"], values["turn"])
            elif path == "/all-lights":
                hardware.set_all_lights(bool(body.get("enabled")))
            elif path == "/hue-calibration":
                self._json(200, vision.set_hue_calibration(body.get("enabled"), body.get("offset")))
                return
            else:
                self._send(404, "Not found\n", "text/plain; charset=utf-8")
                return
            self._json(200, {"ok": True})
        except (KeyError, TypeError, ValueError) as exc:
            self._json(400, {"error": str(exc)})
        except (BrokenPipeError, ConnectionResetError):
            pass

    def _stream(self, latest_jpeg):
        self.send_response(200)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.end_headers()
        last = None
        while True:
            jpeg = latest_jpeg()
            if jpeg is not None and jpeg is not last:
                last = jpeg
                self.wfile.write(
                    b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                    + str(len(jpeg)).encode() + b"\r\n\r\n" + jpeg + b"\r\n")
                self.wfile.flush()
            else:
                time.sleep(0.03)


def _urls(port):
    found = [f"http://{config.CAR_IP}:{port}", f"http://car.local:{port}"]
    try:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.connect(("8.8.8.8", 80))
        ip = sock.getsockname()[0]
        sock.close()
        if ip and not ip.startswith("127.") and ip != config.CAR_IP:
            print(f"Note: the Uno Q is on {ip} now, not CAR_IP {config.CAR_IP}.", flush=True)
            found.append(f"http://{ip}:{port}")
    except OSError:
        pass
    return found


def serve(port=None):
    """Serve the page until Ctrl+C. The wheels are stopped on the way out."""
    port = config.WEB_PORT if port is None else port
    vision.start()
    drive.start_watchdog()
    server = ThreadingHTTPServer(("0.0.0.0", port), _Handler)
    server.daemon_threads = True
    print("Car control page:", flush=True)
    for url in _urls(port):
        print(f"  {url}", flush=True)
    try:
        server.serve_forever()
    finally:
        drive.stop()
        server.server_close()
