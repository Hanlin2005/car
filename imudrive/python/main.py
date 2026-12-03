"""IMU Drive: the page, the settings and the recordings. The driving is in sketch/.

Open http://<car>:8080. Calibrate "forward" once, then Run. The car only drives
while the page is open.
"""

import collections
import json
import math
import os
import queue
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SETTINGS = ROOT / "drive-settings.json"
RUNS = ROOT / "runs"
INCH = 2.54
PORT = 8080

# (key, label, default). The course is in inches, as measured.
COURSE = [
    ("straight1_in", "First straight (in)", 80.0),
    ("curve_outer_in", "Curve length along the OUTER line (in)", 17.0),
    ("lane_width_in", "Lane width (in)", 7.5),
    ("angle_deg", "Turn to the right (deg)", 90.0),
    ("straight2_in", "Second straight (in)", 40.0),
]
# In the order of NavParam in sketch/nav.h, from P_CRUISE on.
TUNING = [
    ("cruise", "Duty on the straights %", 55.0),
    ("curve_duty", "Duty in the curve %", 45.0),
    ("end_duty", "Duty on the last stretch %", 40.0),
    ("slow_before", "Slow down this far before curve / finish (cm)", 18.0),
    ("heading_gain", "Heading gain", 4.0),
    ("cross_gain", "Sideways error gain", 0.04),
    ("rate_ff", "Wheel difference per rad/s (duty %)", 45.0),
    ("rate_kp", "Turn rate Kp", 30.0),
    ("rate_ki", "Turn rate Ki", 80.0),
    ("max_reverse", "Inside wheel max reverse %", 45.0),
    ("min_duty", "Lowest duty that turns a motor %", 25.0),
    ("lead", "Steer ahead (s)", 0.15),
    ("coast", "Brake early (s of travel)", 0.10),
    ("lag_slow", "Slow when the curve lags (duty % per rad)", 60.0),
    ("enc_scale", "Encoder distance scale", 1.0),
    ("assumed_speed", "Slowest expected speed, for time limits (cm/s)", 20.0),
    ("stop_every", "IMU only: stop to re-zero speed every (s, 0 = never)", 2.0),
]
DEFAULTS = {key: value for key, _label, value in COURSE + TUNING}
PHASES = {-1: "zeroing the IMU, keep still", 0: "ready", 1: "starting", 2: "first straight",
          3: "curve", 4: "second straight", 5: "done", 6: "stopped"}
ABORTS = ["", "Stop pressed", "a part took too long", "wheels not moving", "heading far off the path",
          "IMU stopped reporting", "lost the page"]
MODES = ["IMU + encoders", "IMU only"]

lock = threading.Lock()
settings = {"values": dict(DEFAULTS), "forward": None}
sensor = {"t": 0.0, "ok": False, "up": None, "accel": 0.0, "count": 0, "enc_l": 0.0, "enc_r": 0.0}
state = {"phase": 0, "mode": 0, "abort": 0, "time": 0.0, "s": 0.0, "s_enc": 0.0, "s_imu": 0.0,
         "heading": 0.0, "ref": 0.0, "cross": 0.0}
motion = {"x": 0.0, "y": 0.0, "v_enc": 0.0, "v_imu": 0.0, "duty_l": 0.0, "duty_r": 0.0,
          "wanted": 0.0, "rate": 0.0}
marks = [0.0] * 9
diag = {"tries": 0, "found": False, "ack": False, "reports": 0}
ups = collections.deque(maxlen=20)       # recent "up" directions in sensor axes
level_up = None
commands = queue.Queue()
page_seen = 0.0
log = None
message = ""


def center_curve_in(values):
    """Length of the lane center through the curve, from the length of the outer line."""
    return values["curve_outer_in"] - math.radians(values["angle_deg"]) * values["lane_width_in"] / 2


def sketch_params(values):
    course = [values["straight1_in"] * INCH, center_curve_in(values) * INCH,
              math.radians(values["angle_deg"]), values["straight2_in"] * INCH]
    return course + [values[key] for key, _label, _default in TUNING]


def load():
    try:
        saved = json.loads(SETTINGS.read_text())
        settings["values"].update({k: float(v) for k, v in saved.get("values", {}).items() if k in DEFAULTS})
        settings["forward"] = saved.get("forward")
    except FileNotFoundError:
        pass
    except (OSError, ValueError, AttributeError) as exc:
        print(f"Could not read {SETTINGS.name}: {exc}")


def save():
    temporary = SETTINGS.with_suffix(".tmp")
    with open(temporary, "w") as stream:
        json.dump(settings, stream, indent=2)
        stream.flush()
        os.fsync(stream.fileno())
    temporary.replace(SETTINGS)


def _unit(v):
    n = math.sqrt(sum(c * c for c in v))
    return [c / n for c in v] if n > 1e-9 else None


def calibrate(step):
    """Find the car's forward direction in the sensor's axes, without driving:
    which way "up" moves in the sensor when the nose is lifted."""
    global level_up
    with lock:
        if time.monotonic() - sensor["t"] > 0.5 or not sensor["ok"] or len(ups) < 10:
            return "No IMU reading yet."
        up = _unit([sum(u[i] for u in ups) / len(ups) for i in range(3)])
    if step == "level":
        level_up = up
        return "Level saved. Now lift the NOSE about 30 degrees, hold it still, press 'Nose up'."
    if level_up is None:
        return "Press 'Level' first, with the car flat."
    along = sum(a * b for a, b in zip(up, level_up))
    angle = math.degrees(math.acos(max(-1.0, min(1.0, along))))
    if not 15 <= angle <= 70:
        return f"The tilt read {angle:.0f} degrees. Lift the nose between 15 and 70 degrees."
    settings["forward"] = _unit([u - along * l for u, l in zip(up, level_up)])
    level_up = None
    save()
    return f"Forward direction saved ({angle:.0f} degree tilt). Put the car down."


def request_start(mode):
    with lock:
        if time.monotonic() - sensor["t"] > 0.5 or not sensor["ok"]:
            return "The IMU is not reporting."
        if state["phase"] in (-1, 1, 2, 3, 4):
            return "Already running."
    if mode == 1 and not settings["forward"]:
        return "IMU only needs the forward calibration first."
    if center_curve_in(settings["values"]) <= 1:
        return "The curve is too short for this lane width."
    commands.put(("start", mode))
    return f"{MODES[mode]}: keep the car still for 2 seconds."


def on_sensor(ok, qw, qx, qy, qz, accel, count, enc_l, enc_r):
    up = [2 * (qx * qz - qw * qy), 2 * (qy * qz + qw * qx), 1 - 2 * (qx * qx + qy * qy)]
    with lock:
        sensor.update(t=time.monotonic(), ok=bool(ok), up=up, accel=float(accel), count=int(count),
                      enc_l=float(enc_l), enc_r=float(enc_r))
        if ok:
            ups.append(up)
    # note changes in the log, for finding faults later
    if bool(ok) != on_sensor.was_ok:
        on_sensor.was_ok = bool(ok)
        print(f"IMU {'reporting' if ok else 'stopped reporting'} | {diag}")


on_sensor.was_ok = False


def on_state(phase, mode, abort, run_time, s, s_enc, s_imu, heading, ref, cross):
    with lock:
        before = state["phase"]
        state.update(phase=int(phase), mode=int(mode), abort=int(abort), time=float(run_time), s=float(s),
                     s_enc=float(s_enc), s_imu=float(s_imu), heading=float(heading), ref=float(ref),
                     cross=float(cross))
    record(before, int(phase))


def on_motion(x, y, v_enc, v_imu, duty_l, duty_r, wanted, rate):
    with lock:
        motion.update(x=float(x), y=float(y), v_enc=float(v_enc), v_imu=float(v_imu), duty_l=float(duty_l),
                      duty_r=float(duty_r), wanted=float(wanted), rate=float(rate))


def on_diag(tries, found, ack, reports):
    with lock:
        diag.update(tries=int(tries), found=bool(found), ack=bool(ack), reports=int(reports))


def imu_text(fresh):
    if not fresh:
        return "NO DATA from the microcontroller"
    if sensor["ok"]:
        return f"ok ({diag['reports']} reports)"
    if diag["found"]:
        return f"found, but not sending ({diag['reports']} reports, try {diag['tries']})"
    answer = "answers on I2C but will not start" if diag["ack"] else "no answer on I2C"
    return f"NOT FOUND: {answer} (try {diag['tries']})"


def on_marks(*values):
    with lock:
        marks[:] = [float(v) for v in values]


def results():
    """Both distance estimates and the heading where each part ended."""
    out = []
    for i, name in enumerate(("curve start", "curve end", "finish")):
        enc, imu, heading = marks[3 * i:3 * i + 3]
        if enc or imu:
            out.append(f"{name}: encoders {enc / INCH:.1f} in, IMU {imu / INCH:.1f} in, "
                       f"heading {-math.degrees(heading):.1f} deg right")
    return out


def record(before, phase):
    """One CSV row per report while a run is going, and a summary at the end."""
    global log, message
    active = (1, 2, 3, 4)
    with lock:
        if phase in active and log is None:
            RUNS.mkdir(exist_ok=True)
            log = open(RUNS / time.strftime("run-%Y%m%d-%H%M%S.csv"), "w")
            log.write(f"# {MODES[state['mode']]} | {json.dumps(settings)}\n")
            log.write("time,phase,s,s_enc,s_imu,v_enc,v_imu,accel,heading_deg,ref_deg,cross,x,y,"
                      "wanted,rate,duty_l,duty_r,enc_l,enc_r\n")
        if log is None:
            return
        log.write(",".join(f"{v:.3f}" for v in (
            state["time"], phase, state["s"], state["s_enc"], state["s_imu"], motion["v_enc"],
            motion["v_imu"], sensor["accel"], math.degrees(state["heading"]), math.degrees(state["ref"]),
            state["cross"], motion["x"], motion["y"], motion["wanted"], motion["rate"], motion["duty_l"],
            motion["duty_r"], sensor["enc_l"], sensor["enc_r"])) + "\n")
        log.flush()
        if phase not in active:
            ending = "finished" if phase == 5 else "stopped: " + ABORTS[state["abort"]]
            message = f"{MODES[state['mode']]} {ending} after {state['time']:.1f} s"
            for line in [message] + results():
                print(line)
                log.write("# " + line + "\n")
            log.flush()
            os.fsync(log.fileno())
            log.close()
            log = None


def status():
    global page_seen
    page_seen = time.monotonic()
    with lock:
        fresh = time.monotonic() - sensor["t"] < 0.5
        return {
            "phase": PHASES.get(state["phase"], "?"), "mode": MODES[state["mode"]],
            "imu": imu_text(fresh),
            "calibrated": bool(settings["forward"]), "message": message,
            "distance_in": state["s"] / INCH, "encoder_in": state["s_enc"] / INCH,
            "imu_in": state["s_imu"] / INCH, "heading_right_deg": -math.degrees(state["heading"]),
            "target_right_deg": -math.degrees(state["ref"]), "sideways_cm": state["cross"],
            "duty": [motion["duty_l"], motion["duty_r"]], "accel": sensor["accel"],
            "wheels_cm": [sensor["enc_l"], sensor["enc_r"]], "results": results(),
            "center_curve_in": center_curve_in(settings["values"]),
            "settings": [{"key": k, "label": label, "value": settings["values"][k]}
                         for k, label, _d in COURSE + TUNING],
        }


PAGE = """<!doctype html><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>IMU Drive</title>
<style>
body{font:16px system-ui;margin:0 auto;max-width:640px;padding:16px;background:#14161a;color:#e8e8e8}
button{font:inherit;padding:12px 16px;margin:4px 4px 4px 0;border-radius:8px;border:1px solid #555;background:#252a33;color:#fff}
#stop{background:#a62b2b;width:100%;font-size:22px}
pre{background:#0c0d10;padding:12px;border-radius:8px;white-space:pre-wrap}
label{display:flex;justify-content:space-between;gap:8px;margin:6px 0;font-size:14px}input{width:90px}
</style>
<h2>IMU Drive</h2>
<button id="stop">STOP (space bar)</button>
<div><button data-run="1">Run: IMU only</button><button data-run="0">Run: IMU + encoders</button></div>
<p id="say"></p><pre id="live">connecting...</pre>
<h3>Forward calibration (once, needed for IMU only)</h3>
<button data-cal="level">1. Level (car flat)</button><button data-cal="nose">2. Nose up (about 30 deg)</button>
<details><summary>Course and tuning</summary><p id="curve"></p><div id="set"></div></details>
<p>The car stops if this page is closed. There is no obstacle detection.</p>
<script>
const $=id=>document.getElementById(id);
async function post(path,body){const r=await fetch(path,{method:"POST",body:JSON.stringify(body||{})});const d=await r.json();$("say").textContent=d.message||"";}
$("stop").onclick=()=>post("/stop");
addEventListener("keydown",e=>{if(e.code==="Space"||e.key==="Escape"){e.preventDefault();post("/stop");}});
document.querySelectorAll("[data-run]").forEach(b=>b.onclick=()=>{b.blur();post("/start",{mode:+b.dataset.run});});
document.querySelectorAll("[data-cal]").forEach(b=>b.onclick=()=>post("/calibrate",{step:b.dataset.cal}));
async function poll(){try{const d=await(await fetch("/status",{cache:"no-store"})).json();
$("live").textContent=`${d.mode}: ${d.phase}
IMU ${d.imu} | forward ${d.calibrated?"calibrated":"NOT calibrated"}
distance used  ${d.distance_in.toFixed(1)} in
  by encoders  ${d.encoder_in.toFixed(1)} in
  by IMU       ${d.imu_in.toFixed(1)} in
heading ${d.heading_right_deg.toFixed(1)} deg right (path ${d.target_right_deg.toFixed(1)})
sideways error ${d.sideways_cm.toFixed(1)} cm
duty L ${d.duty[0].toFixed(0)}  R ${d.duty[1].toFixed(0)}
forward accel ${d.accel.toFixed(2)} m/s2 | wheels ${d.wheels_cm.map(v=>v.toFixed(1)).join(" / ")} cm

${d.message}
${d.results.join("\\n")}`;
$("curve").textContent=`Lane center through the curve: ${d.center_curve_in.toFixed(1)} in`;
if(!$("set").children.length)for(const s of d.settings){const l=document.createElement("label");l.append(s.label);const i=document.createElement("input");i.type="number";i.step="any";i.value=s.value;i.onchange=()=>post("/set",{key:s.key,value:+i.value});l.append(i);$("set").append(l);}
}catch(e){$("live").textContent="Lost the car.";}setTimeout(poll,200);}
poll();
</script>"""


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def reply(self, code, body, kind="application/json"):
        data = (body if isinstance(body, str) else json.dumps(body)).encode()
        self.send_response(code)
        self.send_header("Content-Type", kind + "; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if self.path == "/":
            self.reply(200, PAGE, "text/html")
        elif self.path == "/status":
            self.reply(200, status())
        else:
            self.reply(404, {"message": "not found"})

    def do_POST(self):
        try:
            body = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0))) or "{}")
            if self.path == "/stop":
                commands.put(("stop", None))
                text = "Stop sent."
            elif self.path == "/start":
                mode = int(body["mode"])
                if mode not in (0, 1):
                    raise ValueError("unknown mode")
                text = request_start(mode)
            elif self.path == "/calibrate":
                text = calibrate(body["step"])
            elif self.path == "/set":
                key, value = body["key"], float(body["value"])
                if key not in DEFAULTS or not math.isfinite(value) or value < 0 or value > 1000:
                    raise ValueError("bad setting")
                settings["values"][key] = value
                save()
                text = "Saved. Used from the next run."
            else:
                return self.reply(404, {"message": "not found"})
            self.reply(200, {"message": text})
        except (KeyError, TypeError, ValueError, OSError) as exc:
            self.reply(400, {"message": f"Error: {exc}"})


def pump(bridge):
    """Send queued commands and the keep-alive. Called from the App loop."""
    global message
    while not commands.empty():
        kind, mode = commands.get()
        if kind == "stop":
            bridge.notify("stop_run")
        else:
            for index, value in enumerate(sketch_params(settings["values"])):
                bridge.notify("set_param", index, float(value))
            forward = settings["forward"] or [0.0, 0.0, 0.0]
            bridge.notify("set_forward", *[float(v) for v in forward])
            message = ""
            with lock:
                marks[:] = [0.0] * 9
            bridge.notify("alive")
            bridge.notify("start_run", mode)
    if time.monotonic() - page_seen < 1.5:
        bridge.notify("alive")
    time.sleep(0.05)


def main():
    from arduino.app_utils import App, Bridge
    load()
    Bridge.provide("sensor", on_sensor)
    Bridge.provide("state", on_state)
    Bridge.provide("motion", on_motion)
    Bridge.provide("marks", on_marks)
    Bridge.provide("diag", on_diag)
    server = ThreadingHTTPServer(("0.0.0.0", PORT), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print(f"IMU Drive page on port {PORT}. Nothing moves until you press Run.")
    App.run(user_loop=lambda: pump(Bridge))


if __name__ == "__main__":
    main()
