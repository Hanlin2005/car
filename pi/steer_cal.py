#!/usr/bin/env python3
"""Steering calibration: drive at a fixed front wheel angle, measure the circle, and see what the
car really did and which constants to change in python/steering.py.

On the Pi, with the car app stopped:   python3 pi/steer_cal.py
Then open http://<pi-ip>:8081

Nothing moves until you hold Drive (or the space bar): the steering goes to the chosen angle first,
then the motors run, and releasing stops them. The Arduino's front distance sensor still stops the
car. Runs are saved in ~/steer_cal_runs.json; nothing in the car app or its settings is changed.
"""
import json
import math
import socket
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "python"))

import ackermann       # noqa: E402
import config          # noqa: E402
import hardware        # noqa: E402
import steering        # noqa: E402

PORT = 8081
SAVE = Path.home() / "steer_cal_runs.json"
HOLD_S = 0.4           # the page repeats "drive" every 0.1 s; silence this long stops the motors
MAX_DRIVE_S = 20.0     # one press never drives longer than this
SETTLE_S = 0.6         # the steering gets this long to arrive before the motors start

lock = threading.Lock()
state = {"angle": 0.0, "duty": 80.0, "hold_t": 0.0, "press": 0, "stopped_press": 0, "press_start": 0.0}
runs = json.loads(SAVE.read_text()) if SAVE.exists() else []


def measured_angle(distance_cm, arc_deg, track_cm):
    """distance_cm: straight line between the marks beside the OUTER rear tyre, before and after the
    car turned arc_deg. Returns (radius at the middle of the rear axle in cm, wheel angle in deg)."""
    if not 20 <= arc_deg <= 340:
        raise ValueError("the car must turn between 20 and 340 degrees")
    radius = distance_cm / (2 * math.sin(math.radians(arc_deg) / 2)) - track_cm / 2
    if radius <= 0:
        raise ValueError("that distance is too short for this track width")
    return radius, math.degrees(math.atan(steering.WHEELBASE_CM / radius))


def drift_angle(drift_cm, forward_cm):
    """A run commanded straight that ended drift_cm to one side after forward_cm: the wheel angle
    that was really there, in degrees (same side as the drift)."""
    if forward_cm <= 0 or not 0 <= drift_cm < forward_cm:
        raise ValueError("enter how far it went forward, and the smaller distance it drifted")
    radius = (forward_cm ** 2 + drift_cm ** 2) / (2 * drift_cm) if drift_cm else math.inf
    return math.degrees(math.atan(steering.WHEELBASE_CM / radius))


def save(body):
    angle = float(body["angle"])
    us = ackermann.us_for_angle(angle)
    run = {"commanded": angle, "us": us, "duty": float(body["duty"]), "when": time.strftime("%m-%d %H:%M")}
    if angle == 0:
        drift = float(body["drift"] or 0)
        real = drift_angle(drift, float(body["forward"]))
        run["measured"] = round(real if body["side"] == "left" else -real, 1)
    else:
        radius, real = measured_angle(float(body["distance"]), float(body["arc"]), float(body["track"]))
        run["radius_cm"] = round(radius, 1)
        run["measured"] = round(real if angle > 0 else -real, 1)
    runs.append(run)
    SAVE.write_text(json.dumps(runs, indent=1))


def suggestion():
    """The lines to paste into python/steering.py: the table with the measured pulses replaced by
    their average measured angle. Also the pulse that should drive straight."""
    if not runs:
        return "Save a run to get suggested constants."
    by_us = {}
    for run in runs:
        by_us.setdefault(int(run["us"]), []).append(run["measured"])
    new = {us: round(sum(v) / len(v), 1) for us, v in by_us.items()}
    # keep an old point only where nothing was measured near it
    points = dict((u, a) for u, a in steering.WHEEL_ANGLE_POINTS if all(abs(u - m) > 40 for m in new))
    points.update(new)
    table = sorted(points.items())
    center = steering.SERVO_CENTER_US
    for (u0, a0), (u1, a1) in zip(table, table[1:]):
        if a0 >= 0 >= a1 and a0 != a1:
            center = round(u0 + a0 / (a0 - a1) * (u1 - u0))
            break
    lines = ["SERVO_CENTER_US = %d" % center,
             "MAX_STEER_LEFT_DEG = %.1f" % max(a for _, a in table),
             "MAX_STEER_RIGHT_DEG = %.1f" % -min(a for _, a in table),
             "WHEEL_ANGLE_POINTS = (%s)" % ", ".join("(%d, %.1f)" % p for p in table)]
    if any(a1 > a0 for (_, a0), (_, a1) in zip(table, table[1:])):
        lines.append("# WARNING: the angles do not fall steadily as the pulse rises. Repeat the odd run.")
    return "\n".join(lines)


def hold(press, angle, duty):
    with lock:
        if press <= state["stopped_press"]:
            return                                      # a late message from a released button
        now = time.monotonic()
        if press != state["press"]:
            state.update(press=press, press_start=now, angle=ackermann.clamp_angle(float(angle)),
                         duty=max(0.0, min(100.0, float(duty))))
        state["hold_t"] = now


def release(press):
    with lock:
        state["stopped_press"] = max(state["stopped_press"], press)
        state["hold_t"] = 0.0


def tick():
    """One 20 Hz step. Not held: stop, which also centres the steering."""
    now = time.monotonic()
    with lock:
        held = (now - state["hold_t"] < HOLD_S and now - state["press_start"] < MAX_DRIVE_S
                and state["press"] > state["stopped_press"])
        angle, duty, since = state["angle"], state["duty"], now - state["press_start"]
    if not held:
        hardware.stop()
    elif since < SETTLE_S:                              # steer first, with the motors off
        hardware.drive(0.01, angle)
    else:
        hardware.drive(duty, angle)
    hardware.pump(None)


def drive_loop():
    while True:
        tick()
        time.sleep(0.05)


PAGE = """<!doctype html><meta charset=utf-8><meta name=viewport content="width=device-width,initial-scale=1">
<title>Steering calibration</title>
<style>
body{font:16px system-ui;margin:12px;max-width:640px}button,input,select{font:inherit;padding:8px}
input[type=number]{width:6em}input[type=range]{width:100%;padding:0}fieldset{margin:10px 0}
#drive{width:100%;padding:28px;font-size:22px;touch-action:none;user-select:none;-webkit-user-select:none}
#drive.on{background:#2a7;color:#fff}#msg{color:#b00;min-height:1.4em}pre{background:#eee;padding:8px;white-space:pre-wrap}
table{border-collapse:collapse;width:100%;font-size:14px}td,th{border:1px solid #bbb;padding:4px;text-align:right}
</style>
<h2>Steering calibration</h2><div id=status>connecting...</div><div id=msg></div>
<fieldset><legend>1. Wheel angle (+ left, - right; most __LEFT__ left, __RIGHT__ right)</legend>
<input id=angle type=number step=0.5 value=0 min=-__RIGHT__ max=__LEFT__> degrees<p>__PRESETS__
<p id=expect></p></fieldset>
<fieldset><legend>2. Drive</legend>Motor power <b id=dutyv>80</b>%<input id=duty type=range min=50 max=100 step=5 value=80>
<p><button id=drive>Hold to drive (or space bar)</button></fieldset>
<fieldset><legend>3. Measure</legend>
<div id=turn>Mark beside the OUTER rear tyre before and after (right tyre in a left turn).
<p>Distance between the marks <input id=distance type=number step=0.1> cm
<p>Car turned <input id=arc type=number value=180> degrees
<p>Rear track width <input id=track type=number step=0.1 value=__TRACK__> cm</div>
<div id=straight>Went forward <input id=forward type=number step=0.5> cm and drifted
<input id=drift type=number step=0.5> cm to the <select id=side><option>right</option><option>left</option></select></div>
<p><button id=save>Save run</button></fieldset>
<table id=table></table>
<p>Put these in python/steering.py:<pre id=suggest></pre>
<script>
const $=id=>document.getElementById(id);let press=Date.now(),timer=null,key="";
async function post(path,body){const r=await fetch(path,{method:"POST",body:JSON.stringify(body)});
 const j=await r.json();$("msg").textContent=j.error||"";return j}
function show(){const a=Number($("angle").value),W=__WHEELBASE__,T=Number($("track").value);
 $("turn").hidden=a==0;$("straight").hidden=a!=0;
 if(a==0){$("expect").textContent="Expect a straight line.";return}
 const r=W/Math.tan(Math.abs(a)*Math.PI/180)+T/2;
 $("expect").textContent=`Expect a half circle ${(2*r).toFixed(0)} cm across (outer tyre).`}
function setAngle(v){$("angle").value=v;show()}
$("angle").oninput=show;$("track").oninput=show;$("duty").oninput=()=>$("dutyv").textContent=$("duty").value;
function start(){if(timer)return;press++;$("drive").classList.add("on");
 const send=()=>post("/drive",{press,angle:Number($("angle").value),duty:Number($("duty").value)});send();timer=setInterval(send,100)}
function stop(){if(!timer)return;clearInterval(timer);timer=null;$("drive").classList.remove("on");post("/stop",{press})}
$("drive").onpointerdown=e=>{e.preventDefault();start()};
["pointerup","pointercancel","blur"].forEach(n=>addEventListener(n,stop));
document.addEventListener("visibilitychange",stop);
addEventListener("keydown",e=>{if(e.code=="Space"){e.preventDefault();if(!e.repeat)start()}});
addEventListener("keyup",e=>{if(e.code=="Space"){e.preventDefault();stop()}});
$("save").onclick=async()=>{const b={};["angle","duty","distance","arc","track","forward","drift","side"].forEach(k=>b[k]=$(k).value);
 const j=await post("/save",b);if(!j.error){$("distance").value="";$("drift").value=""}};
async function poll(){try{const s=await(await fetch("/state")).json();
 $("status").textContent=`Arduino ${s.uno?"connected":"NOT CONNECTED"} | front ${s.front} cm${s.estop?" - STOPPED, something ahead":""}`;
 const k=JSON.stringify(s.runs);if(k!==key){key=k;
  let h="<tr><th>asked<th>got<th>pulse<th>power<th>radius<th></tr>";
  s.runs.forEach((r,i)=>h+=`<tr><td>${r.commanded}<td>${r.measured}<td>${r.us}<td>${r.duty}%<td>${r.radius_cm??"-"}`
   +`<td><button onclick="post('/delete',{i:${i}})">x</button></tr>`);
  $("table").innerHTML=h;$("suggest").textContent=s.suggest}
}catch(e){$("status").textContent="lost the connection to the car"}setTimeout(poll,300)}
show();poll();
</script>"""


def page():
    left, right = steering.MAX_STEER_LEFT_DEG, steering.MAX_STEER_RIGHT_DEG
    presets = " ".join(f"<button onclick=setAngle({a})>{a}</button>" for a in (left, 15, 0, -10, -right))
    text = PAGE
    for key, value in (("__LEFT__", left), ("__RIGHT__", right), ("__PRESETS__", presets),
                       ("__TRACK__", steering.TRACK_CM), ("__WHEELBASE__", steering.WHEELBASE_CM)):
        text = text.replace(key, str(value))
    return text


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def send(self, body, kind="application/json", code=200):
        data = body.encode() if isinstance(body, str) else json.dumps(body).encode()
        self.send_response(code)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if self.path == "/":
            self.send(page(), "text/html; charset=utf-8")
        elif self.path == "/state":
            self.send({"front": hardware.telemetry.get("tof_front"), "estop": bool(hardware.telemetry.get("estop")),
                       "uno": hardware._serial is not None and hardware._serial.connected(),
                       "runs": runs, "suggest": suggestion()})
        else:
            self.send({"error": "not found"}, code=404)

    def do_POST(self):
        try:
            body = json.loads(self.rfile.read(int(self.headers.get("Content-Length") or 0)) or b"{}")
            if self.path == "/drive":
                hold(int(body["press"]), body["angle"], body["duty"])
            elif self.path == "/stop":
                release(int(body["press"]))
            elif self.path == "/save":
                save(body)
            elif self.path == "/delete":
                runs.pop(int(body["i"]))
                SAVE.write_text(json.dumps(runs, indent=1))
            else:
                return self.send({"error": "not found"}, code=404)
            self.send({})
        except Exception as error:
            self.send({"error": str(error)}, code=400)


def main():
    with socket.socket() as probe:
        if probe.connect_ex(("127.0.0.1", config.WEB_PORT)) == 0:
            raise SystemExit("The car app is running (port %d). Stop it first:  pkill -f main.py" % config.WEB_PORT)
    server = ThreadingHTTPServer(("0.0.0.0", PORT), Handler)
    hardware.start()
    hardware.set_mode("straight_test")      # the Arduino's front-sensor stop is active in this mode
    threading.Thread(target=drive_loop, daemon=True).start()
    print(f"Steering calibration: http://<pi-ip>:{PORT}  (Ctrl-C to quit)")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        hardware.shutdown()


if __name__ == "__main__":
    main()
