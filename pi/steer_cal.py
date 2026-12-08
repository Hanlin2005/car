#!/usr/bin/env python3
"""Steering calibration: enter the wheel angle at a servo pulse, or drive an arc and type in the
measured distance or radius. The page predicts each circle from the angles, and with the
differential ticked the wheels are split using those angles.

On the Pi, with the car app stopped:   python3 pi/steer_cal.py
Then open http://<pi-ip>:8081

The motors run only while the Drive button (or the space bar) is held. The servo moves only when
you press "Set steering". The front distance sensor still stops the car. Runs are saved in
~/steer_cal.json, angles in ~/steer_cal_angles.json. Nothing in the car app or its settings is changed.
"""
import csv
import io
import json
import math
import socket
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "python"))

import config          # noqa: E402
import hardware        # noqa: E402
import steering        # noqa: E402
import turnrate        # noqa: E402

PORT = 8081
SAVE = Path.home() / "steer_cal.json"
ANGLES = Path.home() / "steer_cal_angles.json"
ARM_ZERO = Path.home() / "steer_cal_arm_zero.json"
HOLD_S = 0.4           # the page repeats "drive" every 0.1 s; silence this long stops the motors
MAX_DRIVE_S = 20.0     # one press never drives longer than this
SETTLE_S = 1.0         # a run is measured until this long after the motors stop (coasting)
STRAIGHT_US = 20       # this close to centre the typed distance is sideways drift, not an arc

lock = threading.Lock()
servo = None           # steering.Steering, made on the first "Set steering"
differential = steering.Differential()
gyro = turnrate.TurnRate()
state = {"duty": 80.0, "diff": False, "track": steering.TRACK_CM, "hold_t": 0.0, "press": 0, "stopped_press": 0,
         "press_start": 0.0, "driving": False, "moving_servo": False}
run = None             # the run being driven or coasting
last_run = None        # the finished run waiting for its distance
runs = json.loads(SAVE.read_text()) if SAVE.exists() else []
angles = {int(k): v for k, v in json.loads(ANGLES.read_text()).items()} if ANGLES.exists() else {}


def arc_result(us, distance_cm, arc_deg, track_cm, wheelbase_cm=steering.WHEELBASE_CM):
    """distance_cm: straight line between the start and end marks of the OUTER rear tyre.
    arc_deg: how far the car turned. Returns (radius of the rear axle's middle in cm, wheel angle
    in degrees, + = left), or (None, None) for a straight run."""
    if abs(us - steering.SERVO_CENTER_US) <= STRAIGHT_US:
        return None, None
    if not 20 <= arc_deg <= 340:
        raise ValueError("the turn must be between 20 and 340 degrees")
    radius = distance_cm / (2 * math.sin(math.radians(arc_deg) / 2)) - track_cm / 2
    if radius <= 0:
        raise ValueError("that distance is too short for this track width")
    left = (us - steering.SERVO_CENTER_US) * (steering.SERVO_LEFT_US - steering.SERVO_CENTER_US) > 0
    angle = math.degrees(math.atan(wheelbase_cm / radius))
    return round(radius, 1), round(angle if left else -angle, 1)


# The steering linkage seen from above, in mm, from the CAD model (third_layer/full_car.py and
# 'Part Studio 1.step'): servo shaft, the two knuckle pivots, the pins on the knuckle arms.
SHAFT = (58.9, 145.15)
PIVOT_L, PIVOT_R = (0.0, 160.02), (88.9, 160.02)
PIN_L, PIN_R = (6.84, 134.62), (82.06, 134.62)
ARM_MM, LINK_MM = 25.0, 60.0


def _crossings(p0, r0, p1, r1):
    """Where two circles meet."""
    d = math.dist(p0, p1)
    if d > r0 + r1 or d < abs(r0 - r1):
        return []
    a = (r0 * r0 - r1 * r1 + d * d) / (2 * d)
    h = math.sqrt(max(r0 * r0 - a * a, 0.0))
    ux, uy = (p1[0] - p0[0]) / d, (p1[1] - p0[1]) / d
    mx, my = p0[0] + a * ux, p0[1] + a * uy
    return [(mx + k * h * uy, my - k * h * ux) for k in (1, -1)]


def _turned(pivot, pin, start):
    a = (math.atan2(pin[1] - pivot[1], pin[0] - pivot[0])
         - math.atan2(start[1] - pivot[1], start[0] - pivot[0]))
    return (a + math.pi) % (2 * math.pi) - math.pi


def linkage(arm_deg):
    """Servo arm turned from its straight-ahead position (+ = left) -> (left wheel, right wheel)
    angles in degrees. Does not include play in the joints."""
    end = min(_crossings(SHAFT, ARM_MM, PIN_L, LINK_MM), key=lambda q: q[1])
    start = math.atan2(end[1] - SHAFT[1], end[0] - SHAFT[0])
    left, right, tie = PIN_L, PIN_R, math.dist(PIN_L, PIN_R)
    for i in range(1, 201):                       # move in small steps to stay on the right branch
        a = start + math.radians(arm_deg * i / 200)
        end = (SHAFT[0] + ARM_MM * math.cos(a), SHAFT[1] + ARM_MM * math.sin(a))
        ls = _crossings(PIVOT_L, math.dist(PIVOT_L, PIN_L), end, LINK_MM)
        if not ls:
            raise ValueError("the linkage cannot reach that servo angle")
        left = min(ls, key=lambda q: math.dist(q, left))
        rs = _crossings(PIVOT_R, math.dist(PIVOT_R, PIN_R), left, tie)
        if not rs:
            raise ValueError("the linkage cannot reach that servo angle")
        right = min(rs, key=lambda q: math.dist(q, right))
    return (math.degrees(_turned(PIVOT_L, left, PIN_L)), math.degrees(_turned(PIVOT_R, right, PIN_R)))


# The servo arm points toward the back of the car. Its angle is measured from the car's
# front-to-back centre line, + when the tip is to the RIGHT of that line (driver's right).
_END = min(_crossings(SHAFT, ARM_MM, PIN_L, LINK_MM), key=lambda q: q[1])
CAD_ARM_ZERO = math.degrees(math.atan2(_END[0] - SHAFT[0], SHAFT[1] - _END[1]))
measured_zero = json.loads(ARM_ZERO.read_text()) if ARM_ZERO.exists() else None


def arm_zero():
    """Where the arm sits with the wheels straight: measured at centre if saved, else the drawing."""
    return CAD_ARM_ZERO if measured_zero is None else measured_zero


def angle_at(us):
    """Wheel angle (+ = left) at a pulse, from the entered angles: straight lines between them and
    straight ahead at centre. None when no angle has been entered on that side."""
    center = steering.SERVO_CENTER_US
    side = 1 if us > center else -1
    if not any((k - center) * side > 0 for k in angles):
        return 0.0 if us == center else None
    points = {center: 0.0}
    points.update(angles)
    keys = sorted(k for k in points if (k - center) * side >= 0)
    if us <= keys[0]:
        return points[keys[0]]
    for a, b in zip(keys, keys[1:]):
        if us <= b:
            return points[a] + (points[b] - points[a]) * (us - a) / (b - a)
    return points[keys[-1]]


geometry_guess = steering.wheel_spread


def spread_from_angles(us):
    """Replaces steering.wheel_spread, so the differential uses the entered angles."""
    angle = angle_at(us)
    if angle is None:
        return geometry_guess(us)
    return (state["track"] / 2.0) * math.tan(math.radians(angle)) / steering.WHEELBASE_CM


steering.wheel_spread = spread_from_angles


def save_angle(body):
    """At the pulse the servo is set to: the servo arm's angle, or one or both front wheel angles."""
    global measured_zero
    if servo is None or not servo.on:
        raise ValueError("set the steering first")
    central = abs(servo.us - steering.SERVO_CENTER_US) <= STRAIGHT_US
    has_arm = bool(str(body.get("arm", "")).strip())
    if central and not has_arm:
        raise ValueError("pick a position away from centre")
    if has_arm:
        arm = float(body["arm"])
        if not 0 <= arm <= 90:
            raise ValueError("enter 0 to 90 degrees and pick left or right of the centre line")
        arm = arm if body.get("side") == "right" else -arm
        if central:                      # this is the straight-ahead reading
            if angles:
                raise ValueError("delete the saved angles first: they used the old straight-ahead reading")
            measured_zero = round(arm, 1)
            ARM_ZERO.write_text(json.dumps(measured_zero))
            return "Saved your straight-ahead reading. Now set another position and save its angle."
        turned = arm - arm_zero()        # a left turn swings the tip to the right
        if (turned > 0) != (servo.us < steering.SERVO_CENTER_US):
            raise ValueError("that arm angle steers the other way: check left / right of the centre line")
        given = [abs(a) for a in linkage(turned)]
    else:
        given = [abs(float(body[k])) for k in ("left", "right") if str(body.get(k, "")).strip()]
    if not given or not all(0 < a < 70 for a in given):
        raise ValueError("enter an angle between 0 and 70 degrees")
    # two wheels: the angle of one wheel in the middle of the axle (average of the cotangents)
    angle = math.degrees(math.atan(len(given) / sum(1 / math.tan(math.radians(a)) for a in given)))
    angles[servo.us] = round(angle if servo.us < steering.SERVO_CENTER_US else -angle, 1)
    ANGLES.write_text(json.dumps(angles))
    return "Saved %d us: wheel angle %s degrees (see the table below)." % (servo.us, abs(angles[servo.us]))


def wheels(kind, left, right, steer, mode):
    """Replaces hardware._steer_on_pi: the servo stays where the page put it, and the wheels get
    the same differential split as in normal driving (when ticked)."""
    now = time.monotonic()
    dt = min(0.2, now - wheels.last) if wheels.last else 0.0
    wheels.last = now
    if kind != "duty" or not state["diff"] or servo is None or not servo.on:
        differential.reset()
        return kind, left, right
    l, r = differential.split(left * 2.55, right * 2.55, servo.us, hardware.telemetry["left_speed"],
                              hardware.telemetry["right_speed"], dt)
    return kind, l / 2.55, r / 2.55


wheels.last = None


def set_servo(us):
    """Go to centre first, then to the target, so the linkage play is taken up the same way."""
    global servo
    us = steering.clamp_us(us)
    with lock:
        if state["driving"] or run or state["moving_servo"]:
            raise ValueError("wait for the car to stop")
        state["moving_servo"] = True
    try:
        if servo is None:
            servo = steering.Steering(None)
        if servo.on:
            servo.output.move(steering.SERVO_CENTER_US)
        else:
            servo.output.enable(steering.SERVO_CENTER_US)
            servo.on = True
        time.sleep(0.5)
        servo.output.move(us)
        servo.us = us
    finally:
        state["moving_servo"] = False


def hold(press, duty, diff, track=None):
    with lock:
        if press <= state["stopped_press"]:
            return                                      # a late message from a released button
        if servo is None or not servo.on or state["moving_servo"]:
            raise ValueError("set the steering first")
        if press != state["press"]:
            state["press"] = press
            state["press_start"] = time.monotonic()
        state["duty"] = max(0.0, min(100.0, float(duty)))
        state["diff"] = bool(diff)
        if track:
            state["track"] = float(track)
        state["hold_t"] = time.monotonic()


def release(press=None):
    with lock:
        state["stopped_press"] = max(state["stopped_press"], state["press"] if press is None else press)
        state["hold_t"] = 0.0


def tick(dt):
    """One 20 Hz step: drive or stop, and measure the run."""
    global run, last_run
    now = time.monotonic()
    t = hardware.telemetry
    with lock:
        driving = (now - state["hold_t"] < HOLD_S and now - state["press_start"] < MAX_DRIVE_S
                   and state["press"] > state["stopped_press"])
        state["driving"] = driving
        duty = state["duty"]
    rate = gyro.update(hardware.imu, None, still=not driving and run is None, now=now)
    if driving and run is None:
        run = {"us": servo.us, "duty": duty, "diff": state["diff"], "left0": t["left_dist"],
               "right0": t["right_dist"], "start": now, "end": now, "turned": 0.0,
               "gyro_ok": gyro.source == "imu", "estop": False}
    if run is not None:
        if rate is None:
            run["gyro_ok"] = False
        else:
            run["turned"] += math.degrees(rate) * dt
        run["estop"] = run["estop"] or bool(t.get("estop"))
        if driving:
            run["end"] = now
        elif now - run["end"] >= SETTLE_S:
            seconds = run["end"] - run["start"]
            left = t["left_dist"] - run["left0"]
            right = t["right_dist"] - run["right0"]
            last_run = {"us": run["us"], "duty": run["duty"], "diff": run["diff"],
                        "seconds": round(seconds, 1), "left_cm": round(left, 1), "right_cm": round(right, 1),
                        "speed_cmps": round((left + right) / 2 / seconds, 1) if seconds > 0.2 else 0.0,
                        "gyro_deg": round(run["turned"], 1) if run["gyro_ok"] else None,
                        "estop": run["estop"]}
            run = None
    if driving:
        hardware.set_duty(duty, duty)
    else:
        hardware.stop()
    hardware.pump(None)


def drive_loop():
    last = time.monotonic()
    while True:
        now = time.monotonic()
        tick(min(0.2, now - last))
        last = now
        time.sleep(0.05)


def save(body):
    global last_run
    if last_run is None:
        raise ValueError("drive a run first")
    track = float(body["track"])
    if str(body.get("radius", "")).strip():        # radius of the outer rear tyre's circle
        distance, arc = 2 * float(body["radius"]), 180.0
    else:
        distance, arc = float(body["distance"]), float(body["arc"])
    radius, angle = arc_result(last_run["us"], distance, arc, track)
    runs.append(dict(last_run, distance_cm=distance, arc_deg=arc, track_cm=track,
                     radius_cm=radius, wheel_deg=angle, when=time.strftime("%m-%d %H:%M:%S")))
    SAVE.write_text(json.dumps(runs, indent=1))
    last_run = None


def snapshot():
    return {"us": servo.us if servo is not None and servo.on else None, "driving": state["driving"],
            "turned": round(run["turned"], 1) if run and run["gyro_ok"] else None,
            "gyro": gyro.source == "imu", "angles": sorted(angles.items()),
            "arm_zero": round(arm_zero(), 1), "arm_zero_measured": measured_zero is not None, "front": hardware.telemetry.get("tof_front"),
            "estop": bool(hardware.telemetry.get("estop")), "last": last_run, "runs": runs,
            "uno": hardware._serial is not None and hardware._serial.connected()}


PAGE = """<!doctype html><meta charset=utf-8><meta name=viewport content="width=device-width,initial-scale=1">
<title>Steering calibration</title>
<style>
body{font:16px system-ui;margin:12px;max-width:760px}button,input{font:inherit;padding:8px}
input[type=number]{width:6em}input[type=range]{width:100%;padding:0}
#drive{width:100%;padding:28px;font-size:22px;touch-action:none;user-select:none;-webkit-user-select:none}
#drive.on{background:#2a7;color:#fff}table{border-collapse:collapse;width:100%;font-size:14px}
td,th{border:1px solid #bbb;padding:4px;text-align:right}fieldset{margin:10px 0}#msg{color:#b00;min-height:1.4em}
</style>
<h2>Steering calibration</h2><div id=status>connecting...</div><div id=msg></div>
<fieldset><legend>1. Steering (centre __CENTER__, lower = left)</legend>
<input id=us type=number min=__MIN__ max=__MAX__ step=5 value=__CENTER__> us
<button id=set>Set steering</button> <button id=rel>Release servo</button>
<p>__PRESETS__</fieldset>
<fieldset><legend>2. Angle at this position (car standing still)</legend>
Servo arm <input id=arm type=number step=0.5 min=0 max=90> degrees to the
<select id=side><option value=right>right</option><option value=left>left</option></select>
of the car's front-to-back centre line
<p><small id=zero></small>
<p><i>or</i> Left front <input id=al type=number step=0.5> Right front <input id=ar type=number step=0.5> degrees
<button id=saveangle>Save angle</button>
<p><b id=anglemsg></b>
<p><small>Fill in the servo arm, or the wheels. The table shows the wheel angle and circle to expect.</small>
<p><table id=pred></table></fieldset>
<fieldset><legend>3. Speed and drive</legend>
Motor power <b id=dutyv>80</b>%<input id=duty type=range min=50 max=100 step=5 value=80>
<label><input id=diff type=checkbox> Differential on (uses your saved angles; leave off until you have them)</label>
<p><button id=drive>Hold to drive (or space bar)</button></fieldset>
<fieldset><legend>4. Measure the circle</legend><div id=last>No run yet.</div>
<p>Distance between the marks <input id=distance type=number step=0.1> cm
<p><i>or</i> radius of the outer tyre's circle <input id=radius type=number step=0.1> cm
<p>Car turned <input id=arc type=number step=1 value=180> degrees
<p>Rear track width <input id=track type=number step=0.1 value=__TRACK__> cm
<p><button id=save>Save run</button>
<p><small>Mark beside the OUTER rear tyre before and after (right tyre in a left turn). At centre, enter the
sideways drift instead.</small></fieldset>
<table id=table></table><p><a href=/runs.csv>Download as CSV</a>
<script>
const $=id=>document.getElementById(id);let press=Date.now(),timer=null,seen="";
async function post(path,body){const r=await fetch(path,{method:"POST",body:JSON.stringify(body||{})});
 const j=await r.json();$("msg").textContent=j.error||"";return j}
function setUs(v){$("us").value=v;post("/servo",{us:Number(v)})}
$("set").onclick=()=>setUs($("us").value);$("rel").onclick=()=>post("/release");
$("duty").oninput=()=>$("dutyv").textContent=$("duty").value;
function start(){if(timer)return;press++;$("drive").classList.add("on");
 const send=()=>post("/drive",{press,duty:Number($("duty").value),diff:$("diff").checked,track:Number($("track").value)});send();timer=setInterval(send,100)}
function stop(){if(!timer)return;clearInterval(timer);timer=null;$("drive").classList.remove("on");post("/stop",{press})}
$("drive").onpointerdown=e=>{e.preventDefault();start()};
["pointerup","pointercancel","blur"].forEach(n=>addEventListener(n,stop));
document.addEventListener("visibilitychange",stop);
addEventListener("keydown",e=>{if(e.code=="Space"){e.preventDefault();if(!e.repeat)start()}});
addEventListener("keyup",e=>{if(e.code=="Space"){e.preventDefault();stop()}});
$("save").onclick=async()=>{const j=await post("/save",{distance:$("distance").value,radius:$("radius").value,arc:$("arc").value,track:$("track").value});
 if(!j.error){$("distance").value="";$("radius").value=""}};
$("saveangle").onclick=async()=>{const j=await post("/angle",{arm:$("arm").value,side:$("side").value,left:$("al").value,right:$("ar").value});
 $("anglemsg").textContent=j.error?"NOT saved: "+j.error:j.ok;$("anglemsg").style.color=j.error?"#b00":"#070";
 if(!j.error){$("arm").value="";$("al").value="";$("ar").value=""}};
function predict(s){const T=Number($("track").value),W=__WHEELBASE__;
 let h="<tr><th>us<th>wheel angle<th>radius (outer tyre)<th>half circle<th>quarter<th>driven, diff off<th>driven, diff on<th></tr>";
 s.angles.forEach(([us,a])=>{const r=W/Math.tan(Math.abs(a)*Math.PI/180)+T/2;
  const driven=on=>{const m=s.runs.filter(x=>x.us==us&&x.diff==on&&x.radius_cm!=null);if(!m.length)return"-";
   const v=m.reduce((t,x)=>t+x.radius_cm+x.track_cm/2,0)/m.length,p=(v-r)/r*100;
   return`${v.toFixed(1)} (${p>=0?"+":""}${p.toFixed(0)}%)`};
  h+=`<tr><td>${us}<td>${Math.abs(a)} ${a>0?"left":"right"}<td>${r.toFixed(1)}<td>${(2*r).toFixed(0)}<td>${(1.414*r).toFixed(0)}`
   +`<td>${driven(false)}<td>${driven(true)}<td><button onclick="post('/delete-angle',{us:${us}})">x</button></tr>`});
 if(s.arm_zero_measured)h+=`<tr><td>__CENTER__<td>straight (arm ${Math.abs(s.arm_zero)} ${s.arm_zero<0?"left":"right"})<td colspan=6></tr>`;
 $("pred").innerHTML=s.angles.length||s.arm_zero_measured?h:""}
function table(runs){let h="<tr><th>us<th>power<th>speed cm/s<th>diff<th>distance<th>turned<th>radius<th>wheel angle<th></tr>";
 runs.forEach((r,i)=>h+=`<tr><td>${r.us}<td>${r.duty}%<td>${r.speed_cmps}<td>${r.diff?"on":"off"}<td>${r.distance_cm}<td>${r.arc_deg}`
  +`<td>${r.radius_cm??"-"}<td>${r.wheel_deg??"drift"}<td><button onclick="post('/delete',{i:${i}})">x</button></tr>`);
 $("table").innerHTML=h}
async function poll(){try{const s=await(await fetch("/state")).json();
 $("status").textContent=`Arduino ${s.uno?"connected":"NOT CONNECTED"} | gyro ${s.gyro?"ok":"NOT READING"} | servo `
  +(s.us===null?"off":s.us+" us")+` | front ${s.front} cm${s.estop?" - STOPPED, something ahead":""}`
  +(s.turned===null?"":` | TURNED ${Math.abs(s.turned).toFixed(0)} deg`);
 const l=s.last,key=JSON.stringify(l);if(key!=seen){seen=key;
  $("last").textContent=l?`Last run: ${l.us} us, ${l.duty}% power, ${l.seconds} s, ${l.speed_cmps} cm/s, `
   +`wheels ${l.left_cm} / ${l.right_cm} cm, gyro ${l.gyro_deg===null?"unavailable":Math.abs(l.gyro_deg)+" deg"}`
   +(l.estop?" (front sensor stopped it)":""):"No run waiting.";
  if(l&&l.gyro_deg!==null&&Math.abs(l.gyro_deg)>=20)$("arc").value=Math.round(Math.abs(l.gyro_deg))}
 $("zero").textContent=`Wheels straight = arm ${Math.abs(s.arm_zero)} degrees ${s.arm_zero<0?"left":"right"} `
  +(s.arm_zero_measured?"(your reading at __CENTER__)":"(from the drawing; to use your own, save a reading at __CENTER__ first)");
 const k=JSON.stringify([s.angles,s.arm_zero,s.arm_zero_measured,s.runs,$("track").value]);if(k!=$("pred").dataset.k){$("pred").dataset.k=k;predict(s)}
 const t=JSON.stringify(s.runs);if(t!=$("table").dataset.k){$("table").dataset.k=t;table(s.runs)}
}catch(e){$("status").textContent="lost the connection to the car"}setTimeout(poll,250)}
poll();
</script>"""


def page():
    presets = " ".join(f"<button onclick=setUs({us})>{us}</button>" for us in (
        steering.SERVO_LEFT_US, 1000, steering.SERVO_CENTER_US, 1600, steering.SERVO_RIGHT_US))
    text = PAGE
    for key, value in (("__CENTER__", steering.SERVO_CENTER_US), ("__MIN__", steering.SERVO_MIN_US),
                       ("__MAX__", steering.SERVO_MAX_US), ("__TRACK__", steering.TRACK_CM),
                       ("__PRESETS__", presets), ("__WHEELBASE__", steering.WHEELBASE_CM)):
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
            self.send(snapshot())
        elif self.path == "/runs.csv":
            out = io.StringIO()
            if runs:
                writer = csv.DictWriter(out, fieldnames=list(runs[-1]), extrasaction="ignore")
                writer.writeheader()
                writer.writerows(runs)
            self.send(out.getvalue(), "text/csv")
        else:
            self.send({"error": "not found"}, code=404)

    def do_POST(self):
        try:
            length = int(self.headers.get("Content-Length") or 0)
            body = json.loads(self.rfile.read(length) or b"{}")
            reply = {}
            if self.path == "/drive":
                hold(int(body["press"]), body["duty"], body["diff"], body.get("track"))
            elif self.path == "/stop":
                release(int(body["press"]))
            elif self.path == "/servo":
                set_servo(float(body["us"]))
            elif self.path == "/release":
                release()
                if servo is not None:
                    servo.release()
            elif self.path == "/angle":
                reply = {"ok": save_angle(body)}
            elif self.path == "/delete-angle":
                angles.pop(int(body["us"]), None)
                ANGLES.write_text(json.dumps(angles))
            elif self.path == "/save":
                save(body)
            elif self.path == "/delete":
                runs.pop(int(body["i"]))
                SAVE.write_text(json.dumps(runs, indent=1))
            else:
                return self.send({"error": "not found"}, code=404)
            self.send(reply)
        except Exception as error:
            self.send({"error": str(error)}, code=400)


def main():
    with socket.socket() as probe:
        if probe.connect_ex(("127.0.0.1", config.WEB_PORT)) == 0:
            raise SystemExit("The car app is running (port %d). Stop it first:  pkill -f main.py" % config.WEB_PORT)
    server = ThreadingHTTPServer(("0.0.0.0", PORT), Handler)
    hardware.start()
    hardware.set_mode("straight_test")      # the Arduino's front-sensor stop is active in this mode
    hardware._steer_on_pi = wheels
    threading.Thread(target=drive_loop, daemon=True).start()
    print(f"Steering calibration: http://<pi-ip>:{PORT}  (Ctrl-C to quit)")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        release()
        hardware.stop()
        hardware.pump(None)
        if servo is not None:
            servo.release()


if __name__ == "__main__":
    main()
