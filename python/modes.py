"""Runs one mode at a time, started and stopped from the web page.

select(name) picks a mode (and stops whatever was running).
run() starts the selected mode in a background thread.
stop() ends it and stops the wheels.

Everything printed is also kept in a log the web page shows.
"""

import collections
import math
import sys
import threading
import time
import traceback

import car_link
import steering
import config
import hardware
import training_photos
import tuning

# name: (button label, what it does, moves the car by itself)
MODES = collections.OrderedDict([
    ("drive", ("Lane following", "", True)),
    ("merge_test", ("Merge test",
                    "Lane following with a scripted lane change: the car centres itself, "
                    "changes lane the chosen way, settles, and (out and back) returns. "
                    "Prints a report card per leg: time, peak heading, overshoot, settle. "
                    "Car in a lane with both lines in view. Obstacle avoidance is off.",
                    True)),
    ("web", ("Manual driving",
             "Drive with the buttons or WASD / arrow keys. Releasing stops the car.",
             False)),
    ("heading_align", ("Heading align",
                       "Spins in place until the car faces straight along the lane lines, "
                       "then stops. Needs both boundaries of the current lane in view. "
                       "Starts 3 s after Run.",
                       True)),
    ("turn_test", ("Turn test",
                   "Calibrates turning. Spins in place +/-20 deg three times each way, "
                   "then arcs, comparing encoder angle with camera heading. Prints the "
                   "effective wheel base to set as WHEEL_BASE_CM. Car on the floor in a "
                   "lane with both lines in view. Starts 3 s after Run.",
                   True)),
    ("straight_test", ("Straight-line test",
                       "Drives 100 cm with both wheels at the same PWM and no correction, "
                       "then prints how far each went. Car on the floor. "
                       "Starts 3 s after Run.",
                       True)),
    ("duty_test", ("Duty-cycle test",
                   "PROP THE CAR UP. Compares left/right wheel speed at each duty cycle "
                   "(about 30 s), then prints tables.",
                   True)),
    ("lidar_test", ("Lidar test",
                    "Prints front / back / left / right distances. The wheels don't move.",
                    False)),
    ("sensor_test", ("Sensor test",
                     "Prints the time-of-flight distance, the light level, and the lidar "
                     "distances. The wheels don't move.",
                     False)),
    ("motor1_test", ("Motor1",
                     "PROP THE CAR UP. Runs Motor1 (right command) forward and back. "
                     "Prints both encoder readings.",
                     True)),
    ("motor2_test", ("Motor2",
                     "PROP THE CAR UP. Runs Motor2 (left command) forward and back. "
                     "Prints both encoder readings.",
                     True)),
    ("one_motor", ("Single motor",
                   "Holds one wheel at the duty you choose, forward or back, until Stop; the other "
                   "wheel stays still. Raw PWM, no speed control. Prints both encoders. The wheel, "
                   "duty and direction can be changed while it runs.",
                   True)),
])

_lock = threading.RLock()
_selected = config.MODE if config.MODE in MODES else "web"
_running = None           # name of the mode running now, or None
_thread = None
_stop_event = None
_result = ""              # how the last run ended
_heartbeat = time.monotonic()
detail = ""               # one live status line from the running mode
stage = {}                # page banner: current manoeuvre stage + where the last lane change ended
_lane_left = False        # a lane change that way is available right now
_lane_right = False
_lane_request = None      # "left" or "right" from the page, not yet taken
_merge_test = {"direction": "right", "out_and_back": True, "stop_at_done": False}   # Merge test options from the page
_one_motor = {"wheel": "right", "duty": 60.0, "direction": "forward"}   # Single motor options from the page


# ---------------------------------------------------------------- log

class _Tee:
    """Send prints to the terminal and keep the last lines for the page."""

    def __init__(self, real):
        self.real = real
        self.lines = collections.deque(maxlen=400)
        self.next_id = 0
        self._partial = ""
        self._lock = threading.Lock()

    def write(self, text):
        self.real.write(text)
        with self._lock:
            parts = (self._partial + text).split("\n")
            self._partial = parts.pop()
            for line in parts:
                self.lines.append((self.next_id, line))
                self.next_id += 1
        return len(text)

    def flush(self):
        self.real.flush()

    def since(self, first_id):
        with self._lock:
            return [(i, line) for i, line in self.lines if i >= first_id], self.next_id

    def __getattr__(self, name):
        return getattr(self.real, name)


log = _Tee(sys.stdout)


def install_log():
    sys.stdout = log


# ---------------------------------------------------------------- control

def heartbeat():
    """The web page calls this while it is open."""
    global _heartbeat
    _heartbeat = time.monotonic()


def set_lane_availability(left, right):
    global _lane_left, _lane_right
    with _lock:
        _lane_left = bool(left)
        _lane_right = bool(right)


def lane_availability():
    with _lock:
        return _lane_left, _lane_right


def request_lane_change(direction):
    """Remember a Left or Right press. Only while lane following is running,
    and only when that side is available."""
    global _lane_request
    if direction not in ("left", "right"):
        return False
    with _lock:
        if _running not in ("drive", "merge_test"):
            return False
        if direction == "left" and not _lane_left:
            return False
        if direction == "right" and not _lane_right:
            return False
        _lane_request = direction
        return True


def set_merge_test_options(direction=None, out_and_back=None, stop_at_done=None):
    with _lock:
        if direction in ("left", "right"):
            _merge_test["direction"] = direction
        if isinstance(out_and_back, bool):
            _merge_test["out_and_back"] = out_and_back
        if isinstance(stop_at_done, bool):
            _merge_test["stop_at_done"] = stop_at_done
        return dict(_merge_test)


def set_one_motor_options(wheel=None, duty=None, direction=None):
    with _lock:
        if wheel in ("left", "right"):
            _one_motor["wheel"] = wheel
        if duty is not None:
            _one_motor["duty"] = max(0.0, min(100.0, float(duty)))
        if direction in ("forward", "back"):
            _one_motor["direction"] = direction
        return dict(_one_motor)


def one_motor_options():
    with _lock:
        return dict(_one_motor)


def merge_test_options():
    with _lock:
        return dict(_merge_test)


def take_lane_request():
    """The drive loop takes the press, once."""
    global _lane_request
    with _lock:
        direction = _lane_request
        _lane_request = None
        return direction


def status():
    with _lock:
        return {
            "selected": _selected,
            "running": _running,
            "result": _result,
            "detail": detail,
            "stage": dict(stage),
            "modes": [{"name": n, "label": m[0], "help": m[1], "moves": m[2]}
                      for n, m in MODES.items()],
        }


def manual_active():
    return _running == "web"


def select(name):
    global _selected, _result
    if name not in MODES:
        raise ValueError(f"unknown mode {name!r}")
    if _running is not None and _running != name:
        stop()              # not under _lock: the mode thread needs it to finish
    with _lock:
        _selected = name
        _result = ""


def run():
    global _running, _thread, _stop_event, _result, detail
    with _lock:
        if _running is not None:
            return
        name = _selected
        car_link.stop()
        sketch_name = "drive" if name == "merge_test" else name
        config.MODE = sketch_name   # the sketch reads this (e-stop, web timeout)
        hardware.set_mode(sketch_name)
        heartbeat()
        _stop_event = threading.Event()
        _running, _result, detail = name, "", ""
        stage.clear()
        _thread = threading.Thread(target=_run_mode, args=(name, _stop_event),
                                   name=f"mode-{name}", daemon=True)
        _thread.start()
    print(f"=== {MODES[name][0]}: started ===")


def stop():
    global _running, _result
    with _lock:
        if _running is None:
            car_link.stop()
            return
        name, thread, event = _running, _thread, _stop_event
        event.set()
    thread.join(timeout=5.0)
    car_link.stop()
    with _lock:
        if _running == name:
            _running = None
            _result = "stopped"
            config.MODE = "idle"
            hardware.set_mode("idle")
    print(f"=== {MODES[name][0]}: stopped ===")


def _run_mode(name, stop_event):
    global _running, _result
    result = "finished"
    photos_done = None
    try:
        if steering.STEERING_SERVO and name in ("heading_align", "turn_test"):
            print("This mode spins the car in place, which a servo-steered car cannot do. "
                  "Set STEERING_SERVO = False in steering.py to use it.")
            result = "not possible with servo steering"
        else:
            photos_done = training_photos.start(name, stop_event)
            _RUNNERS[name](stop_event)
        if stop_event.is_set():
            result = "stopped"
    except Exception:
        traceback.print_exc()
        result = "error (see log)"
    finally:
        car_link.stop()
        if photos_done is not None:
            photos_done.set()
        try:
            # Forget the learned lane width, horizon and tracked pair: the
            # idle view relocks on what is in front of the car now instead
            # of showing whatever a run taught it last.
            import vision
            vision.reset_lane_track()
        except Exception:
            pass
        with _lock:
            if _running == name and _stop_event is stop_event:
                _running = None
                _result = result
                config.MODE = "idle"
                hardware.set_mode("idle")
        if result != "stopped":
            print(f"=== {MODES[name][0]}: {result} ===")


def _watchdog():
    """Stop a self-driving mode if the web page goes away."""
    while True:
        time.sleep(0.25)
        name = _running
        if name and MODES[name][2]:
            if time.monotonic() - _heartbeat > config.WEB_HEARTBEAT_S:
                print(f"Web page lost for {config.WEB_HEARTBEAT_S:.0f} s: stopping.")
                stop()


# What the lane follower's inner loop is doing, for the page: wanted and measured turn rate (rad/s)
# and where the measurement comes from. Written by _run_drive, read by web.py.
turn_info = {"wanted": None, "measured": None, "source": "none"}


def start_watchdog():
    threading.Thread(target=_watchdog, name="mode-watchdog", daemon=True).start()

# ---------------------------------------------------------------- the modes

def _run_web(stop_event):
    print("Manual driving: hold a direction on the page.")
    stop_event.wait()


def _bend_duty_fraction(curvature):
    start = 1.0 / config.BEND_SLOW_RADIUS_CM
    tight = 1.0 / config.BEND_TIGHT_RADIUS_CM
    severity = max(0.0, min(1.0, (curvature - start) / (tight - start)))
    return 1.0 - severity * (1.0 - config.BEND_MIN_FRACTION)


def _run_drive(stop_event, script=None):
    """Lane following. script (see mergetest.py) may press Left/Right itself
    through request(now, planner, lane), watch every tick through
    observe(...), and end the run by setting finished."""
    global detail
    import lanepath
    import vision
    from controller import LaneFollower
    from corner import CornerTurn
    from launch import Launcher
    from lidar import Lidar
    from planner import CHANGE_LANE, IDLE, FOLLOW_LANE, SLOW, Planner

    import hardware
    from turnrate import TurnRate
    from motionmap import LaneMapPose, inertial
    local_pose = LaneMapPose()
    inertial.reset()
    planner = Planner()
    follower = LaneFollower()
    cornering = CornerTurn()
    launcher = Launcher()
    turn_rate = TurnRate()      # the turn rate the car is really making: gyro, camera as backup
    lidar = Lidar()
    vision.reset_lane_track()
    take_lane_request()
    set_lane_availability(False, False)
    go_at = time.monotonic() + config.DRIVE_START_DELAY_S
    print(f"Lane following starts in {config.DRIVE_START_DELAY_S:.0f} s. "
          f"Starting in lane {config.START_LANE}.")
    last_id = None
    last_print = 0.0
    lost_since = None
    gone_since = None               # when the camera last stopped seeing any lane
    seen_streak = 0                 # consecutive frames with a lane since then
    # Measured travel paces the planned path when localization is available.
    # Observe mode can still preview the path with the wheels stopped.
    odom_cm = 0.0
    previous_wheel_cm = None
    odom_t = time.monotonic()
    bend_fraction = 1.0
    applied_bend_fraction = 1.0
    bend_frames = 0                 # consecutive frames showing a bend/corner ahead (STOP_AT_BEND)
    advance_path = False
    rec = _Recorder() if config.RECORD_DRIVE else None
    merge_prev_phase, merge_t0, merge_dir = None, None, None   # for the page stage banner
    if script is None:
        # Measure every lane change (buttons or avoidance) and print a verdict.
        import mergetest
        script = mergetest.MergeTest(direction=None)

    while not stop_event.is_set():
        # Wait for a new camera frame (the camera sets the loop rate).
        wait_until = time.monotonic() + 0.3
        while not stop_event.is_set():
            frame_id, frame_time, lane, _ = vision.latest()
            if frame_id != last_id or time.monotonic() > wait_until:
                break
            time.sleep(0.005)
        if stop_event.is_set():
            break
        now = time.monotonic()
        if frame_id == last_id or now - frame_time > 0.3:
            lane = None            # no fresh frame: treat as no lane
        last_id = frame_id
        # After the lane has been gone a while (end of the tape, car picked up), a single frame
        # with a fit is a scrap, not the lane: 2026-12-06 the car stopped at the tape end, then
        # one-frame fits on the end of the tape restarted it and spun it 130 deg, and each one
        # reset the end-of-track timer. The lane is back when it holds for DRIVE_RESEEN_FRAMES.
        if lane is None:
            seen_streak = 0
            if gone_since is None:
                gone_since = now
        else:
            seen_streak += 1
            if (gone_since is not None and now - gone_since > config.LANE_LOST_TIMEOUT_S
                    and seen_streak < config.DRIVE_RESEEN_FRAMES):
                lane = None
            else:
                gone_since = None
        elapsed = now - odom_t
        wheel_cm = car_link.wheel_cm()
        wheel_fresh = now - car_link.telemetry.get("t", 0) <= config.IMU_MAX_AGE_S
        mapped = local_pose.update(lane, inertial.yaw(now), wheel_cm, wheel_fresh,
                                   planner.state == CHANGE_LANE or planner.avoiding)
        if config.POSE_FROM_ENCODERS:
            drive_tel = car_link.telemetry
        else:
            if mapped is not None and previous_wheel_cm is not None and config.BASE_DUTY_PCT > 0:
                ds = wheel_cm - previous_wheel_cm
                if abs(ds) <= config.CAR_LENGTH_CM:
                    odom_cm += ds * math.cos(mapped.heading)
            elif advance_path:
                odom_cm += config.NOMINAL_SPEED_CMPS * applied_bend_fraction * elapsed
            drive_tel = {"left_dist": odom_cm, "right_dist": odom_cm,
                         "estop": car_link.telemetry.get("estop")}
        previous_wheel_cm = wheel_cm if wheel_fresh else None
        odom_t = now

        if planner.state == IDLE and now >= go_at:
            planner.start()
            print("Lane following: GO")
        obstacles = lidar.read()
        # Camera obstacles: the nearest one in each lane, as (forward_cm, lane_pos).
        ahead = {}
        cam_time, cam_obstacles = vision.latest_obstacles()
        if now - cam_time >= config.CAMERA_OBSTACLE_STALE_S:
            cam_obstacles = ()
        for o in cam_obstacles:
            if o.lane_index is None or o.forward_cm is None:
                continue
            best = ahead.get(o.lane_index)
            if best is None or o.forward_cm < best[0]:
                ahead[o.lane_index] = (o.forward_cm, o.lane_pos)
        # Tell the detector where the pose says the car is across the course, so a lone tape line is
        # read as the edge of the lane the car is actually in (see lane_detector._locate).
        if cornering.active:
            hint = None
        elif mapped is not None:
            hint = mapped.x / config.LANE_WIDTH_TRUE_CM
        elif planner.state in (FOLLOW_LANE, SLOW):
            hint = planner.lane_index + 0.5
        else:
            hint = None
        vision.set_lane_hint(hint)
        request = take_lane_request()
        if script is not None:
            request = script.request(now, planner, lane) or request
        if request and planner.state in (IDLE, FOLLOW_LANE, SLOW):
            planner.request(request)
        state, speed, target = planner.update(lane, obstacles, drive_tel, ahead=ahead,
                                              yaw_rate=turn_rate.rate, objects=cam_obstacles,
                                              wheel_cm=wheel_cm, mapped=mapped, turn_command=follower.turn_target)
        # Duty slider at 0: observe. Everything runs as if driving, and only the wheel command
        # below is zeroed. `speed` from the planner is a drive level (1 = base duty).
        observe = config.BASE_DUTY_PCT <= 0.0
        level = speed if speed > 0 else 0.0
        if (planner.state != IDLE and level > 0 and config.DRIVE_RAMP_S > 0
                and not config.LAUNCH_ENABLED):     # the launch ramp replaces this one
            # Ease into the drive: the caster swings the nose hardest when the
            # car lurches off from rest, and the controller cannot catch that.
            ramp = min(1.0, (now - go_at) / config.DRIVE_RAMP_S)
            level *= config.DRIVE_RAMP_START + (1.0 - config.DRIVE_RAMP_START) * max(0.0, ramp)
        base_duty = config.BASE_DUTY_PCT * level
        if lane is not None:
            wanted_fraction = _bend_duty_fraction(lane.bend_curvature)
            bend_fraction = min(wanted_fraction, bend_fraction + config.BEND_RELEASE_PER_S * elapsed)
        # Stop short of a bend or corner instead of driving it (short test straights).
        if config.STOP_AT_BEND and lane is not None and planner.state in (FOLLOW_LANE, SLOW, CHANGE_LANE) \
                and not planner.avoiding and not cornering.active:
            short = lane.ahead_cm is not None and lane.ahead_cm < config.STOP_AT_BEND_AHEAD_CM
            tight = lane.bend_curvature >= 1.0 / max(config.STOP_AT_BEND_RADIUS_CM, 1.0)
            corner_near = lane.corner is not None and lane.corner.distance_cm < config.STOP_AT_BEND_AHEAD_CM
            bend_frames = bend_frames + 1 if (short or tight or corner_near) else 0
            if bend_frames >= config.STOP_AT_BEND_FRAMES:
                car_link.set_wheel_speeds(0.0, 0.0)
                why = (f"corner {lane.corner.distance_cm:.0f} cm ahead" if corner_near
                       else f"tape ends {lane.ahead_cm:.0f} cm ahead" if short
                       else f"bend of radius {1.0 / max(lane.bend_curvature, 1e-6):.0f} cm ahead")
                detail = f"stopped: {why}"
                print(f"Lane following: stopped, {why} (STOP_AT_BEND)")
                break
        elif lane is not None:
            bend_frames = 0
        # Slow without dropping below the configured motor breakaway threshold.
        bend_duty = max(min(base_duty, config.DUTY_MIN_PCT), base_duty * bend_fraction)
        applied_bend_fraction = bend_duty / base_duty if base_duty > 0 else 1.0
        base_duty = bend_duty
        # The nominal speed only turns path curvature into a wanted turn rate.
        nominal = config.NOMINAL_SPEED_CMPS * applied_bend_fraction if level > 0 else 0.0
        # Which turn rate is the car making? Gyro first, camera as backup; the gyro's rest offset
        # is learned while the wheels are stopped (before GO, or observing).
        still = planner.state == IDLE or observe or base_duty <= 0.0
        measured = turn_rate.update(hardware.imu, follower.camera_turn_rate(now), still, now,
                                    compare=(planner.state in (FOLLOW_LANE, SLOW) and not planner.avoiding
                                             and lane is not None and lane.lane_confirmed))
        set_lane_availability(planner.left_available, planner.right_available)
        # Lane changes steer harder or softer by the page's Merge slider
        # (with the planned path on, the slider sets the path length instead).
        merge_blend = planner.merge_steering_blend()
        merge_lane = planner.merge_tracking_lane()
        gain_scale = config.MERGE_SHARPNESS if merge_blend and planner.path is None else 1.0
        forward_speed = 0.5 * (car_link.telemetry["left_speed"] + car_link.telemetry["right_speed"])
        was_cornering = cornering.active
        turn = cornering.update(
            lane, car_link.telemetry, measured, turn_rate.source, elapsed,
            # The corner has its own duty; the bend slowdown would take it below what turns.
            base_duty=0.0 if observe else config.BASE_DUTY_PCT * level,
            moving=advance_path and not observe,
            allowed=planner.state in (FOLLOW_LANE, SLOW) and not follower.lane_lost
                    and not config.STOP_AT_BEND,
            steer=follower._turn_wheels, lane_index=planner.lane_index)
        planner.cornering = cornering.active
        if was_cornering and not cornering.active and turn is None:
            follower.reset()                # back to the camera, with a fresh lock on the new lane
            bend_fraction = 1.0
        left, right = turn if turn is not None else follower.update(
            lane, nominal, target, telemetry=drive_tel, now=now, relock=planner.relock,
            gain_scale=gain_scale, merge_blend=merge_blend,
            turn_meas=measured, base_duty=base_duty, merge_lane=merge_lane,
            relock_shift=planner.relock_shift,
            mapped=mapped, forward_speed=max(0.0, min(config.WEB_MAX_SPEED, forward_speed)),
            gyro_yaw_rate=measured if turn_rate.source == "imu" else None)
        sharp = planner.turn_wheels(follower._turn_wheels, measured, 0.0 if observe else base_duty, elapsed)
        if sharp is not None:
            left, right = sharp
            follower.turn_target = planner.turn_command
        if observe or base_duty <= 0.0:
            launcher.reset()
        elif sharp is not None or (turn is not None and cornering.rotating):
            # A turn adds its own duty when the car is stuck. The launch ramp would instead drive
            # both wheels forward, at the box or past the corner.
            launcher.skip(car_link.telemetry)
        else:
            left, right = launcher.apply(left, right, car_link.telemetry, elapsed)
            if launcher.holding:
                follower.hold_turn()
                cornering.hold_turn()
        if steering.STEERING_SERVO:
            # The two places that turned by driving one wheel become full-lock arcs: both wheels
            # take the outer wheel's duty (with its stall boost) and the servo does the turning.
            if sharp is not None and planner.turn_command and planner.phase != "straight":
                follower.servo = 1.0 if planner.turn_command > 0 else -1.0
                left = right = max(left, right)
            elif sharp is None and turn is not None and cornering.rotating:
                # Steer the corner at the wanted rotation rate, not full lock: the arc radius is then
                # speed / rate (Ackermann: tan(delta) = omega * wheelbase / v), so a slower corner duty or a
                # higher CORNER_RATE tightens it. The gyro shortfall adds a little more lock (2026-12-08).
                v = max(15.0, forward_speed)
                wanted = max(0.0, getattr(cornering, "_rotation_rate", config.CORNER_RATE))
                delta = math.atan(wanted * steering.WHEELBASE_CM / v)
                lock = math.radians(steering.MAX_STEER_RIGHT_DEG if cornering.direction > 0 else steering.MAX_STEER_LEFT_DEG)
                frac = delta / max(lock, 1e-3)
                if measured is not None:
                    frac += steering.CORNER_SERVO_KFB * (wanted - abs(measured))
                frac = max(0.0, min(1.0, frac))
                follower.servo = -frac if cornering.direction > 0 else frac
                left = right = max(left, right)
        if planner.stop_reason:
            left = right = level = 0.0
        # While ramping up from rest the car is not travelling yet.
        advance_path = level > 0.0 and not launcher.holding and (observe or left > 0.0 or right > 0.0)
        if observe or base_duty <= 0.0:
            car_link.set_duty(0.0, 0.0)             # left/right stay as "what it would send"
        else:
            # The right motor gives nothing below ~55-60 % (PCB pin 9 path, 2026-12-05): a small
            # positive ask is raised to a duty it can act on, so the turn-rate loop sees a response
            # instead of a dead zone followed by a lurch. 0 stays 0 (one-wheel turns).
            if steering.STEERING_SERVO:
                # No per-wheel floors: they existed to keep a wheel difference honest.
                car_link.set_steered_duty(left, right, follower.servo)
            else:
                if 0.0 < right < config.RIGHT_DUTY_FLOOR_PCT:
                    right = config.RIGHT_DUTY_FLOOR_PCT
                if 0.0 < left < config.LEFT_DUTY_FLOOR_PCT:
                    left = config.LEFT_DUTY_FLOOR_PCT
                car_link.set_duty(left, right)
        turn_info.update(wanted=follower.turn_target, measured=turn_rate.rate, source=turn_rate.source)
        if (config.PLAN_SHOW and planner.state != IDLE and turn is None
                and (not follower.lane_lost or follower.aim is not None)):
            # Share the followed path with the vision thread for the overlays.
            pose = follower.pose
            odom = 0.5 * (float(drive_tel.get("left_dist", 0.0)) + float(drive_tel.get("right_dist", 0.0)))
            pts, look, edges = lanepath.vehicle_plan(
                planner.path, odom, pose.x if pose.locked else 0.0,
                pose.theta if pose.locked else 0.0, config.PURE_PURSUIT_LOOKAHEAD_CM)
            if follower.aim is not None:
                look = list(follower.aim)       # exactly what the controller steers at
            lanepath.publish({"t": time.monotonic(), "pts": pts, "look": look, "edges": edges,
                              "state": planner.state, "phase": planner.phase,
                              "length_cm": planner.path.length if planner.path else 0.0,
                              "observe": observe,
                              "hud": {"pose_x": pose.x, "pose_theta": pose.theta,
                                      "target": follower.target, "trim": follower.trim,
                                      "omega": follower.omega, "kappa": follower.kappa,
                                      "left": left, "right": right}})
        elif follower.lane_lost or turn is not None:
            lanepath.publish(None)
        if rec is not None and planner.state != IDLE:
            rec.add(frame_id, lane, follower, planner.state, left, right, turn_rate, cornering)
        if planner.stop_reason:
            detail = f"stopped: {planner.stop_reason}"
            print(detail)
            break
        if cornering.failed:
            car_link.set_wheel_speeds(0.0, 0.0)
            detail = f"stopped: corner failed, {cornering.message}"
            break
        if script is not None:
            script.observe(now, planner, lane, follower, left, right)
            if script.finished:
                car_link.set_wheel_speeds(0.0, 0.0)
                detail = f"merge test: {script.status}"
                break

        # The run ends when the lane stays gone: the tape ran out, or the car
        # was picked up. Otherwise it would sit and resume when lines reappear.
        if planner.state != IDLE and lane is None and not cornering.active and not (mapped and merge_lane is not None):
            if lost_since is None:
                lost_since = now
            elif now - lost_since > config.DRIVE_END_LOST_S:
                car_link.set_wheel_speeds(0.0, 0.0)
                detail = (f"end of track: no lane for {config.DRIVE_END_LOST_S:.1f} s "
                          f"| lane {planner.lane_index}")
                print("Lane following: no lane for "
                      f"{config.DRIVE_END_LOST_S:.1f} s, stopping (end of track).")
                break
        else:
            lost_since = None

        if planner.state == IDLE:
            state = f"starting in {max(0.0, go_at - now):.1f} s"
        elif cornering.active:
            state = cornering.status
        elif follower.lane_lost and speed > 0:
            state = "LANE_LOST"
        seen = "no lane" if lane is None else \
            f"off {lane.offset:+.1f} cm, head {lane.heading:+.2f}"
        pose = follower.pose
        pose_txt = (f"pose x {pose.x:+.1f} cm th {pose.theta:+.2f}"
                    if pose.locked else "pose unlocked")
        front = "---" if planner.front == float("inf") else f"{planner.front:.0f} cm"
        if ahead:
            front += " cam " + " ".join(f"L{i}:{d:.0f}" for i, (d, _) in sorted(ahead.items()))
        if lane is not None and lane.ahead_cm is not None:
            front += f" | tape {lane.ahead_cm:.0f} cm"
        changing = f" {planner.change_direction} {planner.phase}" if planner.phase else ""
        if script is not None and not getattr(script, "passive", False):
            changing += f" [{script.status}]"
        if observe and planner.state != IDLE:
            changing += " [observe: wheels off]"
        if launcher.holding:
            changing += f" [starting: duty {launcher.duty:.0f}%]"
        if applied_bend_fraction < 0.99:
            changing += f" [bend duty {base_duty:.0f}%]"
        got = "none" if turn_rate.rate is None else f"{turn_rate.rate:+.2f} ({turn_rate.source})"
        rates = f"turn want {follower.turn_target:+.2f} got {got} rad/s"
        if planner.avoiding:
            changing += f" avoiding (home lane {planner.home_lane})"
        detail = (f"lane {planner.lane_index} | {state}{changing} | {seen} | "
                  f"{pose_txt} | {rates} trim {follower.trim:+.1f} | "
                  f"rejected {follower.rejected} | "
                  f"duty L {left:.0f} R {right:.0f} % | front {front}")
        # Stage banner for the page: which part of the manoeuvre the planner is in, plus
        # where the last lane change was declared done (camera vs pose) to tune against.
        phase = planner.phase
        if phase and merge_prev_phase is None:
            merge_t0 = now
        if phase:
            merge_dir = planner.change_direction
        if merge_prev_phase == "settle" and phase is None and planner.state != IDLE:
            stage["last_merge"] = {
                "direction": merge_dir, "lane": planner.lane_index,
                "camera_cm": None if lane is None else round(lane.offset, 1),
                "camera_lane": None if lane is None else lane.lane_index,
                "pose_cm": round(pose.x, 1) if pose.locked else None,
                "time_s": None if merge_t0 is None else round(now - merge_t0, 1)}
            merge_t0 = None
        merge_prev_phase = phase
        if cornering.active:
            stage_name = "CORNER"
        elif phase:
            stage_name = f"MERGE {str(planner.change_direction).upper()}: {phase}"
        elif planner.state == IDLE:
            stage_name = "waiting"
        elif follower.lane_lost and speed > 0:
            stage_name = "LANE LOST"
        else:
            stage_name = f"FOLLOWING lane {planner.lane_index}"
        stage.update(name=stage_name, lane=planner.lane_index,
                     camera_cm=None if lane is None else round(lane.offset, 1),
                     camera_lane=None if lane is None else lane.lane_index,
                     pose_cm=round(pose.x, 1) if pose.locked else None)
        if now - last_print > 0.5:
            last_print = now
            print(detail)
    set_lane_availability(False, False)
    take_lane_request()
    turn_info.update(wanted=None, measured=None, source="none")
    lanepath.publish(None)



def _run_merge_test(stop_event):
    import mergetest
    opts = merge_test_options()
    auto = config.AUTO_AVOID
    config.AUTO_AVOID = False       # an obstacle must not start its own change mid-test
    try:
        _run_drive(stop_event, script=mergetest.MergeTest(**opts))
    finally:
        config.AUTO_AVOID = auto


def _run_heading_align(stop_event):
    """Spin until camera heading is ~0 (nose parallel to the lane), then stop."""
    global detail
    import vision

    vision.reset_lane_track()
    go_at = time.monotonic() + config.DRIVE_START_DELAY_S
    print(f"Heading align starts in {config.DRIVE_START_DELAY_S:.0f} s. "
          "Point the camera at the red and yellow lines.")
    last_id = None
    last_print = 0.0
    heading = None
    good_since = None
    lost_since = None
    done = False

    while not stop_event.is_set():
        wait_until = time.monotonic() + 0.3
        while not stop_event.is_set():
            frame_id, frame_time, lane, _ = vision.latest()
            if frame_id != last_id or time.monotonic() > wait_until:
                break
            time.sleep(0.005)
        if stop_event.is_set():
            break
        now = time.monotonic()
        if frame_id == last_id or now - frame_time > 0.3:
            lane = None
        last_id = frame_id

        if now < go_at:
            car_link.set_wheel_speeds(0.0, 0.0)
            detail = f"starting in {max(0.0, go_at - now):.1f} s"
            if now - last_print > 0.5:
                last_print = now
                print(detail)
            continue

        if done:
            car_link.set_wheel_speeds(0.0, 0.0)
            detail = (f"aligned | head {heading:+.2f} rad "
                      f"({heading * 57.3:+.0f} deg)")
            break

        # Prefer both boundaries: vanishing-point heading is much more reliable then.
        if lane is not None and lane.left_lane_exists and lane.right_lane_exists:
            raw = max(-config.LANE_MAX_HEADING,
                      min(config.LANE_MAX_HEADING, lane.heading))
            if heading is None:
                heading = raw
            else:
                a = config.HEADING_ALIGN_FILTER
                heading = (1.0 - a) * heading + a * raw
            lost_since = None
        else:
            if lost_since is None:
                lost_since = now
            if lost_since is not None and now - lost_since > config.HEADING_ALIGN_LOST_S:
                car_link.set_wheel_speeds(0.0, 0.0)
                detail = "LANE_LOST — need both red and yellow lines"
                if now - last_print > 0.5:
                    last_print = now
                    print(detail)
                # Keep waiting; user can re-aim the car. Don't exit as failed.
            else:
                car_link.set_wheel_speeds(0.0, 0.0)
                detail = "waiting for both lane lines"
            continue

        if abs(heading) <= config.HEADING_ALIGN_DONE:
            if good_since is None:
                good_since = now
            car_link.set_wheel_speeds(0.0, 0.0)
            if now - good_since >= config.HEADING_ALIGN_SETTLE_S:
                done = True
                print(f"Heading align: done (head {heading:+.3f} rad).")
            detail = (f"settling | head {heading:+.2f} rad "
                      f"({heading * 57.3:+.0f} deg)")
        else:
            good_since = None
            # heading > 0 (nose right of lane) -> spin left: left back, right forward.
            spin = max(-config.HEADING_ALIGN_MAX_SPEED,
                       min(config.HEADING_ALIGN_MAX_SPEED,
                           config.HEADING_ALIGN_KP * heading))
            left, right = -spin, spin
            car_link.set_wheel_speeds(left, right)
            detail = (f"aligning | head {heading:+.2f} rad "
                      f"({heading * 57.3:+.0f} deg) | "
                      f"L {left:+.1f} R {right:+.1f} cm/s")

        if now - last_print > 0.5:
            last_print = now
            print(detail)

    car_link.set_wheel_speeds(0.0, 0.0)


class _Recorder:
    """Saves each lane-following frame (raw JPEG) and a CSV of what the car
    measured and commanded, in runs/drive-<date-time>/ next to python/."""

    def __init__(self):
        import os
        import cv2
        self.cv2 = cv2
        base = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "runs")
        self.dir = os.path.join(base, time.strftime("drive-%Y%m%d-%H%M%S"))
        os.makedirs(self.dir, exist_ok=True)
        import json
        with open(os.path.join(self.dir, "settings.json"), "w", encoding="utf-8") as settings:
            json.dump(tuning.snapshot(), settings, indent=2)
        self.csv = open(os.path.join(self.dir, "log.csv"), "w")
        self.csv.write("t,frame,file,seen,offset_cm,heading_rad,left_line,right_line,"
                       "state,turn,rejected,duty_left,duty_right,"
                       "turn_wanted,turn_measured,turn_source,turn_gyro,turn_camera,gyro_bias,duty_diff,"
                       "left_dist,right_dist,corner_phase,corner_to_turn,corner_turned_deg,"
                       "corner_seen_cm,corner_seen_dir\n")
        self.t0 = time.monotonic()
        self.count = 0
        self.last_saved = None
        print(f"Recording this run to {self.dir}")

    def add(self, frame_id, lane, follower, state, left, right, turn_rate, cornering):
        import vision
        name = ""
        if frame_id != self.last_saved and self.count < config.RECORD_MAX_FRAMES:
            fid, frame = vision.latest_frame()
            if frame is not None and fid == frame_id:
                name = f"f{self.count:05d}.jpg"
                self.cv2.imwrite(f"{self.dir}/{name}", frame,
                                 [int(self.cv2.IMWRITE_JPEG_QUALITY), 85])
                self.count += 1
                self.last_saved = frame_id
        if lane is None:
            lane_cols = "0,,,,"
        else:
            lane_cols = (f"1,{lane.offset:.4f},{lane.heading:.4f},"
                         f"{int(lane.left_lane_exists)},{int(lane.right_lane_exists)}")

        def num(v, fmt):
            return "" if v is None else format(v, fmt)

        cam = follower.camera_turn_rate(time.monotonic())
        sight = None if lane is None else lane.corner
        self.csv.write(f"{time.monotonic() - self.t0:.3f},{frame_id},{name},{lane_cols},"
                       f"{state},{follower.omega:.3f},{follower.rejected},{left:.2f},{right:.2f},"
                       f"{follower.turn_target:.3f},{num(turn_rate.rate, '.3f')},{turn_rate.source},"
                       f"{num(turn_rate.raw, '.3f')},{num(cam, '.3f')},{turn_rate.bias:.4f},"
                       f"{follower.turn_diff:.2f},"
                       f"{car_link.telemetry['left_dist']:.1f},{car_link.telemetry['right_dist']:.1f},"
                       f"{cornering.phase or ''},{cornering.to_turn:.1f},{cornering.turned * 57.2958:.1f},"
                       f"{'' if sight is None else format(sight.distance_cm, '.1f')},"
                       f"{'' if sight is None else sight.direction}\n")
        self.csv.flush()


def _run_turn_test(stop_event):
    import turntest

    def show(text):
        global detail
        detail = text

    turntest.run(stop_event, on_progress=show)


def _run_straight(stop_event):
    import straightlinetest
    straightlinetest.reset()
    while not stop_event.is_set() and not straightlinetest.is_done():
        straightlinetest.loop()


def _run_duty(stop_event):
    import dutycycletest
    dutycycletest.reset(stop_event)
    dutycycletest.loop()


def _run_lidar(stop_event):
    import lidartest
    while not stop_event.is_set():
        lidartest.loop()


def _run_sensors(stop_event):
    import benchtest
    benchtest.sensor_loop(stop_event)


def _run_motor1(stop_event):
    import benchtest
    benchtest.motor_loop(stop_event, "motor1")


def _run_motor2(stop_event):
    import benchtest
    benchtest.motor_loop(stop_event, "motor2")


def _run_one_motor(stop_event):
    """One wheel at a raw duty until Stop. The sketch stops the wheels if no command
    arrives for CMD_TIMEOUT_MS, so the duty is resent every 0.1 s and follows the page."""
    global detail
    last_print = 0.0
    last = None
    while not stop_event.is_set():
        opts = one_motor_options()
        duty = opts["duty"] * (1.0 if opts["direction"] == "forward" else -1.0)
        left, right = (duty, 0.0) if opts["wheel"] == "left" else (0.0, duty)
        car_link.set_duty(left, right)
        now = time.monotonic()
        if (opts["wheel"], duty) != last:
            last = (opts["wheel"], duty)
            print(f"Single motor: {opts['wheel']} wheel at {duty:+.0f} % duty")
        if now - last_print >= 0.5:
            last_print = now
            t = car_link.telemetry
            detail = (f"{opts['wheel']} wheel {duty:+.0f} % | "
                      f"left {t.get('left_dist', 0.0):.1f} cm {t.get('left_speed', 0.0):+.1f} cm/s | "
                      f"right {t.get('right_dist', 0.0):.1f} cm {t.get('right_speed', 0.0):+.1f} cm/s")
            print(detail)
        stop_event.wait(0.1)
    car_link.stop()


_RUNNERS = {
    "web": _run_web,
    "drive": _run_drive,
    "merge_test": _run_merge_test,
    "heading_align": _run_heading_align,
    "turn_test": _run_turn_test,
    "straight_test": _run_straight,
    "duty_test": _run_duty,
    "lidar_test": _run_lidar,
    "sensor_test": _run_sensors,
    "motor1_test": _run_motor1,
    "motor2_test": _run_motor2,
    "one_motor": _run_one_motor,
}
