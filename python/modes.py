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

if not config.WHEEL_ENCODERS_ENABLED:
    # Distance-based manoeuvres and encoder calibration require measured travel.
    for name in ("drive", "merge_test", "straight_test", "duty_test"):
        del MODES[name]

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


def _middle_for(planner):
    """The middle of the white lines, only while plainly following the lane it was worked out for."""
    import vision
    from planner import FOLLOW_LANE, SLOW
    if planner.state not in (FOLLOW_LANE, SLOW):
        return None
    middle = vision.latest_middle()
    return middle if middle is not None and middle["lane"] == planner.lane_index else None


def _bend_for(planner):
    """The lane middle laid down for a bend (vision.latest_bend), on the same terms as _middle_for."""
    import vision
    from planner import FOLLOW_LANE, SLOW
    if planner.state not in (FOLLOW_LANE, SLOW):
        return None
    bend = vision.latest_bend()
    return bend if bend is not None and bend["lane"] == planner.lane_index else None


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
            vision.set_obstacle_memory(())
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


def _outer_edge_recovery(lane, lane_index):
    """How strongly the car needs to steer away from a visible outer tape."""
    if lane is None or lane.lane_index != lane_index:
        return 0.0
    if lane_index == 0 and lane.left_lane_exists:
        side = -1
    elif lane_index == config.LANE_COUNT - 1 and lane.right_lane_exists:
        side = 1
    else:
        return 0.0
    half_car = max(config.CAR_WIDTH_CM, config.WHEEL_BASE_CM + config.CAR_WHEEL_WIDTH_CM) / 2
    clearance = max(0.0, config.LANE_WIDTH_TRUE_CM / 2 - half_car)
    outward = side * lane.offset
    outward += config.OUTER_TAPE_LOOKAHEAD_CM * max(0.0, side * math.sin(lane.heading))
    return min(1.0, max(0.0, (outward - clearance) / config.OUTER_TAPE_RECOVERY_SPAN_CM))


def _run_drive(stop_event, script=None):
    """Lane following. script (see mergetest.py) may press Left/Right itself
    through request(now, planner, lane), watch every tick through
    observe(...), and end the run by setting finished."""
    global detail
    import lanepath
    import vision
    from controller import LaneFollower
    from corner import CornerTurn
    from ackermann import GyroTrim
    from launch import BendThrottle, Launcher, ObstacleThrottle, StallBoost
    from lidar import lidar
    from lidar_map import LidarMap
    from planner import CHANGE_LANE, IDLE, FOLLOW_LANE, SLOW, Planner, mapped_obstacle_lanes
    from obstacle_memory import ObstacleMemory

    import hardware
    from turnrate import TurnRate
    from motionmap import LaneMapPose, inertial
    local_pose = LaneMapPose()
    inertial.reset()
    planner = Planner()
    follower = LaneFollower()
    cornering = CornerTurn()
    launcher = Launcher()
    obstacle_throttle = ObstacleThrottle()
    stall_boost = StallBoost()
    bend_throttle = BendThrottle()
    obstacle_memory = ObstacleMemory()
    trim = GyroTrim()
    turn_rate = TurnRate()
    lidar_map = LidarMap()
    vision.reset_lane_track()
    take_lane_request()
    set_lane_availability(False, False)
    go_at = time.monotonic() + config.DRIVE_START_DELAY_S
    print(f"Lane following starts in {config.DRIVE_START_DELAY_S:.0f} s. "
          f"Starting in lane {config.START_LANE}.")
    last_id = None
    last_print = 0.0
    lost_since = None
    tape_end_frames = 0             # frames in a row with both tapes seen and a short reach
    tape_end_at = None              # odometer reading at which the tape ends (stop there)
    gone_since = None               # when the camera last stopped seeing any lane
    seen_streak = 0                 # consecutive frames with a lane since then
    # Measured travel paces the planned path when localization is available.
    # Observe mode can still preview the path with the wheels stopped.
    odom_cm = 0.0
    previous_wheel_cm = None
    odom_t = time.monotonic()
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
                                   planner.state == CHANGE_LANE or planner.avoiding,
                                   camera=planner.camera_rule())
        if config.POSE_FROM_ENCODERS:
            drive_tel = car_link.telemetry
        else:
            if mapped is not None and previous_wheel_cm is not None and config.BASE_DUTY_PCT > 0:
                ds = wheel_cm - previous_wheel_cm
                if abs(ds) <= config.CAR_LENGTH_CM:
                    odom_cm += ds * math.cos(mapped.heading)
            elif advance_path:
                odom_cm += config.NOMINAL_SPEED_CMPS * elapsed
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
        camera_fresh = now - cam_time < config.CAMERA_OBSTACLE_STALE_S
        if not camera_fresh:
            cam_obstacles = ()
        two_tapes = (camera_fresh and lane is not None and lane.lane_confirmed
                     and lane.left_lane_exists and lane.right_lane_exists)
        cam_obstacles = obstacle_memory.update(
            cam_obstacles, None if cornering.active or follower.bend_used else mapped, cam_time,
            learn=two_tapes and abs(mapped.heading if mapped else math.inf) < 0.15,
            view_clear=two_tapes)
        scan_t, scan = lidar.scan()
        lidar_points = lidar.points(scan, aligned=True)
        map_pose = None if cornering.active or follower.bend_used else mapped
        mapped_scan = lidar_map.update(scan_t, lidar_points, map_pose if config.LIDAR_MOUNT is not None else None, now)
        boxes = tuple({**box, "lidar_checked": lidar_map.corroborates(box["corners"], lidar_points)}
                      for box in obstacle_memory.diagram)
        vision.set_obstacle_memory(boxes, mapped_scan)
        for o in cam_obstacles:
            # A blob cut off at a side edge of the image has no usable range (2026-12-13 run 193143:
            # a chair off the track read 12 cm in the destination lane and stopped the weave).
            if o.forward_cm is None or (o.lane_index is None and o.map_box is None) or (
                    o.clipped and not o.clipped_bottom and o.area < getattr(config, "OBSTACLE_NEAR_AREA_PX", 3000)):
                continue
            # 2026-12-14: a box is filed under every lane its width reaches into, not only the lane of
            # its centre (a box on a line, or a barrier across two lanes, blocks both).
            lanes = mapped_obstacle_lanes(o) if o.map_box else {o.lane_index}
            if o.map_box is None and o.lane_pos is not None:
                # ... less the sideways uncertainty at that range, so a box that merely kisses a line does not claim
                # the lane beyond it (run 021755 replay: the first box claimed lane 0 and no side was free).
                reach = max(0.0, o.half_width_cm - max(3.0, getattr(config, 'AVOID_LATERAL_ERR_FRAC', 0.05) * o.forward_cm))
                half = reach / config.LANE_WIDTH_TRUE_CM
                for edge in (o.lane_pos - half, o.lane_pos + half):
                    if -0.2 <= edge <= config.LANE_COUNT + 0.2:
                        lanes.add(int(min(config.LANE_COUNT - 1, max(0, math.floor(edge)))))
            for lane_i in lanes:
                best = ahead.get(lane_i)
                if best is None or o.forward_cm < best[0]:
                    ahead[lane_i] = (o.forward_cm, o.lane_pos)
        # Tell the detector where the pose says the car is across the course, so a lone tape line is
        # read as the edge of the lane the car is actually in (see lane_detector._locate).
        if cornering.active or follower.bend_used:
            hint = None
        elif mapped is not None:
            hint = mapped.x / config.LANE_WIDTH_TRUE_CM
        elif planner.state in (FOLLOW_LANE, SLOW):
            hint = planner.lane_index + 0.5
        else:
            hint = None
        tracking_lane = None
        if not cornering.active and planner.state in (FOLLOW_LANE, SLOW):
            tracking_lane = planner.lane_index
        elif not cornering.active and planner.phase == "settle":
            tracking_lane = planner.merge_tracking_lane()
        vision.set_lane_hint(hint, tracking_lane, cornering.outside_side)
        request = take_lane_request()
        if script is not None:
            request = script.request(now, planner, lane) or request
        if request and planner.state in (IDLE, FOLLOW_LANE, SLOW):
            planner.request(request)
        measured = turn_rate.update(
            hardware.imu, follower.camera_turn_rate(now), not advance_path or config.BASE_DUTY_PCT <= 0, now,
            compare=(planner.state in (FOLLOW_LANE, SLOW) and not planner.avoiding
                     and lane is not None and lane.lane_confirmed))
        state, speed, target = planner.update(lane, obstacles, drive_tel, ahead=ahead,
                                              yaw_rate=measured, objects=cam_obstacles,
                                              wheel_cm=wheel_cm, mapped=mapped, turn_command=follower.turn_target,
                                              obstacle_frame=cam_time)
        # Duty slider at 0: observe. Everything runs as if driving, and only the wheel command
        # below is zeroed. `speed` from the planner is a drive level (1 = base duty).
        observe = config.BASE_DUTY_PCT <= 0.0
        level = speed if speed > 0 else 0.0
        # The least duty that still moves the car. Slowing down (not stopping) stays above it.
        move_duty = min(config.BASE_DUTY_PCT, config.MOVE_DUTY_MIN_PCT)
        if level > 0 and config.BASE_DUTY_PCT > 0:
            level = max(level, move_duty / config.BASE_DUTY_PCT)
        if (planner.state != IDLE and level > 0 and config.DRIVE_RAMP_S > 0
                and not config.LAUNCH_ENABLED):     # the launch ramp replaces this one
            # Ease into the drive: the caster swings the nose hardest when the
            # car lurches off from rest, and the controller cannot catch that.
            ramp = min(1.0, (now - go_at) / config.DRIVE_RAMP_S)
            level *= config.DRIVE_RAMP_START + (1.0 - config.DRIVE_RAMP_START) * max(0.0, ramp)
        base_duty = config.BASE_DUTY_PCT * level
        forward_speed = 0.5 * (car_link.telemetry["left_speed"] + car_link.telemetry["right_speed"])
        # 2026-12-10 (user): no braking for the box while changing lane round it (TURN_KEEP_SPEED);
        # an infinite distance also resets the throttle. The planner's own too-close stops still apply.
        keep_speed = getattr(config, "TURN_KEEP_SPEED", 0) and planner.state == CHANGE_LANE
        close_duty = obstacle_throttle.apply(
            base_duty if wheel_fresh else 0.0,
            float("inf") if keep_speed else planner.approach_distance, forward_speed, elapsed)
        if close_duty is not None:
            base_duty = close_duty
        sharp_pass = planner.state == CHANGE_LANE and planner.short_pass
        edge_recovery = (_outer_edge_recovery(lane, planner.lane_index)
                         if planner.state in (FOLLOW_LANE, SLOW) and not cornering.active else 0.0)
        duty_cap = config.AVOID_TURN_DUTY_PCT if sharp_pass else config.BASE_DUTY_PCT
        if edge_recovery:
            limit = min(duty_cap, config.OUTER_TAPE_DUTY_PCT)
            duty_cap += edge_recovery * (limit - duty_cap)
        base_duty = min(base_duty, duty_cap)
        bend = _bend_for(planner)
        rolling_bend = bool(config.BEND_PATH and bend is not None and bend["active"]
                            and now - bend["time"] <= config.BEND_PATH_MAX_AGE_S and wheel_fresh)
        # Keep obstacle and outer-edge caps as independent upper bounds. Bend
        # duty is a rolling target that may rise if the tires stop moving.
        bend_ceiling = base_duty
        if planner.state not in (FOLLOW_LANE, SLOW) or cornering.active or not wheel_fresh:
            bend_throttle.apply(0.0, False, 0.0, elapsed)
            bend_duty = None
        else:
            bend_duty = bend_throttle.apply(base_duty, rolling_bend, forward_speed, elapsed)
        if bend_duty is not None:
            base_duty = bend_duty
        nominal = config.NOMINAL_SPEED_CMPS if level > 0 else 0.0
        set_lane_availability(planner.left_available, planner.right_available)
        # Lane changes steer harder or softer by the page's Merge slider
        # (with the planned path on, the slider sets the path length instead).
        merge_blend = planner.merge_steering_blend()
        merge_lane = planner.merge_tracking_lane()
        gain_scale = config.MERGE_SHARPNESS if merge_blend and planner.path is None else 1.0
        gain_scale += config.OUTER_TAPE_RECOVERY_GAIN * edge_recovery
        was_cornering = cornering.active
        turn = cornering.update(
            lane, car_link.telemetry, measured, turn_rate.source, elapsed,
            base_duty=0.0 if observe else config.BASE_DUTY_PCT * level,
            moving=advance_path and not observe,
            allowed=planner.state in (FOLLOW_LANE, SLOW) and not follower.lane_lost,
            steer=follower.steer, lane_index=planner.lane_index)
        if was_cornering and not cornering.active and turn is None:
            follower.reset()                # back to the camera, with a fresh lock on the new lane
        left, right = turn if turn is not None else follower.update(
            lane, nominal, target, telemetry=drive_tel, now=now, relock=planner.relock,
            gain_scale=gain_scale, merge_blend=merge_blend,
            base_duty=base_duty, merge_lane=merge_lane,
            relock_shift=planner.relock_shift,
            path=planner.follow_path(),
            mapped=mapped, forward_speed=max(0.0, min(config.WEB_MAX_SPEED, forward_speed)),
            middle=_middle_for(planner),
            bend=bend, odometer=(wheel_cm if wheel_fresh else None, inertial.yaw(now)),
            gyro_yaw_rate=measured if turn_rate.source == "imu" else None)
        # Keep this lane selected through the bend, even when the straight camera fit jumps lanes.
        planner.cornering = cornering.active or follower.bend_used
        sharp = planner.turn_wheels(follower.steer, 0.0 if observe else base_duty, measured, elapsed)
        if sharp is not None:
            left, right = sharp
        if observe or base_duty <= 0.0:
            launcher.reset()
        elif close_duty is not None or rolling_bend:
            launcher.skip(car_link.telemetry)
        else:
            left, right = launcher.apply(left, right, car_link.telemetry, elapsed)
            if launcher.holding:
                follower.hold_turn()
                cornering.hold_turn()
        if (observe or base_duty <= 0.0 or planner.stop_reason or launcher.holding
                or not wheel_fresh or (bend_duty is not None and follower.lane_lost)):
            stall_boost.reset()
        else:
            left, right = stall_boost.apply(
                left, right, car_link.telemetry, elapsed,
                ceiling=bend_ceiling if bend_duty is not None else None,
                rolling_floor=config.BEND_ROLLING_MIN_PCT if bend_duty is not None else None)
        if (sharp_pass or edge_recovery) and max(left, right) > duty_cap:
            scale = duty_cap / max(left, right)
            left, right = left * scale, right * scale
        if planner.stop_reason:
            left = right = level = 0.0
        # While ramping up from rest the car is not travelling yet.
        advance_path = level > 0.0 and not launcher.holding and (observe or left > 0.0 or right > 0.0)
        if observe or base_duty <= 0.0:
            trim.reset()
            car_link.set_duty(0.0, 0.0)             # left/right stay as "what it would send"
        else:
            # Every path supplies its final curvature to the same gyro yaw-rate loop.
            duty = max(left, right)
            rolling = duty > 0 and nominal > 0 and not launcher.holding
            angle = trim.angle(nominal if rolling else 0.0, follower.kappa_cmd, measured, elapsed)
            car_link.drive(duty, angle)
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
            if follower.bend_used and follower.bend_points is not None:
                pts = [[float(x), float(z)] for x, z in follower.bend_points if z > -5.0]
            tracking_lane = None
            if planner.state in (FOLLOW_LANE, SLOW):
                tracking_lane = planner.lane_index
            elif planner.phase == "settle":
                tracking_lane = planner.merge_tracking_lane()
            lanepath.publish({"t": time.monotonic(), "pts": pts, "look": look, "edges": edges,
                              "state": planner.state, "phase": planner.phase,
                              "tracking_lane": tracking_lane,
                              "length_cm": planner.path.length if planner.path else 0.0,
                              "observe": observe,
                              "hud": {"pose_x": pose.x, "pose_theta": pose.theta,
                                      "target": follower.target, "trim": follower.trim,
                                      "omega": follower.omega, "kappa": follower.kappa,
                                      "left": left, "right": right}})
        elif config.PLAN_SHOW and turn is not None and cornering.phase is not None:
            pose = follower.pose
            lanepath.publish({"t": time.monotonic(), "look": None, "edges": [], "observe": observe,
                              "pts": lanepath.corner_path(cornering.phase, cornering.to_turn, cornering.direction,
                                                          cornering.turned, cornering.target,
                                                          cornering._radius(cornering.direction)),
                              "state": "CORNER", "phase": cornering.phase, "length_cm": 0.0,
                              "hud": {"pose_x": pose.x, "pose_theta": pose.theta, "target": follower.target,
                                      "trim": follower.trim, "omega": follower.turn_target,
                                      "kappa": follower.kappa_cmd, "left": left, "right": right}})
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
        # Not while a bend is followed along its laid-down middle: the lines go out of view there.
        if (planner.state != IDLE and lane is None and not cornering.active and not follower.bend_used
                and not (mapped and merge_lane is not None)):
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

        # 2026-12-14: the end of the track from the tape itself, before the lane is lost. Both tapes seen
        # and the fitted reach (ahead_cm, ~1 m on open track) short for TAPE_END_FRAMES frames in a row
        # means the tape ends there: nothing beyond it. A cover on a tape does not shorten the reach (the
        # piece beyond it is the long one). Stop at the end by odometry instead of 75 cm past it.
        if (getattr(config, "TAPE_END_STOP", 0) and planner.state in (FOLLOW_LANE, SLOW)
                and not planner.avoiding and not cornering.active and not rolling_bend
                and not follower.bend_used and lane is not None
                and lane.lane_confirmed and lane.left_lane_exists and lane.right_lane_exists
                and abs(lane.heading) < config.LANE_CHANGE_DONE_HEADING
                and lane.ahead_cm is not None and lane.ahead_cm < config.TAPE_END_REACH_CM):
            tape_end_frames += 1
            if tape_end_frames >= config.TAPE_END_FRAMES and tape_end_at is None and wheel_fresh:
                tape_end_at = wheel_cm + max(0.0, lane.ahead_cm - config.TAPE_END_MARGIN_CM)
                print(f"Tape ends {lane.ahead_cm:.0f} cm ahead: stopping there (end of track).")
        elif tape_end_at is None:
            tape_end_frames = 0
        if rolling_bend:
            tape_end_at = None
        if tape_end_at is not None and wheel_fresh and wheel_cm >= tape_end_at:
            car_link.set_wheel_speeds(0.0, 0.0)
            detail = f"end of track: the tape ended | lane {planner.lane_index}"
            print("Lane following: the tape ended, stopping (end of track).")
            break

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
        got = "none" if turn_rate.rate is None else f"{turn_rate.rate:+.2f} ({turn_rate.source})"
        rates = f"turn want {follower.turn_target:+.2f} got {got} rad/s"
        if planner.avoiding:
            changing += f" avoiding (home lane {planner.home_lane})"
        if getattr(follower, "middle_used", False):
            changing += " [white-line aim]"
        if follower.bend_used:
            changing += f" [bend path {'right' if follower.bend_direction > 0 else 'left'}]"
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
            side = "RIGHT" if cornering.direction > 0 else "LEFT"
            if cornering.phase == "approach":
                stage_name = f"CORNER AHEAD {side}: turning in {max(0.0, cornering.to_turn):.0f} cm"
            elif cornering.phase == "turn":
                stage_name = (f"TURNING {side}: {math.degrees(cornering.turned):.0f} of "
                              f"{math.degrees(cornering.target):.0f} deg")
            else:
                stage_name = f"AFTER THE {side} TURN: finding the lane"
        elif phase:
            stage_name = f"MERGE {str(planner.change_direction).upper()}: {phase}"
        elif planner.state == IDLE:
            stage_name = "waiting"
        elif follower.lane_lost and speed > 0:
            stage_name = "LANE LOST"
        elif follower.bend_used:
            stage_name = f"BEND {'RIGHT' if follower.bend_direction > 0 else 'LEFT'}: following remembered white lines"
        else:
            stage_name = f"FOLLOWING lane {planner.lane_index}"
        turning = cornering.phase if cornering.active else "bend" if follower.bend_used else None
        stage.update(name=stage_name, turning=turning, lane=planner.lane_index,
                     camera_cm=None if lane is None else round(lane.offset, 1),
                     camera_lane=None if lane is None else lane.lane_index,
                     pose_cm=round(pose.x, 1) if pose.locked else None)
        if now - last_print > 0.5:
            last_print = now
            print(detail)
    set_lane_availability(False, False)
    vision.set_lane_hint(None)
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
                       "corner_seen_cm,corner_seen_dir,white_aim,bend_path\n")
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
                       f"{follower.kappa_cmd:.4f},"
                       f"{car_link.telemetry['left_dist']:.1f},{car_link.telemetry['right_dist']:.1f},"
                       f"{cornering.phase or ''},{cornering.to_turn:.1f},{cornering.turned * 57.2958:.1f},"
                       f"{'' if sight is None else format(sight.distance_cm, '.1f')},"
                       f"{'' if sight is None else sight.direction},"
                       f"{int(follower.middle_used)},{follower.bend_direction if follower.bend_used else ''}\n")
        self.csv.flush()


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
        car_link.set_wheels_raw(left, right)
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
    "straight_test": _run_straight,
    "duty_test": _run_duty,
    "lidar_test": _run_lidar,
    "sensor_test": _run_sensors,
    "motor1_test": _run_motor1,
    "motor2_test": _run_motor2,
    "one_motor": _run_one_motor,
}
