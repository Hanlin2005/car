"""Starts and stops the run, and drives the wheels.

Follow: a thread takes each new camera result, gives it to the lane follower (a PID) and sends
the two PWM values it returns to the wheels. Manual: the page's arrows set the two PWM values.
Anything that goes quiet stops the car: the page (heartbeat), the arrows, the camera.
"""

import csv
import threading
import time
from pathlib import Path

import config
import hardware
import vision
from lane_follow import LaneFollower

_lock = threading.Lock()
_send_lock = threading.Lock()        # a stop and the follower's last write never interleave
_state = {"mode": "idle", "message": "Stopped.", "countdown": 0.0}
_stop = threading.Event()             # the current run's stop flag; every run gets a new one
_follower = LaneFollower()           # the run's follower
_preview = LaneFollower(track_lane=True)   # shown while stopped: the same PID on the live camera, wheels off
_last_page = time.monotonic()        # the last time the page asked for /status
_last_manual = 0.0                   # the last manual drive command
_runs_dir = Path(__file__).resolve().parents[1] / "runs"


def heartbeat():
    global _last_page
    _last_page = time.monotonic()


def snapshot():
    """Everything the page shows about the run."""
    with _lock:
        state = dict(_state)
        f = _follower if state["mode"] in ("starting", "following") else _preview
        pid = f.pid
        lane = _merge_observation()
        state.update({
            "error": f.error, "p": pid.p_term, "i": pid.i_term, "d": pid.d_term,
            "correction": pid.output, "left": f.left, "right": f.right,
            "aim_lane": f.aim_lane, "source": f.source,
            "merge_lane": f.merge_lane if state["mode"] == "following" else None,
            "merge_dir": None if f.merge_lane is None else ("left" if f.merge_lane < f.home else "right"),
            "target_pos": f.target_pos,
            "merge_left": f.can_merge(-1, lane), "merge_right": f.can_merge(1, lane),
            "lost_s": None if f.lost_s == float("inf") else f.lost_s,
        })
    return state


def _merge_observation():
    """Read the current merge observation with _lock held."""
    if _state["mode"] != "following" or _stop.is_set():
        return None
    _, frame_time, lane, _ = vision.latest()
    return lane if time.monotonic() - frame_time <= config.LOST_HOLD_S else None


def request_merge(direction):
    step = {"left": -1, "right": 1}.get(direction)
    with _lock:
        return _follower.request_merge(step, _merge_observation(), time.monotonic())


def _set(mode=None, message=None, countdown=None):
    with _lock:
        if mode is not None:
            _state["mode"] = mode
        if message is not None:
            _state["message"] = message
        if countdown is not None:
            _state["countdown"] = countdown


def start():
    """Start lane following (after the start delay)."""
    global _stop
    with _lock:
        if _state["mode"] in ("starting", "following"):
            return
        _state["mode"] = "starting"
        _stop = threading.Event()
    heartbeat()
    threading.Thread(target=_follow, args=(_stop,), name="follow", daemon=True).start()


def stop(message="Stopped."):
    _stop.set()
    with _send_lock:                 # after this, the follow thread cannot send another PWM
        hardware.stop()
        hardware.set_mode("manual")
    vision.set_overlay(None)
    _set(mode="idle", message=message, countdown=0.0)


def manual(left, right):
    """The page's arrows: raw PWM percent for each wheel. Ignored while following."""
    global _last_manual
    if _state["mode"] in ("starting", "following"):
        return False
    hardware.set_mode("manual")
    hardware.set_duty(left, right)
    _last_manual = time.monotonic()
    _set(mode="manual" if (left or right) else "idle", message="Manual driving." if (left or right) else "Stopped.")
    return True


def _open_log():
    if not config.RECORD_RUNS:
        return None, None
    try:
        _runs_dir.mkdir(exist_ok=True)
        f = open(_runs_dir / time.strftime("run-%Y%m%d-%H%M%S.csv"), "w", newline="")
        w = csv.writer(f)
        w.writerow(["t", "frame", "error", "p", "i", "d", "correction", "left", "right",
                    "kp", "ki", "kd", "turn_pwm", "pos", "target_pos", "merge_lane"])
        return f, w
    except OSError as exc:
        print(f"Could not open the run log: {exc}")
        return None, None


def _overlay_info(f, left, right, live):
    """What the follower wants drawn on the video and the top-down view."""
    pid = f.pid
    return {"error": f.error, "p": pid.p_term, "i": pid.i_term, "d": pid.d_term, "correction": pid.output,
            "left": left, "right": right, "live": live, "pos": f.pos, "target_pos": f.target_pos,
            "path": f.path_ahead(), "path_total_s": f.curve.duration if f.curve is not None else None}


def _follow(stop_event):
    _follower.reset()
    hardware.set_mode("follow")
    hardware.stop()
    # Wait before moving, so there is time to take the hand away.
    end = time.monotonic() + config.START_DELAY_S
    while time.monotonic() < end:
        if stop_event.is_set():
            return
        _set(message="Starting...", countdown=end - time.monotonic())
        time.sleep(0.05)
    _set(mode="following", message="Following the lane.", countdown=0.0)
    log, writer = _open_log()
    t0 = time.monotonic()
    last_id = -1
    last_flush = t0
    try:
        while not stop_event.is_set():
            frame_id, frame_time, lane, _jpeg = vision.latest()
            if time.monotonic() - frame_time > config.LOST_STOP_S:
                stop("Camera frames lost: stopped.")
                break
            if frame_id == last_id:
                time.sleep(0.004)
                continue
            last_id = frame_id
            with _lock:
                left, right = _follower.update(lane, frame_time)
            if _follower.merge_timed_out:
                stop("Lane change timed out: stopped.")
                break
            if _follower.lost_s > config.LOST_STOP_S:
                stop("No lane: stopped.")
                break
            with _send_lock:
                if stop_event.is_set():
                    break
                hardware.set_duty(left, right)
            pid = _follower.pid
            vision.set_overlay(_overlay_info(_follower, left, right, True))
            if writer is not None:
                writer.writerow([f"{frame_time - t0:.3f}", frame_id, f"{_follower.error:.4f}",
                                 f"{pid.p_term:.3f}", f"{pid.i_term:.3f}", f"{pid.d_term:.3f}",
                                 f"{pid.output:.3f}", f"{left:.1f}", f"{right:.1f}",
                                 config.KP, config.KI, config.KD, config.TURN_PWM,
                                 "" if _follower.pos is None else f"{_follower.pos:.4f}",
                                 "" if _follower.target_pos is None else f"{_follower.target_pos:.4f}",
                                 "" if _follower.merge_lane is None else _follower.merge_lane])
                if time.monotonic() - last_flush > 1.0:
                    log.flush()
                    last_flush = time.monotonic()
    finally:
        if log is not None:
            log.close()
        if not stop_event.is_set():
            stop()


def preview():
    """While no run is going, feed the camera to a spare follower and draw what it would do.
    Nothing is sent to the wheels."""
    last_id = -1
    while True:
        if _state["mode"] in ("starting", "following"):
            _preview.reset()
            time.sleep(0.1)
            continue
        frame_id, frame_time, lane, _jpeg = vision.latest()
        if frame_id == last_id:
            time.sleep(0.01)
            continue
        last_id = frame_id
        left, right = _preview.update(lane, frame_time)
        if _state["mode"] in ("starting", "following"):
            continue
        if lane is None and _preview.lost_s > config.LOST_HOLD_S:
            vision.set_overlay(None)
            continue
        vision.set_overlay(_overlay_info(_preview, left, right, False))


def watchdog():
    """Stops the car when the page is gone or the arrows were let go."""
    while True:
        time.sleep(0.1)
        now = time.monotonic()
        mode = _state["mode"]
        if mode in ("starting", "following") and now - _last_page > config.WEB_HEARTBEAT_S:
            stop("The page went away: stopped.")
        elif mode == "manual" and now - _last_manual > 0.6:
            stop()


def start_watchdog():
    threading.Thread(target=watchdog, name="watchdog", daemon=True).start()
    threading.Thread(target=preview, name="preview", daemon=True).start()
