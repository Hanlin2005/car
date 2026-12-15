"""Persist dashboard tuning on the board and snapshot it for recorded drives."""

import json
import math
import tempfile
import threading
from pathlib import Path

import config

_SETTINGS = Path(__file__).resolve().parents[1] / "drive-settings.json"
_lock = threading.Lock()
_changed = {}      # only what was set on the dashboard is saved, so config.py edits to the rest still apply

# (config name, label, min, max, step), grouped as the dashboard shows them
TUNE_GROUPS = [
    ("Starting from rest", [
        ('LAUNCH_ENABLED', 'Ramp up from rest (1 on, 0 off)', 0, 1, 1),
        ('LAUNCH_START_PCT', 'Start duty %', 0, 60, 1),
        ('LAUNCH_RAMP_PCT_PER_S', 'Ramp speed (duty % per s)', 5, 150, 5),
        ('LAUNCH_MAX_PCT', 'Highest ramp duty %', 30, 100, 1),
        ('LAUNCH_MOVE_CM', 'Wheel travel that counts as moving (cm)', 0.1, 3, 0.1),
        ('LAUNCH_BLEND_S', 'Ease steering in over (s)', 0, 2, 0.1),
        ('LAUNCH_GIVE_UP_S', 'Give up at top duty after (s)', 0.2, 3, 0.1),
        ('LAUNCH_STALL_S', 'Stalled after wheels frozen (s)', 0.2, 3, 0.1),
        ('DRIVE_START_DELAY_S', 'Wait after Run (s)', 0, 10, 0.5),
    ]),
    ("Lane following", [
        ('PURE_PURSUIT_LOOKAHEAD_CM', 'Pursuit lookahead (cm)', 10, 80, 0.5),
        ('PURSUIT_GAIN_SCALE', 'Pursuit gain scale', 0.1, 2, 0.005),
        ('PURE_PURSUIT_DEADZONE_CM', 'Pursuit dead zone (cm)', 0, 5, 0.01),
        ('MAX_OMEGA', 'Max turn rate (rad/s)', 0.2, 1.5, 0.05),
        ('MAX_OMEGA_RATE', 'Max turn rate change (rad/s per s)', 0.5, 20, 0.5),
        ('NOMINAL_SPEED_CMPS', 'Nominal speed for curvature (cm/s)', 5, 60, 1),
        ('TRIM_KI', 'Trim speed (0 = off)', 0, 3, 0.05),
        ('TRIM_MAX_CM', 'Trim limit (cm)', 0, 10, 0.005),
        ('TRIM_BAND_CM', 'Trim only within (cm)', 0, 15, 0.05),
        ('ODOM_CAMERA_BLEND', 'Camera blend per frame', 0.05, 1, 0.05),
        ('HEADING_DAMPING', 'Heading damping', 0, 2, 0.05),
        ('LANE_JUMP_CM', 'Ignore offset jumps over (cm)', 1, 15, 0.01),
    ]),
    ("Turn PID", [
        ('DUTY_MIN_PCT', 'Lowest wheel duty %', 0, 60, 1),
        ('RIGHT_DUTY_FLOOR_PCT', 'Right wheel: raise any ask below this to it (%)', 0, 80, 1),
        ('LEFT_DUTY_FLOOR_PCT', 'Left wheel: raise any ask below this to it (%)', 0, 80, 1),
        ('DUTY_MAX_PCT', 'Highest wheel duty %', 30, 100, 1),
    ]),
    ("Lane changes", [
        ('LANE_CHANGE_STANLEY', 'Follow the curve: Stanley (1) or old way (0)', 0, 1, 1),
        ('MERGE_PURSUIT', 'Merge by aiming at the next lane: on (1) or follow the curve (0)', 0, 1, 1),
        ('MERGE_PURSUIT_LOOKAHEAD_CM', 'Merge aim: lookahead from the camera (cm)', 5, 60, 0.5),
        ('MERGE_PURSUIT_DONE_CM', 'Merge aim: done within (cm) of the new middle', 0.5, 8, 0.1),
        ('STANLEY_GAIN', 'Stanley: pull back onto the curve', 0.2, 5, 0.1),
        ('STEER_DELAY_S', 'Stanley: steering delay to allow for (s)', 0, 0.6, 0.05),
        ('CHANGE_GAIN', 'Old way: turn rate gain', 0, 15, 0.5),
        ('CHANGE_MAX_OMEGA', 'Old way: max turn rate (rad/s)', 0.2, 1.5, 0.05),
        ('LANE_CHANGE_LENGTH_CM', 'Length at Merge 1.0 (cm)', 30, 200, 5),
        ('LANE_CHANGE_MAX_PATH_HEADING', 'Max crossing angle (rad)', 0.1, 1, 0.01),
        ('POSE_CAMERA_OVERRIDE_FRAMES', 'Mid-merge: steady camera frames that correct the pose', 2, 15, 1),
        ('LANE_CHANGE_DONE_CM', 'Done: offset under (cm)', 1, 10, 0.01),
        ('LANE_CHANGE_DONE_HEADING', 'Done: heading under (rad)', 0.05, 0.5, 0.01),
        ('LANE_CHANGE_DONE_YAW_RATE', 'Done: rotation under (rad/s)', 0.02, 1, 0.01),
        ('LANE_CHANGE_SETTLE_S', 'Done: held for (s)', 0, 2, 0.05),
        ('LANE_CHANGE_TIMEOUT_S', 'Give up after (s)', 2, 30, 0.5),
        ('MERGE_POSE_HEADING_GATE', 'Heading disagreement allowed (rad)', 0.05, 1, 0.01),
    ]),
    ("Corner", [
        ('CORNER_ANGLE_DEG', 'Corner: degrees to turn on the gyro', 60, 130, 1),
        ('CORNER_START_LATER_CM', 'Corner: start the arc later (+) or earlier (-), cm', -25, 25, 1),
        ('CORNER_RADIUS_LEFT_CM', 'Corner: planned radius of a left turn (cm, = left lock)', 25, 50, 1),
        ('CORNER_RADIUS_RIGHT_CM', 'Corner: planned radius of a right turn (cm, = right lock)', 30, 60, 1),
        ('CORNER_COAST_S', 'Corner: release the lock this early (s x turn rate)', 0, 0.6, 0.05),
        ('CORNER_EXIT_MAX_CM', 'Corner: stop if no lane this far after the turn (cm)', 20, 120, 5),
    ]),
    ("Bends", [
        ('FOLLOW_WHITE_LINES', 'Steer along the middle of the white lines (1) or not (0)', 0, 1, 1),
        ('WHITE_LINE_GAIN', 'Steering gain on the white-line middle', 0.5, 1.5, 0.05),
        ('WHITE_LINE_MIN_LINES', 'White lines needed to steer by them', 1, 2, 1),
        ('BEND_PATH', 'Follow a confirmed centerline through bends (1 = on)', 0, 1, 1),
        ('BEND_TARGET_SPEED_CMPS', 'Target rolling speed in a bend (cm/s)', 10, 50, 1),
        ('BEND_AIM', 'Aim on the curve at the lookahead (1) or on the straight fit (0)', 0, 1, 0.1),
        ('BEND_FEEDFORWARD', 'Steer into the bend ahead (fraction, 0 = off)', 0, 1.5, 0.05),
        ('BEND_BLIND_HOLD_CM', 'Keep the last bend this far with no camera (cm)', 0, 100, 5),
        ('BEND_LOOKAHEAD_CM', 'Tape samples used for the bend fit (cm)', 30, 100, 5),
        ('BEND_SLOW_RADIUS_CM', 'Start slowing at radius (cm)', 40, 200, 5),
        ('BEND_TIGHT_RADIUS_CM', 'Full slowdown at radius (cm)', 10, 39, 1),
        ('BEND_MIN_FRACTION', 'Duty fraction on tight bends', 0.3, 1, 0.05),
    ]),
    ("Stopping", [
        ('AUTO_AVOID', 'Pass an obstacle on our own (1) or just stop (0)', 0, 1, 1),
        ('AVOID_CLEARANCE_CM', 'Pass: clearance beside the box (cm)', 0, 10, 0.5),
        ('AVOID_SPARE_CM', 'Pass: aim this much further out (cm)', 0, 10, 0.5),
        ('AVOID_TOUCH_CM', 'Pass: stop when this close to the box (cm, negative = tolerate)', -5, 5, 0.5),
        ('SLOW_DISTANCE_CM', 'Slow for obstacles within (cm)', 20, 200, 5),
        ('SIDE_CLEAR_DISTANCE_CM', 'Side clearance to change lanes (cm)', 10, 200, 5),
        ('SLOW_FRACTION', 'Duty fraction when slowed', 0.2, 1, 0.05),
        ('MOVE_DUTY_MIN_PCT', 'Never slow below this duty %', 30, 100, 1),
        ('ODOM_BLIND_TIMEOUT_S', 'Stop: no accepted camera for (s)', 0.2, 3, 0.1),
        ('ODOM_BLIND_DISTANCE_CM', 'Stop: driven blind for (cm)', 5, 80, 1),
        ('DRIVE_END_LOST_S', 'End run: no lane for (s)', 0.5, 10, 0.5),
    ]),
]
TUNE_SPEC = [item for _title, items in TUNE_GROUPS for item in items]

_RANGES = {name: (low, high) for name, _label, low, high, _step in TUNE_SPEC}
_RANGES.update(CRUISE_SPEED=(0.0, config.WEB_MAX_SPEED), BASE_DUTY_PCT=(0.0, 100.0),
               VISION_GAIN=(0.0, 1.5), MERGE_SHARPNESS=(0.5, 3.0),
               CAMERA_LIGHT_THRESHOLD=(0, 255))


def _apply(values):
    for key, value in values.items():
        setattr(config, key, value)
    if "CRUISE_SPEED" in values:
        config.SLOW_SPEED = config.CRUISE_SPEED / 2.0


def load():
    try:
        saved = json.loads(_SETTINGS.read_text(encoding="utf-8"))
    except FileNotFoundError:
        return
    except (OSError, ValueError) as exc:
        print(f"Could not load drive settings: {exc}")
        return
    if not isinstance(saved, dict):
        print("Could not load drive settings: expected an object")
        return
    values = {}
    for key, (low, high) in _RANGES.items():
        value = saved.get(key)
        if type(value) in (int, float) and low <= value <= high and math.isfinite(value):
            values[key] = value
    if isinstance(saved.get("VISION_CONTROL"), bool):
        values["VISION_CONTROL"] = saved["VISION_CONTROL"]
    with _lock:
        _apply(values)
        _changed.update(values)


def _snapshot():
    return {key: getattr(config, key) for key in (*_RANGES, "VISION_CONTROL")}


def snapshot():
    with _lock:
        values = _snapshot()
        values.update({key: value for key, value in vars(config).items()
                       if key.startswith(("BEND_", "LANE_CHANGE_", "CORNER_", "LAUNCH_"))})
        return values


def save(**changes):
    with _lock:
        values = _changed | changes
        with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=_SETTINGS.parent,
                                         prefix=".drive-settings-", delete=False) as stream:
            temporary = Path(stream.name)
            try:
                json.dump(values, stream, indent=2, allow_nan=False)
                stream.close()
                temporary.replace(_SETTINGS)
            finally:
                temporary.unlink(missing_ok=True)
        _apply(changes)
        _changed.update(changes)
