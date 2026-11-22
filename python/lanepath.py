"""The path the car is following, and how to show it.

LanePath is the planned lateral path for a lane change: a smooth S-curve
(quintic, zero slope and curvature at both ends) from the lane the car is
leaving to the next one, laid down along the wheel odometer when the change
starts. The planner hands the controller the point on that curve one
lookahead ahead, so pure pursuit tracks a real curve instead of a step.
The curve's shape is fixed when it is planned; the car's position on it
comes from the fused pose every frame. It is re-planned once, when the
camera locks onto the new pair of lines ("relock"), from wherever the car
is then to the measured new centre.

Units: s (along the track) is odometer metres. x (across) is the
controller's lateral unit, in which one lane is LANE_WIDTH_M (see config).
LANE_SCALE converts true forward metres into that unit for drawing.

publish()/current() share the plan between the drive loop (which knows the
pose and the path) and the vision thread (which draws it on the video and
the top-down view). The plan is a dict in the vehicle frame: x right, z
ahead, both in the controller unit.
"""

import math
import threading
import time

import config

INF = float("inf")

_lock = threading.Lock()
_plan = None


def lane_scale():
    """Controller lateral units per true metre."""
    true_w = getattr(config, "LANE_WIDTH_TRUE_M", config.LANE_WIDTH_M)
    return config.LANE_WIDTH_M / max(true_w, 1e-3)


class LanePath:
    def __init__(self, s0, x0, x1, length):
        self.s0 = float(s0)
        self.x0 = float(x0)
        self.x1 = float(x1)
        self.length = max(float(length), 0.05)

    @property
    def s_end(self):
        return self.s0 + self.length

    @staticmethod
    def _blend(t):
        t = min(1.0, max(0.0, t))
        return t * t * t * (10.0 - 15.0 * t + 6.0 * t * t)

    def offset_at(self, s):
        """Lateral target at odometer position s."""
        return self.x0 + (self.x1 - self.x0) * self._blend((s - self.s0) / self.length)

    def done(self, s):
        return s >= self.s_end

    def rebase(self, s, x_now, x_end=0.0, min_remaining=0.25):
        """Re-plan from the car's position now to x_end, keeping the end
        point along the track (or at least min_remaining ahead)."""
        remaining = max(min_remaining, self.s_end - s)
        self.s0 = float(s)
        self.x0 = float(x_now)
        self.x1 = float(x_end)
        self.length = remaining


def vehicle_points(path, s_car, x_car, heading, lookahead, rng=None, step=0.05):
    """The path ahead of the car, in the vehicle frame (x right, z ahead,
    controller units), plus the lookahead point. path None = lane centre.
    heading + is nose right, as the controller uses it."""
    k = lane_scale()
    rng = rng if rng is not None else getattr(config, "PLAN_RANGE_M", 1.0)
    ch, sh = math.cos(heading), math.sin(heading)
    pts = []
    n = max(2, int(rng / step))
    for i in range(n + 1):
        dz_true = rng * i / n
        xp = path.offset_at(s_car + dz_true) if path is not None else 0.0
        rel_x = xp - x_car
        dz = dz_true * k
        pts.append([rel_x * ch - dz * sh, rel_x * sh + dz * ch])
    look_true = lookahead / k
    xl = path.offset_at(s_car + look_true) if path is not None else 0.0
    rel_x = xl - x_car
    look = [rel_x * ch - lookahead * sh, rel_x * sh + lookahead * ch]
    return pts, look


def publish(plan):
    global _plan
    with _lock:
        _plan = plan


def current(max_age=0.5):
    with _lock:
        p = _plan
    if p is None or time.monotonic() - p.get("t", 0.0) > max_age:
        return None
    return p


# ---------------------------------------------------------------- drawing

def _floor_to_pixel(x, z, w, h, pose):
    """Floor point (controller units, x right, z ahead of the camera) -> pixel."""
    focal, tilt, cam_h = pose
    s, c = math.sin(tilt), math.cos(tilt)
    y_cam = cam_h * c - z * s
    z_cam = cam_h * s + z * c
    if z_cam <= 1e-3:
        return None
    return (int(round(w / 2 + focal * x / z_cam)), int(round(h / 2 + focal * y_cam / z_cam)))


def draw_camera(frame, plan, detector):
    """Draw the plan on the camera frame (in place) and return it."""
    if plan is None or frame is None:
        return frame
    import cv2
    import birdseye
    h, w = frame.shape[:2]
    horizon = detector.horizon_row
    if horizon is None:
        horizon = config.LANE_HORIZON_FRAC * h
    lane_px = detector.lane_width_px or config.LANE_DEFAULT_WIDTH_FRAC * w
    pose = birdseye.camera_pose(w, h, horizon, lane_px)
    if pose is None:
        return frame
    changing = plan.get("state") == "CHANGE_LANE"
    color = (255, 200, 0) if changing else (120, 255, 120)   # BGR: cyan-ish when changing, green when straight
    prev = None
    for x, z in plan.get("pts", []):
        p = _floor_to_pixel(x, z, w, h, pose)
        if p is not None and prev is not None and 0 <= p[1] < h and 0 <= prev[1] < h:
            cv2.line(frame, prev, p, color, 2, cv2.LINE_AA)
        prev = p
    look = plan.get("look")
    if look:
        p = _floor_to_pixel(look[0], look[1], w, h, pose)
        if p is not None and 0 <= p[1] < h:
            cv2.circle(frame, p, 5, (255, 255, 255), -1, cv2.LINE_AA)
            cv2.circle(frame, p, 5, color, 2, cv2.LINE_AA)
    if changing:
        txt = f"path {plan.get('length_m', 0):.2f} m {plan.get('phase') or ''}".strip()
        cv2.putText(frame, txt, (w - 6 - 7 * len(txt), h - 6),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, color, 1, cv2.LINE_AA)
    return frame


def draw_birdseye(img, plan, view):
    """Draw the plan on the top-down view (in place). view is the BirdsEye."""
    if plan is None or img is None:
        return img
    import cv2
    changing = plan.get("state") == "CHANGE_LANE"
    color = (255, 200, 0) if changing else (120, 255, 120)
    prev = None
    for x, z in plan.get("pts", []):
        p = view._to_px(x, z)
        if prev is not None:
            cv2.line(img, prev, p, color, 2, cv2.LINE_AA)
        prev = p
    look = plan.get("look")
    if look:
        p = view._to_px(look[0], look[1])
        cv2.circle(img, p, 4, (255, 255, 255), -1, cv2.LINE_AA)
        cv2.circle(img, p, 4, color, 1, cv2.LINE_AA)
    return img
