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

Units: s (along the track) is odometer cm. x (across) is the
real cm (one lane is LANE_WIDTH_CM).
LANE_SCALE converts true forward cm into that unit for drawing.

publish()/current() share the plan between the drive loop (which knows the
pose and the path) and the vision thread (which draws it on the video and
the top-down view). The plan is a dict in the vehicle frame: x right, z
ahead, both in real cm.
"""

import math
import threading
import time

import config

INF = float("inf")

_lock = threading.Lock()
_plan = None


def lane_scale():
    """Controller lateral units per real cm. 1.0 now: the controller works in real cm."""
    true_w = getattr(config, "LANE_WIDTH_TRUE_CM", config.LANE_WIDTH_CM)
    return config.LANE_WIDTH_CM / max(true_w, 1e-3)


class LanePath:
    def __init__(self, s0, x0, x1, length):
        self.s0 = float(s0)
        self.x0 = float(x0)
        self.x1 = float(x1)
        self.length = max(float(length), 5.0)      # cm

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

    def slope_at(self, s):
        """d(offset)/d(odometer) of the curve at s: how steeply it is moving sideways
        (0 outside the curve). The angle the car should be pointing along it is atan(slope)."""
        t = (s - self.s0) / self.length
        if t <= 0.0 or t >= 1.0:
            return 0.0
        return (self.x1 - self.x0) * 30.0 * t * t * (1.0 - t) ** 2 / self.length

    def rebase(self, s, x_now, x_end=0.0, min_remaining=25.0):
        """Re-plan from the car's position now to x_end, keeping the end
        point along the track (or at least min_remaining ahead)."""
        remaining = max(min_remaining, self.s_end - s)
        self.s0 = float(s)
        self.x0 = float(x_now)
        self.x1 = float(x_end)
        self.length = remaining


def vehicle_points(path, s_car, x_car, heading, lookahead, rng=None, step=5.0):
    """The path ahead of the car, in the vehicle frame (x right, z ahead,
    controller units), plus the lookahead point. path None = lane centre.
    heading + is nose right, as the controller uses it."""
    k = lane_scale()
    rng = rng if rng is not None else getattr(config, "PLAN_RANGE_CM", 100.0)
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
            # The pure-pursuit aim point, with the line the car is steering along.
            cv2.line(frame, (w // 2, h - 1), p, (255, 255, 255), 1, cv2.LINE_AA)
            cv2.circle(frame, p, 7, (255, 255, 255), -1, cv2.LINE_AA)
            cv2.circle(frame, p, 7, color, 2, cv2.LINE_AA)
            cv2.putText(frame, "aim", (p[0] + 10, p[1] + 4), cv2.FONT_HERSHEY_SIMPLEX,
                        0.4, (255, 255, 255), 1, cv2.LINE_AA)
    if changing:
        txt = f"path {plan.get('length_cm', 0):.0f} cm {plan.get('phase') or ''}".strip()
        cv2.putText(frame, txt, (w - 6 - 7 * len(txt), h - 6),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, color, 1, cv2.LINE_AA)
    return frame


def _dashed(img, p0, p1, color, thickness, dash, gap):
    """Dashed line between two pixel points."""
    import cv2
    import math
    length = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
    if length < 1:
        return
    ux, uy = (p1[0] - p0[0]) / length, (p1[1] - p0[1]) / length
    t = 0.0
    while t < length:
        a = (int(round(p0[0] + ux * t)), int(round(p0[1] + uy * t)))
        e = min(t + dash, length)
        b = (int(round(p0[0] + ux * e)), int(round(p0[1] + uy * e)))
        cv2.line(img, a, b, color, thickness, cv2.LINE_AA)
        t += dash + gap


def draw_lane_lines(img, detector, view, w, h):
    """Draw the lane lines the detector fitted on the top-down view (in place),
    extended to the car.

    Solid = the stretch of floor the camera saw. Dashed = the same straight
    line carried down to the car, over the floor nearer than the camera can see
    (and past the car's rear). Dotted = carried on ahead of what was seen.
    The lane centre (green) is the midpoint of the two lines. The numbers at the
    bottom are the true cm from the car's centre to each line.
    """
    if img is None or detector is None or not getattr(detector, "debug", None):
        return img
    import cv2
    import numpy as np
    import birdseye
    from lane_detector import LaneDetector
    d = detector.debug
    horizon = detector.horizon_row
    if horizon is None:
        horizon = config.LANE_HORIZON_FRAC * h
    lane_px = detector.lane_width_px or config.LANE_DEFAULT_WIDTH_FRAC * w
    pose = birdseye.camera_pose(w, h, horizon, lane_px)
    if pose is None:
        return img
    kind = d.get("lane", 1)
    red, yellow = (0, 0, 255), (0, 255, 255)
    fits = {}
    for name, line, color in (("left", d.get("left"), red if kind == 0 else yellow),
                              ("right", d.get("right"), red if kind == 2 else yellow)):
        if line is None:
            continue
        pts = []
        for i in range(9):
            y = line.y_bottom + (line.y_top - line.y_bottom) * i / 8.0
            p = LaneDetector._to_floor(line.x_at(y), y, w, h, pose)
            if p is not None:
                pts.append(p)
        if len(pts) < 2:
            continue
        zs = np.array([p[1] for p in pts])
        xs = np.array([p[0] for p in pts])
        if np.ptp(zs) < 1e-6:
            continue
        a, b = np.polyfit(zs, xs, 1)               # x = a*z + b on the floor
        fits[name] = (float(a), float(b), float(zs.min()), float(zs.max()), color)

    z_car = -view.behind          # the car's rear edge, the bottom of the view
    z_top = view.ahead

    def seg(a, b, z0, z1, color, thick, style):
        p0 = view._to_px(a * z0 + b, z0)
        p1 = view._to_px(a * z1 + b, z1)
        if style == "solid":
            cv2.line(img, p0, p1, color, thick, cv2.LINE_AA)
        elif style == "dashed":
            _dashed(img, p0, p1, color, thick, 7, 5)
        else:
            _dashed(img, p0, p1, tuple(int(c * 0.6) for c in color), 1, 2, 6)

    for name, (a, b, z_lo, z_hi, color) in fits.items():
        seg(a, b, z_car, z_lo, color, 2, "dashed")       # carried down to the car
        seg(a, b, z_lo, z_hi, color, 3, "solid")         # seen
        if z_hi < z_top:
            seg(a, b, z_hi, z_top, color, 1, "dotted")   # carried on ahead

    k = lane_scale()
    if "left" in fits and "right" in fits:
        aL, bL, loL, hiL, _ = fits["left"]
        aR, bR, loR, hiR, _ = fits["right"]
        a, b = 0.5 * (aL + aR), 0.5 * (bL + bR)
        lo, hi = max(loL, loR), min(hiL, hiR)
        green = (0, 220, 0)
        if lo < hi:
            seg(a, b, z_car, lo, green, 1, "dashed")
            seg(a, b, lo, hi, green, 2, "solid")
            seg(a, b, hi, z_top, green, 1, "dotted")
        else:
            seg(a, b, z_car, z_top, green, 1, "dashed")
    # Where each line passes the car, with the distance from the car's centre.
    for name, (a, b, _lo, _hi, color) in fits.items():
        p = view._to_px(b, 0.0)
        cv2.circle(img, p, 3, color, -1, cv2.LINE_AA)
        dist = abs(b) / (k * (1.0 + a * a) ** 0.5)
        label = f"{dist:.1f}cm"
        x = p[0] - 4 - 7 * len(label) if name == "left" else p[0] + 5
        cv2.putText(img, label, (x, p[1] + 14), cv2.FONT_HERSHEY_SIMPLEX, 0.38, color, 1, cv2.LINE_AA)
    cv2.putText(img, "solid: seen   dashed: extended", (3, img.shape[0] - 5),
                cv2.FONT_HERSHEY_SIMPLEX, 0.33, (170, 170, 170), 1, cv2.LINE_AA)
    return img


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
        cv2.line(img, view._to_px(0.0, 0.0), p, (255, 255, 255), 1, cv2.LINE_AA)
        cv2.circle(img, p, 6, (255, 255, 255), -1, cv2.LINE_AA)
        cv2.circle(img, p, 6, color, 2, cv2.LINE_AA)
        cv2.putText(img, "aim", (p[0] + 9, p[1] + 4), cv2.FONT_HERSHEY_SIMPLEX,
                    0.4, (255, 255, 255), 1, cv2.LINE_AA)
    return img


def steer_info(plan):
    """(direction, fraction) of the controller's current turn command, or None when not driving.
    direction is 'left', 'right' or 'straight'; fraction 0..1 of STEER_BAR_FULL. omega + = turn left."""
    if not plan or not plan.get("hud"):
        return None
    w = float(plan["hud"].get("omega", 0.0))
    if abs(w) < config.STEER_SHOW_MIN:
        return "straight", 0.0
    return ("left" if w > 0 else "right"), min(1.0, abs(w) / max(config.STEER_BAR_FULL, 1e-3))


def draw_steer(frame, plan):
    """Steering indicator at the right of the camera view (in place): which way the car
    is correcting right now, and how hard. Lit left arrow = steering left, lit right
    arrow = steering right; the bar fills from the centre toward that side."""
    info = steer_info(plan)
    if frame is None or info is None:
        return frame
    import cv2
    import numpy as np
    direction, frac = info
    h, w = frame.shape[:2]
    gw, gh = 118, 40
    x0, y0 = w - gw - 4, 22
    cv2.rectangle(frame, (x0, y0), (x0 + gw, y0 + gh), (20, 20, 20), -1)
    cv2.rectangle(frame, (x0, y0), (x0 + gw, y0 + gh), (90, 90, 90), 1)
    left_col, right_col = (255, 200, 0), (0, 165, 255)           # BGR: cyan-ish / orange
    off = (70, 70, 70)
    cy = y0 + 14
    # arrows
    lit_l, lit_r = direction == "left", direction == "right"
    cv2.fillPoly(frame, [np.array([(x0 + 4, cy), (x0 + 20, cy - 9), (x0 + 20, cy + 9)])], left_col if lit_l else off)
    cv2.fillPoly(frame, [np.array([(x0 + gw - 4, cy), (x0 + gw - 20, cy - 9), (x0 + gw - 20, cy + 9)])], right_col if lit_r else off)
    # bar from the centre
    bx0, bx1 = x0 + 26, x0 + gw - 26
    mid = (bx0 + bx1) // 2
    cv2.rectangle(frame, (bx0, cy - 5), (bx1, cy + 5), (50, 50, 50), -1)
    half = (bx1 - bx0) // 2
    if direction == "left":
        cv2.rectangle(frame, (mid - int(half * frac), cy - 5), (mid, cy + 5), left_col, -1)
    elif direction == "right":
        cv2.rectangle(frame, (mid, cy - 5), (mid + int(half * frac), cy + 5), right_col, -1)
    cv2.line(frame, (mid, cy - 8), (mid, cy + 8), (255, 255, 255), 1)
    text = {"left": "steering LEFT", "right": "steering RIGHT", "straight": "straight"}[direction]
    if plan.get("state") == "CHANGE_LANE":
        text = "lane change"
    cv2.putText(frame, text, (x0 + 6, y0 + 33), cv2.FONT_HERSHEY_SIMPLEX, 0.38,
                left_col if lit_l else right_col if lit_r else (190, 190, 190), 1, cv2.LINE_AA)
    return frame


def draw_hud(frame, plan, lane, detector):
    """Draw what the car measures and what it is steering at (in place).

    Distances are true centimetres (the controller unit divided by lane_scale()). The camera's lateral unit is stretched by
    lane_scale(), so divide by it to get the real floor distance.
    plan is the published drive state (or None when not driving); lane is the
    frame's LaneInfo (or None).
    """
    if frame is None:
        return frame
    import cv2
    h, w = frame.shape[:2]
    k = lane_scale()
    font = cv2.FONT_HERSHEY_SIMPLEX
    rows = []

    if lane is not None:
        half = config.LANE_WIDTH_CM / 2
        left_cm = (half + lane.offset) / k       # car to its left line
        right_cm = (half - lane.offset) / k      # car to its right line
        lpx = detector.lane_width_px if detector is not None else None
        cx = detector.debug.get("center_bot") if detector is not None and detector.debug else None
        if cx is not None and lpx:
            # Measuring bars along the bottom: from the car (image centre) to each line.
            y = h - 10
            xl, xr = int(cx - lpx / 2), int(cx + lpx / 2)
            for x_line, seen, cm in ((xl, lane.left_lane_exists, left_cm),
                                     (xr, lane.right_lane_exists, right_cm)):
                col = (0, 255, 0) if seen else (0, 165, 255)   # orange = line not seen, placed from the other
                x_line = max(2, min(w - 3, x_line))
                cv2.line(frame, (w // 2, y), (x_line, y), col, 1, cv2.LINE_AA)
                cv2.line(frame, (x_line, y - 5), (x_line, y + 5), col, 2, cv2.LINE_AA)
                label = f"{cm:.1f}" + ("" if seen else "~")
                tx = (w // 2 + x_line) // 2 - 4 * len(label)
                cv2.putText(frame, label, (tx, y - 4), font, 0.38, col, 1, cv2.LINE_AA)
        rows.append(f"line L {left_cm:.1f}  R {right_cm:.1f} cm")
        rows.append(f"camera off {lane.offset / k:+.1f} cm  head {math.degrees(lane.heading):+.1f} deg")
    else:
        rows.append("no lane")

    if plan is not None and plan.get("hud"):
        d = plan["hud"]
        rows.append(f"pose   x {d['pose_x'] / k:+.1f} cm  th {math.degrees(d['pose_theta']):+.1f} deg")
        rows.append(f"target x {d['target'] / k:+.1f} cm  trim {d['trim'] / k:+.1f}")
        if plan.get("look"):
            lx, lz = plan["look"]
            rows.append(f"aim    {abs(lx) / k:.1f} cm {'right' if lx > 0 else 'left'}, {lz / k:.0f} ahead")
        rows.append(f"turn {d['omega']:+.2f} rad/s  curve {d['kappa'] * k * 100:+.2f} /m")
        if d.get("yaw_meas") is not None or d.get("yaw_gain") is not None:
            real = "  -  " if d.get("yaw_meas") is None else f"{d['yaw_meas']:+.2f}"
            rows.append(f"real turn {real}  applied {d.get('omega_applied', 0.0):+.2f}  gain {d.get('yaw_gain', 1.0):.2f}")
        unit = "% PWM" if d.get("duty") else "cm/s"
        if d.get("angle_target") is not None:
            rows.append(f"angle want {math.degrees(d['angle_target']):+.1f}  err {math.degrees(d['angle_error']):+.1f} deg  PID {d['u']:+.1f}%")
        if plan.get("observe"):
            rows.insert(0, "OBSERVE: wheels off")
            rows.append(f"would send L {d['left']:.1f}  R {d['right']:.1f} {unit}")
        else:
            rows.append(f"wheels L {d['left']:.1f}  R {d['right']:.1f} {unit}")

    line_h = 12
    box_w = 7 * max(len(r) for r in rows) + 4
    box_h = line_h * len(rows) + 4
    top = 20 if config.SHOW_LANES else 0     # keep clear of the detector's one-line label
    roi = frame[top:top + box_h, 0:box_w]
    roi[:] = (roi * 0.35).astype(roi.dtype)
    for i, row in enumerate(rows):
        cv2.putText(frame, row, (3, top + 12 + i * line_h), font, 0.36, (190, 255, 190), 1, cv2.LINE_AA)
    return frame
