"""The path the car is following, and how to show it.

LanePath is the planned lateral path for a lane change: a smooth S-curve
(quintic, zero slope and curvature at both ends) from the lane the car is
leaving to the next one, laid down along the wheel odometer when the change
starts. The planner hands the controller the point on that curve one
lookahead ahead, so pure pursuit tracks a real curve instead of a step.
The curve's shape is fixed when it is planned; the car's position on it
comes from the fused pose every frame. When the camera locks onto the new
pair of lines ("relock"), the same curve is expressed relative to the new
lane center.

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

import ackermann
import config

INF = float("inf")

_lock = threading.Lock()
_plan = None


def lane_scale():
    """Controller lateral units per real cm. 1.0 now: the controller works in real cm."""
    true_w = getattr(config, "LANE_WIDTH_TRUE_CM", config.LANE_WIDTH_CM)
    return config.LANE_WIDTH_CM / max(true_w, 1e-3)


class LanePath:
    def __init__(self, s0, x0, x1, length, start_heading=0.0):
        self.start_slope = math.tan(start_heading) * lane_scale()
        self.s0 = float(s0)
        self.x0 = float(x0)
        self.x1 = float(x1)
        self.length = max(float(length), 5.0)      # cm
        self.settling = False                     # True once the car is arriving in the new lane (planner)

    @property
    def s_end(self):
        return self.s0 + self.length

    @staticmethod
    def _blend(t):
        t = min(1.0, max(0.0, t))
        return t * t * t * (10.0 - 15.0 * t + 6.0 * t * t)

    def offset_at(self, s):
        """Lateral target at odometer position s."""
        t = min(1.0, max(0.0, (s - self.s0) / self.length))
        # Match the incoming heading and end parallel to the destination lane.
        tangent = self.start_slope * self.length * t * (1-t)**3 * (1+3*t)
        return self.x0 + (self.x1 - self.x0) * self._blend(t) + tangent

    def heading_at(self, s):
        t = min(1.0, max(0.0, (s - self.s0) / self.length))
        slope = 30 * (self.x1-self.x0) / self.length * t*t * (1-t)**2
        slope += self.start_slope * (1-t)**2 * (1+2*t-15*t*t)
        return math.atan(slope / lane_scale())

    def recenter(self):
        """Translate the curve to the destination lane's coordinate frame."""
        self.x0 -= self.x1
        self.x1 = 0.0

    def steering_blend(self, s):
        """Fade extra merge steering in and out without a step at relock."""
        progress = min(1.0, max(0.0, (s - self.s0) / self.length))
        return math.sin(math.pi * progress) ** 2


class TurnPath:
    """The sharp way past a close obstacle: turn hard, drive straight, turn back.

    The crossing angle is solved from the two distances, so there is always
    exactly one curve and it is only as sharp as it has to be. x0 and x1 are
    the drive axle's start and end across the track (real cm from the starting
    lane's centre) and forward is the distance the axle may use to get there.
    Pass None for the shortest two-arc crossing, for a full clearance check.
    Each arc uses the calibrated limit in the direction the front wheels turn.
    feasible is False when there is not the room for that."""

    def __init__(self, s0, x0, x1, forward, heading=0.0):
        self.s0 = float(s0)
        self.side = 1.0 if x1 >= x0 else -1.0
        self.target = x1                          # axle, across, when finished
        self.turn_out_radius = ackermann.min_radius(self.side < 0)
        self.turn_back_radius = ackermann.min_radius(self.side > 0)
        turn_out, turn_back = self.turn_out_radius, self.turn_back_radius
        total_radius = turn_out + turn_back
        start = self.side * heading               # angle already turned toward that side
        across = abs(x1 - x0)
        across_at_full_turn = turn_out * math.cos(start) + turn_back
        arc_cos = (across_at_full_turn - across) / total_radius
        if forward is None:
            # Turning back immediately after the first arc minimizes forward travel.
            self.feasible = 0.0 <= arc_cos <= 1.0
            self.angle = math.acos(max(0.0, min(1.0, arc_cos)))
            self.feasible = self.feasible and self.angle >= max(0.0, start)
        else:
            # Removing the straight segment leaves p sin a - q cos a = total radius.
            p = max(forward, 0.0) + turn_out * math.sin(start)
            q = across - across_at_full_turn
            size = max(math.hypot(p, q), 1e-9)
            self.feasible = size >= total_radius
            angle = math.asin(min(1.0, total_radius / size)) + math.atan2(q, p)
            self.angle = min(math.pi / 2, max(0.0, angle))
            # Less sideways distance than the two arcs alone cover: no straight part, a smaller angle.
            if across_at_full_turn - total_radius * math.cos(self.angle) > across:
                self.angle = math.acos(max(-1.0, min(1.0, arc_cos)))
                self.feasible = (total_radius * math.sin(self.angle) - turn_out * math.sin(start)
                                 <= max(forward, 0.0))
        self.feasible = self.feasible and self.angle >= max(0.0, start)
        rise = turn_out * (math.cos(start) - math.cos(self.angle))
        fall = turn_back * (1.0 - math.cos(self.angle))
        straight = max(0.0, across - rise - fall) / max(math.sin(self.angle), 1e-6)
        # Axle poses (across, along, heading toward the side), for the checks and drawing.
        poses = []
        x = z = 0.0
        for radius, begin, end in ((turn_out, start, self.angle), (None, self.angle, self.angle),
                                   (turn_back, self.angle, 0.0)):
            x_start, z_start = x, z
            for i in range(25):
                f = i / 24
                if radius is None:
                    a = begin
                    x = x_start + straight * f * math.sin(a)
                    z = z_start + straight * f * math.cos(a)
                else:
                    a = begin + (end - begin) * f
                    turn = 1.0 if end >= begin else -1.0
                    x = x_start + turn * radius * (math.cos(begin) - math.cos(a))
                    z = z_start + turn * radius * (math.sin(a) - math.sin(begin))
                poses.append((x0 + self.side * x, z, self.side * a))
        arm = config.CORNER_CAMERA_TO_AXLE_CM
        if forward is not None:
            self.feasible = self.feasible and z <= max(0.0, forward) + 1e-6
        z0 = -arm * math.cos(heading)             # the axle, seen from the camera now
        self.poses = [(px, z0 + pz, h) for px, pz, h in poses]
        # The same curve as the camera moves along it, for offset_at and the overlays.
        self._camera = []
        for px, pz, h in self.poses:
            along = pz + arm * math.cos(h)
            if not self._camera or along > self._camera[-1][0]:
                self._camera.append((along, (px + arm * math.sin(h)) * lane_scale(), h))
        self.x0 = self._camera[0][1]
        self.x1 = self._camera[-1][1]
        self.length = max(self._camera[-1][0], 5.0)

    @property
    def s_end(self):
        return self.s0 + self.length

    def _at(self, s, column):
        d = s - self.s0
        table = self._camera
        if d <= table[0][0]:
            return table[0][column]
        for a, b in zip(table, table[1:]):
            if d <= b[0]:
                f = (d - a[0]) / (b[0] - a[0])
                return a[column] + f * (b[column] - a[column])
        return table[-1][column]

    def offset_at(self, s):
        return self._at(s, 1)

    def heading_at(self, s):
        return self._at(s, 2)

    def steering_blend(self, s):
        return 0.0                                # the planner drives the wheels itself


def wheel_section(x, z, sin_h, cos_h):
    """Axle centre and outside half-width, referenced to the camera in real cm."""
    arm = config.CORNER_CAMERA_TO_AXLE_CM
    half_width = (config.WHEEL_BASE_CM + config.CAR_WHEEL_WIDTH_CM) / 2
    return x - arm*sin_h, z - arm*cos_h, half_width


def vehicle_plan(path, s_car, x_car, heading, lookahead, rng=None, step=5.0):
    """The path ahead of the car, in the vehicle frame (x right, z ahead,
    controller units), plus the lookahead point. path None = lane centre.
    heading + is nose right, as the controller uses it."""
    k = lane_scale()
    rng = rng if rng is not None else getattr(config, "PLAN_RANGE_CM", 100.0)
    ch, sh = math.cos(heading), math.sin(heading)
    pts = []
    edges = [[], []] if path is not None else []
    n = max(2, int(rng / step))
    for i in range(n + 1):
        dz_true = rng * i / n
        xp = path.offset_at(s_car + dz_true) if path is not None else 0.0
        rel_x = xp - x_car
        dz = dz_true * k
        x, z = rel_x * ch - dz * sh, rel_x * sh + dz * ch
        pts.append([x, z])
        if edges:
            h = path.heading_at(s_car + dz_true) - heading
            sin_h, cos_h = math.sin(h), math.cos(h)
            axle_x, axle_z, half = wheel_section(x / k, z / k, sin_h, cos_h)
            for trace, side in zip(edges, (-half, half)):
                trace.append([(axle_x + side*cos_h)*k, (axle_z - side*sin_h)*k])
    look_true = lookahead / k
    xl = path.offset_at(s_car + look_true) if path is not None else 0.0
    rel_x = xl - x_car
    look = [rel_x * ch - lookahead * sh, rel_x * sh + lookahead * ch]
    return pts, look, edges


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
    for points, thickness in [(edge, 1) for edge in plan.get("edges", [])] + [(plan.get("pts", []), 2)]:
        prev = None
        for x, z in points:
            p = _floor_to_pixel(x, z, w, h, pose)
            if p is not None and prev is not None and 0 <= p[1] < h and 0 <= prev[1] < h:
                cv2.line(frame, prev, p, color, thickness, cv2.LINE_AA)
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


def draw_lane_lines(img, detector, view, w, h, lane=None):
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
    from lane_detector import LaneDetector, lane_pair
    d = detector.debug
    horizon = detector.horizon_row
    if horizon is None:
        horizon = config.LANE_HORIZON_FRAC * h
    lane_px = detector.lane_width_px or config.LANE_DEFAULT_WIDTH_FRAC * w
    pose = birdseye.camera_pose(w, h, horizon, lane_px)
    if pose is None:
        return img
    kind = d.get("lane", 1)
    disp = getattr(config, "TAPE_DISPLAY", {"red": ("red", "", (0, 0, 255)), "yellow": ("yellow", "", (0, 255, 255))})
    red, yellow = disp["red"][2], disp["yellow"][2]
    fits = {}
    paint = {"red": red, "yellow": yellow}
    left_color, right_color = lane_pair(kind)      # keeps a lane number off the course in range
    for name, line, color in (("left", d.get("left"), paint[left_color]),
                              ("right", d.get("right"), paint[right_color])):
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

    # The two tapes are parallel on the floor, so when both are seen they get one common slope
    # (the mean). Each keeps the point it was seen at, so the drawn line still sits on its tape.
    if "left" in fits and "right" in fits:
        common = 0.5 * (fits["left"][0] + fits["right"][0])
        for name in ("left", "right"):
            a, b, lo, hi, color = fits[name]
            zm = 0.5 * (lo + hi)
            fits[name] = (common, a * zm + b - common * zm, lo, hi, color)

    # 2026-12-10: the rest of the course (config.COURSE_TAPES) from the lane's own lines: parallel, one
    # lane width apart. Thin dashed in each tape's colour, lane numbers ahead (own lane white). Standing
    # still too: it needs only this frame's lines.
    if getattr(config, "LANE_DRAW_COURSE", 1) and fits:
        from lane_detector import course_tapes
        ref = "left" if "left" in fits else "right"
        a, b = fits[ref][0], fits[ref][1]
        k_ref = kind if ref == "left" else kind + 1
        step = config.LANE_WIDTH_CM * math.sqrt(1.0 + a * a)      # perpendicular width -> sideways at fixed z
        tapes = course_tapes()
        drawn = {kind: "left" in fits, kind + 1: "right" in fits}
        for k, tape in enumerate(tapes):
            if drawn.get(k):
                continue
            seg(a, b + (k - k_ref) * step, z_car, z_top, paint[tape], 2, "dashed")
        z_lab = min(z_top - 5.0, 45.0)
        for index in range(len(tapes) - 1):
            x = a * z_lab + b + (index + 0.5 - k_ref) * step
            px, py = view._to_px(x, z_lab)
            if 0 <= px < img.shape[1] - 14:
                mine = index == kind
                cv2.putText(img, f"L{index}", (px - 8, py), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                            (255, 255, 255) if mine else (170, 170, 170), 2 if mine else 1, cv2.LINE_AA)

    for name, (a, b, z_lo, z_hi, color) in fits.items():
        seg(a, b, z_car, z_lo, color, 2, "dashed")       # carried down to the car
        seg(a, b, z_lo, z_hi, color, 3, "solid")         # seen
        if z_hi < z_top:
            seg(a, b, z_hi, z_top, color, 1, "dotted")   # carried on ahead

    k = lane_scale()
    # Where the tapes pass the car's front (z = 0), sideways, in the floor model's cm.
    at_car = {name: f[1] for name, f in fits.items()}
    true_w = config.LANE_WIDTH_CM
    # The car's place between the tapes, in TRUE cm. Both tapes are measured at the same row, so
    # the ratio of the two distances does not depend on the scale of the floor model; the
    # known 19.05 cm gap between the tapes then gives each side in real cm.
    left_cm = right_cm = None
    if "left" in at_car and "right" in at_car and at_car["left"] < 0 < at_car["right"]:
        span = at_car["right"] - at_car["left"]
        slope = fits["left"][0]
        stretch = (1.0 + slope * slope) ** 0.5             # 1 / cos(angle of the tapes to the car's heading)
        # Distances from the car to each tape, measured square to the tape (true cm).
        left_cm = true_w * (-at_car["left"]) / span
        right_cm = true_w * at_car["right"] / span
        # The lane at its TRUE width as a faint band. Cut sideways across a tilted lane it is
        # 19.05 * stretch wide, and its centre is where those two distances put it.
        cx = 0.5 * (right_cm - left_cm) * stretch           # lane centre, cm right of the car, sideways
        half_lat = 0.5 * true_w * stretch
        band = np.array([view._to_px(cx - half_lat + slope * z_car, z_car),
                         view._to_px(cx - half_lat + slope * z_top, z_top),
                         view._to_px(cx + half_lat + slope * z_top, z_top),
                         view._to_px(cx + half_lat + slope * z_car, z_car)], np.int32)
        shade = img.copy()
        cv2.fillPoly(shade, [band], (120, 90, 40))
        cv2.addWeighted(shade, 0.30, img, 0.70, 0, img)
        for edge in (-half_lat, half_lat):
            cv2.line(img, view._to_px(cx + edge + slope * z_car, z_car),
                     view._to_px(cx + edge + slope * z_top, z_top), (255, 255, 255), 1, cv2.LINE_AA)
        # the centre line of the lane, and the car's offset from it
        _dashed(img, view._to_px(cx + slope * z_car, z_car), view._to_px(cx + slope * z_top, z_top),
                (0, 220, 0), 1, 6, 5)
        if abs(cx) * view.scale > 2:
            cv2.arrowedLine(img, view._to_px(0, 0), view._to_px(cx, 0), (255, 0, 255), 3, cv2.LINE_AA,
                            tipLength=0.4)
        cv2.rectangle(img, (0, 17), (img.shape[1], 46), (0, 0, 0), -1)
        cv2.putText(img, f"left {left_cm:.1f} cm | right {right_cm:.1f} cm   (lane {true_w:.2f})",
                    (3, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.36, (255, 255, 255), 1, cv2.LINE_AA)
        off = 0.5 * (left_cm - right_cm)                   # car right of the lane centre, square to the tape
        side = "right of centre" if off > 0.3 else "left of centre" if off < -0.3 else "on the centre"
        cv2.putText(img, f"car {abs(off):.1f} cm {side}",
                    (3, 41), cv2.FONT_HERSHEY_SIMPLEX, 0.34, (255, 0, 255), 1, cv2.LINE_AA)
    # Where each line passes the car, with the distance from the car's centre.
    for name, (a, b, _lo, _hi, color) in fits.items():
        p = view._to_px(b, 0.0)
        cv2.circle(img, p, 3, color, -1, cv2.LINE_AA)
        if left_cm is not None:
            dist = left_cm if name == "left" else right_cm
        else:
            dist = abs(b) / (k * (1.0 + a * a) ** 0.5)
        label = f"{dist:.1f}cm"
        x = p[0] - 4 - 7 * len(label) if name == "left" else p[0] + 5
        cv2.putText(img, label, (x, p[1] + 14), cv2.FONT_HERSHEY_SIMPLEX, 0.38, color, 1, cv2.LINE_AA)
    if lane is not None:
        # The car's heading against the lane, the same number the controller steers with
        # (+ = nose pointing right of the lane direction). It is only a real heading when both
        # tapes are seen; with one tape the controller ignores it.
        deg = math.degrees(lane.heading)
        both = lane.left_lane_exists and lane.right_lane_exists
        where = "nose RIGHT" if deg > 0.5 else "nose LEFT" if deg < -0.5 else "straight"
        cv2.rectangle(img, (0, 46), (img.shape[1], 60), (0, 0, 0), -1)
        cv2.putText(img, f"heading {deg:+.1f} deg ({where})" + ("" if both else "  [1 tape]"),
                    (3, 57), cv2.FONT_HERSHEY_SIMPLEX, 0.36,
                    (0, 255, 255) if both else (0, 140, 255), 1, cv2.LINE_AA)
    cv2.putText(img, "solid: seen   dashed: extended", (3, img.shape[0] - 5),
                cv2.FONT_HERSHEY_SIMPLEX, 0.33, (170, 170, 170), 1, cv2.LINE_AA)
    return img


def corner_path(phase, to_turn, direction, turned, target, radius, step=0.12):
    """What a corner will drive, as (cm right, cm ahead of the camera) points: on to the turn point,
    round an arc of that radius for the angle still to turn, then straight. direction +1 = right."""
    z = -config.CAMERA_TO_REAR_AXLE_CM
    if phase == "approach":
        remaining, straight = target or math.radians(config.CORNER_ANGLE_DEG), max(0.0, to_turn)
    else:
        remaining, straight = (max(0.0, target - turned) if phase == "turn" else 0.0), 0.0
    points = [(0.0, z), (0.0, z + straight)]
    count = max(1, int(math.ceil(remaining / step)))
    for i in range(1, count + 1):
        angle = remaining * i / count
        points.append((direction * radius * (1.0 - math.cos(angle)), z + straight + radius * math.sin(angle)))
    x, ahead = points[-1]
    points.append((x + direction * 30.0 * math.sin(remaining), ahead + 30.0 * math.cos(remaining)))
    return points


def draw_birdseye(img, plan, view):
    """Draw the plan on the top-down view (in place). view is the BirdsEye."""
    if plan is None or img is None:
        return img
    import cv2
    changing = plan.get("state") == "CHANGE_LANE"
    color = (255, 200, 0) if changing else (120, 255, 120)
    for points, thickness in [(edge, 1) for edge in plan.get("edges", [])] + [(plan.get("pts", []), 2)]:
        prev = None
        for x, z in points:
            p = view._to_px(x, z)
            if prev is not None:
                cv2.line(img, prev, p, color, thickness, cv2.LINE_AA)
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
        # 2026-12-12 (user): inches on the HUD
        rows.append(f"line L {left_cm / 2.54:.1f}  R {right_cm / 2.54:.1f} in")
        rows.append(f"camera off {lane.offset / k / 2.54:+.1f} in  head {math.degrees(lane.heading):+.1f} deg")
        # What the tape ahead does: bend radius from the sampled curvature, a sighted corner,
        # how far the sampled tape reaches. The fit itself only uses the straight part.
        parts = []
        if lane.bend_curvature > 1.0 / 300.0 and (config.BEND_AIM or config.BEND_FEEDFORWARD):
            parts.append(f"bend R {1.0 / lane.bend_curvature / 2.54:.0f} in")   # only when it steers
        if lane.corner is not None:
            parts.append(f"corner {'R' if lane.corner.direction > 0 else 'L'} {lane.corner.distance_cm / 2.54:.0f} in")
        # "tape to" dropped from the HUD 2026-12-12: it is where the straight fit stops, 5-12 in long
        # against the tape measure, and was read as the corner distance.
        if parts:
            rows.append("  ".join(parts))
    else:
        rows.append("no lane")

    if plan is not None and plan.get("hud"):
        d = plan["hud"]
        rows.append(f"pose   x {d['pose_x'] / k / 2.54:+.1f} in  th {math.degrees(d['pose_theta']):+.1f} deg")
        rows.append(f"target x {d['target'] / k:+.1f} cm  trim {d['trim'] / k:+.1f}")
        if plan.get("look"):
            lx, lz = plan["look"]
            rows.append(f"aim    {abs(lx) / k:.1f} cm {'right' if lx > 0 else 'left'}, {lz / k:.0f} ahead")
        rows.append(f"turn {d['omega']:+.2f} rad/s  curve {d['kappa'] * k * 100:+.2f} /m")
        if plan.get("observe"):
            rows.insert(0, "OBSERVE: wheels off")
            rows.append(f"would send duty L {d['left']:.0f}  R {d['right']:.0f} %")
        else:
            rows.append(f"duty L {d['left']:.0f}  R {d['right']:.0f} %")

    line_h = 12
    box_w = 7 * max(len(r) for r in rows) + 4
    box_h = line_h * len(rows) + 4
    top = 20 if config.SHOW_LANES else 0     # keep clear of the detector's one-line label
    roi = frame[top:top + box_h, 0:box_w]
    roi[:] = (roi * 0.35).astype(roi.dtype)
    for i, row in enumerate(rows):
        cv2.putText(frame, row, (3, top + 12 + i * line_h), font, 0.36, (190, 255, 190), 1, cv2.LINE_AA)
    return frame
