"""What the follower sees and wants, drawn on the top-down view (the 2D image).

Drawn over the warped floor: the lane lines the detector fitted, carried down to the car (solid = seen,
dashed = carried to the car, dotted = carried on ahead), the centre of the lane being aimed for, the car's
front, the ERROR (an arrow along the car's front edge from the car to that lane centre) and the PID's
steering (an arrow across the car). While merging, the S-shaped curve the PID is following is drawn too.
x is cm right of the car, z is cm ahead of it.
"""

import math

import config


def _dashed(cv2, img, p0, p1, color, thickness, dash, gap):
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


def _pose(detector, w, h):
    """(focal, tilt, camera height) of the floor model, or None."""
    import birdseye
    horizon = detector.horizon_row
    if horizon is None:
        horizon = config.LANE_HORIZON_FRAC * h
    lane_px = detector.lane_width_px or config.LANE_DEFAULT_WIDTH_FRAC * w
    return birdseye.camera_pose(w, h, horizon, lane_px)


def s_curve_on_floor(info, slope, z_top):
    """The S-curve the PID is following, as floor points [(x cm right of the car, z cm ahead)], or None.

    The curve is in time (scurve.py). To lay it on the floor its whole length is drawn MERGE_CURVE_LENGTH_CM long,
    and it is cut down as the merge goes on, so the drawing and the car's progress agree. The car's heading is
    taken as the lane's slope. It carries on straight at the destination lane's centre to the top of the view."""
    if not info or not info.get("path") or info.get("pos") is None or not info.get("path_total_s"):
        return None
    per_s = config.MERGE_CURVE_LENGTH_CM / info["path_total_s"]
    pts = []
    for tau, target in info["path"]:
        z = tau * per_s
        pts.append(((target - info["pos"]) * config.LANE_WIDTH_CM + slope * z, z))
    x_end = pts[-1][0] - slope * pts[-1][1]
    if z_top > pts[-1][1]:
        pts.append((x_end + slope * z_top, z_top))
    return pts


def _fits(detector, view, w, h):
    """The detector's chosen left and right line as x = a*z + b on the floor: {name: (a, b, z_lo, z_hi, colour)}."""
    import numpy as np
    from lane_detector import LaneDetector
    d = detector.debug
    pose = _pose(detector, w, h)
    if pose is None:
        return {}
    kind = d.get("lane", 1)
    yellow, pink = config.OUTER_YELLOW_BGR, config.INNER_PINK_BGR
    fits = {}
    for name, line, color in (("left", d.get("left"), yellow if kind == 0 else pink),
                              ("right", d.get("right"), yellow if kind == 2 else pink)):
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
        a, b = np.polyfit(zs, xs, 1)
        fits[name] = (float(a), float(b), float(zs.min()), float(zs.max()), color)
    return fits


def draw(img, detector, view, w, h, info):
    """Draw on the top-down view (in place). info is the follower's overlay dict (or None)."""
    if img is None or detector is None or not getattr(detector, "debug", None):
        return img
    import cv2
    font = cv2.FONT_HERSHEY_SIMPLEX
    fits = _fits(detector, view, w, h)
    z_car, z_top = -view.behind, view.ahead

    def px(x, z):
        return view._to_px(x, z)

    def seg(a, b, z0, z1, color, thick, style):
        p0, p1 = px(a * z0 + b, z0), px(a * z1 + b, z1)
        if style == "solid":
            cv2.line(img, p0, p1, color, thick, cv2.LINE_AA)
        elif style == "dashed":
            _dashed(cv2, img, p0, p1, color, thick, 7, 5)
        else:
            _dashed(cv2, img, p0, p1, tuple(int(c * 0.6) for c in color), 1, 2, 6)

    for _name, (a, b, lo, hi, color) in fits.items():
        seg(a, b, z_car, lo, color, 2, "dashed")
        seg(a, b, lo, hi, color, 3, "solid")
        if hi < z_top:
            seg(a, b, hi, z_top, color, 1, "dotted")
    # where each line passes the car's front, with its distance
    for name, (a, b, _lo, _hi, color) in fits.items():
        p = px(b, 0.0)
        cv2.circle(img, p, 3, color, -1, cv2.LINE_AA)
        label = f"{abs(b):.0f}cm"
        x = p[0] - 4 - 6 * len(label) if name == "left" else p[0] + 4
        cv2.putText(img, label, (x, p[1] + 12), font, 0.33, color, 1, cv2.LINE_AA)

    if info is not None:
        cv2.rectangle(img, (0, 17), (128, 104), (0, 0, 0), -1)      # a dark panel under the text
    if info is not None and info.get("pos") is not None and info.get("target_pos") is not None:
        slope = sum(f[0] for f in fits.values()) / len(fits) if fits else 0.0
        # The lane being aimed for, at its TRUE width. The car's position on the course (pos, in lane widths from
        # the left yellow line) puts its left edge (target - 0.5 lane widths) and its right edge (+ 0.5) at known
        # distances from the car, so the band is always LANE_WIDTH_CM wide whatever the line fits say.
        half_lane = 0.5 * config.LANE_WIDTH_CM
        cx = (info["target_pos"] - info["pos"]) * config.LANE_WIDTH_CM          # the lane's centre, cm right of the car
        import numpy as np
        band = np.array([px(cx - half_lane + slope * z_car, z_car), px(cx - half_lane + slope * z_top, z_top),
                         px(cx + half_lane + slope * z_top, z_top), px(cx + half_lane + slope * z_car, z_car)], np.int32)
        shade = img.copy()
        cv2.fillPoly(shade, [band], (120, 90, 40))
        cv2.addWeighted(shade, 0.35, img, 0.65, 0, img)
        for edge in (-half_lane, half_lane):
            cv2.line(img, px(cx + edge + slope * z_car, z_car), px(cx + edge + slope * z_top, z_top),
                     (255, 255, 255), 1, cv2.LINE_AA)
        cyan = (255, 200, 0)
        seg(slope, cx, z_car, z_top, cyan, 1, "dashed")
        # the ERROR: from the car's front to the lane centre, along the front edge
        err_color = (255, 0, 255)
        p0, p1 = px(0.0, 0.0), px(cx, 0.0)
        if abs(p1[0] - p0[0]) > 2:
            cv2.arrowedLine(img, p0, p1, err_color, 3, cv2.LINE_AA, tipLength=0.4)
        cv2.circle(img, p1, 4, cyan, -1, cv2.LINE_AA)
        e = info["error"]
        cv2.putText(img, f"error {e:+.2f}", (3, 30), font, 0.4, err_color, 1, cv2.LINE_AA)
        cv2.putText(img, "car RIGHT of centre" if e > 0.02 else "car LEFT of centre" if e < -0.02 else "on the centre",
                    (3, 44), font, 0.34, err_color, 1, cv2.LINE_AA)
        path = s_curve_on_floor(info, slope, z_top)
        if path is not None:
            import numpy as np
            poly = np.array([px(x, z) for x, z in path], np.int32)
            cv2.polylines(img, [poly], False, (0, 0, 0), 5, cv2.LINE_AA)
            cv2.polylines(img, [poly], False, (255, 255, 255), 2, cv2.LINE_AA)
            cv2.circle(img, tuple(int(v) for v in poly[0]), 4, (255, 255, 255), -1, cv2.LINE_AA)
            cv2.putText(img, "S-curve", (3, 99), font, 0.4, (255, 255, 255), 1, cv2.LINE_AA)
    elif info is not None:
        cv2.putText(img, f"error {info['error']:+.2f} (image row)", (3, 30), font, 0.4, (255, 0, 255), 1, cv2.LINE_AA)

    if info is not None:
        # the PID's steering: an arrow across the car, pointing the way the car is asked to turn
        corr = info["correction"]
        frac = max(-1.0, min(1.0, corr / max(config.MAX_CORRECTION, 1e-3)))
        y = view.size[1] - 14
        mid = view.size[0] // 2
        color = (0, int(255 - 120 * abs(frac)), int(60 + 195 * abs(frac)))
        if abs(corr) >= 0.5:
            length = int(14 + (mid - 30) * abs(frac))
            d = -1 if corr > 0 else 1                       # positive correction = turn left
            cv2.arrowedLine(img, (mid - d * length // 2, y), (mid + d * length // 2, y), color,
                            4, cv2.LINE_AA, tipLength=0.4)
        else:
            cv2.circle(img, (mid, y), 5, (0, 200, 0), -1, cv2.LINE_AA)
        cv2.putText(img, "steer " + ("LEFT" if corr > 0.5 else "RIGHT" if corr < -0.5 else "straight"),
                    (3, 58), font, 0.4, color, 1, cv2.LINE_AA)
        cv2.putText(img, f"P{info['p']:+.1f} I{info['i']:+.1f} D{info['d']:+.1f}", (3, 72), font, 0.34,
                    (255, 255, 255), 1, cv2.LINE_AA)
        cv2.putText(img, f"L {info['left']:.0f}  R {info['right']:.0f}", (3, 85), font, 0.34,
                    (255, 255, 255), 1, cv2.LINE_AA)
    return img


def draw_camera(img, detector, w, h, info):
    """Draw the S-curve the PID is following on the camera image (in place)."""
    if img is None or not info or detector is None or not getattr(detector, "debug", None):
        return img
    pose = _pose(detector, w, h)
    if pose is None:
        return img
    import cv2
    import numpy as np
    focal, tilt, cam_h = pose
    s, c = math.sin(tilt), math.cos(tilt)
    slope = 0.0
    fits = _fits(detector, None, w, h)
    if fits:
        slope = sum(f[0] for f in fits.values()) / len(fits)
    path = s_curve_on_floor(info, slope, config.BIRDSEYE_RANGE_CM)
    if path is None:
        return img
    pts = []
    for x, z in path:
        z_cam = cam_h * s + z * c
        if z_cam <= 1e-3:
            continue
        y_cam = cam_h * c - z * s
        u, v = int(round(w / 2 + focal * x / z_cam)), int(round(h / 2 + focal * y_cam / z_cam))
        if 0 <= v < h:
            pts.append((u, v))
    if len(pts) >= 2:
        poly = np.array(pts, np.int32)
        cv2.polylines(img, [poly], False, (0, 0, 0), 4, cv2.LINE_AA)
        cv2.polylines(img, [poly], False, (255, 255, 255), 2, cv2.LINE_AA)
    return img
