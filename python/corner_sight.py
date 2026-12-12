"""corner_sight.py: a 90-degree corner sighting from the lane detector's fitted lines.

A sharp corner shows as the followed (inside) tape's straight fit ending where a FLAT line (tape running
across the picture, |dx/dy| >= FLAT_SLOPE) begins, and that flat leg extending away to one side only:
the side it extends to is the turn direction. Distance = floor z of the junction. Needs the camera pose.
"""
import math

FLAT_SLOPE = 2.5        # |dx/dy| of a line that counts as tape running across the image
JOIN_CM = 14.0          # the straight part must end within this of the leg (floor cm)
LEG_MIN_PX = 40         # the leg has to be at least this long in the image
ONE_SIDED = 0.8         # share of the leg's length that must lie on the turn side of the junction


def _to_floor(u, v, w, h, pose):
    focal, tilt, cam_h = pose
    a = (u - w / 2) / focal; b = (v - h / 2) / focal
    s, c = math.sin(tilt), math.cos(tilt)
    down = b * c + s
    if down <= 1e-3:
        return None
    k = cam_h / down
    return a * k, (c - b * s) * k


def sight(debug, w, h, pose):
    """(distance_cm, direction, junction_row, junction_col) or None. debug = LaneDetector.debug."""
    if debug is None or pose is None:
        return None
    flats, steeps = [], []
    for key in ("left", "right"):
        line = debug.get(key)
        if line is not None:
            (flats if abs(line.slope) >= FLAT_SLOPE else steeps).append(line)
    for key in ("left_extra", "right_extra"):
        for line in debug.get(key, ()):
            (flats if abs(line.slope) >= FLAT_SLOPE else steeps).append(line)
    best = None
    for leg in flats:
        xs = [x for _y, x in leg.points]; ys = [y for y, _x in leg.points]
        if max(xs) - min(xs) < LEG_MIN_PX:
            continue
        y_leg = sum(ys) / len(ys)
        for tape in steeps:
            # the tape's far (top) end, and the leg at that column
            y_end = tape.y_top
            x_end = tape.x_at(y_end)
            x_at_leg = tape.x_at(y_leg)
            p_end = _to_floor(x_end, y_end, w, h, pose)
            p_leg = _to_floor(x_at_leg, y_leg, w, h, pose)
            if p_end is None or p_leg is None:
                continue
            if not (-JOIN_CM <= p_leg[1] - p_end[1] <= JOIN_CM):
                continue              # the straight part does not end at this leg
            if not (min(xs) - 25 <= x_at_leg <= max(xs) + 25):
                continue              # the leg is not where the tape meets it
            left_len = max(0.0, x_at_leg - min(xs)); right_len = max(0.0, max(xs) - x_at_leg)
            total = left_len + right_len
            if total <= 0:
                continue
            if left_len / total >= ONE_SIDED:
                direction = -1
            elif right_len / total >= ONE_SIDED:
                direction = +1
            else:
                continue              # leg runs both ways past the tape: the outer tape's leg, or a crossing
            dist = p_leg[1]
            score = (len(tape.points), -abs(p_leg[1] - p_end[1]))
            if best is None or score > best[0]:
                best = (score, dist, direction, y_leg, x_at_leg)
    if best is None:
        return None
    _s, dist, direction, y_leg, x_leg = best
    return dist, direction, y_leg, x_leg


# ---- rule B: the traced tail of the followed tape turns sideways ---------------------------------
TAIL_MIN_PTS = 5        # traced points past the straight fit
TAIL_MIN_CM = 3.5       # the tail must move at least this far sideways on the floor (the trace often hops
                        # to the next tape after ~30 px of leg) ...
TAIL_NEAR_CM = 20.0     # the leg must lie within this range of the straight part's end
TAIL_SIDEWAYS = 1.2     # ... and at least this many times more sideways than ahead
TAIL_ROWS = 7           # the leg stays within this many image rows of its first point
TAIL_HOP_PX = 16        # a bigger step between traced points = the tracer hopped to another tape


def sight_tail(debug, w, h, pose):
    """(distance_cm, direction, junction_row, junction_col) from the tape tracer's tail, or None."""
    if debug is None or pose is None:
        return None
    best = None
    for key in ("left", "right"):
        line = debug.get(key)
        if line is None or abs(line.slope) >= FLAT_SLOPE:
            continue
        fitted = line.fitted or len(line.points)
        tail = list(getattr(line, "curve_points", ()) or ())[fitted:]
        if len(tail) < TAIL_MIN_PTS:
            continue
        # Only the first stretch after the junction: the leg. In the picture the leg stays within a few
        # rows of where it starts; a bigger row change, or a hop between points, means the tracer moved
        # on to another tape. (Image rows, not floor cm: one row is several cm at this range.)
        seg_img = [tail[0]]
        for (y, x) in tail[1:]:
            qy, qx = seg_img[-1]
            if abs(y - tail[0][0]) > TAIL_ROWS or math.hypot(y - qy, x - qx) > TAIL_HOP_PX:
                break
            seg_img.append((y, x))
        seg = [p for y, x in seg_img if (p := _to_floor(x, y, w, h, pose)) is not None and p[1] > 0]
        if len(seg) < TAIL_MIN_PTS:
            continue
        dx = seg[-1][0] - seg[0][0]
        # range change along the leg: median of the far half against median of the near half (single
        # traced points sit a few rows off, which is 5-10 cm at this range)
        half = len(seg) // 2
        near_z = sorted(p[1] for p in seg[:half] or seg)
        far_z = sorted(p[1] for p in seg[half:])
        dz = far_z[len(far_z) // 2] - near_z[len(near_z) // 2]
        if abs(dx) < TAIL_MIN_CM or abs(dx) < TAIL_SIDEWAYS * abs(dz):
            continue
        # the leg's range from the half of the segment away from the vertex (the vertex blob pulls
        # the first traced points low in the picture)
        zs = sorted(p[1] for p in seg[len(seg) // 2:])
        leg_z = zs[len(zs) // 2]
        y_j, x_j = line.points[-1]          # far end of the straight fit = the junction
        p_j = _to_floor(x_j, y_j, w, h, pose)
        if p_j is None or abs(leg_z - p_j[1]) > TAIL_NEAR_CM:
            continue                        # a tape much farther than the straight part's end: not its leg
        score = abs(dx)
        if best is None or score > best[0]:
            best = (score, leg_z, -1 if dx < 0 else 1, y_j, x_j)
    if best is None:
        return None
    _s, dist, direction, y_j, x_j = best
    return dist, direction, y_j, x_j


def sight_any(debug, w, h, pose):
    return sight_tail(debug, w, h, pose) or sight(debug, w, h, pose)


# ---- the horizon from the lane lines themselves -------------------------------------------------
VP_MIN_SEP_PX = 40      # the two lines must be this far apart at the bottom row to give a usable crossing


def vanishing_row(debug, h):
    """Row where the two fitted lane lines cross = the floor's horizon in THIS frame (pitch changes
    from hand pressure, bumps and the chassis settling move it by 10+ rows, which is metres of range
    near the horizon). None without two steep lines."""
    if debug is None:
        return None
    left, right = debug.get("left"), debug.get("right")
    if left is None or right is None or abs(left.slope) >= FLAT_SLOPE or abs(right.slope) >= FLAT_SLOPE:
        return None
    if abs(left.slope - right.slope) < 1e-3 or right.x_at(h - 1) - left.x_at(h - 1) < VP_MIN_SEP_PX:
        return None
    # x = m*y + c for both: m1*y + c1 = m2*y + c2
    y = (right.intercept - left.intercept) / (left.slope - right.slope)
    if not (0.25 * h <= y <= 0.85 * h):
        return None
    return float(y)


def pose_for_frame(debug, w, h, base_pose_cfg, last_row=None):
    """(pose, horizon_row): the configured (focal, horizon, height) with the horizon replaced by the
    frame's own vanishing row when the lane shows one, else the last one seen, else the configured."""
    focal, horizon_row, cam_h = base_pose_cfg
    focal = focal * w / 320.0
    row = vanishing_row(debug, h)
    used = row if row is not None else (last_row if last_row is not None else horizon_row * h / 240.0)
    return (focal, math.atan2(h / 2.0 - used, focal), cam_h), row
