"""Bends followed along a line laid down on the floor map, the way a lane change follows its planned path.

The camera sees floor only from about 32 cm ahead, through a narrow (~26 deg) view. In a bend the lines
slide out of view, the inside one first, and the straight-line lane fits jump about: on 2026-12-10 the
car saw right-hand bends coming and still went straight off them (20:56 and 21:05 runs). A lane change
copes with the same blindness by laying a fixed path along the wheels and gyro and following it whatever
the camera does. Here the middle of the car's lane, worked out from the white lines, is laid on that
same wheel-and-gyro map (the tape map's camera pose). When it bends ahead the car follows it as laid,
carrying on along it while the lines are out of view. A new sighting only moves it when it agrees with
it, or keeps disagreeing the same way for a few frames.

Which white line belongs to the car's lane is decided against the laid-down middle (half a lane to
either side of it), not against the camera: deep in a bend the car can point straight at its own lane
line, and the camera test then threw the line away (21:05 run).

Map frame as tapemap: x right, z ahead, heading + = nose right, cm. Lines come in the camera's floor
frame: (cm right, cm ahead).
"""

import math

import numpy as np

from lane_tracker import _near_fresh, _normal, _sample, _tangents

SIDE_SLACK_CM = 6.0        # a lane line runs within this of half a lane from the laid-down middle
FIRST_SIDE_SLACK_CM = 7.0  # nothing laid down yet: half a lane from the camera, as middle_line does
NEAR_FIT_CM = 16.0         # ... judged on this much of the line's near end as a straight line
MAX_START_CM = 60.0        # ... which must start within this of the camera
MIN_ALONG = 0.3            # ... and point ahead, not across
SAME_SIDE = 0.8            # this share of a line's points must be on the same side of the middle
AGREE_CM = 5.0             # a sighting this close to the laid-down middle (median) agrees with it
BLEND = 0.5                # in a bend an agreeing sighting moves the middle this much of the way onto it
FADE_CM = 25.0             # the laid-down middle behind a sighting is slid onto it, fading out over this
REPLACE_FRAMES = 3         # one that keeps disagreeing the same way this many frames running replaces it
MIN_SIGHT_CM = 12.0        # a sighted middle shorter than this is not used
KEEP_BEHIND_CM = 30.0      # laid-down middle kept behind the camera
BEND_DEG = 22.0            # the middle turns at least this much within BEND_SPAN_CM ahead: a bend
BEND_SPAN_CM = 80.0
MIN_SPAN_CM = 35.0         # less middle than this ahead says nothing about a bend
STRAIGHT_DEG = 8.0         # it turns less than this over the next BEND_SPAN_CM: the bend is over
CONFIRM_FRAMES = 2         # frames running that must agree on starting or ending a bend
EXTEND_CM = 40.0           # past its last sighted point a bend carries on as an arc this long
EXTEND_FIT_CM = 24.0       # ... with the curvature of this much of the sighted end
EXTEND_MAX_DEG = 60.0      # ... turning no more than this
MAX_KAPPA = 1.0 / 35.0     # ... and no tighter than the car can turn (1/cm)
BLIND_MAX_CM = 45.0        # this much driving with no agreeing sighting: the path is given up
BLIND_MAX_S = 1.5          # ... or this long (turning almost on the spot drives few cm)
STEP_CM = 2.0


def to_world(local, pose):
    cx, cz, h = pose
    s, c = math.sin(h), math.cos(h)
    return np.column_stack([cx + c * local[:, 0] + s * local[:, 1], cz - s * local[:, 0] + c * local[:, 1]])


def to_local(world, pose):
    cx, cz, h = pose
    s, c = math.sin(h), math.cos(h)
    dx, dz = world[:, 0] - cx, world[:, 1] - cz
    return np.column_stack([c * dx - s * dz, s * dx + c * dz])


def moved(points, distance, turn):
    """points (camera frame) as seen after driving distance cm while turning by turn rad (+ = right)."""
    dx, dz = distance * math.sin(turn / 2.0), distance * math.cos(turn / 2.0)
    return to_local(np.asarray(points, dtype=float), (dx, dz, turn))


def _arc(points):
    return np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))]


def _heading(vector):
    return math.atan2(vector[0], vector[1])        # + = to the right of straight ahead


def project(points, path):
    """Each point against the polyline path: (signed distance, + = right of the path's direction;
    distance along the path; whether it lies alongside the path rather than off either end; the
    nearest point on the path)."""
    points = np.asarray(points, dtype=float).reshape(-1, 2)
    a, b = path[:-1], path[1:]
    ab = b - a
    length2 = np.maximum((ab * ab).sum(axis=1), 1e-9)
    t = ((points[:, None, :] - a[None]) * ab[None]).sum(axis=2) / length2
    tc = np.clip(t, 0.0, 1.0)
    nearest = a[None] + tc[..., None] * ab[None]
    k = np.argmin(((points[:, None, :] - nearest) ** 2).sum(axis=2), axis=1)
    rows = np.arange(len(points))
    unit = ab[k] / np.sqrt(length2[k])[:, None]
    rel = points - a[k]
    side = rel[:, 0] * unit[:, 1] - rel[:, 1] * unit[:, 0]
    along = _arc(path)[k] + t[rows, k] * np.sqrt(length2[k])
    inside = ~(((k == 0) & (t[rows, k] < 0.0)) | ((k == len(ab) - 1) & (t[rows, k] > 1.0)))
    return side, along, inside, nearest[rows, k]


def _resample(points):
    points = np.asarray(points, dtype=float)
    keep = np.r_[True, np.linalg.norm(np.diff(points, axis=0), axis=1) > 1e-6]
    points = points[keep]
    if len(points) < 2:
        return None
    return _sample(points)


def _smooth(points):
    if points is None or len(points) < 5:
        return points
    out = points.copy()
    out[1:-1] = (points[:-2] + points[1:-1] + points[2:]) / 3.0
    return out


def _span(path, start, length):
    """The part of path from distance start to start + length along it."""
    along = _arc(path)
    keep = (along >= start) & (along <= start + length)
    return path[keep]


def _turn(points):
    """How far the polyline's direction turns from its first 10 cm to its last 10 cm, rad, + = right."""
    if points is None or len(points) < 2:
        return 0.0
    along = _arc(points)
    if along[-1] < MIN_SPAN_CM:
        return 0.0
    first = points[min(np.searchsorted(along, 10.0), len(points) - 1)] - points[0]
    last = points[-1] - points[max(np.searchsorted(along, along[-1] - 10.0) - 1, 0)]
    return math.remainder(_heading(last) - _heading(first), math.tau)


def extension(path):
    """An arc carrying on past the end of path with the curvature of its last EXTEND_FIT_CM (no
    tighter than the car can turn), or an empty array."""
    if path is None or len(path) < 4:
        return np.empty((0, 2))
    along = _arc(path)
    if along[-1] < EXTEND_FIT_CM:
        return np.empty((0, 2))
    i = int(np.searchsorted(along, along[-1] - EXTEND_FIT_CM))
    mid = max(i, min(len(path) - 2, (i + len(path)) // 2))
    first, last = path[mid] - path[i], path[-1] - path[mid]
    if np.linalg.norm(first) < 1e-6 or np.linalg.norm(last) < 1e-6:
        return np.empty((0, 2))
    turn = math.remainder(_heading(last) - _heading(first), math.tau)
    kappa = max(-MAX_KAPPA, min(MAX_KAPPA, turn / max(along[-1] - along[i], 1.0) * 2.0))
    heading = _heading(last)
    point = path[-1].copy()
    out, turned = [], 0.0
    for _ in range(int(EXTEND_CM / STEP_CM)):
        heading += kappa * STEP_CM
        turned += kappa * STEP_CM
        if abs(turned) > math.radians(EXTEND_MAX_DEG):
            break
        point = point + STEP_CM * np.array([math.sin(heading), math.cos(heading)])
        out.append(point)
    return np.array(out) if out else np.empty((0, 2))


def _head_side(points, half):
    """With nothing laid down: which side of the car's lane the line is (+1 right, -1 left), from its
    near end's perpendicular distance from the camera, or None. As middle_line._from_line."""
    along = _arc(points)
    head = points[along <= NEAR_FIT_CM]
    if len(head) < 4:
        head = points[:4]
    if np.linalg.norm(head[0]) > MAX_START_CM:
        return None
    direction = head[-1] - head[0]
    direction = direction / max(float(np.linalg.norm(direction)), 1e-6)
    if direction[1] < MIN_ALONG:
        return None
    distance = float(head[0] @ np.array([direction[1], -direction[0]]))
    if abs(abs(distance) - half) > FIRST_SIDE_SLACK_CM:
        return None
    return 1.0 if distance > 0 else -1.0


def _path_side(points, laid, half):
    """Which side of the laid-down middle (camera frame) the line runs, half a lane off, or None."""
    side, _along, inside, _ = project(points, laid)
    if inside.sum() < 4:
        return None
    side = side[inside]
    median = float(np.median(side))
    if abs(abs(median) - half) > SIDE_SLACK_CM or np.mean(np.sign(side) == np.sign(median)) < SAME_SIDE:
        return None
    return 1.0 if median > 0 else -1.0


def _join(middles):
    """One middle from the middles two lines give: averaged where they overlap, the longer one carried
    on by the other. None when they disagree."""
    middles = sorted(middles, key=len, reverse=True)
    base = middles[0].copy()
    for other in middles[1:]:
        side, along, inside, nearest = project(base, other)
        if inside.sum() >= 3:
            if np.median(np.abs(side[inside])) > AGREE_CM:
                return None
            base[inside] = 0.5 * (base[inside] + nearest[inside])
        _side, along, inside, _ = project(other, base)
        length = _arc(base)[-1]
        before = other[(~inside) & (along < 0)]
        after = other[(~inside) & (along > length)]
        base = np.vstack([before, base, after])
    return _resample(base)


class BendPath:
    def __init__(self):
        self.clear()

    def clear(self):
        self.path = None          # laid-down middle, map frame, near end first, STEP_CM apart
        self.active = False       # following it through a bend
        self.direction = 0        # +1 right-hand bend, -1 left
        self.turn = 0.0           # rad the middle turns ahead, + = right
        self._starts = 0
        self._ends = 0
        self._against = []        # sightings that disagreed, frames running
        self._agreed_at = None    # distance driven at the last agreeing sighting
        self._agreed_time = None  # ... and when
        self._now = None

    def update(self, lines, fresh, pose, half_width_cm, driven, now=None):
        """lines: the white lines (camera frame lists of [x, z]); fresh: this frame's tape points (camera
        frame); pose: the camera's (x, z, heading) on the map; driven: cm driven (tapemap.driven); now: s.
        Returns {"active", "direction", "turn_deg", "points" (camera frame, the arc past the sighted end
        included while active), "observed" (how many points were sighted), "agreed"}, or None."""
        half = half_width_cm / 2.0
        self._now = now
        fresh = np.asarray(fresh, dtype=float).reshape(-1, 2)
        laid = None
        if self.path is not None:
            laid = to_local(self.path, pose)
            ext = extension(self.path)
            if len(ext):
                laid = np.vstack([laid, to_local(ext, pose)])
        middles = []
        for line in lines:
            points = _sample(np.asarray(line, dtype=float)) if len(line) >= 2 else None
            if points is None:
                continue
            if points[-1][1] < points[0][1]:
                points = points[::-1]
            seen = _near_fresh(points, fresh)
            if seen.sum() < 3:                                # not seen in this frame
                continue
            # Only what this frame sees: the white lines carry remembered tape back toward the car, and
            # that second memory of it bent the laid-down middle into hooks near the car (replays).
            points = points[int(np.argmax(seen)):]
            if len(points) < 5:
                continue
            side = _path_side(points, laid, half) if laid is not None and len(laid) >= 2 else None
            if side is None and not self.active:
                # Mid-turn, the car can face a neighboring line. Only accept a boundary of the
                # remembered lane until we come out of the bend.
                side = _head_side(points, half)
            if side is None:
                continue
            middles.append(points - side * half * _normal(_tangents(points)))
        sight = _join(middles) if middles else None
        if sight is not None and _arc(sight)[-1] < MIN_SIGHT_CM:
            sight = None
        agreed = False
        if sight is not None:
            agreed = self._take(to_world(sight, pose), driven)
        if self.path is None:
            return None
        self._trim(pose)
        if self.path is None:
            return None
        self._decide(pose, agreed, driven)
        if self.path is None:
            return None
        points = self.path
        observed = len(points)
        if self.active:
            ext = extension(points)
            if len(ext):
                points = np.vstack([points, ext])
        local = to_local(points, pose)
        return {"active": self.active, "direction": self.direction, "turn_deg": math.degrees(self.turn),
                "points": [[round(float(x), 1), round(float(z), 1)] for x, z in local],
                "observed": observed, "agreed": agreed}

    def _take(self, sight, driven):
        """Lay a sighted middle (map frame) down. Returns whether it agreed with what was there."""
        if self.path is None or len(self.path) < 2:
            self._lay(sight, driven)
            return True
        compare = self.path
        side, _along, inside, _ = project(sight, compare)
        if inside.sum() < 4:
            ext = extension(self.path)
            if len(ext):
                compare = np.vstack([self.path, ext])
                side, _along, inside, _ = project(sight, compare)
        distance = float(np.median(np.abs(side[inside]))) if inside.sum() >= 4 else 0.0
        if distance <= AGREE_CM or not self.active:
            self._against = []
            self._merge(sight, driven)
            return distance <= AGREE_CM
        # Deep in a bend a sighting that disagrees is more likely a bad one. Only one that keeps
        # disagreeing the same way replaces what was laid down.
        if self._against:
            side, _along, inside, _ = project(sight, self._against[-1])
            if inside.sum() < 4 or np.median(np.abs(side[inside])) > AGREE_CM:
                self._against = []
        self._against.append(sight)
        if len(self._against) >= REPLACE_FRAMES:
            self._lay(sight, driven)
            return True
        return False

    def _lay(self, sight, driven):
        self.path = _smooth(_resample(sight))
        self._against = []
        self._agreed_at, self._agreed_time = driven, self._now

    def _merge(self, sight, driven):
        """Move what was laid down onto a sighting: all the way on a straight, BLEND of the way in a bend.
        Beyond either end of what was there the sighting carries on from the blend, and the stretch
        behind where it starts is slid along with it, fading out over FADE_CM: no sideways jog where old
        and new meet (it sat right where the steering aims, 2026-12-10 replays)."""
        alpha = BLEND if self.active else 1.0
        _side, along, inside, nearest = project(sight, self.path)
        index = np.flatnonzero(inside)
        if not len(index):
            self.path = _smooth(_resample(np.vstack([self.path, sight]))) if along[0] > 0 else self.path
            self._agreed_at, self._agreed_time = driven, self._now
            return
        offset = sight - nearest
        first, last = index[0], index[-1]
        blended = sight - (1.0 - alpha) * offset
        order = np.arange(len(sight))
        blended[order < first] = sight[order < first] - (1.0 - alpha) * offset[first]
        blended[order > last] = sight[order > last] - (1.0 - alpha) * offset[last]
        arc = _arc(self.path)
        start = along[first]
        keep = arc < start - STEP_CM
        behind = self.path[keep]
        weight = np.clip(1.0 - (start - arc[keep]) / FADE_CM, 0.0, 1.0)[:, None]
        behind = behind + weight * alpha * offset[first]
        merged = _smooth(_resample(np.vstack([behind, blended]) if len(behind) else blended))
        if merged is not None:
            self.path = merged
            self._agreed_at, self._agreed_time = driven, self._now

    def _trim(self, pose):
        """Drop what lies more than KEEP_BEHIND_CM behind the camera."""
        _side, along, _inside, _ = project(np.array([pose[:2]]), self.path)
        keep = _arc(self.path) >= along[0] - KEEP_BEHIND_CM
        self.path = self.path[keep] if keep.sum() >= 2 else None

    def _decide(self, pose, agreed, driven):
        """Start or end a bend."""
        _side, along, _inside, _ = project(np.array([pose[:2]]), self.path)
        here = max(0.0, float(along[0]))
        length = _arc(self.path)[-1]
        if (self._agreed_at is not None and driven - self._agreed_at > BLIND_MAX_CM) or \
                (self._agreed_time is not None and self._now is not None and self._now - self._agreed_time > BLIND_MAX_S):
            self.clear()                         # nothing has confirmed it for too long
            return
        if self.active and here > length + EXTEND_CM * 0.75:
            self.clear()                         # driven past the end of it
            return
        self.turn = _turn(_span(self.path, here, BEND_SPAN_CM))
        if not self.active:
            if abs(self.turn) >= math.radians(BEND_DEG):
                direction = 1 if self.turn > 0 else -1
                self._starts = self._starts + 1 if direction == self.direction or self._starts == 0 else 1
                self.direction = direction
                if self._starts >= CONFIRM_FRAMES:
                    self.active, self._ends = True, 0
            else:
                self._starts = 0
                self.direction = 0
            return
        # Over the same span that started it: a bend that starts far ahead is not over just because the
        # first stretch of it is straight.
        ahead = _span(self.path, here, BEND_SPAN_CM)
        straight = (agreed and len(ahead) >= 2 and _arc(ahead)[-1] >= MIN_SPAN_CM
                    and abs(_turn(ahead)) < math.radians(STRAIGHT_DEG))
        self._ends = self._ends + 1 if straight else 0
        if self._ends >= CONFIRM_FRAMES:
            self.active, self._starts, self.direction = False, 0, 0


def pursue(points, lookahead_cm, wheelbase_cm):
    """Pure pursuit along points (camera frame) from the rear axle, wheelbase_cm behind the camera (which
    sits about over the front axle). Returns (the point steered at, camera frame; curvature 1/cm, + =
    right), or None once the path is used up."""
    rear = np.asarray(points, dtype=float) + (0.0, wheelbase_cm)
    if len(rear) < 2:
        return None
    dist = np.linalg.norm(rear, axis=1)
    start = int(np.argmin(dist))
    aim = None
    for i in range(start, len(rear)):
        if dist[i] >= lookahead_cm and rear[i, 1] > 0:
            if i > start and dist[i - 1] < lookahead_cm:
                f = (lookahead_cm - dist[i - 1]) / max(dist[i] - dist[i - 1], 1e-6)
                aim = rear[i - 1] + f * (rear[i] - rear[i - 1])
            else:
                aim = rear[i]
            break
    if aim is None:
        if dist[-1] < 0.6 * lookahead_cm or rear[-1, 1] <= 0:
            return None
        aim = rear[-1]
    x, z = float(aim[0]), float(aim[1])
    return (x, z - wheelbase_cm), 2.0 * x / max(x * x + z * z, 1e-2)
