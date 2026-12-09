"""Tape lines that persist: each tape is one line kept in world coordinates, drawn as a spline.

tapemap.traces() makes the white lines again from the remembered squares on every frame, so a line can
break up, merge or move from one frame to the next. This keeps each tape as an object instead:

  * a line is a chain of CONTROL POINTS, one every SPACING cm along the tape, joined by a smooth
    (Catmull-Rom) spline that passes through them;
  * each frame the new white lines are matched to the stored lines. A matched point pulls only the
    control points next to it, sideways to the line, and only part of the way (ALPHA, at most
    MAX_MOVE_CM). One bad frame cannot move a line far. A bend the camera keeps seeing is kept, because
    control points can sit anywhere: nothing forces a curve to be gentle;
  * where a new white line carries on past the end of a stored line, the chain is extended; lines that
    meet end to end are joined; a line that lies on another is dropped;
  * control points not seen again within STALE_CM of driving are trimmed from the ends, so the line stays
    one connected piece.

Display only: nothing steers by it.
"""

import math

import numpy as np

SPACING = 8.0          # cm between control points
STEP = 2.0             # cm between the points of the drawn spline
GATE_CM = 5.0          # a new white line this close to a stored one is the same tape
PARALLEL = math.cos(math.radians(35))
ALPHA = 0.35           # share of the sideways gap closed per frame
MAX_MOVE_CM = 3.0
MIN_LENGTH_CM = 10.0   # shorter new white lines are ignored
JOIN_CM = 7.0          # ends this close, pointing at each other, are one line
CONFIRM_FRAMES = 4     # a new line must be matched in this many frames before it is drawn
TENTATIVE_CM = 15.0    # ... and is dropped if it is not matched again within this much driving
STALE_CM = 250.0       # control points not seen for this much driving are trimmed from the ends
FORGET_CM = 200.0      # lines wholly farther than this from the car are dropped
BEHIND_CM, AHEAD_CM, HALF_CM = 50.0, 100.0, 60.0    # what is handed to the page, around the camera


def resample(points, spacing):
    """The polyline at equal arc-length steps, first and last points kept."""
    points = np.asarray(points, dtype=float)
    if len(points) < 2:
        return points
    gaps = np.linalg.norm(np.diff(points, axis=0), axis=1)
    length = np.r_[0.0, np.cumsum(gaps)]
    if length[-1] < 1e-6:
        return points[:1]
    count = max(2, int(round(length[-1] / spacing)) + 1)
    at = np.linspace(0.0, length[-1], count)
    return np.column_stack([np.interp(at, length, points[:, k]) for k in (0, 1)])


def spline(control, step=STEP):
    """Catmull-Rom spline through the control points, a point about every `step` cm."""
    control = np.asarray(control, dtype=float)
    if len(control) < 3:
        return resample(control, step) if len(control) == 2 else control
    padded = np.vstack([2 * control[0] - control[1], control, 2 * control[-1] - control[-2]])
    out = []
    for i in range(1, len(padded) - 2):
        p0, p1, p2, p3 = padded[i - 1], padded[i], padded[i + 1], padded[i + 2]
        count = max(2, int(math.ceil(np.linalg.norm(p2 - p1) / step)))
        t = np.linspace(0.0, 1.0, count, endpoint=False)[:, None]
        out.append(0.5 * ((2 * p1) + (-p0 + p2) * t + (2 * p0 - 5 * p1 + 4 * p2 - p3) * t ** 2
                          + (-p0 + 3 * p1 - 3 * p2 + p3) * t ** 3))
    out.append(control[-1:])
    return np.vstack(out)


def turning(control):
    """How far the line turns from one end to the other, in radians."""
    step = np.diff(spline(control), axis=0)
    if len(step) < 2:
        return 0.0
    return float(np.ptp(np.unwrap(np.arctan2(step[:, 0], step[:, 1]))))


def tangents(points):
    i = np.arange(len(points))
    delta = points[np.minimum(i + 1, len(points) - 1)] - points[np.maximum(i - 1, 0)]
    return delta / np.maximum(np.linalg.norm(delta, axis=1, keepdims=True), 1e-9)


class Line:
    def __init__(self, ident, control, driven):
        self.id = ident
        self.control = np.asarray(control, dtype=float)
        self.seen = np.full(len(self.control), driven, dtype=float)
        self.hits = 1
        self.frame = -1
        self.last = driven        # driven when it was last matched

    @property
    def confirmed(self):
        return self.hits >= CONFIRM_FRAMES

    def dense(self):
        return spline(self.control)


class TapeLines:
    def __init__(self):
        self.clear()

    def clear(self):
        self.lines = []
        self.next_id = 1
        self.frame = 0

    # ----- one frame -----
    def update(self, traces, pose, driven):
        """traces: tapemap.traces() (lists of [x, z] cm in the camera's frame). pose: the camera's (x, z, heading)
        in the world. driven: distance driven. Returns the lines in the camera's frame, as lists of [x, z]."""
        cx, cz, heading = pose
        s, c = math.sin(heading), math.cos(heading)
        self.frame += 1
        for trace in traces:
            local = np.asarray(trace, dtype=float)
            if len(local) < 2:
                continue
            world = np.column_stack([cx + c * local[:, 0] + s * local[:, 1], cz - s * local[:, 0] + c * local[:, 1]])
            observed = resample(world, 2.0)
            if len(observed) >= 2 and np.linalg.norm(observed[-1] - observed[0]) >= MIN_LENGTH_CM:
                self._take(observed, driven)
        self._tidy(pose, driven)
        return self._export(pose)

    def _take(self, observed, driven):
        o_tan = tangents(observed)
        best = None
        for line in self.lines:
            dense = line.dense()
            d_tan = tangents(dense)
            gap = np.linalg.norm(observed[:, None] - dense[None, :], axis=2)
            nearest = np.argmin(gap, axis=1)
            near = gap[np.arange(len(observed)), nearest]
            along = np.einsum("ij,ij->i", o_tan, d_tan[nearest])
            valid = (near <= GATE_CM) & (np.abs(along) >= PARALLEL)
            count = int(valid.sum())
            if count >= max(3, 0.3 * len(observed)) and (best is None or count > best[0]):
                best = (count, line, dense, d_tan, nearest, valid, along)
        if best is None:
            fresh = Line(self.next_id, resample(observed, SPACING), driven)
            fresh.frame = self.frame
            self.lines.append(fresh)
            self.next_id += 1
            return
        _, line, dense, d_tan, nearest, valid, along = best
        if line.frame != self.frame:
            line.hits += 1
            line.frame = self.frame
        line.last = driven
        if float(along[valid].sum()) < 0:         # the new line runs the other way round
            observed, valid, nearest = observed[::-1], valid[::-1], nearest[::-1]
        self._pull(line, dense, d_tan, observed, valid, nearest, driven)
        self._extend(line, observed, valid)

    def _pull(self, line, dense, d_tan, observed, valid, nearest, driven):
        """Move the control points next to each matched point, sideways to the line, part of the way."""
        arc = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(dense, axis=0), axis=1))]
        at_control = arc[np.argmin(np.linalg.norm(dense[None, :] - line.control[:, None], axis=2), axis=1)]
        shift = np.zeros_like(line.control)
        weight = np.zeros(len(line.control))
        for k in np.flatnonzero(valid):
            j = nearest[k]
            normal = np.array([-d_tan[j][1], d_tan[j][0]])
            sideways = float((observed[k] - dense[j]) @ normal)
            w = np.clip(1.0 - np.abs(at_control - arc[j]) / SPACING, 0.0, 1.0)
            shift += w[:, None] * sideways * normal
            weight += w
        used = weight > 1e-6
        if not used.any():
            return
        move = ALPHA * shift[used] / weight[used, None]
        size = np.linalg.norm(move, axis=1, keepdims=True)
        line.control[used] += move * np.minimum(1.0, MAX_MOVE_CM / np.maximum(size, 1e-9))
        line.seen[used] = driven

    def _extend(self, line, observed, valid):
        """Carry the chain on where the new white line continues past either end."""
        hits = np.flatnonzero(valid)
        last, first = hits[-1], hits[0]
        driven = float(line.seen.max())
        if last < len(observed) - 2 and np.linalg.norm(observed[last + 1] - line.control[-1]) <= 2 * SPACING:
            more = resample(np.vstack([line.control[-1], observed[last + 1:]]), SPACING)[1:]
            if len(more):
                line.control = np.vstack([line.control, more])
                line.seen = np.r_[line.seen, np.full(len(more), driven)]
        if first > 1 and np.linalg.norm(observed[first - 1] - line.control[0]) <= 2 * SPACING:
            more = resample(np.vstack([observed[:first], line.control[0]]), SPACING)[:-1]
            if len(more):
                line.control = np.vstack([more, line.control])
                line.seen = np.r_[np.full(len(more), driven), line.seen]

    # ----- housekeeping -----
    def _tidy(self, pose, driven):
        keep = []
        for line in self.lines:
            if not line.confirmed and driven - line.last > TENTATIVE_CM:
                continue
            fresh = driven - line.seen <= STALE_CM
            if not fresh.any():
                continue
            first, last = np.flatnonzero(fresh)[[0, -1]]
            line.control, line.seen = line.control[first:last + 1], line.seen[first:last + 1]
            if len(line.control) < 2 or np.linalg.norm(np.ptp(line.control, axis=0)) < MIN_LENGTH_CM:
                continue
            if np.min(np.linalg.norm(line.control - np.array(pose[:2]), axis=1)) > FORGET_CM:
                continue
            keep.append(line)
        self.lines = keep
        self._join()
        self._drop_doubles()

    def _join(self):
        """Lines that meet end to end, pointing at each other, are one line."""
        merged = True
        while merged:
            merged = False
            for a in self.lines:
                for b in self.lines:
                    if a is b:
                        continue
                    for flip_a in (False, True):
                        for flip_b in (False, True):
                            ca = a.control[::-1] if flip_a else a.control
                            cb = b.control[::-1] if flip_b else b.control
                            gap = cb[0] - ca[-1]
                            distance = float(np.linalg.norm(gap))
                            if not 0 <= distance <= JOIN_CM or len(ca) < 2 or len(cb) < 2:
                                continue
                            ta, tb = ca[-1] - ca[-2], cb[1] - cb[0]
                            ta, tb = ta / max(np.linalg.norm(ta), 1e-9), tb / max(np.linalg.norm(tb), 1e-9)
                            toward = gap / max(distance, 1e-9) if distance > 1e-6 else ta
                            if min(ta @ toward, tb @ toward, ta @ tb) < PARALLEL:
                                continue
                            if turning(np.vstack([ca, cb])) >= math.radians(150):
                                continue          # that would double back: two tapes, not one
                            sa = a.seen[::-1] if flip_a else a.seen
                            sb = b.seen[::-1] if flip_b else b.seen
                            a.control, a.seen = np.vstack([ca, cb]), np.r_[sa, sb]
                            self.lines.remove(b)
                            merged = True
                            break
                        if merged:
                            break
                    if merged:
                        break
                if merged:
                    break

    def _drop_doubles(self):
        """Of two lines lying on each other, keep the longer."""
        order = sorted(self.lines, key=lambda line: -len(line.control))
        kept = []
        for line in order:
            dense = line.dense()
            double = False
            for other in kept:
                other_dense = other.dense()
                gap = np.min(np.linalg.norm(dense[:, None] - other_dense[None, :], axis=2), axis=1)
                if np.mean(gap <= 3.5) > 0.6:
                    double = True
                    break
            if not double:
                kept.append(line)
        self.lines = kept

    # ----- out -----
    def _export(self, pose):
        cx, cz, heading = pose
        s, c = math.sin(heading), math.cos(heading)
        out = []
        for line in self.lines:
            if not line.confirmed:
                continue
            dense = line.dense()
            dx, dz = dense[:, 0] - cx, dense[:, 1] - cz
            x, z = c * dx - s * dz, s * dx + c * dz
            inside = (np.abs(x) <= HALF_CM) & (z >= -BEHIND_CM) & (z <= AHEAD_CM)
            run = []
            for point, ok in zip(zip(x, z), inside):
                if ok:
                    run.append([round(float(point[0]), 1), round(float(point[1]), 1)])
                elif len(run) >= 2:
                    out.append(run)
                    run = []
                else:
                    run = []
            if len(run) >= 2:
                out.append(run)
        return out
