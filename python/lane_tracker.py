"""Track a lane's curved center from time-aligned floor traces for the map preview."""

import math

import numpy as np


SAMPLE_CM = 2.0
WIDTH_TOLERANCE_CM = 5.0
ASSOCIATION_CM = 5.0
PARALLEL = math.cos(math.radians(35))
MIN_SAMPLES = 5
LOCK_FRAMES = 3
COAST_SECONDS = 0.35
COAST_CM = 8.0
SINGLE_SIDE_SECONDS = 1.0
SINGLE_SIDE_CM = 22.0


def _sample(points):
    distance = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))]
    samples = np.arange(0.0, distance[-1] + 1e-6, SAMPLE_CM)
    if len(samples) < MIN_SAMPLES:
        return None
    return np.column_stack([np.interp(samples, distance, column) for column in points.T])


def _tangents(points):
    i = np.arange(len(points))
    delta = points[np.minimum(i + 2, len(points) - 1)] - points[np.maximum(i - 2, 0)]
    return delta / np.maximum(np.linalg.norm(delta, axis=1, keepdims=True), 1e-6)


def _normal(tangent):
    return tangent[..., ::-1] * (1, -1)


def _segments(mask):
    indices = np.flatnonzero(np.diff(np.r_[False, mask, False]))
    return (slice(start, end) for start, end in indices.reshape(-1, 2) if end - start >= MIN_SAMPLES)


def _match(points, tangents, reference, ref_tangents, max_distance):
    distance = np.linalg.norm(points[:, None] - reference[None, :], axis=2)
    distance[np.einsum("ik,jk->ij", tangents, ref_tangents) < PARALLEL] = np.inf
    nearest = np.argmin(distance, axis=1)
    matched = distance[np.arange(len(points)), nearest] <= max_distance
    return nearest, matched


def _near_fresh(points, fresh):
    if not len(fresh):
        return np.zeros(len(points), dtype=bool)
    delta = points[:, None] - fresh[None, :]
    return np.any(np.sum(delta * delta, axis=2) <= 3.5 ** 2, axis=1)


def _boundaries(traces, forward, half_width, fresh):
    """Try the two possible sides for each trace. Confirm the side by pairing or association."""
    bands = []
    for trace in traces:
        points = _sample(np.asarray(trace, dtype=float))
        if points is None:
            continue
        # Orient from the near end. The far end can run sideways around the bend.
        if float((points[-1] - points[0]) @ forward) < 0:
            points = points[::-1]
        seen = _near_fresh(points, fresh)
        if seen.sum() < 3:
            continue
        tangent = _tangents(points)
        across = half_width * _normal(tangent)
        bands.append((points, tangent, points + across, points - across, seen))
    return bands


def _paired(bands, width):
    for i, (a, at, _, _, a_seen) in enumerate(bands):
        for j, (b, bt, _, _, b_seen) in enumerate(bands):
            if i == j:
                continue
            delta = b[None, :] - a[:, None]
            gap = np.einsum("ijk,ik->ij", delta, _normal(at))
            along = np.abs(np.einsum("ijk,ik->ij", delta, at))
            error = abs(gap - width) + along
            aligned = np.einsum("ik,jk->ij", at, bt) >= PARALLEL
            valid = (abs(gap - width) <= WIDTH_TOLERANCE_CM) & (along <= 4.0) & aligned
            error[~valid] = np.inf
            nearest = np.argmin(error, axis=1)
            for run in _segments(np.isfinite(error[np.arange(len(a)), nearest])):
                right = nearest[run]
                if np.any(np.diff(right) < 0) or a_seen[run].sum() < 3 or b_seen[right].sum() < 3:
                    continue
                path = _sample((a[run] + b[right]) / 2.0)
                if path is not None:
                    yield i, j, path


class LaneTracker:
    def __init__(self, width_cm, lookahead_cm):
        self.width = width_cm
        self.lookahead = lookahead_cm
        self.clear()

    def clear(self):
        self.lane = None
        self.path = None            # world-coordinate centerline
        self.count = 0
        self.last_pair = self.last_seen = (-math.inf, -math.inf)

    def update(self, lane, pose, traces, fresh, seed, now, driven):
        """Return a camera-relative centerline and target. Pose is x, z, yaw on the tape map.

        The planner owns the lane ID. Seed is (camera offset to the right, camera
        heading relative to the lane) only when vision confirms this lane's pair.
        """
        if lane != self.lane or pose is None:
            self.clear()
        self.lane = lane
        if lane is None or pose is None:
            return None

        x, z, heading = pose
        s, c = math.sin(heading), math.cos(heading)
        rotation = np.array([[c, -s], [s, c]])
        origin = np.array([x, z])
        seen_age, seen_travel = now - self.last_seen[0], driven - self.last_seen[1]
        pair_age, pair_travel = now - self.last_pair[0], driven - self.last_pair[1]
        if self.path is not None and (seen_age > COAST_SECONDS or seen_travel > COAST_CM):
            self.path = None
            self.count = 0

        previous = None if self.path is None else np.einsum("ij,kj->ik", self.path - origin, rotation)
        if previous is None:
            if seed is None:
                return None
            offset, theta = seed
            forward = np.array([-math.sin(theta), math.cos(theta)])
            reference = np.arange(10.0, 51.0, SAMPLE_CM)[:, None] * forward - offset * _normal(forward)
        else:
            reference = previous
            tangent = _tangents(reference)
            forward = tangent[np.argmin(np.linalg.norm(reference, axis=1))]
        ref_tangents = _tangents(reference)
        fresh = np.asarray(fresh, dtype=float).reshape(-1, 2)
        bands = _boundaries(traces, forward, self.width / 2.0, fresh)

        found = []
        for left, right, path in _paired(bands, self.width):
            _, match = _match(path, _tangents(path), reference, ref_tangents, ASSOCIATION_CM)
            # Require substantial overlap. A single crossing is not a lane association.
            if any(_segments(match)) and (previous is not None or np.any(match & (path[:, 1] <= 33.0))):
                found.append((int(match.sum()), left, right, path))

        quality = "predicted"
        if found:
            _, left, right, path = max(found, key=lambda candidate: candidate[0])
            self.last_pair = self.last_seen = (now, driven)
            self.count = min(self.count + 1, LOCK_FRAMES)
            quality = "two tapes"
            paths = ((bands[left][2], bands[left][4]), (bands[right][3], bands[right][4]))
        elif previous is None or self.count < LOCK_FRAMES:
            return None             # another compatible pair can confirm before the candidate expires
        elif pair_age <= SINGLE_SIDE_SECONDS and pair_travel <= SINGLE_SIDE_CM:
            path = previous
            paths = tuple((candidate, seen) for _, _, left, right, seen in bands for candidate in (left, right))
        else:
            path = previous
            paths = ()

        if paths:
            # Extend only along a side that overlaps the associated lane. Check the
            # direction too, so glare or a seam crossing the lane can't take it over.
            candidates = []
            for candidate, seen in paths:
                index, match = _match(candidate, _tangents(candidate), path, _tangents(path), ASSOCIATION_CM)
                for run in _segments(match):
                    if seen[run].sum() >= 3:
                        candidates.append((run.stop - run.start, candidate, run, index))
            if candidates:
                _, candidate, run, index = max(candidates, key=lambda item: item[0])
                old_end = index[run.stop - 1]
                if old_end >= len(path) - 3 and run.stop < len(candidate):
                    anchor = path[old_end] - candidate[run.stop - 1]
                    extension = candidate[run.stop:] + anchor
                    path = np.concatenate((path[:old_end + 1], extension))
                if quality == "predicted":
                    # Correct overlapping points toward the visible side in world coordinates.
                    index, match = _match(path, _tangents(path), candidate, _tangents(candidate), ASSOCIATION_CM)
                    path = path.copy()
                    path[match] += 0.25 * (candidate[index[match]] - path[match])
                    self.last_seen = (now, driven)
                    quality = "one tape"

        self.path = np.einsum("ij,jk->ik", path, rotation) + origin
        if self.count < LOCK_FRAMES:
            return None
        # Follow arc length starting at the nearest point along the path. If the
        # visible portion begins ahead of the car, count the approach to its start.
        nearest = int(np.argmin(np.linalg.norm(path, axis=1)))
        ahead = path[nearest:]
        start = max(0.0, float(ahead[0] @ _tangents(path)[nearest])) if nearest == 0 else 0.0
        distance = start + np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(ahead, axis=0), axis=1))]
        aim = None
        if start <= self.lookahead <= distance[-1]:
            point = [float(np.interp(self.lookahead, distance, column)) for column in ahead.T]
            if point[1] > 0.0:
                aim = point
        return {"lane": lane, "quality": quality, "points": path.tolist(), "look": aim}
