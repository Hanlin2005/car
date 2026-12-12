"""A live map of the tape around the car, remembered after it leaves the camera's view.

Each camera frame the tape pixels are laid out on the floor (the same projection as the corner
finder, with the fitted camera pose OBSTACLE_POSE) and stored in 2 cm squares. Between frames the
car's own movement is followed: distance from the wheel encoders, turning from the gyro. Tape that
has passed under the car or out to the side therefore stays where it really is.

This is only shown on the page. Nothing here steers the car. The picture drifts slowly with encoder
slip, so old tape is dropped once it is far behind.
"""

import math
from collections import deque

import birdseye
import car_link
import config
import corner
import steering
from motionmap import world_point

CELL = 2.0            # cm
SHOW = 3.0            # a square needs this much evidence before it is drawn
FULL = 8.0            # ... and cannot collect more than this, so wrong tape fades in a second or so
STALE_CM = 80.0       # ... and tape not seen again within this much driving is forgotten (the position drifts)
FORGET_CM = 150.0     # squares farther than this from the car are dropped
AHEAD, BEHIND, HALF, PX = 100, 50, 60, 4      # the picture: cm around the camera, pixels per cm
COLOURS = ((170, 90, 255), (60, 240, 200))    # BGR: the pink/red tape, the neon yellow-green tape


def _skeleton_path(cells):
    """Trace between the far ends of one connected skeleton."""
    def walk(start):
        queue = deque([start])
        previous = {start: None}
        while queue:
            point = queue.popleft()
            x, z = point
            for dx, dz in ((1, 0), (-1, 0), (0, 1), (0, -1),
                           (1, 1), (1, -1), (-1, 1), (-1, -1)):
                neighbor = x + dx, z + dz
                if neighbor in cells and neighbor not in previous:
                    previous[neighbor] = point
                    queue.append(neighbor)
        return point, previous

    end, _ = walk(min(cells))
    other, previous = walk(end)
    path = []
    while other is not None:
        path.append(other)
        other = previous[other]
    return path


def _join_traces(np, paths):
    """Join close endpoints when both traces point into the gap."""
    while True:
        ends = []
        for i, path in enumerate(paths):
            for at_start, oriented in ((False, path), (True, path[::-1])):
                edge = oriented[-1]
                direction = edge - oriented[-min(5, len(path))]
                ends.append((i, at_start, edge, direction / np.linalg.norm(direction)))

        best = None
        for n, (i, start_i, edge, direction) in enumerate(ends):
            for j, start_j, other_edge, other_direction in ends[n + 1:]:
                if i == j:
                    continue
                gap = other_edge - edge
                distance = float(np.linalg.norm(gap))
                if not 0 < distance <= 3:
                    continue
                if min(float(direction @ gap), float(other_direction @ -gap)) < 0.65 * distance:
                    continue
                if best is None or distance < best[0]:
                    best = (distance, i, start_i, j, start_j)
        if best is None:
            return paths
        _, i, start_i, j, start_j = best
        first = paths[i][::-1] if start_i else paths[i]
        second = paths[j] if start_j else paths[j][::-1]
        paths[i] = np.concatenate((first, second))
        del paths[j]


class TapeMap:
    def __init__(self):
        self.clear()

    def clear(self):
        self.x = self.z = self.heading = 0.0      # rear axle, cm and rad (+ = turned right)
        self.driven = 0.0
        self.cells = {}                           # (ix, iz, colour) -> evidence
        self.seen_at = {}                         # (ix, iz, colour) -> cm driven when last seen
        self.now_seen = set()
        self.trail = [(0.0, 0.0)]
        self._dist = self._yaw = None
        self.note = ""

    def camera(self):
        """(x, z, heading) of the camera on the map."""
        return (*world_point(0.0, config.CAMERA_TO_REAR_AXLE_CM, (self.x, self.z, self.heading)),
                self.heading)

    def odometer(self):
        """(wheel cm, gyro yaw) the camera pose was last moved to, either None if unknown. Lets the drive
        loop carry something placed on the map on by how far the car has gone since (bend_path)."""
        return self._dist, self._yaw

    def fresh_points(self):
        """This frame's observed tape cell centers, relative to the camera, in cm."""
        cx, cz, heading = self.camera()
        s, c = math.sin(heading), math.cos(heading)
        points = []
        for ix, iz in {(ix, iz) for ix, iz, _ in self.now_seen}:
            dx, dz = (ix + 0.5) * CELL - cx, (iz + 0.5) * CELL - cz
            points.append((c * dx - s * dz, s * dx + c * dz))
        return points

    def move(self, telemetry, yaw, now):
        """Follow the car: telemetry is car_link.telemetry, yaw the gyro heading (None if unusable)."""
        fresh = now - telemetry.get("t", -1e9) < 0.5
        dist = car_link.wheel_cm(telemetry) if fresh else None
        step = turn = 0.0
        if dist is not None and self._dist is not None and abs(dist - self._dist) < 30:
            step = dist - self._dist
        if yaw is not None and self._yaw is not None:
            turn = math.remainder(yaw - self._yaw, math.tau)
        self._dist, self._yaw = dist, yaw
        middle = self.heading + 0.5 * turn
        self.x += step * math.sin(middle)
        self.z += step * math.cos(middle)
        self.heading += turn
        self.driven += abs(step)
        self.note = "no gyro" if yaw is None else "no wheel data" if dist is None else ""
        if math.dist(self.trail[-1], (self.x, self.z)) >= 3:
            self.trail = (self.trail + [(self.x, self.z)])[-60:]

    def see(self, np, masks, roi_top, width, height, scale=None):
        """Add one frame's tape. masks: the lane region's two colour masks. scale: the detector's learned
        (horizon row, lane width in px), which puts the tapes LANE_WIDTH_CM apart; None uses OBSTACLE_POSE."""
        if config.FLOOR_POSE:
            scale = None                # a measured pose beats the horizon and width learned while driving
        focal, horizon, cam_h = config.FLOOR_POSE or config.OBSTACLE_POSE
        focal *= width / config.FRAME_WIDTH
        horizon *= height / config.FRAME_HEIGHT
        pose = (focal, math.atan2(height / 2 - horizon, focal), cam_h)
        if scale is not None and None not in scale:
            pose = birdseye.camera_pose(width, height, *scale) or pose
            focal = pose[0]
        cx, cz, h = self.camera()
        s, c = math.sin(h), math.cos(h)

        seen = set()
        for colour, mask in enumerate(masks):
            points = corner._floor_points(np, mask, roi_top, width, height, pose)
            if not len(points):
                continue
            wx = cx + c * points[:, 0] + s * points[:, 1]
            wz = cz - s * points[:, 0] + c * points[:, 1]
            seen.update((int(a), int(b), colour) for a, b in zip(np.floor(wx / CELL), np.floor(wz / CELL)))
        for key in seen:
            self.cells[key] = min(FULL, self.cells.get(key, 0.0) + 1.0)
            self.seen_at[key] = self.driven
        self.now_seen = seen

        # A square the camera is looking straight at, with no tape in or beside it, was wrong or has moved.
        near = {(a + i, b + j) for a, b, _ in seen for i in (-1, 0, 1) for j in (-1, 0, 1)}
        slope = 0.8 * (width / 2) / focal
        rx, rz = self.x, self.z
        for key in list(self.cells):
            wx, wz = (key[0] + 0.5) * CELL, (key[1] + 0.5) * CELL
            if (abs(wx - rx) > FORGET_CM or abs(wz - rz) > FORGET_CM
                    or self.driven - self.seen_at[key] > STALE_CM):
                del self.cells[key], self.seen_at[key]
                continue
            if (key[0], key[1]) in near:
                continue
            dx, dz = wx - cx, wz - cz
            ahead = s * dx + c * dz
            if 30.0 < ahead < 60.0 and abs(c * dx - s * dz) < slope * ahead:
                self.cells[key] -= 0.5
                if self.cells[key] <= 0:
                    del self.cells[key], self.seen_at[key]

    def traces(self, cv2, np):
        """Centerlines of repeated tape observations, in the camera's floor frame."""
        thinning = getattr(getattr(cv2, "ximgproc", None), "thinning", None)
        if thinning is None:
            return []
        cx, cz, heading = self.camera()
        s, c = math.sin(heading), math.cos(heading)

        def local(ix, iz):
            dx, dz = (ix + 0.5) * CELL - cx, (iz + 0.5) * CELL - cz
            return c * dx - s * dz, s * dx + c * dz

        # The overlay shows tape geometry. The hue of one tape can change with
        # the lighting, so use both color masks when finding connected pieces.
        nearby = set()
        for (ix, iz, _), score in self.cells.items():
            if score >= SHOW:
                x, z = local(ix, iz)
                if abs(x) <= HALF and -12.0 <= z <= AHEAD:
                    nearby.add((ix, iz))
        if len(nearby) < 8:
            return []

        cells = np.array(sorted(nearby), dtype=np.int32)
        origin = cells.min(axis=0) - 2
        x, z = (cells - origin).T
        mask = np.zeros((z.max() + 3, x.max() + 3), np.uint8)
        mask[z, x] = 255
        count, labels, stats, _ = cv2.connectedComponentsWithStats(thinning(mask))
        paths = []
        for i in range(1, count):
            if stats[i, cv2.CC_STAT_AREA] < 4:
                continue
            z, x = np.nonzero(labels == i)
            path = _skeleton_path(set(zip(x.tolist(), z.tolist())))
            if len(path) >= 4:
                paths.append(np.array(path, dtype=np.int32))

        lines = []
        for path in _join_traces(np, paths):
            if len(path) < 8:
                continue
            simplified = cv2.approxPolyDP(path, 0.75, False)
            points = simplified.reshape(-1, 2) + origin
            dx, dz = np.diff(points, axis=0).T
            heading_change = np.ptp(np.unwrap(np.arctan2(dx, dz)))
            if heading_change >= math.radians(150):
                continue    # two nearby tapes or a smudge joined into a doubled-back trace
            lines.append([[round(float(v), 1) for v in local(ix, iz)] for ix, iz in points])
        return lines

    def render(self, cv2, np):
        """The map as a picture, turned so the car always points up."""
        img = np.full(((AHEAD + BEHIND) * PX, 2 * HALF * PX, 3), 24, np.uint8)
        cx, cz, h = self.camera()
        s, c = math.sin(h), math.cos(h)

        def px(right, ahead):
            return int(round((right + HALF) * PX)), int(round((AHEAD - ahead) * PX))

        def local(wx, wz):
            return c * (wx - cx) - s * (wz - cz), s * (wx - cx) + c * (wz - cz)

        for v in range(-BEHIND, AHEAD + 1, 10):
            cv2.line(img, px(-HALF, v), px(HALF, v), (52, 52, 52), 1)
        for v in range(-HALF, HALF + 1, 10):
            cv2.line(img, px(v, -BEHIND), px(v, AHEAD), (52, 52, 52), 1)
        for v in (30, 60, 90):
            cv2.putText(img, f"{v} cm", (4, px(0, v)[1] - 3), 0, 0.4, (140, 140, 140), 1, cv2.LINE_AA)
        slope = (config.FRAME_WIDTH / 2) / (config.FLOOR_POSE or config.OBSTACLE_POSE)[0]
        for side in (-1, 1):      # what the camera can see
            cv2.line(img, px(0, 0), px(side * slope * AHEAD, AHEAD), (0, 90, 120), 1, cv2.LINE_AA)

        for key, score in self.cells.items():
            if score < SHOW:
                continue
            colour = COLOURS[key[2]]
            if key not in self.now_seen:              # remembered, not in view this frame
                colour = tuple(int(v * 0.55) for v in colour)
            point = px(*local((key[0] + 0.5) * CELL, (key[1] + 0.5) * CELL))
            cv2.circle(img, point, int(0.5 * CELL * PX), colour, -1, cv2.LINE_AA)

        for a, b in zip(self.trail, self.trail[1:]):
            cv2.line(img, px(*local(*a)), px(*local(*b)), (150, 110, 60), 2, cv2.LINE_AA)
        rear = -config.CAMERA_TO_REAR_AXLE_CM
        half = config.CAR_CHASSIS_WIDTH_CM / 2
        cv2.rectangle(img, px(-half, rear + steering.WHEELBASE_CM + 1), px(half, rear - 1), (235, 150, 60), 2, cv2.LINE_AA)
        radius, width = config.CAR_WHEEL_DIAMETER_CM / 2, config.CAR_WHEEL_WIDTH_CM / 2
        for axle, track in ((rear + steering.WHEELBASE_CM, config.CAR_FRONT_TRACK_CM), (rear, config.CAR_REAR_TRACK_CM)):
            for side in (-1, 1):
                cv2.rectangle(img, px(side * track / 2 - width, axle + radius),
                              px(side * track / 2 + width, axle - radius), (235, 150, 60), -1)
        cv2.circle(img, px(0, 0), 4, (255, 255, 0), -1, cv2.LINE_AA)

        text = f"Tape map  driven {self.driven:.0f} cm"
        cv2.putText(img, text + (f"  ({self.note})" if self.note else ""), (6, 16), 0, 0.5,
                    (80, 160, 255) if self.note else (210, 210, 210), 1, cv2.LINE_AA)
        return img
