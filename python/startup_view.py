"""Use the stopped countdown to map obstacles across all visible lanes."""

import math
from dataclasses import dataclass, replace

import config
from motionmap import world_point
from obstacle_detector import Obstacle
from turn_memory import floor_pose


@dataclass
class _Track:
    x: float
    z: float
    observation: Obstacle
    seen: float
    hits: int = 1


class StartupView:
    """Bridge a few missing frames as the car sets off using its measured motion."""

    def __init__(self):
        self.tracks = []
        self.frame = None
        self.pose = None

    def observe(self, objects, pose, frame, now):
        if pose is None:
            self.tracks.clear()
            self.pose = None
            return objects

        x, z, h = pose.x, pose.z, pose.heading
        if self.pose is not None:
            px, pz, ph = self.pose
            if (abs(x - px) > config.LANE_WIDTH_TRUE_CM / 2 or abs(z - pz) > config.CAR_LENGTH_CM
                    or abs(math.remainder(h - ph, math.tau)) > 0.35):
                self.tracks.clear()
        self.pose = x, z, h
        self.tracks = [track for track in self.tracks if now - track.seen <= config.CAMERA_OBSTACLE_STALE_S]
        fresh = frame != self.frame
        self.frame = frame
        seen = set()
        current = []
        for obj in objects:
            if obj.forward_cm is None or obj.lateral_cm is None:
                current.append(obj)
                continue
            across, along = world_point(obj.lateral_cm, obj.forward_cm, (x, z, h))
            nearest = min((i for i, track in enumerate(self.tracks) if i not in seen
                           and abs(across - track.x) <= 4.0 and abs(along - track.z) <= 8.0),
                          key=lambda i: math.hypot(across - self.tracks[i].x, along - self.tracks[i].z),
                          default=None)
            if nearest is None:
                if fresh and not obj.clipped:
                    seen.add(len(self.tracks))
                    self.tracks.append(_Track(across, along, obj, now))
            else:
                seen.add(nearest)
                track = self.tracks[nearest]
                if fresh and not obj.clipped:
                    track.x += 0.5 * (across - track.x)
                    track.z += 0.5 * (along - track.z)
                    track.observation = obj
                    track.seen = now
                    track.hits += 1
            current.append(_assign_lane(obj, across) if obj.lane_index is None else obj)

        c, s = math.cos(h), math.sin(h)
        for i, track in enumerate(self.tracks):
            if i in seen or track.hits < 2:
                continue
            dx, dz = track.x - x, track.z - z
            forward = s * dx + c * dz
            if forward <= 0.0:
                continue
            # An unmatched clipped observation may already be the same obstacle.
            lateral = c * dx - s * dz
            if any(obj.clipped and obj.lateral_cm is not None
                   and abs(obj.lateral_cm - lateral) <= 4.0 for obj in objects):
                continue
            estimate = replace(track.observation, lateral_cm=lateral, forward_cm=forward)
            current.append(_assign_lane(estimate, track.x))
        return current


def _assign_lane(obj, across):
    position = across / config.LANE_WIDTH_TRUE_CM
    lane = None
    if -0.2 <= position <= config.LANE_COUNT + 0.2:
        lane = min(config.LANE_COUNT - 1, max(0, math.floor(position)))
    return replace(obj, lane_pos=position, lane_index=lane)


def lane_coverage(lane, objects, width, height):
    """Visible floor within each lane, bounded by the fitted tape's reach."""
    distances = [None] * config.LANE_COUNT
    for obj in objects:
        if obj.lane_index is not None and 0 <= obj.lane_index < config.LANE_COUNT and obj.forward_cm is not None:
            current = distances[obj.lane_index]
            distances[obj.lane_index] = obj.forward_cm if current is None else min(current, obj.forward_cm)

    sections = [{"index": i, "coverage": "uncertain", "obstacle_cm": value}
                for i, value in enumerate(distances)]
    if lane is None or not lane.lane_confirmed or lane.lane_pos is None or not lane.ahead_cm:
        return sections

    focal, tilt, camera_height = floor_pose(width, height)
    cosine, sine = math.cos(tilt), math.sin(tilt)
    c, s = math.cos(lane.heading), math.sin(lane.heading)
    lane_width = config.LANE_WIDTH_TRUE_CM
    position = lane.lane_pos * lane_width
    for section in sections:
        index = section["index"]
        section["coverage"] = "out of view"
        for forward in range(5, int(min(lane.ahead_cm, config.AVOID_DISTANCE_CM)) + 1, 5):
            visible = 0
            for fraction in (0.0, 0.25, 0.5, 0.75, 1.0):
                across = (index + fraction) * lane_width - position
                x, z = c * across - s * forward, s * across + c * forward
                depth = camera_height * sine + z * cosine
                if depth <= 0.0:
                    continue
                u = width / 2 + focal * x / depth
                v = height / 2 + focal * (camera_height * cosine - z * sine) / depth
                visible += 0 <= u < width and height * config.OBSTACLE_ROI_TOP <= v < height
            if visible == 5:
                section["coverage"] = "in view ahead"
                break
            if visible:
                section["coverage"] = "partly in view"
    return sections
