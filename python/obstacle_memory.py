"""Track confirmed stationary obstacles in the lane frame for one drive."""

from collections import deque
from dataclasses import dataclass, field, replace
import math
from statistics import median

import config

CONFIRM_FRAMES = 4
MAX_LEARNING_RANGE_CM = 110.0
MATCH_EDGE_CM = 5.0
MATCH_DEPTH_CM = 20.0
CLEAR_FRAMES = 8


@dataclass
class Track:
    sighting: object
    samples: deque = field(default_factory=lambda: deque(maxlen=7))
    misses: int = 0
    confirmed: bool = False
    seen: bool = True

    @property
    def bounds(self):
        return tuple(median(values) for values in zip(*self.samples))


class ObstacleMemory:
    def __init__(self):
        self.tracks = []
        self.frame = None
        self.last_pose = None
        self.diagram = ()

    @staticmethod
    def _measure(obj, pose, ground=True):
        c, s = math.cos(pose.heading), math.sin(pose.heading)
        x, z = obj.lateral_cm, obj.forward_cm
        left, right = obj.ground_edges_cm if ground and obj.ground_edges_cm else (
            x - obj.half_width_cm, x + obj.half_width_cm)
        return (pose.x + c * left + s * z, pose.x + c * right + s * z,
                pose.z + c * z - s * x)

    @staticmethod
    def _match(track, measurement, obj, pose):
        left, right, z = measurement
        old_left, old_right, old_z = track.bounds
        depth_error = abs(z - old_z)
        if depth_error > MATCH_DEPTH_CM or obj.clipped_bottom:
            return None
        if obj.clipped:
            if not track.confirmed:
                return None
            # Only the inboard edge of a side-cropped box is visible.
            left_side = obj.x <= 0
            if left_side != ((old_left + old_right) / 2 < pose.x):
                return None
            edge_error = abs(right - old_right) if left_side else abs(left - old_left)
        else:
            edge_error = max(abs(left - old_left), abs(right - old_right))
        if edge_error <= (3.0 if obj.clipped else MATCH_EDGE_CM):
            return edge_error + depth_error / 5

    def update(self, objects, pose, frame, *, learn, view_clear):
        """Return current detections plus confirmed tracks projected into this camera frame."""
        self.diagram = ()
        if pose is None:
            self.tracks.clear()
            self.frame = self.last_pose = None
            return objects
        current = (pose.x, pose.z)
        if self.last_pose and (abs(current[0] - self.last_pose[0]) > config.LANE_WIDTH_TRUE_CM / 2
                               or abs(current[1] - self.last_pose[1]) > config.CAR_LENGTH_CM):
            self.tracks.clear()
        self.last_pose = current
        if frame != self.frame:
            self.frame = frame
            self._observe(objects, pose, learn, view_clear)
        return self._project(objects, pose)

    def _observe(self, objects, pose, learn, view_clear):
        unmatched = set(range(len(self.tracks)))
        for obj in objects:
            if obj.forward_cm is None or obj.lateral_cm is None:
                continue
            measurement = self._measure(obj, pose)
            choices = []
            for index in unmatched:
                score = self._match(self.tracks[index], measurement, obj, pose)
                if score is not None:
                    choices.append((score, index))
            good = learn and not obj.clipped and 0 < obj.forward_cm <= MAX_LEARNING_RANGE_CM
            if not choices:
                if good:
                    track = Track(obj)
                    track.samples.append(measurement)
                    self.tracks.append(track)
                continue
            _, index = min(choices)
            track = self.tracks[index]
            unmatched.remove(index)
            track.seen = True
            track.misses = 0
            if good:
                track.sighting = obj
                track.samples.append(measurement)
                track.confirmed |= len(track.samples) >= CONFIRM_FRAMES
        for index in unmatched:
            track = self.tracks[index]
            track.seen = False
            left, right, front = track.bounds
            lateral, forward = self._local((left + right) / 2, front, pose)
            # Contradict a track only when its full front face ought to be in view.
            in_view = 28 < forward < 95 and abs(lateral) + (right - left) / 2 < 0.48 * forward
            if view_clear and in_view:
                track.misses += 1

        self.tracks = [track for track in self.tracks
                       if (track.confirmed or track.seen)
                       and track.misses < CLEAR_FRAMES
                       and track.bounds[2] + config.OBSTACLE_DEPTH_CM + config.CAR_LENGTH_CM > pose.z]

    @staticmethod
    def _local(x, z, pose):
        c, s = math.cos(pose.heading), math.sin(pose.heading)
        dx, dz = x - pose.x, z - pose.z
        return c * dx - s * dz, s * dx + c * dz

    def _project(self, objects, pose):
        known = [track for track in self.tracks if track.confirmed]
        projected = []
        diagram = []
        for track in known:
            left, right, front = track.bounds
            back = front + config.OBSTACLE_DEPTH_CM
            corners = [self._local(x, z, pose) for x, z in
                       ((left, front), (right, front), (right, back), (left, back))]
            diagram.append({"corners": corners, "visible": track.seen})
            center = (left + right) / 2
            lateral, forward = self._local(center, front, pose)
            lane_pos = center / config.LANE_WIDTH_TRUE_CM
            lane = int(lane_pos) if 0 <= lane_pos < config.LANE_COUNT else None
            projected.append(replace(track.sighting, forward_cm=max(0.0, forward), lateral_cm=lateral,
                                     lane_index=lane, lane_pos=lane_pos, half_width_cm=(right - left) / 2,
                                     clipped=False, clipped_bottom=False, map_box=(left, right, front, back)))
        self.diagram = tuple(diagram)
        # Replace only a sighting that agrees with exactly one known box. An
        # unexpected object or a bottom-clipped blob still reaches the stop checks.
        for obj in objects:
            if obj.forward_cm is not None and obj.lateral_cm is not None:
                measurement = self._measure(obj, pose)
                matches = [track for track in known if self._match(track, measurement, obj, pose) is not None]
                if len(matches) == 1:
                    left, right, front = measurement
                    old_left, old_right, old_front = matches[0].bounds
                    # Preserve a whole sighting that brings the near face or
                    # the inboard edge materially closer than the stored box.
                    nearer = front < old_front - 6.0
                    intrudes = (right > old_right + 2.0 if (old_left + old_right) / 2 < pose.x
                                else left < old_left - 2.0)
                    if obj.clipped or not (nearer or intrudes):
                        continue
            projected.append(obj)
        return tuple(projected)
