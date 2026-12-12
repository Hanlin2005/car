"""Remember a repeatedly observed tape bend in the wheel-and-gyro floor map."""

import math
from collections import deque
from statistics import median

import config
from motionmap import world_point


def floor_pose(width, height):
    """Use the measured camera pose even when live lane fitting loses the horizon."""
    focal, horizon, camera_height = config.FLOOR_POSE or config.OBSTACLE_POSE
    focal *= width / config.FRAME_WIDTH
    horizon *= height / config.FRAME_HEIGHT
    return focal, math.atan2(height / 2.0 - horizon, focal), camera_height


class TurnMemory:
    """Hold a bend's position and direction for a brief loss of tape."""

    def __init__(self):
        self.clear()

    def clear(self):
        self.lane = None
        self.observations = deque(maxlen=5)
        self.turn = None
        self.ref_time = self.ref_distance = -math.inf
        self.last_support = -math.inf
        self.support_limit = 0.0

    @staticmethod
    def _same(a, b):
        heading = b[3]
        dx, dz = a[0] - b[0], a[1] - b[1]
        across = math.cos(heading) * dx - math.sin(heading) * dz
        along = math.sin(heading) * dx + math.cos(heading) * dz
        return (a[2] == b[2] and abs(across) <= 5.0 and abs(along) <= 12.0
                and abs(math.remainder(a[3] - heading, math.tau)) <= 0.25)

    def update(self, lane, pose, sight, seed, now, driven):
        if self.lane != lane or pose is None:
            self.clear()
        self.lane = lane
        if lane is None or pose is None:
            return None

        if seed is not None:
            self.ref_time, self.ref_distance = now, driven
        recent_lane = now - self.ref_time <= 0.45 and driven - self.ref_distance <= 16.0
        compatible = seed is None or (sight is not None and abs(sight.offset - seed[0]) < 6.0
                                      and abs(sight.heading - seed[1]) < 0.25)
        sample = None
        if (sight is not None and recent_lane and compatible
                and math.radians(35) <= sight.angle_rad <= math.radians(115)):
            offset = -sight.offset - sight.distance_cm * math.tan(sight.heading)
            x, z = world_point(offset, sight.distance_cm, pose)
            sample = x, z, sight.direction, pose[2] - sight.heading, sight.angle_rad
        self.observations.append((now, sample))

        supporting = [] if sample is None else [
            item for when, item in self.observations
            if now - when <= 0.65 and item is not None and self._same(item, sample)]
        if self.turn is None and len(supporting) >= 3:
            self.turn = (median(item[0] for item in supporting), median(item[1] for item in supporting),
                         sample[2], sample[3], median(item[4] for item in supporting))
        matched = self.turn is not None and sample is not None and self._same(sample, self.turn)
        if matched:
            self.last_support = now
            self.support_limit = driven + min(90.0, sight.distance_cm + config.LANE_WIDTH_TRUE_CM)
        if self.turn is None or now - self.last_support > 4.0 or driven > self.support_limit:
            self.turn = None
            return None

        x, z, direction, heading, angle = self.turn
        dx, dz = x - pose[0], z - pose[1]
        c, s = math.cos(pose[2]), math.sin(pose[2])
        point = [c * dx - s * dz, s * dx + c * dz]
        if point[1] < -5.0:
            self.turn = None
            self.observations.clear()
            return None
        return {"direction": "right" if direction > 0 else "left", "point": point,
                "heading": heading - pose[2], "angle": direction * angle, "remembered": not matched}
