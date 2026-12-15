"""Register repeated lidar returns in the drive's encoder/gyro lane frame."""

import math

CELL_CM = 4.0
RANGE_CM = 200.0
CONFIRM_SCANS = 3
FORGET_S = 12.0


class LidarMap:
    def __init__(self):
        self.cells = {}
        self.stamp = None
        self.previous_pose = None

    def update(self, stamp, points, pose, now):
        if pose is None:
            self.__init__()
            return ()
        position = (pose.x, pose.z)
        if self.previous_pose and math.dist(position, self.previous_pose) > 12:
            self.__init__()
        self.previous_pose = position
        s, c = math.sin(pose.heading), math.cos(pose.heading)
        if stamp != self.stamp and points:
            self.stamp = stamp
            cells = {(math.floor((pose.x + c*x + s*z) / CELL_CM),
                      math.floor((pose.z - s*x + c*z) / CELL_CM))
                     for x, z in points if math.hypot(x, z) <= RANGE_CM}
            for key in cells:
                count, seen = self.cells.get(key, (0, 0))
                self.cells[key] = (min(count + 1, CONFIRM_SCANS) if stamp - seen < 0.6 else 1, stamp)
        visible = []
        for key, (confidence, seen) in list(self.cells.items()):
            dx, dz = (key[0] + 0.5) * CELL_CM - pose.x, (key[1] + 0.5) * CELL_CM - pose.z
            if math.hypot(dx, dz) > RANGE_CM or now - seen > FORGET_S:
                del self.cells[key]
            elif confidence >= CONFIRM_SCANS:
                visible.append((round(c*dx - s*dz, 1), round(s*dx + c*dz, 1)))
        return tuple(visible)

    @staticmethod
    def corroborates(corners, points):
        """Check for more than one return near a camera-mapped footprint."""
        origin, right, _, back = corners
        u = (right[0] - origin[0], right[1] - origin[1])
        v = (back[0] - origin[0], back[1] - origin[1])
        width, depth = math.hypot(*u), math.hypot(*v)
        if width < 1 or depth < 1:
            return False
        hits = 0
        for x, z in points:
            dx, dz = x - origin[0], z - origin[1]
            side = (dx*u[0] + dz*u[1]) / width
            along = (dx*v[0] + dz*v[1]) / depth
            if -4 <= side <= width + 4 and -4 <= along <= depth + 4:
                hits += 1
                if hits >= 2:
                    return True
        return False
