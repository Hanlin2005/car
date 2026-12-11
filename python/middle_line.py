"""The point to steer at in the middle of the lane, from the white (tape-map) lines.

Each white line that runs beside the car, about half a lane to one side, is a boundary of the car's
lane. Moved half a lane toward the car it is the lane's middle, round bends too, so one line is
enough. The aim point is where that middle is one lookahead away from the car. Lines are in the
camera's frame: (cm right, cm ahead), and reach behind the camera because the map remembers them.
"""

import numpy as np

import config
from lane_tracker import _near_fresh, _normal, _sample, _tangents

SIDE_SLACK_CM = 6.0      # how far off half a lane a line beside the car may be
BEHIND_CM = 12.0         # how far behind the camera still counts as "beside the car"
AGREE_CM = 6.0           # two lines must put the aim this close together, or neither is trusted
STEP_CM = 8.0            # the aim may not jump further than this between two frames


def _from_line(line, fresh, half, lookahead):
    points = _sample(np.asarray(line, dtype=float))
    if points is None:
        return None
    if points[-1][1] < points[0][1]:
        points = points[::-1]                        # near end first
    if _near_fresh(points, fresh).sum() < 3:         # not one this frame still sees
        return None
    near = points[(points[:, 1] >= -BEHIND_CM) & (points[:, 1] <= lookahead)]
    if len(near) < 4:
        return None
    beside = float(near[:4, 0].mean())               # sideways distance where it passes the car
    if abs(abs(beside) - half) > SIDE_SLACK_CM:
        return None
    side = -1.0 if beside < 0 else 1.0               # -1: the lane's left line
    middle = points - side * half * _normal(_tangents(points))
    distance = np.linalg.norm(middle, axis=1)
    for i in range(1, len(middle)):
        if distance[i - 1] < lookahead <= distance[i] and middle[i, 1] > 0:
            f = (lookahead - distance[i - 1]) / (distance[i] - distance[i - 1])
            return middle[i - 1] + f * (middle[i] - middle[i - 1])
    return None


class MiddleLine:
    def __init__(self):
        self.clear()

    def clear(self):
        self._last = None

    def update(self, lines, fresh, width_cm, lookahead_cm):
        """{"quality": "two lines" | "one line", "look": (right, ahead)}, or None. An aim is only
        given once a second frame agrees with it."""
        fresh = np.asarray(fresh, dtype=float).reshape(-1, 2)
        aims = [aim for aim in (_from_line(line, fresh, width_cm / 2.0, lookahead_cm) for line in lines)
                if aim is not None]
        if not aims or max(np.linalg.norm(a - aims[0]) for a in aims) > AGREE_CM:
            self._last = None
            return None
        look = np.mean(aims, axis=0)
        confirmed = self._last is not None and np.linalg.norm(look - self._last) <= STEP_CM
        self._last = look
        if not confirmed:
            return None
        return {"quality": "two lines" if len(aims) > 1 else "one line",
                "look": (float(look[0]), float(look[1]))}
