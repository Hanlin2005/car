"""The point to steer at in the middle of the lane, from the white lines on the page.

Each white line that runs beside the car, about half a lane to one side, is a boundary of the car's
lane. Moved half a lane toward the car it is the lane's middle, round bends too, so one line is
enough. The aim point is where that middle is one lookahead (config.WHITE_LINE_LOOKAHEAD_CM) away from
the camera. Lines are in the camera's frame: (cm right, cm ahead); the near part is remembered tape.
"""

import numpy as np

import config
from lane_tracker import _near_fresh, _normal, _sample, _tangents

SIDE_SLACK_CM = 7.0      # how far off half a lane a lane line may pass the camera (the car off centre)
NEAR_FIT_CM = 16.0       # this much of a line's near end, as a straight line, says where it passes the car
FAR_SLACK_CM = 20.0      # a middle that only starts this much beyond the lookahead is aimed at where it starts
MIN_ALONG = 0.3          # a line's near end must point at least this much ahead (unit vector z), not across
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
    # 2026-12-10: which side of the car the line runs, and how far, from its nearest stretch extended as
    # a straight line: the perpendicular distance from the camera. Works at any heading, and when the
    # line only starts some way ahead (the camera sees no floor nearer than ~32 cm). It used to need
    # samples beside the car, which only remembered tape gave, so the aim almost never existed.
    along = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(points, axis=0), axis=1))]
    head = points[along <= NEAR_FIT_CM]
    if len(head) < 4:
        head = points[:4]
    if np.linalg.norm(head[0]) > lookahead + FAR_SLACK_CM:   # starts far beyond the aim distance
        return None
    direction = head[-1] - head[0]
    direction = direction / max(float(np.linalg.norm(direction)), 1e-6)
    if direction[1] < MIN_ALONG:                     # running across the car's path, not along it
        return None
    right = np.array([direction[1], -direction[0]])  # perpendicular, to the right of the line's direction
    distance_right = float(head[0] @ right)          # + = the line passes to the right of the camera
    if abs(abs(distance_right) - half) > SIDE_SLACK_CM:
        return None                                  # not a boundary of the car's own lane
    side = 1.0 if distance_right > 0 else -1.0       # -1: the lane's left line
    middle = points - side * half * _normal(_tangents(points))
    distance = np.linalg.norm(middle, axis=1)
    if distance[0] >= lookahead:
        # The camera sees no floor this near on this side (a lane line enters the view only ~41 cm
        # ahead): aim at where the middle starts, a little farther than the lookahead.
        return middle[0] if middle[0][1] > 0 and distance[0] <= lookahead + FAR_SLACK_CM else None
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
