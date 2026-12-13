"""A 2D model of the lane: where the tape lines are around the car, as smooth curves.

The course's tape lines are one shape, side by side LANE_WIDTH_CM apart. In the camera's floor frame
(x right, z ahead, cm) line i is at

    x_i(z) = c0 + i * LANE_WIDTH_CM + c1 * z + c2 * z * z / 2

so three numbers hold all of them: c0 where the leftmost line is, c1 its slope (minus the car's
heading in the lane), c2 the bend (+ = right). A Kalman filter keeps them:

  predict  the wheels and gyro say how the lines moved relative to the car;
  correct  each tape pixel is matched to the NEAREST PREDICTED line and pulls the model a little.
           Pixels far from every predicted line (wall base, cabinet, floor marks) are ignored,
           and there is no guessing whether a lone line is the left one or the right one.

Display only for now: nothing here steers the car.
"""

import math

import numpy as np

import car_link
import config
import corner
import lanepath

RANGE_CM = 90.0       # tape farther than this is not used
BIN_CM = 8.0          # pixels of one line are summed up per this much distance
GATE_CM = (3.0, 6.0)  # a pixel this far from a predicted line does not belong to it (sure .. unsure model)
LOST_CM = 60.0        # driven this far with nothing matching: the model is no longer trusted
RESTART_FRAMES = 8    # the detector disagreeing this many frames running (both lines seen) restarts it
SURE_FIT = 0.6        # share of the tape pixels the model must explain to call itself sure
SURE_MATCHES = 5      # and the pieces of tape it must have used from this frame
DROP_FIT = 0.3        # below this for RESTART_FRAMES frames it is thrown away and started afresh


class LaneModel:
    def __init__(self):
        self.clear()

    def clear(self):
        self.c = None                 # [c0, c1, c2]
        self.P = None                 # their covariance
        self.matched = 0              # measurements used from the last frame
        self.unseen_cm = 0.0
        self.fit = 0.0                # share of recent tape pixels that lie on its lines
        self._disagree = self._poor = 0
        self._dist = self._yaw = None

    # ----- what the rest of the program may read -----
    @property
    def ok(self):
        return self.c is not None and self.unseen_cm <= LOST_CM

    @property
    def sure(self):
        return self.ok and self.fit >= SURE_FIT and self.matched >= SURE_MATCHES

    @property
    def lane_pos(self):
        """The camera across the course, in lanes from the leftmost line (0.5 = middle of lane 0)."""
        return -self.c[0] / config.LANE_WIDTH_CM

    @property
    def heading(self):
        return -self.c[1]

    @property
    def curvature(self):
        return self.c[2]

    def line_x(self, i, z):
        return self.c[0] + i * config.LANE_WIDTH_CM + self.c[1] * z + self.c[2] * z * z / 2

    # ----- predict -----
    def move(self, wheel_cm, yaw):
        """wheel_cm: distance driven so far (None if stale). yaw: gyro heading, + = right (None if unusable)."""
        ds = dh = 0.0
        if wheel_cm is not None and self._dist is not None and abs(wheel_cm - self._dist) < 30:
            ds = wheel_cm - self._dist
        if yaw is not None and self._yaw is not None:
            dh = math.remainder(yaw - self._yaw, math.tau)
        self._dist, self._yaw = wheel_cm, yaw
        if self.c is None:
            return
        F = np.array([[1.0, ds, ds * ds / 2], [0.0, 1.0, ds], [0.0, 0.0, 1.0]])
        self.c = F @ self.c
        self.c[0] -= config.CAMERA_TO_REAR_AXLE_CM * dh      # the camera swings sideways as the car turns
        self.c[1] -= dh
        noise = np.diag([(0.2 + 0.05 * abs(ds)) ** 2, (0.008 + 0.1 * abs(dh)) ** 2, (0.0003 + 0.0001 * abs(ds)) ** 2])
        self.P = F @ self.P @ F.T + noise
        self.unseen_cm += abs(ds)

    # ----- correct -----
    def _start(self, lane):
        self.c = np.array([-lane.lane_pos * config.LANE_WIDTH_CM, -lane.heading, 0.0])
        self.P = np.diag([3.0 ** 2, 0.1 ** 2, 0.008 ** 2])
        self.unseen_cm = 0.0
        self.fit = 0.5
        self._disagree = self._poor = 0

    def see(self, points, lane):
        """points: (n, 2) tape pixels on the floor (x, z). lane: the detector's LaneInfo or None; only used
        to start the model, and to restart it if both-line readings keep disagreeing with it."""
        clear = (lane is not None and lane.lane_confirmed and lane.lane_pos is not None
                 and lane.left_lane_exists and lane.right_lane_exists)
        if not self.ok:
            self.matched = 0
            if clear:
                self._start(lane)
            return
        if clear and abs(lane.lane_pos - self.lane_pos) > 0.35:
            self._disagree += 1
            if self._disagree >= RESTART_FRAMES:
                self._start(lane)
        else:
            self._disagree = 0
        self.matched = 0
        if len(points):
            points = points[(points[:, 1] > 0) & (points[:, 1] <= RANGE_CM)]
        if len(points) < 10:
            self.fit *= 0.9            # nothing to check it against
            return
        x, z = points[:, 0], points[:, 1]
        lines = np.stack([self.line_x(i, z) for i in range(config.LANE_COUNT + 1)], axis=1)
        nearest = np.argmin(np.abs(lines - x[:, None]), axis=1)
        miss = x - lines[np.arange(len(x)), nearest]
        gate = min(GATE_CM[1], max(GATE_CM[0], 3.0 * math.sqrt(self.P[0, 0])))
        near = np.abs(miss) <= gate
        self.fit += 0.3 * (np.count_nonzero(near) / len(near) - self.fit)
        self._poor = self._poor + 1 if self.fit < DROP_FIT else 0
        if self._poor >= RESTART_FRAMES:
            self.c = None
            return
        bins = (z // BIN_CM).astype(int)
        # Near bins first: they are the most accurate.
        for b in np.unique(bins[near]):
            for i in range(config.LANE_COUNT + 1):
                pick = near & (bins == b) & (nearest == i)
                if np.count_nonzero(pick) < 3:
                    continue
                zm = float(np.median(z[pick]))
                H = np.array([1.0, zm, zm * zm / 2])
                value = float(np.median(x[pick])) - i * config.LANE_WIDTH_CM
                innovation = value - float(H @ self.c)      # against the model as it is by now
                R = (1.5 + zm / 30.0) ** 2
                S = float(H @ self.P @ H) + R
                if innovation * innovation > 9.0 * S:
                    continue
                K = self.P @ H / S
                self.c = self.c + K * innovation
                self.P = self.P - np.outer(K, H @ self.P)
                self.matched += 1
        self.c[2] = max(-1 / 30.0, min(1 / 30.0, self.c[2]))
        if self.matched >= 3:
            self.unseen_cm = 0.0

    # ----- the camera loop's side -----
    def update(self, telemetry, yaw, now, debug, width, height, lane):
        """One frame: move with the car, then correct from the lane detector's tape masks."""
        fresh = now - telemetry.get("t", -1e9) < 0.5
        self.move(car_link.wheel_cm(telemetry) if fresh else None, yaw)
        if debug is None:
            return
        # 2026-12-12: a sharp corner (the tape tracer ran on past the straight fit) is not a bend this
        # quadratic can hold; it pulled the model hard the wrong way. Only the tape up to the end of the
        # straight part is shown to the model; the corner is the corner finder's job.
        far = None
        info = debug.get("info")
        if info is not None and getattr(info, "ahead_cm", None):
            for name in ("left", "right"):
                line = debug.get(name)
                if line is None:
                    continue
                traced = len(getattr(line, "curve_points", ()) or ())
                if traced > (line.fitted or len(line.points)) + 3:
                    far = max(10.0, float(info.ahead_cm) - 4.0)
                    break
        points = np.concatenate([corner._floor_points(np, debug[name], debug["roi_top"], width, height,
                                                      camera_pose(width, height), range_cm=far)
                                 for name in ("left_mask", "right_mask")])
        self.see(points, lane)

    def scene(self):
        """The model as floor coordinates (cm, x right, z ahead of the camera) for the page's track view."""
        if not self.ok:
            return None
        return {"sure": bool(self.sure),
                "lines": [[[round(float(self.line_x(i, z)), 1), z] for z in range(0, 91, 6)]
                          for i in range(config.LANE_COUNT + 1)]}

    def draw(self, cv2, img):
        """The model's lines on the camera picture: cyan when it is sure, grey when it is not."""
        if not self.ok:
            return img
        height, width = img.shape[:2]
        pose = camera_pose(width, height)
        colour = (255, 255, 0) if self.sure else (150, 150, 150)
        for i in range(config.LANE_COUNT + 1):
            line = [lanepath._floor_to_pixel(self.line_x(i, z), z, width, height, pose) for z in range(14, 90, 4)]
            line = [p for p in line if p and -width < p[0] < 2 * width]
            for a, b in zip(line, line[1:]):
                cv2.line(img, a, b, (0, 0, 0), 3, cv2.LINE_AA)
                cv2.line(img, a, b, colour, 1, cv2.LINE_AA)
        return img


def camera_pose(width, height):
    focal, _, cam_h = config.FLOOR_POSE or config.OBSTACLE_POSE
    focal *= width / config.FRAME_WIDTH
    horizon = (config.FLOOR_POSE[1] if config.FLOOR_POSE else config.LANE_MODEL_HORIZON_ROW) * height / config.FRAME_HEIGHT
    return focal, math.atan2(height / 2 - horizon, focal), cam_h
