"""Top-down (bird's-eye) view of the floor in front of the car, for the web page.

The floor is flat, so every image pixel below the horizon maps to one spot on
it. That mapping needs the camera's focal length, tilt, and height:

  focal length  from CAMERA_HFOV_DEG
  tilt          from the horizon row the lane detector learns (where the
                lane lines meet), or LANE_HORIZON_FRAC before it has one
  height        from the lane width: the tape LANE_WIDTH_CM apart appears
                lane_width_px apart on the bottom row, which only fits one
                camera height

So the view needs no extra measurements, but its scale is only as right as
LANE_WIDTH_CM. Straight tape should come out as two parallel lines; if they
splay apart or pinch together far away, the horizon (tilt) is off.
"""

import math

import config


def camera_pose(width, height, horizon_row, lane_px):
    """(focal_px, tilt_rad, camera_height_cm), or None if the geometry is unusable.

    tilt is how far the optical axis points below horizontal.
    """
    focal = (width / 2) / math.tan(math.radians(config.CAMERA_HFOV_DEG) / 2)
    cy = height / 2
    tilt = math.atan2(cy - horizon_row, focal)
    bottom = height - 1
    # Angle below horizontal of the ray through the bottom row.
    below = tilt + math.atan2(bottom - cy, focal)
    if below <= 0.01 or lane_px <= 0:
        return None
    # The bottom row hits the floor this far ahead, per cm of camera height.
    ahead_per_h = 1 / math.tan(below)
    depth_per_h = math.sin(tilt) + ahead_per_h * math.cos(tilt)
    cam_h = focal * config.LANE_WIDTH_CM / (lane_px * depth_per_h)
    return focal, tilt, cam_h


class BirdsEye:
    def __init__(self):
        import cv2
        import numpy as np
        self._cv2, self._np = cv2, np
        self.scale = config.BIRDSEYE_PX_PER_CM
        self.half_w = config.BIRDSEYE_HALF_WIDTH_CM
        self.ahead = config.BIRDSEYE_RANGE_CM
        self.behind = max(22, int(config.CAR_LENGTH_CM) + 3)    # room below the camera to draw the car
        self.size = (int(2 * self.half_w * self.scale),
                     int((self.ahead + self.behind) * self.scale))

    def _to_px(self, x_m, z_m):
        """Floor point (cm right, cm ahead of the camera) -> view pixel."""
        return (int(round(self.size[0] / 2 + x_m * self.scale)),
                int(round((self.ahead - z_m) * self.scale)))

    def render(self, frame, detector):
        """Warp the frame (with its lane overlay) onto the floor. Returns a BGR image."""
        cv2, np = self._cv2, self._np
        h, w = frame.shape[:2]
        horizon = detector.horizon_row
        if horizon is None:
            horizon = config.LANE_HORIZON_FRAC * h
        lane_px = detector.lane_width_px or config.LANE_DEFAULT_WIDTH_FRAC * w
        out = np.zeros((self.size[1], self.size[0], 3), np.uint8)
        pose = camera_pose(w, h, horizon, lane_px)
        if pose is None:
            self._text(out, "Horizon too low to map the floor", (0, 0, 255))
            return out
        focal, tilt, cam_h = pose

        # Floor (X right, Z ahead, 1) -> image pixel, for a camera cam_h above
        # the floor and tilted down by tilt.
        s, c = math.sin(tilt), math.cos(tilt)
        k = np.array([[focal, 0, w / 2], [0, focal, h / 2], [0, 0, 1]])
        floor_to_cam = np.array([[1, 0, 0], [0, -s, cam_h * c], [0, c, cam_h * s]])
        # View pixel -> floor point.
        view_to_floor = np.array([[1 / self.scale, 0, -self.half_w],
                                  [0, -1 / self.scale, self.ahead],
                                  [0, 0, 1]])
        m = k @ floor_to_cam @ view_to_floor
        warped = cv2.warpPerspective(frame, m, self.size,
                                     flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP,
                                     borderMode=cv2.BORDER_CONSTANT)
        # The floor nearer than the bottom image row isn't visible. Behind the
        # camera the math mirrors the image, so blank all of it.
        nearest = cam_h / math.tan(tilt + math.atan2(h / 2 - 1, focal))
        _, near_row = self._to_px(0, nearest)
        warped[max(near_row, 0):] = 0
        out[:] = warped

        self._grid(out)
        self._car(out)
        self._text(out, f"cam {cam_h:.0f} cm up, tilt {math.degrees(tilt):+.0f} deg",
                   (200, 200, 200))
        return out

    def _grid(self, img):
        cv2 = self._cv2
        grey = (70, 70, 70)
        step = 10
        x = 0.0
        while x <= self.half_w:
            for sx in ((x, -x) if x else (0.0,)):
                cv2.line(img, self._to_px(sx, -self.behind), self._to_px(sx, self.ahead), grey, 1)
            x += step
        z = 0.0
        while z <= self.ahead + 1e-6:
            y = self._to_px(0, z)[1]
            cv2.line(img, (0, y), (self.size[0], y), grey, 1)
            if z > 0 and abs(z - round(z)) < 1e-6 and round(z) % 50 == 0:
                cv2.putText(img, f"{z:.0f} cm", (3, y - 3), cv2.FONT_HERSHEY_SIMPLEX,
                            0.35, (160, 160, 160), 1, cv2.LINE_AA)
            z += step

    def _car(self, img):
        """The car from above, front at the camera: a body CAR_LENGTH_CM long and CAR_WIDTH_CM wide
        (7 x 4 in) with two big wheels on its sides at the front, CAR_WHEEL_DIAMETER_CM long (along the
        car) and CAR_WHEEL_WIDTH_CM wide, their centres WHEEL_BASE_CM apart. Drawn in blue so it stands
        out from the floor and the grid (colours are BGR)."""
        cv2, np = self._cv2, self._np
        half = config.CAR_WIDTH_CM / 2
        length = config.CAR_LENGTH_CM
        blue, light, dark = (235, 120, 25), (255, 205, 130), (45, 38, 30)

        # Body: translucent blue so the grid shows through, then a bright outline.
        body0, body1 = self._to_px(-half, 0), self._to_px(half, -length)
        layer = img.copy()
        cv2.rectangle(layer, body0, body1, blue, -1)
        cv2.addWeighted(layer, 0.8, img, 0.2, 0, img)
        cv2.rectangle(img, body0, body1, light, 2, cv2.LINE_AA)

        # Cabin / roof: a lighter panel in the middle of the body.
        roof0 = self._to_px(-half * 0.62, -length * 0.30)
        roof1 = self._to_px(half * 0.62, -length * 0.88)
        cv2.rectangle(img, roof0, roof1, (200, 80, 10), -1)
        cv2.rectangle(img, roof0, roof1, light, 1, cv2.LINE_AA)

        # Wheels: dark tyres with a light edge and a centre tread line.
        cx = config.WHEEL_BASE_CM / 2
        ww = config.CAR_WHEEL_WIDTH_CM / 2
        diameter = config.CAR_WHEEL_DIAMETER_CM
        for side in (-1, 1):
            p0 = self._to_px(side * cx - ww, 0)
            p1 = self._to_px(side * cx + ww, -diameter)
            cv2.rectangle(img, p0, p1, dark, -1)
            cv2.rectangle(img, p0, p1, (215, 215, 215), 1, cv2.LINE_AA)
            cv2.line(img, self._to_px(side * cx, -0.5), self._to_px(side * cx, -diameter + 0.5),
                     (150, 150, 150), 1, cv2.LINE_AA)

        # An arrow on the nose showing which way the car faces, and the camera as a bright dot.
        tri = np.array([self._to_px(0, -1.0), self._to_px(-half * 0.55, -length * 0.26),
                        self._to_px(half * 0.55, -length * 0.26)], np.int32)
        cv2.fillConvexPoly(img, tri, (255, 255, 255), cv2.LINE_AA)
        cv2.circle(img, self._to_px(0, 0), 4, (255, 255, 0), -1, cv2.LINE_AA)
        cv2.circle(img, self._to_px(0, 0), 4, (60, 40, 0), 1, cv2.LINE_AA)

    def _text(self, img, text, color):
        cv2 = self._cv2
        cv2.rectangle(img, (0, 0), (img.shape[1], 16), (0, 0, 0), -1)
        cv2.putText(img, text, (3, 12), cv2.FONT_HERSHEY_SIMPLEX, 0.36, color, 1,
                    cv2.LINE_AA)
