"""Orange obstacles by color segmentation.

Orange pixels are picked out in HSV, cleaned up, and grouped into blobs.
Each blob's bottom edge is where it meets the floor, so the lane detector's
floor mapping (same camera pose it learns from the tape) turns that point
into a forward distance and a sideways offset from the camera. The
nearest blob is what the planner cares about.

The red tape sits next to orange in hue, so a blob also has to be shaped
like an object, not a line: enough of its bounding box filled in, and not
much wider than it is tall. Tune the hue range with the mask preview on
the web page.
"""

import math
from dataclasses import dataclass

import birdseye
import config
from lane_detector import LaneDetector


@dataclass
class Obstacle:
    x: int            # bounding box in image pixels
    y: int
    w: int
    h: int
    area: float       # filled pixels
    forward_cm: float  # cm ahead of the camera along the floor (None if not mapped)
    lateral_cm: float  # cm to the right of the camera axis (None if not mapped)
    lane_pos: float = None   # sideways position in lane widths from the left red line (0..3)
    lane_index: int = None   # 0 = leftmost lane; None if unknown
    half_width_cm: float = 0.0  # half the blob width projected onto the floor
    clipped: bool = False      # a cropped box cannot give a reliable new range
    clipped_bottom: bool = False  # it reaches the bottom of the image, so it may really be under the nose
    ground_edges_cm: tuple | None = None
    map_box: tuple | None = None  # confirmed world left, right, front, back


class ObstacleDetector:
    def __init__(self):
        import cv2
        import numpy as np
        self._cv2 = cv2
        self._np = np
        self._kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        self.obstacles = []      # nearest first
        self.mask = None         # last orange mask (full frame), for the preview
        self.floor_pose = None  # exact projection used for this frame's ranges
        self.debug = {}          # why blobs were dropped on the last frame, for /status

    def detect(self, frame, lane_detector, lane=None):
        """Find orange blobs. Returns the obstacles, nearest first.

        lane_detector supplies the camera pose (horizon row and lane width in
        pixels) so blob bottoms can be put on the floor. lane is this frame's
        LaneInfo (or None): its lane_pos and heading place each obstacle in a
        lane. The car's own sideways position plus the obstacle's offset
        across the lane direction gives the obstacle's position in lane
        widths from the left red line, and that floors to the lane index.
        """
        cv2, np = self._cv2, self._np
        h, w = frame.shape[:2]
        roi_top = int(h * config.OBSTACLE_ROI_TOP)
        hsv = cv2.cvtColor(cv2.GaussianBlur(frame, (5, 5), 0), cv2.COLOR_BGR2HSV)
        mask = None
        for lo, hi in config.OBSTACLE_HSV_RANGES:
            part = cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
            mask = part if mask is None else cv2.bitwise_or(mask, part)
        mask[:roi_top, :] = 0
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self._kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self._kernel, iterations=2)
        self.mask = mask

        pose = self.floor_pose = self._pose(lane_detector, w, h)
        min_area = config.OBSTACLE_MIN_AREA_FRAC * w * h
        found = []
        rejected = []
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for c in contours:
            area = float(cv2.contourArea(c))
            x, y, bw, bh = (int(v) for v in cv2.boundingRect(c))
            if area < min_area:
                if area >= 20:
                    rejected.append(["small", x, y, bw, bh, round(area)])
                continue
            if bw > config.OBSTACLE_MAX_ASPECT * bh:
                rejected.append(["aspect", x, y, bw, bh, round(area)])
                continue                       # a flat streak, not an object
            if bw < getattr(config, "OBSTACLE_MIN_WIDTH_PX", 0):
                rejected.append(["thin", x, y, bw, bh, round(area)])
                continue                       # a sliver of tape, not an object
            # The hallway's wooden door is orange too (2026-12-10: it was passed as a second obstacle).
            # A very tall thin strip is its frame; a strip with wood on a side is inside the door. A box
            # cut off by a side edge of the picture may look narrow, so those are kept.
            if x > 0 and x + bw < w and (bh > config.OBSTACLE_MAX_TALLNESS * bw or (
                    bh > 1.5 * bw and self._wood_beside(frame, x, y, bw, bh) > config.OBSTACLE_WOOD_BESIDE)):
                rejected.append(["door", x, y, bw, bh, round(area)])
                continue
            if area < config.OBSTACLE_MIN_FILL * bw * bh:
                rejected.append(["fill", x, y, bw, bh, round(area)])
                continue                       # a diagonal line (tape), not a solid blob
            forward = lateral = None
            half_width = 0.0
            ground_edges = None
            # The floor contact row. On a glossy floor the box's reflection (or its shadow) hangs
            # below it as a narrowing tail that the colour range half-catches, which read a 98 cm
            # box as 77 (2026-12-08). The bottom edge is the lowest row where the blob is still at
            # least OBSTACLE_BOTTOM_WIDTH_FRAC of its widest row.
            bottom_row = y + bh - 1
            blob = np.zeros((bh, bw), np.uint8)
            cv2.drawContours(blob, [c - (x, y)], -1, 255, cv2.FILLED)
            widths = (blob > 0).sum(axis=1)
            if widths.size and widths.max() > 0:
                ok = np.nonzero(widths >= getattr(config, "OBSTACLE_BOTTOM_WIDTH_FRAC", 0.6) * widths.max())[0]
                if ok.size:
                    bottom_row = y + int(ok[-1])
            bottom_row = self._base_row(hsv, x, bw, bottom_row)
            if pose is not None:
                floor = LaneDetector._to_floor(x + bw / 2, bottom_row, w, h, pose)
                if floor is None:
                    rejected.append(["above floor", x, y, bw, bh])
                    continue
                lateral, forward = floor
                # 2026-12-12: tape lies flat, a box stands up. If this blob stood where it meets the floor,
                # how tall would it be? A short end of red tape near the picture's edge passed every shape
                # test above and stopped three runs as a "second obstacle".
                lens_row = h / 2 - pose[0] * math.tan(pose[1])
                height = pose[2] * (bottom_row - y) / max(bottom_row - lens_row, 1.0)
                if height < getattr(config, "OBSTACLE_MIN_HEIGHT_CM", 0.0):
                    rejected.append(["flat", x, y, bw, bh, round(height, 1)])
                    continue
                edge = LaneDetector._to_floor(x, bottom_row, w, h, pose)
                half_width = lateral - edge[0] if edge is not None else 0.0
                # The lower face gives a better width than the entire orange
                # silhouette when a tall box is near the edge of the image.
                base_y = min(bh - 1, bottom_row - y)
                base_x = np.nonzero(blob[max(0, base_y - 4):base_y + 1].any(axis=0))[0]
                if base_x.size >= 2:
                    endpoints = tuple(LaneDetector._to_floor(x + px, bottom_row, w, h, pose)
                                      for px in (base_x[0], base_x[-1] + 1))
                    if all(point is not None for point in endpoints):
                        ground_edges = tuple(point[0] for point in endpoints)
                if forward > config.OBSTACLE_MAX_RANGE_CM:
                    rejected.append(["far", x, y, bw, bh, round(forward, 1)])
                    continue
            lane_pos = lane_index = None
            if forward is not None and lane is not None:
                car_pos = lane.lane_pos
                if car_pos is None:
                    # No floor fit this frame: assume the car is centred in
                    # the lane it believes it is in.
                    car_pos = lane.lane_index + 0.5
                # Offset across the lane, not across the camera axis: when the
                # nose points right by h, the lane's rightward direction in
                # camera terms is (cos h, sin h).
                across = lateral * math.cos(lane.heading) + forward * math.sin(lane.heading)
                lane_pos = car_pos + across / config.LANE_WIDTH_TRUE_CM
                if -0.2 <= lane_pos <= config.LANE_COUNT + 0.2:
                    lane_index = int(min(config.LANE_COUNT - 1, max(0, math.floor(lane_pos))))
            # A blob cut off at a SIDE edge has neither a range nor a lateral position worth using
            # (2026-12-13 run 193143: an orange chair off the track entered the left edge mid-weave,
            # ranged 12 cm at 28 deg off-axis, i.e. "inside the car's width", and stopped the car).
            clipped_bottom = y + bh == h
            clipped = x == 0 or x + bw == w or clipped_bottom
            found.append(Obstacle(x, y, bw, bh, area, forward, lateral, lane_pos, lane_index,
                                  half_width, clipped, clipped_bottom, ground_edges))
        self.debug = {
            "frame": [int(w), int(h), str(frame.dtype)],
            "mask_px": int(cv2.countNonZero(mask)),
            "pose": None if pose is None else [round(float(v), 3) for v in pose],
            "horizon": None if lane_detector.horizon_row is None
            else round(float(lane_detector.horizon_row), 1),
            "lane_px": None if lane_detector.lane_width_px is None
            else round(float(lane_detector.lane_width_px), 1),
            "rejected": rejected[:8],
        }
        # Nearest first: mapped ones by forward distance, unmapped ones after
        # (bigger = closer).
        found.sort(key=lambda o: (o.forward_cm is None,
                                  o.forward_cm if o.forward_cm is not None else -o.area))
        self.obstacles = found
        return found

    def _base_row(self, hsv, x, bw, row):
        """Follow a blob down to where it meets the floor.

        2026-12-10: the lower half of the box is a deeper, darker red than OBSTACLE_HSV_RANGES takes,
        so its middle was used as its base and a box 31 cm away read as 70 (the car drove into it).
        From the blob's bottom, keep going down while the middle of the row is still saturated
        red or orange, however dark. The floor and its reflections are far less saturated.
        """
        cv2, np = self._cv2, self._np
        x0, x1 = x + bw // 5, x + bw - bw // 5
        below = hsv[row + 1:, x0:x1]
        if not below.size:
            return row
        base = None
        for lo, hi in config.OBSTACLE_BASE_HSV_RANGES:
            part = cv2.inRange(below, np.array(lo, np.uint8), np.array(hi, np.uint8))
            base = part if base is None else cv2.bitwise_or(base, part)
        broken = np.nonzero((base > 0).mean(axis=1) < 0.5)[0]
        extra = int(broken[0]) if broken.size else base.shape[0]
        # 2026-12-13 (measured on the mat): the bright orange boxes are already whole in the blob, and
        # their lit face reflects on the glossy mat as saturated orange, so this walk ran 10 rows into
        # the reflection and halved a 56 cm range (which also halves the sideways offset and moved a
        # middle-lane box into the car's lane). A few rows still cover a dark foot.
        return row + min(extra, int(getattr(config, "OBSTACLE_BASE_MAX_ROWS", 3)))

    def _wood_beside(self, frame, x, y, bw, bh):
        """The larger share, left or right of a blob, of pixels that are orange or brown at any brightness."""
        cv2, w = self._cv2, frame.shape[1]
        most = 0.0
        for x0, x1 in ((max(0, x - 10), max(0, x - 3)), (min(w, x + bw + 3), min(w, x + bw + 10))):
            band = frame[y + bh // 5: y + bh - bh // 5, x0:x1]
            if band.size:
                hsv = cv2.cvtColor(band, cv2.COLOR_BGR2HSV)
                wood = (hsv[:, :, 0] >= 3) & (hsv[:, :, 0] <= 22) & (hsv[:, :, 1] > 150) & (hsv[:, :, 2] > 60)
                most = max(most, float(wood.mean()))
        return most

    @staticmethod
    def _pose(lane_detector, w, h):
        if config.OBSTACLE_POSE:
            # Calibrated with a tape measure; see config.OBSTACLE_POSE. The horizon row is
            # the camera's pitch, and that moves with the chassis (2026-12-06: the lane
            # detector's learned horizon went 122 -> 117 across a reboot, and the fixed row
            # read a 140 cm box at 235). Follow the live horizon the tape lines give, shifted
            # by the calibrated difference between the two; fixed row until one is learned.
            focal, horizon, cam_h = config.OBSTACLE_POSE
            focal *= w / config.FRAME_WIDTH
            horizon *= h / config.FRAME_HEIGHT
            learned = lane_detector.horizon_row
            if learned is not None and getattr(config, "OBSTACLE_HORIZON_OFFSET", None) is not None:
                horizon = learned + config.OBSTACLE_HORIZON_OFFSET
            return focal, math.atan2(h / 2 - horizon, focal), cam_h
        horizon = lane_detector.horizon_row
        if horizon is None:
            horizon = config.LANE_HORIZON_FRAC * h
        lane_px = lane_detector.lane_width_px or config.LANE_DEFAULT_WIDTH_FRAC * w
        return birdseye.camera_pose(w, h, horizon, lane_px)

    def draw(self, frame):
        """Box each obstacle on the camera frame (in place) and return it."""
        cv2 = self._cv2
        for i, o in enumerate(self.obstacles):
            color = (0, 140, 255) if i == 0 else (0, 200, 255)
            cv2.rectangle(frame, (o.x, o.y), (o.x + o.w, o.y + o.h), color, 2)
            cv2.circle(frame, (o.x + o.w // 2, o.y + o.h - 1), 3, color, -1)
            if o.forward_cm is None:
                text = "obstacle ?"
            else:
                side = "L" if o.lateral_cm < -2 else "R" if o.lateral_cm > 2 else ""
                text = f"obstacle {o.forward_cm:.0f}cm {abs(o.lateral_cm):.0f}cm{side}"
                if o.lane_index is not None:
                    text += f" lane {o.lane_index + 1}"
            (tw, _th), _b = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.4, 1)
            tx = max(0, min(o.x, frame.shape[1] - tw - 2))   # keep the label inside the frame
            cv2.putText(frame, text, (tx, max(12, o.y - 4)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4, color, 1, cv2.LINE_AA)
        return frame

    def preview(self, frame):
        """Camera frame with the orange mask painted over it, for tuning."""
        cv2, np = self._cv2, self._np
        if self.mask is None:
            return frame
        out = (frame * 0.35).astype(np.uint8)
        out[self.mask > 0] = frame[self.mask > 0]
        y = int(frame.shape[0] * config.OBSTACLE_ROI_TOP)
        cv2.line(out, (0, y), (frame.shape[1], y), (90, 90, 90), 1)
        return self.draw(out)
