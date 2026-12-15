"""Camera frame -> where the car is in its lane. Uses the camera only.

Three lanes on the course:

  RED |-- lane 0 --| YELLOW |-- lane 1 --| YELLOW |-- lane 2 --| RED

Lane 0 is red on the left and yellow on the right. Lane 1 is yellow on both
sides. Lane 2 is yellow on the left and red on the right. So the colors of
the pair being followed say which lane the car is in. Each color is picked
out in HSV, straight lines are fitted in the bottom of the image, and the
lane center is the midpoint of the pair being followed.

The fit keeps the pair from the previous frame. When that pair drifts far
off-center (lane change), it re-locks onto the pair nearest the image center.
"""

import math
import time
from dataclasses import dataclass, field

import birdseye
import config
import corner


@dataclass
class LaneGeometry:
    center_cm: float  # signed perpendicular distance, positive to the right
    angle: float      # lane direction relative to the camera, positive to the right
    observed: bool    # both boundaries were assigned to this lane


@dataclass
class LaneInfo:
    offset: float    # real cm from lane center (+ = car is right of center)
    heading: float   # radians between car and lane direction (+ = pointing right)
    left_lane_exists: bool    # left boundary of this lane was seen this frame
    right_lane_exists: bool   # right boundary of this lane was seen this frame
    neighbor_left: bool       # a full lane is visible on the left
    neighbor_right: bool      # a full lane is visible on the right
    lane_index: int           # 0 = leftmost lane of config.COURSE_TAPES
    lane_confirmed: bool      # at least two lines agree on the lane (or both
                              # boundaries seen), not carried over
    lane_pos: float = None    # car's sideways position in lane widths from
                              # the left red line (0..3), from the floor fit
    bend_curvature: float = 0.0  # peak visible tape curvature, in 1/cm
    bend_direction: int = 0      # +1 the tape bends to the right ahead, -1 left, 0 straight/unknown
    bend_offset_cm: float = 0.0  # 2026-12-09: where the tape really is at the pursuit lookahead, cm to the
                                 # right (+) of the straight-line fit. Pure pursuit adds it to its target so
                                 # the aim point sits on the curve, not on the chord through it.
    lane_map: dict = field(default_factory=dict)
    tape_observations: tuple = ()  # (color, signed distance in cm, lane angle) for each robust fit
    corner: object = None     # corner.CornerSight for a corner coming up, or None
    ahead_cm: float = None    # how far ahead the farthest fitted tape sample lies on the floor
                              # (None: no line mapped). About 80 on a straight; it shrinks as
                              # the tape ends or turns away at a corner.


def course_tapes():
    """The course left to right, one channel name per tape: "red" for the first colour,
    "yellow" for the second (config.COURSE_TAPES; the names are the code's, not the paint's)."""
    return tuple("red" if c == "R" else "yellow" for c in getattr(config, "COURSE_TAPES", "RYYR"))


def tape_slots():
    """Channel name -> tape indexes (from the left edge) that carry it."""
    tapes = course_tapes()
    return {name: tuple(i for i, t in enumerate(tapes) if t == name) for name in ("red", "yellow")}


def lane_pair(lane):
    """(left channel, right channel) of the lane's two boundaries."""
    tapes = course_tapes()
    lane = max(0, min(len(tapes) - 2, int(lane)))
    return tapes[lane], tapes[lane + 1]


@dataclass
class _Line:
    """x = slope * y + intercept, in full-frame pixel coordinates."""
    slope: float
    intercept: float
    y_top: int
    y_bottom: int
    points: tuple = ()       # original (row, column) tape samples, near to far
    fitted: int = 0          # how many of them, from the near end, the straight fit used
                             # (fewer than len(points) when the tape bends away ahead)
    samples: object = None   # (ys, xs) of every centreline sample of this colour, for _follow_tape
    curve_points: tuple = () # 2026-12-09: points plus the tape samples that continue past the far end of
                             # the straight fit, followed row by row round a bend. Only the bend estimate
                             # (_bend_curvature) reads these; everything else keeps the straight fit.

    def x_at(self, y):
        return self.slope * y + self.intercept


class LaneDetector:
    def __init__(self):
        self.expected_pos = None    # the drive loop's idea of the car's position in lane widths, or None
        self.expected_side = None   # 2026-12-12: in a corner a lone line is this boundary of the lane (+1 right,
                                    # -1 left): the outside tape is what stays in view while turning
        self.box_regions = []       # obstacle boxes erased from the tape masks on the last frame (_box_regions)
        self._box_kernel = None
        self._cv2 = None
        self._np = None
        try:
            import cv2
            import numpy as np
            self._cv2, self._np = cv2, np
        except ImportError:
            print("OpenCV/numpy missing, so lane detection is off. "
                  "Install python3-opencv on the Uno Q.")
        # The trained tape finder (lane_net.py). None: use the colour ranges.
        self._net = None
        self._corner_net = None     # 2026-12-12: trained corner reader (corner_net.py) when config.CORNER_NET
        self.corner_net_reading = None
        self._ridge = None
        if self._cv2 is not None and getattr(config, "LANE_RIDGE", 0):
            import ridge_tape
            self._ridge = ridge_tape.RidgeTape()
            print("Lane tape is found by local contrast (ridge_tape.py).")
        elif self._cv2 is not None and config.LANE_USE_NET:
            try:
                import lane_net
                self._net = lane_net.LaneNet()
                print("Lane tape is found by the network (lane_net.onnx).")
            except Exception as error:      # missing or unreadable model: still drive on colour
                print(f"Lane network not loaded ({error}). Using the colour ranges instead.")
        # Lane width in pixels at the bottom row, learned when both lines are
        # visible. Used to place the missing line when only one is seen.
        self._lane_px = None
        self._bend_direction = 0
        # Horizon row (where the lane lines meet), learned the same way.
        self._horizon = None
        # The pair followed last frame, so a second line of the same color
        # stays a neighbor instead of pulling the fit sideways.
        self._prev_left = None
        self._prev_right = None
        # Which lane the followed pair belongs to, by its colors:
        # 0 = red|yellow, 1 = yellow|yellow, 2 = yellow|red.
        self._lane = config.START_LANE
        # Sideways position in lane widths from the left red line, from the
        # floor fit. Used to keep the lane steady between frames.
        self._pos = config.START_LANE + 0.5
        # Frames in a row where lines were seen but the floor fit failed.
        # Many in a row means the learned width is wrong: forget it.
        self._floor_misses = 0
        # When the lines were last all gone (None while they are in view).
        self._lost_since = None
        # The last frame's results, for drawing on the web page.
        self.debug = None

    def _ensure_corner_net(self):
        """Load the corner network the first time it is wanted (config.CORNER_NET); None if it cannot load."""
        if self._corner_net is None and getattr(config, "CORNER_NET", 0) and self._cv2 is not None:
            try:
                import corner_net
                self._corner_net = corner_net.CornerNet()
                print("Corner network loaded (corner_net.onnx).")
            except Exception as exc:
                print(f"Corner network not loaded: {exc}")
                self._corner_net = False
        return self._corner_net or None

    @property
    def horizon_row(self):
        """Learned image row where the lane lines meet, or None before both are seen."""
        return self._horizon

    @property
    def lane_width_px(self):
        """Learned lane width on the bottom image row, or None before both are seen."""
        return self._lane_px

    def reset_track(self):
        """Forget which lines were followed, and lock onto the lane ahead.

        Also forgets the learned lane width and horizon: a run that spun or
        crossed the lines at an angle may have taught it nonsense.
        """
        self._prev_left = None
        self._prev_right = None
        self._lane = config.START_LANE
        self._pos = config.START_LANE + 0.5
        self._lane_px = None
        self._horizon = None
        self.expected_pos = None    # the drive loop's idea of the car's position in lane widths, or None
        self._floor_misses = 0

    @property
    def lane_index(self):
        """Lane the detector believes it is following (0, 1 or 2)."""
        return self._lane

    def detect(self, frame, hue_offset=0):
        """Return LaneInfo, or None if no lane is visible."""
        self.debug = None
        if frame is None or self._cv2 is None:
            return None
        cv2, np = self._cv2, self._np

        h, w = frame.shape[:2]
        roi_top = int(h * config.LANE_ROI_TOP)
        roi = frame[roi_top:, :]

        if self._ridge is not None:
            red_mask, yellow_mask = self._ridge.masks(roi, roi_top, h)
        elif self._net is not None:
            red_mask, yellow_mask = self._net.masks(roi)    # first and second tape colour
        else:
            # Blur before converting: red's hue wraps from 179 to 0, so blurring
            # in HSV would average red pixels into a nonsense hue.
            blur = config.LANE_HSV_BLUR
            color_roi = cv2.GaussianBlur(roi, (blur, blur), 0) if blur else roi
            hsv = cv2.cvtColor(color_roi, cv2.COLOR_BGR2HSV)
            if hue_offset:
                hsv[:, :, 0] = (hsv[:, :, 0].astype(np.int16) + hue_offset) % 180
            red_mask = self._mask(hsv, config.LEFT_LINE_HSV_RANGES)      # red
            if config.LANE_RED_CLOSE:
                kernel = cv2.getStructuringElement(cv2.MORPH_RECT, config.LANE_RED_CLOSE)
                red_mask = cv2.morphologyEx(red_mask, cv2.MORPH_CLOSE, kernel)
            yellow_mask = self._mask(hsv, config.RIGHT_LINE_HSV_RANGES)  # yellow
            if config.LANE_RELATIVE_COLOR and (cv2.countNonZero(red_mask) + cv2.countNonZero(yellow_mask)
                                               < config.LANE_REL_FALLBACK_PX):
                # The fixed ranges above found (almost) nothing: dim or washed-out
                # light. Fall back to tape that is only a little more colourful
                # than the floor around it. A mask that lights a large part of the
                # image is a colour edge in the scene (a bright sheet against a
                # dark wall), not tape: ignore it.
                rel_red, rel_yellow = self._relative_masks(roi)
                limit = config.LANE_REL_MAX_FRAC * roi.shape[0] * roi.shape[1]
                if cv2.countNonZero(rel_red) < limit:
                    red_mask = cv2.bitwise_or(red_mask, rel_red)
                if getattr(config, "LANE_SECOND_FROM_REL", False):
                    # The second colour is only tape where it also differs from the floor around it:
                    # 2026-12-06 the tile floor itself read inside the green range (H 88, S 32) under
                    # the camera's white balance, so a fixed range alone lit the whole floor.
                    yellow_mask = cv2.bitwise_and(yellow_mask, rel_yellow)
                elif cv2.countNonZero(rel_yellow) < limit:
                    yellow_mask = cv2.bitwise_or(yellow_mask, rel_yellow)

        self.box_regions = self._box_regions(frame, roi_top) if getattr(config, "LANE_ERASE_BOXES", 0) else []
        for x0, y0, x1, y1 in self.box_regions:
            # No tape shows through a box: its red body and its bottom edge are not lines.
            y0, y1 = max(y0 - roi_top, 0), max(y1 - roi_top, 0)
            red_mask[y0:y1, x0:x1] = 0
            yellow_mask[y0:y1, x0:x1] = 0
        red_mask = self._drop_solid(red_mask)
        yellow_mask = self._drop_solid(yellow_mask)
        violet_mask = None
        if getattr(config, "CORNER_MARK", 0):
            lo, hi = config.CORNER_MARK_HSV
            hsv_roi = cv2.cvtColor(cv2.GaussianBlur(roi, (5, 5), 0), cv2.COLOR_BGR2HSV)
            violet_mask = cv2.inRange(hsv_roi, tuple(lo), tuple(hi))
            # a thin line thresholded pixel by pixel is full of holes: close it along the row direction
            # (the marker runs across the picture) and drop specks, so it reads as one continuous band
            kw, kh = getattr(config, "CORNER_MARK_CLOSE", (15, 5))
            kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (int(kw), int(kh)))
            violet_mask = cv2.morphologyEx(violet_mask, cv2.MORPH_CLOSE, kernel)
            violet_mask = cv2.morphologyEx(violet_mask, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3)))
            # specks and small blotches are not tape: keep components of at least CORNER_MARK_MIN_PX pixels
            min_px = int(getattr(config, "CORNER_MARK_MIN_PX", 60))
            n_cc, labels, stats, _c = cv2.connectedComponentsWithStats(violet_mask, 8)
            if n_cc > 1:
                keep = np.zeros(n_cc, bool)
                keep[1:] = stats[1:, cv2.CC_STAT_AREA] >= min_px
                violet_mask = np.where(keep[labels], 255, 0).astype(np.uint8)
        red_max_slope = config.LANE_RED_MAX_SLOPE if self._net is None and self._ridge is None else None
        reds = self._tape_lines(red_mask, roi_top, max_slope=red_max_slope)
        yellows = self._tape_lines(yellow_mask, roi_top)
        if getattr(config, "LANE_SHARED_VANISHING", 0):
            reds, yellows = self._share_vanishing_point(reds, yellows, h)

        y_bot = h - 1
        left, right, lane_kind = self._choose_pair(reds, yellows, y_bot, w)
        confirmed = left is not None and right is not None
        if left is None and right is None:
            left, right, lane_kind = self._fallback_lines(
                reds, yellows, y_bot, w)
        if left and right and left.x_at(y_bot) >= right.x_at(y_bot):
            left = right = None
            confirmed = False

        # On the floor, the lines' sideways distances from the car say which
        # lane it is in whatever way the car is pointing. The image-row pair
        # above is only a fallback for when the floor mapping is unusable.
        floor = self._floor_lines(reds, yellows, w, h, roi_top)
        located = self._locate(floor) if floor else None
        pos = None
        lane_map = {}
        if located is not None:
            left, right, lane_kind, pos, confirmed, slots = located
            lane_map = self._map_lanes(floor, slots, pos)
            straight = all(abs(phi) < 0.2 for _l, _c, _u, phi in floor)
            self._floor_misses = 0
        else:
            # No floor fit. Judge "pointing along the lines" from the image:
            # a straight-on pair is left/right symmetric about the center.
            straight = (left is not None and right is not None and
                        abs(left.slope + right.slope) < 0.3 * abs(left.slope - right.slope))
            if len(reds) + len(yellows) >= 2 and self._lane_px is not None:
                self._floor_misses += 1
                if self._floor_misses > config.LANE_RELEARN_FRAMES:
                    # Two or more lines in view that the floor model cannot
                    # place, frame after frame: the learned width is wrong
                    # (the car was picked up and put down, say).
                    # Start learning again.
                    self._lane_px = None
                    self._horizon = None
                    self._floor_misses = 0

        self.debug = {"roi_top": roi_top, "left": left, "right": right, "violet_mask": violet_mask,
                      "lane": lane_kind, "confirmed": confirmed, "pos": pos,
                      "left_extra": [line for line in reds if line is not left and line is not right],
                      "right_extra": [line for line in yellows
                                      if line is not left and line is not right],
                      "left_mask": red_mask, "right_mask": yellow_mask,
                      "course": self._course_view(floor, located),
                      "info": None}
        if left is None and right is None:
            now = time.monotonic()
            if self._lost_since is None:
                self._lost_since = now
            elif now - self._lost_since > config.LANE_FORGET_S:
                # No tape for this long: the car was probably lifted. Where it is
                # put down the camera sees the floor from a different height and
                # tilt, so what was learned about the lane width and horizon is
                # wrong and would keep misplacing the lines. Learn them afresh.
                self._lane_px = None
                self._horizon = None
                self._prev_left = None
                self._prev_right = None
                self._floor_misses = 0
            return None
        self._lost_since = None

        # Lane width in pixels at the bottom row. Only meaningful when the
        # car points along the lines; at an angle the row cuts them obliquely.
        if left and right and straight:
            width = right.x_at(y_bot) - left.x_at(y_bot)
            if width > config.LANE_MIN_WIDTH_FRAC * w:
                self._lane_px = width if self._lane_px is None else \
                    0.8 * self._lane_px + 0.2 * width
        lane_px = self._lane_px or config.LANE_DEFAULT_WIDTH_FRAC * w
        if left is not None and right is not None:
            pair_px = right.x_at(y_bot) - left.x_at(y_bot)
        else:
            pair_px = lane_px
        if located is not None:
            # A neighbor lane is in view when its far boundary was placed.
            neighbor_left = (lane_kind - 1) in slots
            neighbor_right = (lane_kind + 2) in slots
        else:
            neighbor_left, neighbor_right = self._neighbors(
                left, right, reds, yellows, y_bot, pair_px, lane_kind)

        # Vanishing point: where the two lane lines meet in the distance.
        # Perspective makes being off-center TILT the lane in the image, but
        # pointing at an angle SHIFTS the vanishing point sideways. So heading
        # comes from the vanishing point, and offset from the bottom row.
        fixed_horizon = getattr(config, "LANE_HORIZON_FIXED_FRAC", 0.0)
        if fixed_horizon:
            # 2026-12-10: the measured camera pose's horizon (FLOOR_POSE), not one learned from line pairs.
            # The learned row sat at the top of its band (~122 of 240, true ~138), and heading is read where
            # the two lines cross that row: off centre their tilts are lopsided, so a wrong row turned
            # offset into heading (~0.01 rad per cm, always "pointing back in"). Merges ended on the line.
            self._horizon = fixed_horizon * h
        elif left and right and abs(left.slope - right.slope) > 0.05:
            y_vp = (right.intercept - left.intercept) / (left.slope - right.slope)
            lo_h = getattr(config, "LANE_HORIZON_MIN_FRAC", 0.0) * h
            hi_h = min(roi_top, getattr(config, "LANE_HORIZON_MAX_FRAC", 1.0) * h)
            # Remember the horizon row for frames with only one line, but
            # only from a pair the floor fit accepted and a row where the
            # floor's horizon can actually be. Two unrelated lines (mid lane
            # change) meet anywhere, and a wrong horizon breaks the floor fit
            # for every frame after it.
            if confirmed and lo_h < y_vp < hi_h:
                self._horizon = y_vp if self._horizon is None else \
                    0.9 * self._horizon + 0.1 * y_vp
        y_vp = self._horizon if self._horizon is not None else config.LANE_HORIZON_FRAC * h
        if left and right:
            x_vp = (left.x_at(y_vp) + right.x_at(y_vp)) / 2
            cx_bot = (left.x_at(y_bot) + right.x_at(y_bot)) / 2
        else:
            # One line: it still runs through the vanishing point, and the
            # lane center is half a lane width from it at the bottom.
            line = left or right
            x_vp = line.x_at(y_vp)
            cx_bot = line.x_at(y_bot) + (lane_px / 2 if left else -lane_px / 2)

        # Lane center left of the image center -> car is right of center.
        offset = (w / 2 - cx_bot) * config.LANE_WIDTH_CM / lane_px - config.CAMERA_LATERAL_OFFSET_CM
        # Vanishing point left of the image center -> car points right.
        heading = math.atan2(w / 2 - x_vp, self._focal_px(w))
        if config.OFFSET_HEADING_CORRECTION:
            # The bottom row is the floor z_bot cm ahead. A car pointing left (heading < 0)
            # sees the lane centre there closer to straight ahead than it is at the camera:
            # offset_at_camera = offset_at_bottom_row - z_bot * tan(heading).
            # y_vp / lane_px carry the fallbacks: after the detector forgets its horizon (spin,
            # pick-up) self._horizon is None and this raised on every frame (2026-12-06).
            near = self._to_floor(w / 2, y_bot, w, h,
                                  birdseye.camera_pose(w, h, y_vp, lane_px))
            if near is not None:
                offset -= near[1] * math.tan(heading)
        # 2026-12-10: the camera reads ~4.6 deg further left than the car points (CAMERA_HEADING_TRIM_RAD).
        # Added after the offset step above, which works along the camera's own view and needs its raw angle.
        heading += getattr(config, "CAMERA_HEADING_TRIM_RAD", 0.0)
        cx_look = cx_bot + (x_vp - cx_bot) * (y_bot - roi_top) / max(y_bot - y_vp, 1)

        if left is not None:
            self._prev_left = left
        if right is not None:
            self._prev_right = right
        if confirmed or located is not None:
            # The floor fit decides the lane (its hysteresis stops flip-flop
            # on a line). Updating only on two-line confirmation left the
            # one-line fallback answering with the OLD lane after a change,
            # so the offset alternated between two lanes' values.
            self._lane = lane_kind
        if pos is not None:
            self._pos = pos
        if getattr(config, "LANE_TRACE", 1):
            for line in (left, right):
                if line is not None and not line.curve_points and line.samples is not None:
                    line.curve_points = self._follow_tape(line, *line.samples)
        ahead_cm = self._ahead_cm(left, right, w, h)
        info = LaneInfo(offset=offset, heading=heading,
                        left_lane_exists=left is not None,
                        right_lane_exists=right is not None,
                        neighbor_left=neighbor_left,
                        neighbor_right=neighbor_right,
                        lane_index=lane_kind,
                        lane_confirmed=confirmed,
                        lane_pos=pos,
                        bend_curvature=self._bend_curvature(left, right, w, h),
                        bend_direction=self._bend_direction,
                        bend_offset_cm=getattr(self, '_bend_offset', 0.0),
                        ahead_cm=ahead_cm,
                        lane_map=lane_map,
                        corner=self._corner(red_mask, yellow_mask, roi_top, w, h,
                                            ahead_cm, offset, heading,
                                            *(turn_and_reach := self._turn_direction(left, right, w, h))),
                        tape_observations=tuple((color, u * config.LANE_WIDTH_CM, phi)
                                                for line, color, u, phi in floor or ()
                                                if len(line.points) >= 3))
        # 2026-12-12: the lane ENDS. Inside LANE_END_STANDDOWN_CM of the inside tape's end what is left
        # in view are stubs, and a lane fitted to them flips +-15 deg frame to frame. Report no lane;
        # the corner turn drives from memory there. (The sighting above was still made from this frame.)
        standdown = float(getattr(config, "LANE_END_STANDDOWN_CM", 0.0) or 0.0)
        reach = turn_and_reach[1]
        self.debug["corner_dir"] = turn_and_reach[0]
        # 2026-12-12: the trained corner network reads the whole frame on its own (corner_net.py). Mode 1 fills in
        # a sighting when the geometry has none, mode 2 replaces the geometry's. Its reading is always on the overlay.
        self.corner_net_reading = None
        net_mode = int(getattr(config, "CORNER_NET", 0) or 0)
        if net_mode:
            cnet = self._ensure_corner_net()
            if cnet is not None:
                try:
                    reading = cnet.read(frame)
                except Exception as exc:
                    reading = None
                    self._corner_note(f"corner net failed: {exc}")
                self.corner_net_reading = reading
                if (reading is not None and reading.direction != 0
                        and reading.p >= float(getattr(config, "CORNER_NET_MIN_P", 0.8))
                        and 0.0 <= reading.distance_cm <= float(getattr(config, "CORNER_NET_MAX_CM", 85.0))
                        and (net_mode >= 2 or info.corner is None)):
                    info.corner = corner.CornerSight(reading.distance_cm, reading.direction, offset, heading, math.pi / 2)
                    self.debug["corner_dir"] = reading.direction
                elif net_mode >= 2:
                    info.corner = None
        self.debug["corner_net"] = self.corner_net_reading
        self.debug["corner_sight"] = info.corner
        min_span = int(getattr(config, "LANE_MIN_SPAN_ROWS", 0) or 0)
        spans = [ln.y_bottom - ln.y_top for ln in (left, right) if ln is not None]
        stubs = min_span > 0 and spans and max(spans) < min_span
        if (standdown > 0 and reach is not None and reach < standdown) or stubs:
            self.lane_end_cm = reach
            self.debug.update({"center_bot": cx_bot, "center_look": cx_look,
                               "y_look": roi_top, "x_vp": x_vp, "info": None, "lane_end_cm": reach})
            return None
        self.lane_end_cm = reach
        self.debug.update({"center_bot": cx_bot, "center_look": cx_look,
                           "y_look": roi_top, "x_vp": x_vp, "info": info, "lane_end_cm": reach})
        return info

    # ---- Floor-based lane localization --------------------------------

    def _turn_direction(self, left, right, w, h):
        """(direction, inside reach): which way the tape ahead turns, +1 right, -1 left, 0 unknown,
        and how far the INSIDE tape of that turn reaches on the floor (cm; None if unknown). Two cues
        for the direction: samples beyond the straight fit bend to one side (the kink), and at a 90 deg
        corner the inside tape ends nearer than the outside one (2026-12-06: the tape-end fallback took
        every corner as a right turn and the car turned right at a left corner).

        The inside reach matters because the corner code places the turn point half a lane past the
        inside corner. At a two-lane corner the outside tape bends a full lane width later, so a
        sighting made from it put the turn a lane late (lane 0 -> the car pivoted into lane 1)."""
        votes = 0
        for line in (left, right):
            if line is None or line.fitted >= len(line.points):
                continue
            far = line.points[line.fitted:]
            if len(far) < 2:
                continue                           # one stray sample is noise, not a kink
            dev = sum(x - line.x_at(y) for y, x in far) / len(far)
            if abs(dev) >= 3.0:
                votes += 1 if dev > 0 else -1
        cpose_cfg = getattr(config, "CORNER_POSE", None)
        if cpose_cfg:
            # 2026-12-12: the tape-measured pose (CORNER_POSE), not the learned one (its scale moved
            # 327-437 px between runs). The fit stops CORNER_VERTEX_ROWS short of the vertex.
            focal, horizon_row, cam_h = cpose_cfg
            pose = (focal * w / 320.0, math.atan2(h / 2.0 - horizon_row * h / 240.0, focal * w / 320.0), cam_h)
            vertex_rows = float(getattr(config, "CORNER_VERTEX_ROWS", 0.0))
        else:
            horizon = self._horizon if self._horizon is not None else config.LANE_HORIZON_FRAC * h
            lane_px = self._lane_px or config.LANE_DEFAULT_WIDTH_FRAC * w
            pose = birdseye.camera_pose(w, h, horizon, lane_px)
            vertex_rows = 0.0
        reach = [None, None]
        leg_side = [0, 0]
        violet = self.debug.get("violet_mask") if self.debug else None
        contact = [None, None]
        if pose is not None and violet is not None and getattr(config, "CORNER_MARK", 0):
            roi_top = self.debug.get("roi_top", 0)
            for i, line in enumerate((left, right)):
                contact[i] = self.mark_contact(line, violet, roi_top, h)
            ends = [c is not None and c[0] == "ends" for c in contact]
            crosses = [c is not None and c[0] == "crosses" for c in contact]
            mark_dir = 0
            if ends[0] and not ends[1]:
                mark_dir = -1                      # left tape stops at the purple: left corner
            elif ends[1] and not ends[0]:
                mark_dir = 1
            if mark_dir:
                i = 0 if mark_dir < 0 else 1
                row = contact[i][1]
                p = self._to_floor((left if i == 0 else right).x_at(row), row, w, h, pose)
                if p is not None and 0 < p[1] < 300:
                    self._mark_hit = (mark_dir, p[1])
                    reach[i] = p[1]
                    leg_side[i] = mark_dir         # counts like a seen leg in the direction vote below
        if pose is not None:
            for i, line in enumerate((left, right)):
                if line is None or reach[i] is not None:
                    continue
                # A tape that leaves the picture through the side has not ended: its samples just
                # stop where the frame does (2026-12-07: the neon edge line of the outer lane runs out
                # of the left of the frame ~35 cm ahead on a straight, which read as "left tape ends
                # first" = a left corner, and the car spun at GO). Its reach is unknown.
                far_y, far_x = line.points[-1]
                if far_x < config.LANE_EDGE_MARGIN_PX or far_x > w - 1 - config.LANE_EDGE_MARGIN_PX:
                    continue
                mask = self.mask_for(self.debug, "left" if i == 0 else "right") if self.debug else None
                roi_top = self.debug.get("roi_top", 0) if self.debug else 0
                kink = self.kink_row(line, mask, roi_top, h) if self.debug else None
                if kink is not None:
                    side = self.kink_side(line, mask, roi_top, h, kink)
                    if side == 0:
                        continue                          # vanished (wheel, edge, gap): not a corner, reach unknown
                    leg_side[i] = side
                    y_end = kink                          # where the tape turns off the straight line
                else:
                    y_end = min(y for y, _x in line.points) - vertex_rows
                    if y_end > roi_top + 2:
                        continue                          # ends mid-picture without turning: unknown
                p = self._to_floor(line.x_at(y_end), y_end, w, h, pose)
                reach[i] = p[1] if p is not None and 0 < p[1] < 300 else None
        # 2026-12-12: medians over the last few frames. The outside tape's fit ends at a different row
        # from frame to frame where the far tape crosses it (175-192), which flipped "which tape ends
        # first"; and when the outside tape leaves the view the direction already established holds.
        import collections, time
        keep = int(getattr(config, "CORNER_END_MEDIAN_FRAMES", 5) or 1)
        hist = getattr(self, "_reach_hist", None)
        if hist is None or hist.maxlen != keep:
            hist = self._reach_hist = collections.deque(maxlen=keep)
        now = time.monotonic()
        if hist and now - hist[-1][0] > 1.0:
            hist.clear()                       # a pause (stopped, no frames): start afresh
        hist.append((now, reach[0], reach[1], leg_side[0] + leg_side[1]))
        def med(i):
            v = sorted(r[i] for r in hist if r[i] is not None)
            return v[len(v) // 2] if len(v) >= max(1, (keep + 1) // 2) else None
        m_left, m_right = med(1), med(2)
        legs = sum(r[3] for r in hist)        # which way the tapes were seen turning, over the window
        direction = 0
        if legs:
            direction = -1 if legs < 0 else 1  # 2026-12-12: the legs decide; one tape is enough
        elif votes:
            direction = 1 if votes > 0 else -1
        elif m_left is not None and m_right is not None:
            gap = m_right - m_left            # right tape reaches farther: left tape ends first = left turn
            if abs(gap) >= config.CORNER_INSIDE_SHORTER_CM:
                direction = -1 if gap > 0 else 1
        if direction != 0 and (legs or (m_left is not None and m_right is not None)):
            self._corner_dir_memory = (now, direction)
        elif direction == 0:
            memory = getattr(self, "_corner_dir_memory", None)
            if memory is not None and now - memory[0] <= float(getattr(config, "CORNER_DIR_MEMORY_S", 1.5)):
                direction = memory[1]          # the outside tape has left the view: keep the direction seen
        inner = None
        if direction < 0:
            inner = m_left
            if inner is None and m_right is not None:
                inner = m_right - config.LANE_WIDTH_CM   # only the outside tape turns in view: its kink is a lane farther
        elif direction > 0:
            inner = m_right
            if inner is None and m_left is not None:
                inner = m_left - config.LANE_WIDTH_CM
        if direction == 0 or inner is None:
            # One tape alone and no recent direction says nothing reliable (2026-12-07: "outer reach
            # minus a lane width" from a lone line made a 12 cm corner on a straight and the car spun).
            return direction, None
        return direction, inner

    def _corner(self, red_mask, yellow_mask, roi_top, w, h, ahead_cm=None, offset=None, heading=None,
                turn_dir=0, inner_reach=None):
        # Only with a learned camera pose: guessed geometry gives guessed corners.
        if not config.CORNER_TURN:
            return None
        tail_mode = getattr(config, "CORNER_SIGHT_TAIL", 0) and getattr(config, "CORNER_POSE", None)
        find_mode = getattr(config, "CORNER_SIGHT_FIND", 0)
        if find_mode and not tail_mode:
            # the old finder needs the learned camera pose (guessed geometry gives guessed corners)
            if self._horizon is None or self._lane_px is None:
                self._corner_note(f"no pose: horizon {self._horizon} lane_px {self._lane_px}")
                return None
            pose = birdseye.camera_pose(w, h, self._horizon, self._lane_px)
            if pose is None:
                self._corner_note("camera_pose None")
                return None
        if tail_mode:
            # 2026-12-12: the traced tail of the followed tape turning sideways (corner_sight.py), with the
            # tape-measured camera pose. Checked on 14 frames of the mat's left corner: 69/58/48 cm read
            # 60/65/44, nothing in the blind and mid-turn frames.
            import corner_sight
            # Fixed, tape-measured pose. (The two lane lines' vanishing row was tried as a per-frame horizon
            # on 2026-12-12 and read 13 in short: it is not where the floor's horizon is.)
            focal, horizon_row, cam_h = config.CORNER_POSE
            cpose = (focal * w / 320.0, math.atan2(h / 2.0 - horizon_row * h / 240.0, focal * w / 320.0), cam_h)
            found = corner_sight.sight_any(self.debug, w, h, cpose)
            sight = None if found is None else corner.CornerSight(found[0], found[1], offset, heading, math.pi / 2)
            raw = None if found is None else round(found[0] / 2.54, 1)
        elif find_mode:
            sight = corner.find(self._cv2, self._np, (red_mask, yellow_mask), roi_top, w, h, pose)
        else:
            sight = None            # 2026-12-12: the inside tape's end below is the sighting
        if sight is not None and (sight.distance_cm < config.CORNER_TAPE_END_MIN_CM
                                  or (heading is not None and sight.heading is not None
                                      and abs(sight.heading - heading) > config.CORNER_SIGHT_HEADING_TOL)):
            # Closer than the camera's view starts, or its own heading estimate disagrees with the
            # lane's: a tape scrap or a box edge, not the course (2026-12-07: "corner right 12 cm
            # ahead, heading +0.54" on a straight while the lane read -0.10; the car spun in place).
            sight = None
        end_cm = inner_reach                 # the inside tape's end: needs both tapes in view
        if end_cm is None and config.CORNER_TAPE_END_DIRECTION != 0:
            end_cm = ahead_cm                # the old one-direction course: any tape end will do
        if end_cm is not None and (end_cm < config.CORNER_TAPE_END_MIN_CM
                                   or heading is None or abs(heading) > config.CORNER_EXIT_HEADING):
            end_cm = None                    # too close to be a sighting, or the car is not along the lane
        if (sight is not None and inner_reach is not None and sight.direction == turn_dir
                and sight.distance_cm > inner_reach + 0.5 * config.CORNER_MATCH_CM):
            # The kink finder often measures the outside tape's bend, a lane width beyond the inside
            # corner the turn point is built on; the two sources then disagree frame to frame and the
            # sightings never agree long enough to arm. The inside tape's end is the reference.
            sight = corner.CornerSight(inner_reach, sight.direction, sight.offset, sight.heading)
        if sight is None and config.CORNER_TAPE_END_CM > 0 and end_cm is not None \
                and end_cm < config.CORNER_TAPE_END_CM and offset is not None and heading is not None:
            # The tape ends ahead without a recognisable kink: take it as the course's corner, in the
            # direction the tape itself suggests; CORNER_TAPE_END_DIRECTION only when that is unknown
            # (0 there = no sighting without a direction).
            direction = turn_dir or (0 if config.CORNER_TAPE_END_DIRECTION == 0
                                     else 1 if config.CORNER_TAPE_END_DIRECTION > 0 else -1)
            if direction:
                sight = corner.CornerSight(end_cm, direction, offset, heading)
        self._corner_note(f"raw {locals().get('raw')} in -> {'none' if sight is None else f'{sight.distance_cm / 2.54:.1f} in dir {sight.direction}'}"
                          f" (inner_reach {None if inner_reach is None else round(inner_reach / 2.54, 1)} turn_dir {turn_dir}"
                          f" heading {None if heading is None else round(heading, 2)})")
        return sight

    def _corner_note(self, text):
        """Corner sighting trace in the app log, at most twice a second (2026-12-12 debugging)."""
        import time
        now = time.monotonic()
        if now - getattr(self, "_corner_note_t", 0.0) >= 0.5:
            self._corner_note_t = now
            print(f"corner sighting: {text}", flush=True)

    def _ahead_cm(self, left, right, w, h):
        """Farthest floor distance (cm ahead of the camera) of either fitted line's samples."""
        horizon = self._horizon if self._horizon is not None else config.LANE_HORIZON_FRAC * h
        lane_px = self._lane_px or config.LANE_DEFAULT_WIDTH_FRAC * w
        pose = birdseye.camera_pose(w, h, horizon, lane_px)
        if pose is None:
            return None
        farthest = None
        for line in (left, right):
            for y, x in (line.points if line is not None else ()):
                p = self._to_floor(x, y, w, h, pose)
                if p is not None and 0 < p[1] < 300 and (farthest is None or p[1] > farthest):
                    farthest = p[1]
        return farthest

    def _bend_curvature(self, left, right, w, h):
        """Estimate curvature from tape samples before the straight-line fit."""
        horizon = self._horizon if self._horizon is not None else config.LANE_HORIZON_FRAC * h
        lane_px = self._lane_px or config.LANE_DEFAULT_WIDTH_FRAC * w
        pose = birdseye.camera_pose(w, h, horizon, lane_px)
        if pose is None:
            return 0.0
        peak = 0.0
        self._bend_direction = 0
        deviations = []
        look = float(getattr(config, 'PURE_PURSUIT_LOOKAHEAD_CM', 40.0))
        for line in (left, right):
            if line is None or len(line.points) < 4:
                continue
            points = [p for y, x in (line.curve_points or line.points)
                      if (p := self._to_floor(x, y, w, h, pose)) is not None
                      and 0 < p[1] <= config.BEND_LOOKAHEAD_CM]
            if len(points) < 4 or points[-1][1] - points[0][1] < 15.0:
                continue
            xs, zs = self._np.asarray(points).T
            z_first = zs[0]
            zs = zs - zs[0]
            a, b, c = self._np.polyfit(zs, xs, 2)
            # The curve against the chord the straight fit sees, at the pursuit lookahead (never
            # extrapolated past a quarter beyond the last sample).
            m, k = self._np.polyfit(zs, xs, 1)
            z_eval = min(max(look - z_first, 0.0), 1.25 * zs[-1])
            deviations.append((a * z_eval * z_eval + b * z_eval + c) - (m * z_eval + k))
            near_slope, far_slope = b, 2 * a * zs[-1] + b
            min_slope = 0.0 if near_slope * far_slope <= 0 else min(abs(near_slope), abs(far_slope))
            k = abs(2 * a) / (1 + min_slope**2)**1.5
            if k > peak:
                peak = k
                self._bend_direction = 1 if a > 0 else -1      # x grows to the right: a > 0 bends right
        self._bend_offset = float(sum(deviations) / len(deviations)) if deviations else 0.0
        return peak

    def _floor_lines(self, reds, yellows, w, h, roi_top):
        """Each fitted line as (line, color, u, phi) on the floor.

        u is the line's sideways distance from the car in lane widths
        (+ = right), measured perpendicular to the line, so it does not
        change with the car's heading. phi is the line's direction relative
        to the car (+ = it runs off to the right). None if the camera pose
        is unusable (horizon too low) or no line maps to the floor.
        """
        horizon = self._horizon if self._horizon is not None else config.LANE_HORIZON_FRAC * h
        lane_px = self._lane_px or config.LANE_DEFAULT_WIDTH_FRAC * w
        pose = birdseye.camera_pose(w, h, horizon, lane_px)
        if pose is None:
            return None
        y_bot = h - 1
        # Second sample well below the horizon, where the mapping is stable.
        y_far = max(roi_top + 0.2 * (y_bot - roi_top), horizon + 0.12 * (y_bot - horizon))
        out = []
        min_span = getattr(config, "LANE_MIN_SPAN_ROWS", 0)
        for lines, color in ((reds, "red"), (yellows, "yellow")):
            # 2026-12-14: a stub (a tape's fat near end against the image edge, fitted on its own over a
            # dozen rows) is not a tape of its own while a long line of the colour is in view; put on the
            # floor it took a slot and the lane flipped between it and the real pair (see _choose_pair).
            if any(l.y_bottom - l.y_top >= min_span for l in lines):
                lines = [l for l in lines if l.y_bottom - l.y_top >= min_span]
            for line in lines:
                near = self._to_floor(line.x_at(y_bot), y_bot, w, h, pose)
                far = self._to_floor(line.x_at(y_far), y_far, w, h, pose)
                if near is None or far is None:
                    continue
                dx, dz = far[0] - near[0], far[1] - near[1]
                norm = math.hypot(dx, dz)
                if norm < 1e-6:
                    continue
                dx, dz = dx / norm, dz / norm
                if dz < 0:
                    dx, dz = -dx, -dz
                # Signed perpendicular distance from the reference point
                # (the camera, or LANE_REF_BEHIND_CAMERA_CM behind it).
                d = near[0] * dz - near[1] * dx
                d -= config.LANE_REF_BEHIND_CAMERA_CM * dx
                d += config.CAMERA_LATERAL_OFFSET_CM     # from the lens to the car's centreline
                # Line direction relative to the car: the camera's ~4.6 deg turn taken out (opposite sign to heading).
                phi = math.atan2(dx, dz) - getattr(config, "CAMERA_HEADING_TRIM_RAD", 0.0)
                out.append((line, color, d / config.LANE_WIDTH_CM, phi))
        return out or None

    @staticmethod
    def _course_view(floor, located):
        """2026-12-10: what the camera overlay needs to draw every course tape: (position in lane widths
        from the left edge tape, {tape index: fitted image line}) or None. From this frame alone, so it
        works standing still."""
        if not floor or located is None or located[3] is None or not located[5]:
            return None
        return located[3], dict(located[5])

    def _draw_course(self, out, w, h, course, disp, lane):
        """Every tape of config.COURSE_TAPES on the picture: thin solid where this frame placed it, dashed
        where it only follows from the others. Drawn in the image itself: on a flat floor, parallel tapes
        an equal distance apart cross any image row at equal spacing and meet at one vanishing point, so
        the placed tapes give the rest without the (approximate) floor geometry. Lane numbers L0.. ahead,
        the car's own lane in white."""
        cv2, np = self._cv2, self._np
        _pos, placed = course
        y_bot = h - 1
        horizon = self._horizon if self._horizon is not None else config.LANE_HORIZON_FRAC * h
        ks = sorted(placed)
        bottoms = np.array([placed[k].x_at(y_bot) for k in ks], float)
        vp = None
        if len(ks) >= 2:
            spacing = np.polyfit(np.array(ks, float), bottoms, 1)        # x at the bottom row = a*k + b
            # vanishing point: least-squares meeting point of the placed lines (x = m*y + c each)
            m = np.array([placed[k].slope for k in ks]); c = np.array([placed[k].x_at(0) for k in ks])
            if np.ptp(m) > 0.05:
                A = np.column_stack([np.ones(len(ks)), -m])                # x - m*y = c
                (vx, vy), *_ = np.linalg.lstsq(A, c, rcond=None)
                if 0.15 * h < vy < config.LANE_ROI_TOP * h + 10:
                    vp = (float(vx), float(vy))
        else:
            spacing = None
        if spacing is None:
            if self._lane_px is None:
                return
            spacing = (float(self._lane_px), float(bottoms[0] - self._lane_px * ks[0]))
        if vp is None:
            k0 = ks[0]
            vp = (placed[k0].x_at(horizon), float(horizon))
        top = vp[1] + 0.12 * (y_bot - vp[1])                               # stop short of the vanishing point

        def x_at(k, y):
            xb = spacing[0] * k + spacing[1]
            f = (y_bot - y) / max(y_bot - vp[1], 1.0)
            return xb + (vp[0] - xb) * f

        for k, name in enumerate(course_tapes()):
            colour = disp[name][2]
            p1 = (int(round(x_at(k, y_bot))), y_bot)
            p2 = (int(round(x_at(k, top))), int(round(top)))
            if k in placed:
                cv2.line(out, p1, p2, colour, 1, cv2.LINE_AA)
            else:
                steps = 12
                for i in range(0, steps, 2):                               # dashed: placed from the others
                    ya = y_bot - (y_bot - top) * i / steps
                    yb = y_bot - (y_bot - top) * (i + 1) / steps
                    cv2.line(out, (int(round(x_at(k, ya))), int(round(ya))),
                             (int(round(x_at(k, yb))), int(round(yb))), colour, 2, cv2.LINE_AA)
        y_lab = vp[1] + 0.30 * (y_bot - vp[1])
        for index in range(config.LANE_COUNT):
            x = 0.5 * (x_at(index, y_lab) + x_at(index + 1, y_lab))
            if not 8 <= x < w - 16:
                continue
            mine = index == lane
            cv2.putText(out, f"L{index}", (int(x) - 8, int(y_lab)), cv2.FONT_HERSHEY_SIMPLEX, 0.4,
                        (255, 255, 255) if mine else (190, 190, 190), 2 if mine else 1, cv2.LINE_AA)

    @staticmethod
    def _to_image(x, z, w, h, pose):
        """Floor point (cm right, cm ahead of the camera) -> image pixel, or None behind the camera."""
        focal, tilt, cam_h = pose
        sn, cs = math.sin(tilt), math.cos(tilt)
        denom = z * cs + cam_h * sn
        if denom <= 1e-6:
            return None
        b = (cam_h * cs - z * sn) / denom
        k = cam_h / (b * cs + sn)
        if k <= 1e-6:
            return None
        return w / 2 + (x / k) * focal, h / 2 + b * focal

    @staticmethod
    def _to_floor(u, v, w, h, pose):
        """Image pixel -> floor point (cm right, cm ahead of the camera)."""
        focal, tilt, cam_h = pose
        a = (u - w / 2) / focal
        b = (v - h / 2) / focal
        s, c = math.sin(tilt), math.cos(tilt)
        down = b * c + s          # ray's downward component per unit forward
        if down <= 1e-3:
            return None           # at or above the horizon
        k = cam_h / down
        return a * k, (c - b * s) * k

    @property
    def _SLOTS(self):
        return tape_slots()            # tape index from the left edge, per channel (config.COURSE_TAPES)

    @staticmethod
    def _map_lanes(floor, slots, position):
        if len(slots) < 2:
            return {}
        geometry = {id(line): (u, phi) for line, _color, u, phi in floor}
        tape = {slot: geometry[id(line)] for slot, line in slots.items()}
        heading = sum(phi for _u, phi in tape.values()) / len(tape)
        lanes = {}
        for index in range(config.LANE_COUNT):
            left, right = tape.get(index), tape.get(index + 1)
            if (left is not None and right is not None
                    and abs(right[0] - left[0] - 1.0) <= config.LANE_LOCATE_TOL
                    and abs(right[1] - left[1]) <= config.LANE_MAX_HEADING):
                lanes[index] = LaneGeometry((left[0] + right[0]) * config.LANE_WIDTH_CM / 2,
                                            (left[1] + right[1]) / 2, True)
            else:
                lanes[index] = LaneGeometry((index + 0.5 - position) * config.LANE_WIDTH_CM,
                                            heading, False)
        return lanes

    def _locate(self, floor):
        """Fit the floor lines to RED|YEL|YEL|RED.

        Tape k sits at k lane widths from the left red. A line of color c at
        sideways distance u puts the car at p = k - u for each slot k of that
        color. The p with the most agreeing lines wins; ties go to the p
        closest to last frame's. Returns (left, right, lane, p, confirmed,
        slots) or None.
        """
        tol = config.LANE_LOCATE_TOL
        count = config.LANE_COUNT
        candidates = []
        for line, color, u, _phi in floor:
            for k in self._SLOTS[color]:
                p = k - u
                if -0.5 <= p <= count + 0.5:
                    candidates.append(p)
        if not candidates:
            return None

        best = None
        for p0 in candidates:
            slots = {}
            colour_of = {}
            for line, color, u, phi in floor:
                k = min(self._SLOTS[color], key=lambda kk: abs(kk - u - p0))
                err = abs(k - u - p0)
                if err <= tol and (k not in slots or slots[k][1] > err):
                    slots[k] = (line, err, u)
                    colour_of[k] = color
            if not slots:
                continue
            p = sum(k - u for k, (_l, _e, u) in slots.items()) / len(slots)
            # Most lines agreeing wins; then a position on the course beats
            # one beside it (a lone red could be either edge); then the
            # position nearest last frame's; then the tightest fit.
            # 2026-12-07: first of all, a reading the drive loop's pose can believe. With one
            # colour in view (two pink lines, the only yellow one out of sight) a lone line fits
            # either edge of its lane, and "nearest to last frame" kept the lane the car had just
            # left after a merge; the follower then dragged it back. A reading that both colours
            # support is believed whatever the pose says.
            on_course = -0.15 <= p <= count + 0.15
            two_colours = len({colour_of[k] for k in slots}) >= 2
            prior = getattr(self, 'expected_pos', None)
            believable = two_colours or prior is None or abs(p - prior) <= config.LANE_PRIOR_TOL
            anchor = prior if prior is not None else self._pos
            score = (believable, len(slots), on_course, -abs(p - anchor),
                     -sum(e for _l, e, _u in slots.values()))
            if best is None or score > best[0]:
                best = (score, p, slots)
        if best is None:
            return None
        _score, p, slots = best
        lane = int(min(count - 1, max(0, math.floor(p))))
        # Hysteresis: stay in the last lane until the car is clearly past
        # its line, so the answer does not flip-flop while crossing.
        hyst = config.LANE_SWITCH_HYST
        prev = self._lane
        if lane != prev and (prev - hyst) <= p <= (prev + 1 + hyst):
            lane = prev
        placed = {k: v[0] for k, v in slots.items()}
        left = placed.get(lane)
        right = placed.get(lane + 1)
        if left is None and right is None:
            return None       # placed only a far line: no boundary to follow
        confirmed = len(placed) >= 2
        return left, right, lane, p, confirmed, placed

    @staticmethod
    def _focal_px(width):
        return (width / 2) / math.tan(math.radians(config.CAMERA_HFOV_DEG) / 2)

    def _mask(self, hsv, ranges):
        cv2, np = self._cv2, self._np
        mask = None
        for lo, hi in ranges:
            part = cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
            mask = part if mask is None else cv2.bitwise_or(mask, part)
        kernel = np.ones((3, 3), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        return mask

    def _relative_masks(self, roi):
        """(red, yellow) masks from how far each pixel's colour differs from the
        floor around it, in Lab (a: green-red, b: blue-yellow).

        The camera has no colour calibration, so the floor's tint changes
        across the frame and the tape's saturation drops in dim light, but
        thin tape still differs from the floor next to it. The local floor
        colour is a heavy blur of the region (tape is too thin to move it).
        Yellow = b up, a not. Red = a up, at least as much as b.
        """
        cv2, np = self._cv2, self._np
        lab = cv2.cvtColor(roi, cv2.COLOR_BGR2LAB).astype(np.float32)
        h, w = lab.shape[:2]
        k = max(1, int(config.LANE_REL_SCALE))
        small = cv2.resize(lab, (max(w // k, 1), max(h // k, 1)), interpolation=cv2.INTER_AREA)
        bg = cv2.GaussianBlur(small, (0, 0), config.LANE_REL_SIGMA)
        bg = cv2.resize(bg, (w, h), interpolation=cv2.INTER_LINEAR)
        da = lab[:, :, 1] - bg[:, :, 1]
        db = lab[:, :, 2] - bg[:, :, 2]
        if getattr(config, "LANE_REL_SECOND", "yellow") == "green":
            # Green: a well below the local floor, and more so than b moves either way.
            yellow = (-da > config.LANE_REL_GREEN) & (-da > 0.8 * np.abs(db))
        else:
            yellow = (db > config.LANE_REL_YELLOW) & (db > 1.5 * np.maximum(da, 0.0))
        red = (da > config.LANE_REL_RED) & (da > 0.8 * db)
        kernel = np.ones((3, 3), np.uint8)
        out = []
        for m in (red, yellow):
            out.append(cv2.morphologyEx(m.astype(np.uint8) * 255, cv2.MORPH_OPEN, kernel))
        return out[0], out[1]

    def _box_regions(self, frame, roi_top):
        """Rectangles (x0, y0, x1, y1, frame pixels, end-exclusive) over each obstacle box, from its
        top to a few pixels under where it meets the floor.

        2026-12-10: the boxes are the same red as the red tape (hue ~5 vs ~2), so the network marked
        a box's bottom edge as a red (once yellow) line and the colour ranges marked the whole box.
        Boxes are found the way obstacle_detector finds them: the bright orange body
        (OBSTACLE_HSV_RANGES) shaped like an object, then followed down through its darker red foot
        (OBSTACLE_BASE_HSV_RANGES) to the floor."""
        cv2, np = self._cv2, self._np
        h, w = frame.shape[:2]
        top = int(h * config.OBSTACLE_ROI_TOP)
        hsv = cv2.cvtColor(cv2.GaussianBlur(frame[top:], (5, 5), 0), cv2.COLOR_BGR2HSV)
        body = None
        for lo, hi in config.OBSTACLE_HSV_RANGES:
            part = cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
            body = part if body is None else cv2.bitwise_or(body, part)
        if self._box_kernel is None:
            self._box_kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        body = cv2.morphologyEx(body, cv2.MORPH_OPEN, self._box_kernel)
        body = cv2.morphologyEx(body, cv2.MORPH_CLOSE, self._box_kernel, iterations=2)
        foot = None
        for lo, hi in config.OBSTACLE_BASE_HSV_RANGES:
            part = cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
            foot = part if foot is None else cv2.bitwise_or(foot, part)
        side = int(getattr(config, "LANE_BOX_SIDE_PX", 2))
        below = int(getattr(config, "LANE_BOX_BELOW_PX", 6))
        min_area = config.OBSTACLE_MIN_AREA_FRAC * w * h
        regions = []
        contours, _ = cv2.findContours(body, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for c in contours:
            area = float(cv2.contourArea(c))
            x, y, bw, bh = (int(v) for v in cv2.boundingRect(c))
            if (area < min_area or bw > config.OBSTACLE_MAX_ASPECT * bh
                    or bw < getattr(config, "OBSTACLE_MIN_WIDTH_PX", 0)
                    or area < config.OBSTACLE_MIN_FILL * bw * bh
                    or (x > 0 and x + bw < w and bh > config.OBSTACLE_MAX_TALLNESS * bw)):
                continue                      # tape, a streak, noise or a door frame: not a box
            if y + top >= roi_top:
                # Lying on the floor: a box is taller than the lens (4.6 cm), so its top shows above the
                # horizon, above the lane region. Bright red tape close to the car passed the tests above.
                continue
            # Down through the foot while the middle of the row is still box-red. At most another
            # box height: red tape running under the box must not drag the region down the image.
            bottom = y + bh
            x0, x1 = x + bw // 5, x + bw - bw // 5
            rows = foot[bottom:bottom + bh, x0:x1]
            if rows.size:
                broken = np.nonzero((rows > 0).mean(axis=1) < 0.5)[0]
                bottom += int(broken[0]) if broken.size else rows.shape[0]
            regions.append((max(0, x - side), y + top, min(w, x + bw + side), min(h, bottom + top + below)))
        return regions

    def _drop_solid(self, mask):
        """Erase solid tape-coloured objects (an orange box) so they are not fitted as lines."""
        cv2 = self._cv2
        count, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
        drop = None
        for i in range(1, count):
            x, y, bw, bh, area = stats[i]
            if (bw >= config.LANE_SOLID_MIN_W_PX and bh >= config.LANE_SOLID_MIN_H_PX
                    and area >= config.LANE_SOLID_MIN_FILL * bw * bh):
                drop = (labels == i) if drop is None else (drop | (labels == i))
        if drop is None:
            return mask
        out = mask.copy()
        out[drop] = 0
        return out

    def _tape_samples(self, mask, roi_top):
        """Samples along the tape's centreline, whichever way the tape runs.

        2026-12-10: the middle of every tape-narrow run of mask pixels, along rows AND along columns.
        The middle of any straight chord across a band lies on its centreline, so both sets sit on
        the centreline; together they give at least one sample per pixel along the tape at any angle
        (rows alone thin out on slanted tape, columns alone on steep tape), which the line search's
        unbroken-tape check needs. Tape running across the image is one wide run per row but narrow
        per column, so bends and sideways tape are still sampled. A blob wider and taller than tape
        (a box, a reflection) gives no narrow runs either way and drops out.

        Replaces the 2026-12-09 thinning (cv2.ximgproc.thinning plus a distance transform), which
        found the same centreline but cost ~19 ms a frame on the Pi for the two masks; this is ~1 ms."""
        np = self._np
        m = mask > 0
        if not m.any():
            return np.zeros(0), np.zeros(0)
        h, w = m.shape
        widest = config.LANE_TAPE_MAX_WIDTH_PX

        def middles(a, clip_edges):
            """(row, middle column) of each run of True in each row of a, 2..widest long."""
            step = np.diff(np.pad(a, ((0, 0), (1, 1))).astype(np.int8), axis=1)
            rows, starts = np.nonzero(step == 1)
            ends = np.nonzero(step == -1)[1]
            width = ends - starts
            thin = (width >= 2) & (width <= widest)
            if clip_edges:
                # 2026-12-14: a run cut off by the side of the picture has its middle well inside the
                # true tape centre. In the outer lane the near red band ran off the right edge and its
                # middles pulled the fitted line flat; extrapolated to the car's row it read the car
                # 3-4 cm nearer the middle than it was. Such runs are not centreline samples.
                thin &= (starts > 0) & (ends < a.shape[1])
            return rows[thin], (starts[thin] + ends[thin] - 1) / 2.0

        ry, rx = middles(m, True)
        cx, cy = middles(m.T, False)   # along columns: (column, middle row); the bottom edge is the near limit, not a cut

        ys = np.concatenate([ry.astype(float), cy])
        xs = np.concatenate([rx, cx.astype(float)])
        # A row run and a column run often find the same pixel: keep one sample per pixel.
        key = np.round(ys).astype(np.int64) * (w + 1) + np.round(xs).astype(np.int64)
        _key, first = np.unique(key, return_index=True)
        return ys[first] + roi_top, xs[first]

    def _share_vanishing_point(self, reds, yellows, h):
        """2026-12-14: on a straight course every tape is parallel, so all of them meet at one point on
        the horizon. The longest fitted line fixes that point; any line much shorter than it (its near
        part cut off by the image edge, a stretch hidden by a box) keeps only its sideways position
        (its samples' centroid) and takes its direction from that point. A short fit extrapolated to
        the car's row magnified any slope error into centimetres: in the outer lane the clipped red
        tape read the car 3-4 cm nearer the middle than it was, and it sat on the tape.
        Off (LANE_SHARED_VANISHING 0) the lines are left as fitted. Corners are driven by the corner
        code from the traced samples, which this does not touch."""
        horizon = self._horizon if self._horizon is not None else config.LANE_HORIZON_FRAC * h
        lines = list(reds) + list(yellows)
        if len(lines) < 2:
            return reds, yellows
        span = lambda line: line.y_bottom - line.y_top
        anchor = max(lines, key=span)
        if span(anchor) < getattr(config, "LANE_MIN_SPAN_ROWS", 28):
            return reds, yellows
        x_vp = anchor.x_at(horizon)
        ratio = getattr(config, "LANE_SHARED_VANISHING_RATIO", 0.6)

        def constrained(line):
            if line is anchor or span(line) >= ratio * span(anchor) or not line.points:
                return line
            ys = [y for y, _x in line.points]
            xs = [x for _y, x in line.points]
            cy, cx = sum(ys) / len(ys), sum(xs) / len(xs)
            if cy - horizon < 5:
                return line
            slope = (cx - x_vp) / (cy - horizon)
            return _Line(slope, x_vp - slope * horizon, line.y_top, line.y_bottom, line.points,
                         line.fitted, line.samples, line.curve_points)

        return [constrained(l) for l in reds], [constrained(l) for l in yellows]

    def _tape_lines(self, mask, roi_top, max_slope=None):
        """Straight lines through the tape centreline samples (RANSAC).

        Straight lines are picked out of the samples one at a time, so a reflection or door
        touching the tape is outvoted instead of bending or hiding it. A line is only kept where
        the tape is unbroken along it. Lines flatter than LANE_LINE_MAX_SLOPE (tape running across
        the image) are not returned: the lane geometry (bottom-row crossing, vanishing point)
        has no meaning for them. Their samples still feed the bend tracer (curve_points).
        """
        np = self._np
        ys, xs = self._tape_samples(mask, roi_top)
        all_ys, all_xs = ys, xs
        rng = np.random.default_rng(1)             # same picture, same answer
        lines = []
        if max_slope is None:
            max_slope = config.LANE_LINE_MAX_SLOPE
        while len(lines) < config.LANE_TAPE_MAX_LINES and len(ys) >= config.LANE_TAPE_MIN_ROWS:
            a, b = rng.integers(0, len(ys), (2, config.LANE_TAPE_TRIES))
            length = np.hypot(ys[a] - ys[b], xs[a] - xs[b])
            use = length >= 6
            if not use.any():
                break
            a, b, length = a[use], b[use], length[use]
            dy, dx = (ys[a] - ys[b]) / length, (xs[a] - xs[b]) / length      # unit direction per guess
            # Distance of every sample from every guessed line.
            off = np.abs((ys[None, :] - ys[a][:, None]) * dx[:, None]
                         - (xs[None, :] - xs[a][:, None]) * dy[:, None])
            close = off <= config.LANE_TAPE_TOL_PX
            best = int(close.sum(axis=1).argmax())
            member = close[best]
            # Tape is unbroken: keep the longest stretch along the line without a big gap.
            t = (ys - ys[a][best]) * dy[best] + (xs - xs[a][best]) * dx[best]
            on = np.unique(np.round(t[member]).astype(int))
            parts = np.split(on, np.nonzero(np.diff(on) > config.LANE_TAPE_MAX_GAP_ROWS)[0] + 1)
            run = max(parts, key=len)
            if len(run) >= config.LANE_TAPE_MIN_ROWS and len(run) >= 0.6 * (run[-1] - run[0] + 1):
                kept = member & (t >= run[0] - 0.5) & (t <= run[-1] + 0.5)
                py, px = ys[kept], xs[kept]
                # Total-least-squares direction of the kept samples (works at any angle).
                cy, cx = py.mean(), px.mean()
                cov = np.cov(np.vstack([py - cy, px - cx]))
                _vals, vecs = np.linalg.eigh(cov)
                vy, vx = vecs[:, -1]
                if abs(vy) > 1e-6 and abs(vx / vy) <= max_slope:
                    m = float(vx / vy)
                    c = float(cx - m * cy)
                    order = np.argsort(-py)
                    lines.append(_Line(m, c, int(py.min()), int(py.max()),
                                       tuple(zip(py[order].tolist(), px[order].tolist())),
                                       int(kept.sum())))
            ys, xs = ys[~member], xs[~member]
        for line in lines:
            line.samples = (all_ys[::2], all_xs[::2])   # traced later, only for the pair in use; every
                                                        # other centreline sample is plenty for a trace
        return lines

    def _follow_tape(self, line, ys, xs):
        """The line's samples plus the tape that continues beyond its far end, followed sample to
        sample as it bends (the straight fit stops where the tape leaves its tolerance). Near to far.
        ys/xs hold every tape sample (row-run middles and column-run middles) in frame pixels.
        Plain Python on a per-row index: a few hundred samples, under 2 ms (numpy per step was 9 ms)."""
        points = list(line.points)
        if len(points) < 2 or len(ys) == 0:
            return tuple(points)
        reach = float(config.LANE_TAPE_MAX_GAP_ROWS + 2)
        far_y = points[-1][0]
        # Samples beyond the straight part's far end, bucketed by row. Each is [y, x, used].
        rows = {}
        keep_below = far_y + 3.0 * reach
        for y, x in zip(ys.tolist(), xs.tolist()):
            if y < keep_below:
                rows.setdefault(int(y), []).append([y, x, False])
        if not rows:
            return tuple(points)
        for y, x in points:
            if y < far_y + reach:
                for r in range(int(y) - 1, int(y) + 2):
                    for sample in rows.get(r, ()):
                        if abs(sample[0] - y) <= 1.0 and abs(sample[1] - x) <= 2.0:
                            sample[2] = True
        # 2026-12-12: samples that sit on the straight fit within its rows belong to it too (column-run
        # middles of a thick slanted tape lie a few px off the row-run middles); otherwise a kink step
        # could walk back down the tape.
        tol = float(config.LANE_TAPE_TOL_PX) + 2.0
        for r in range(int(line.y_top) - 2, int(line.y_bottom) + 3):
            for sample in rows.get(r, ()):
                if abs(sample[1] - line.x_at(sample[0])) <= tol:
                    sample[2] = True
        cy, cx = float(points[-1][0]), float(points[-1][1])
        # Direction the straight part runs in (towards the far end): one row up, slope columns across.
        dy, dx = -1.0, -float(line.slope)
        norm = (dy * dy + dx * dx) ** 0.5
        dy, dx = dy / norm, dx / norm
        span = int(reach) + 1
        # 2026-12-12: a sharp corner (the mat's 90 deg kinks) turns the tape by more than the 72 deg
        # cone below allows. When nothing lies ahead, take the nearest unused sample in any direction
        # that is not straight back (used samples are already marked) and restart the direction there.
        kink_cos = float(getattr(config, "LANE_TRACE_KINK_COS", -0.95))
        kink_reach = float(getattr(config, "LANE_TRACE_KINK_REACH_PX", 3.0 * reach))
        kink_span = int(kink_reach) + 1
        # The sideways leg of a sharp corner stays within a few rows of the vertex; a tape many rows
        # above is the next leg of the course. 2026-12-12: with no row limit the nearest sample was a
        # coin flip between the two (21 px left vs 18 px up), and the trace hopped between them frame
        # to frame (wandering centre curve, jumping bend radius, missed sightings).
        kink_rows = float(getattr(config, "LANE_TRACE_KINK_ROWS", 10.0))
        for _ in range(100):
            best, best_dist, kinked = None, reach + 1.0, False
            for r in range(int(cy) - span, int(cy) + span + 1):
                for sample in rows.get(r, ()):
                    if sample[2]:
                        continue
                    wy, wx = sample[0] - cy, sample[1] - cx
                    dist = (wy * wy + wx * wx) ** 0.5
                    if 3.0 <= dist < best_dist and wy * dy + wx * dx >= 0.3 * dist:
                        best, best_dist = sample, dist
            if best is None:
                best_dist = kink_reach + 1.0
                for r in range(int(cy) - kink_span, int(cy) + kink_span + 1):
                    for sample in rows.get(r, ()):
                        if sample[2]:
                            continue
                        wy, wx = sample[0] - cy, sample[1] - cx
                        if abs(wy) > kink_rows:
                            continue
                        dist = (wy * wy + wx * wx) ** 0.5
                        if 3.0 <= dist < best_dist and wy * dy + wx * dx >= kink_cos * dist:
                            best, best_dist, kinked = sample, dist, True
            if best is None:
                break
            wy, wx = best[0] - cy, best[1] - cx
            if kinked:
                dy, dx = wy / best_dist, wx / best_dist
            else:
                dy, dx = 0.6 * dy + 0.4 * wy / best_dist, 0.6 * dx + 0.4 * wx / best_dist
            norm = (dy * dy + dx * dx) ** 0.5
            dy, dx = dy / norm, dx / norm
            cy, cx = best[0], best[1]
            for r in range(int(cy) - 1, int(cy) + 2):
                for sample in rows.get(r, ()):
                    if abs(sample[0] - cy) <= 1.0 and abs(sample[1] - cx) <= 2.0:
                        sample[2] = True
            points.append((cy, cx))
        return tuple(points)

    def _width_bounds(self, width):
        if self._lane_px is None:
            return config.LANE_MIN_WIDTH_FRAC * width, config.LANE_MAX_WIDTH_FRAC * width
        return 0.5 * self._lane_px, 1.6 * self._lane_px

    def _choose_pair(self, reds, yellows, y_bot, width):
        """Pick the lane pair being followed.

        Lanes are numbered from the left as config.COURSE_TAPES lays them out: lane i lies between
        tape i and tape i + 1. A pair has to be about one lane wide with no other tape between.
        """
        lo, hi = self._width_bounds(width)
        by_name_all = {"red": list(reds), "yellow": list(yellows)}
        # 2026-12-14: a stub (the fat near end of a tape against the image edge fitted on its own,
        # 13 samples over 12 rows) was offered as a boundary and, extrapolated to the bottom row, landed
        # between the real pair in every other frame, "blocking" it. The lane then flipped between the
        # true pair (2 deg) and the stub pair (9 deg, 4 cm) on a parked car. Lines shorter than
        # LANE_MIN_SPAN_ROWS neither block nor pair while longer lines of their colour exist.
        min_span = getattr(config, "LANE_MIN_SPAN_ROWS", 0)
        long_only = {color: [l for l in lines if l.y_bottom - l.y_top >= min_span]
                     for color, lines in by_name_all.items()}
        pairs = []  # (left, right, lane_index)
        for by_name in (long_only, by_name_all):
            all_lines = by_name["red"] + by_name["yellow"]
            for lane in range(config.LANE_COUNT):
                left_color, right_color = lane_pair(lane)
                for left_line in by_name[left_color]:
                    for right_line in by_name[right_color]:
                        gap = right_line.x_at(y_bot) - left_line.x_at(y_bot)
                        if lo <= gap <= hi and not self._pair_blocked(
                                left_line, right_line, all_lines, y_bot):
                            pairs.append((left_line, right_line, lane))
            if pairs:
                break

        if not pairs:
            return None, None, self._lane

        def center_dist(pair):
            left_line, right_line, _ = pair
            mid = (left_line.x_at(y_bot) + right_line.x_at(y_bot)) / 2.0
            return abs(mid - width / 2.0)

        lane_px = self._lane_px if self._lane_px is not None else 0.45 * width
        if self._prev_left is not None and self._prev_right is not None:
            prev_mid = (self._prev_left.x_at(y_bot) + self._prev_right.x_at(y_bot)) / 2.0
            # During a lane change the old pair drifts off-center. Once the
            # car is past that lane's edge tape (more than half a lane from
            # its center), re-lock onto whichever valid pair is nearest the
            # image center, so a change through the middle lane sees it.
            if abs(prev_mid - width / 2.0) > 0.6 * lane_px:
                left_line, right_line, lane_kind = min(pairs, key=center_dist)
            else:
                def rank(pair):
                    left_line, right_line, _ = pair
                    return (abs(left_line.x_at(y_bot) - self._prev_left.x_at(y_bot))
                            + abs(right_line.x_at(y_bot) - self._prev_right.x_at(y_bot)))
                left_line, right_line, lane_kind = min(pairs, key=rank)
        else:
            # No history: take the lane the car is actually in (the pair
            # around the image center). START_LANE only breaks a tie when
            # the car sits between two lanes at startup.
            centered = [p for p in pairs if center_dist(p) < 0.5 * lane_px]
            preferred = ([p for p in centered if p[2] == config.START_LANE]
                         or centered or pairs)
            left_line, right_line, lane_kind = min(preferred, key=center_dist)
        return left_line, right_line, lane_kind

    @staticmethod
    def _pair_blocked(left_line, right_line, lines, y_bot):
        """True when some other tape sits between these two boundaries."""
        left = left_line.x_at(y_bot)
        right = right_line.x_at(y_bot)
        for line in lines:
            if line is left_line or line is right_line:
                continue
            if left < line.x_at(y_bot) < right:
                return True
        return False

    def _fallback_lines(self, reds, yellows, y_bot, width):
        """One-sided detection when no full-width pair is visible.

        Uses the lane followed last, since one line alone does not say
        which lane it belongs to.
        """
        lane = self._lane
        by_name = {"red": reds, "yellow": yellows}
        # This lane's colours first; then the neighbours' (2026-12-06, two-lane course: from the
        # pink|pink lane only the green line was in view for 0.4 s of a merge and it was ignored,
        # because this looked for pink only).
        order = [lane, lane - 1, lane + 1]
        if getattr(self, 'expected_pos', None) is not None:
            hinted = int(max(0, min(config.LANE_COUNT - 1, math.floor(self.expected_pos))))
            order = [hinted] + [c for c in order if c != hinted]
        side = getattr(self, 'expected_side', None)
        for cand in order:
            if not 0 <= cand < config.LANE_COUNT:
                continue
            lc, rc = lane_pair(cand)
            if side:
                # 2026-12-12 (user's rule): turning a corner only the OUTSIDE tape stays in view, so a lone
                # line is that boundary. Without this, in a lane whose two tapes share a colour the lone
                # outside line was taken as the inside one and the offset was a whole lane out.
                lines = by_name[rc] if side > 0 else by_name[lc]
                prev = self._prev_right if side > 0 else self._prev_left
                pick = self._nearest(lines, prev, y_bot, width)
                if pick is not None:
                    return (None, pick, cand) if side > 0 else (pick, None, cand)
                continue
            left = self._nearest(by_name[lc], self._prev_left, y_bot, width)
            others = [line for line in by_name[rc] if line is not left]   # same colour both sides: not the same line
            right = self._nearest(others, self._prev_right, y_bot, width)
            if left is not None or right is not None:
                return left, right, cand
        return None, None, lane

    def _nearest(self, lines, previous, y_bot, width):
        if not lines:
            return None
        if previous is not None:
            return min(lines, key=lambda line: abs(line.x_at(y_bot) - previous.x_at(y_bot)))
        return min(lines, key=lambda line: abs(line.x_at(y_bot) - width / 2.0))

    def _neighbors(self, left, right, reds, yellows, y_bot, lane_px, lane):
        """Neighbor lanes for RED|YELLOW|YELLOW|RED.

        A neighbor exists when that lane's far boundary is seen about one
        lane width beyond the pair. Lane 0: a yellow to the right. Lane 1:
        a red on either side. Lane 2: a yellow to the left.
        """
        if left is None or right is None:
            return False, False
        lx = left.x_at(y_bot)
        rx = right.x_at(y_bot)

        def beyond_right(lines):
            return any(rx + 0.65 * lane_px < line.x_at(y_bot) < rx + 1.5 * lane_px
                       for line in lines if line is not right)

        def beyond_left(lines):
            return any(lx - 1.5 * lane_px < line.x_at(y_bot) < lx - 0.65 * lane_px
                       for line in lines if line is not left)

        by_name = {"red": reds, "yellow": yellows}
        has_left = lane - 1 >= 0 and beyond_left(by_name[lane_pair(lane - 1)[0]])
        has_right = lane + 1 < config.LANE_COUNT and beyond_right(by_name[lane_pair(lane + 1)[1]])
        return has_left, has_right

    def draw(self, frame):
        """Draw fitted tape lines and the lane center on a copy of the camera frame."""
        if frame is None or self._cv2 is None:
            return frame
        cv2 = self._cv2
        out = frame.copy()
        h, w = out.shape[:2]
        d = self.debug
        if getattr(config, "OVERLAY_ONLY", "") == "violet":
            v = None if d is None else d.get("violet_mask")
            if v is not None:
                roi_top = d.get("roi_top", 0)
                sel = v > 0
                region = out[roi_top:roi_top + v.shape[0], :v.shape[1]]
                region[sel] = (0.3 * region[sel] + self._np.array([255, 0, 255]) * 0.7).astype(self._np.uint8)
                n = int(sel.sum())
            else:
                n = 0
            lo, hi = getattr(config, "CORNER_MARK_HSV", ((0, 0, 0), (0, 0, 0)))
            self._label(out, f"VIOLET MASK ONLY: {n} px  hue {lo[0]}-{hi[0]} sat>{lo[1]} val>{lo[2]}", (255, 0, 255))
            return out
        if d is None:
            self._label(out, "NO LANE", (0, 0, 255))
            return out
        self._tint_curve_tape(out, w, h, d)
        y_bot = h - 1
        lane = d.get("lane", 0)
        disp = getattr(config, "TAPE_DISPLAY", {"red": ("red", "#ff6c69", (0, 0, 255)),
                                                 "yellow": ("yellow", "#eaca6e", (0, 255, 255))})
        lc, rc = lane_pair(lane)
        left_color = disp[lc][2]
        right_color = disp[rc][2]
        for color, key in (("red", "left_extra"), ("yellow", "right_extra")):
            for line in d[key]:
                cv2.line(out, (round(line.x_at(line.y_top)), line.y_top),
                         (round(line.x_at(line.y_bottom)), line.y_bottom), disp[color][2], 2, cv2.LINE_AA)
        for line, color in ((d["left"], left_color), (d["right"], right_color)):
            if line:
                cv2.line(out, (round(line.x_at(line.y_top)), line.y_top),
                         (round(line.x_at(line.y_bottom)), line.y_bottom), color, 3, cv2.LINE_AA)
                # 2026-12-09: the tape traced on past the straight fit, round the bend (dotted)
                extra = getattr(line, 'curve_points', ())[line.fitted or len(line.points):]
                for i in range(0, len(extra), 2):
                    y, x = extra[i]
                    cv2.circle(out, (int(round(x)), int(round(y))), 2, color, -1, cv2.LINE_AA)
        if "center_bot" in d and d.get("info") is not None:      # no lane centre in the corner zone
            cv2.line(out, (int(d["center_look"]), d["y_look"]),
                     (int(d["center_bot"]), y_bot), (0, 255, 0), 2)
        # 2026-12-09: the lane centre along the traced tape (bright green), and the point pure
        # pursuit is steering at right now (white ring), both from the floor frame.
        horizon = self._horizon if self._horizon is not None else config.LANE_HORIZON_FRAC * h
        lane_px = self._lane_px or config.LANE_DEFAULT_WIDTH_FRAC * w
        pose = birdseye.camera_pose(w, h, horizon, lane_px)
        if pose is not None:
            for line, sign in ((d["left"], 1.0), (d["right"], -1.0)):
                extra = getattr(line, 'curve_points', ()) if line else ()
                if not line or len(extra) <= (line.fitted or len(line.points)) + 3:
                    continue
                floor_pts = []
                for y, x in extra:
                    p = self._to_floor(x, y, w, h, pose)
                    if p is None or p[1] <= 0:
                        continue
                    # thin to ~2 cm steps along the tape so the tangent below is not noise
                    if floor_pts and (p[0] - floor_pts[-1][0]) ** 2 + (p[1] - floor_pts[-1][1]) ** 2 < 4.0:
                        continue
                    floor_pts.append(p)
                centre = []
                half = sign * config.LANE_WIDTH_CM / 2.0
                for i, p in enumerate(floor_pts):
                    # 2026-12-12: offset along the local right-hand normal of the traced tape (near to
                    # far), so the centre stays beside the tape round a corner instead of shifting in x.
                    a = floor_pts[max(i - 3, 0)]
                    b = floor_pts[min(i + 3, len(floor_pts) - 1)]
                    tx, tz = b[0] - a[0], b[1] - a[1]
                    n = (tx * tx + tz * tz) ** 0.5
                    nx, nz = (tz / n, -tx / n) if n > 1e-6 else (1.0, 0.0)
                    q = self._to_image(p[0] + half * nx, p[1] + half * nz, w, h, pose)
                    if q is not None:
                        centre.append((int(round(q[0])), int(round(q[1]))))
                if len(centre) >= 2:
                    cv2.polylines(out, [self._np.array(centre, self._np.int32)], False, (80, 255, 80), 2, cv2.LINE_AA)
            try:
                import controller
                aim = controller.latest.get("aim")
            except Exception:
                aim = None
            if aim is not None:
                q = self._to_image(aim[0], aim[1], w, h, pose)
                if q is not None and 0 <= q[0] < w and 0 <= q[1] < h:
                    cv2.circle(out, (int(round(q[0])), int(round(q[1]))), 6, (255, 255, 255), 2, cv2.LINE_AA)
                    cv2.circle(out, (int(round(q[0])), int(round(q[1]))), 2, (0, 0, 0), -1, cv2.LINE_AA)
        if getattr(config, "LANE_DRAW_COURSE", 1) and d.get("course") is not None:
            self._draw_course(out, w, h, d["course"], disp, lane)
        self._draw_corner(out, w, h, d)
        self._draw_curve_start(out, w, h, d)
        cv2.line(out, (w // 2, y_bot - 20), (w // 2, y_bot), (255, 255, 255), 2)

        info = d["info"]
        if info is None:
            end = d.get("lane_end_cm")
            self._label(out, "NO LANE" if end is None else f"LANE ENDS {end / 2.54:.0f} in ahead: corner zone", (0, 0, 255))
        else:
            side = "R" if info.offset > 0 else "L"
            turn = "R" if info.heading > 0 else "L"
            l_col = disp[lc][0][0].upper()
            r_col = disp[rc][0][0].upper()
            l = l_col if info.left_lane_exists else "-"
            r = r_col if info.right_lane_exists else "-"
            kind = f"L{lane}" + ("" if info.lane_confirmed else "?")
            if info.lane_pos is not None:
                kind += f" p{info.lane_pos:.1f}"
            nb = (" <L" if info.neighbor_left else "") + (" R>" if info.neighbor_right else "")
            text = (f"{kind} off {abs(info.offset):.0f}cm {side}  "
                    f"head {abs(math.degrees(info.heading)):.0f} {turn}  [{l}|{r}]{nb}")
            self._label(out, text, (0, 255, 0))
        return out

    def kink_row(self, line, mask, roi_top, h):
        """2026-12-12 (user: 'the curve starts where the yellow goes in'): the row where the tape leaves
        the fitted straight line. Per row, the WHOLE contiguous run of tape that contains the line is
        taken (a window around the line biased the centre towards it and put the corner a tape-width
        late); its centre and width are compared with the rows below. The corner is the first row,
        scanning near to far, where the centre has moved off the line or the run has widened (the
        two legs merge at the vertex), held for CORNER_KINK_ROWS rows. None = runs straight to the end."""
        np = self._np
        if line is None or mask is None:
            return None
        need = int(getattr(config, "CORNER_KINK_ROWS", 3))
        top = max(roi_top, int(line.y_top) - 12)
        start = min(int(line.y_bottom), int(line.y_top) + 24)
        widths, off_rows, last_on = [], 0, None
        for y in range(start, top - 1, -1):           # near to far
            r = y - roi_top
            if r < 0 or r >= mask.shape[0]:
                break
            row = mask[r] > 0
            x_fit = line.x_at(y)
            xi = int(round(x_fit))
            if not (0 <= xi < row.shape[0]):
                break
            # the run containing the line (or the nearest tape within 6 px)
            if not row[xi]:
                near = np.nonzero(row[max(0, xi - 6):xi + 7])[0]
                if len(near) == 0:
                    off_rows += 1
                    if off_rows >= need:
                        return last_on
                    continue
                xi = max(0, xi - 6) + int(near[np.argmin(np.abs(near - (xi - max(0, xi - 6))))])
            a = xi
            while a > 0 and row[a - 1]:
                a -= 1
            b = xi
            while b < row.shape[0] - 1 and row[b + 1]:
                b += 1
            width = b - a + 1
            centre = 0.5 * (a + b)
            ref = sorted(widths)[len(widths) // 2] if len(widths) >= 4 else width
            tol = max(3.0, 0.35 * ref)
            widened = len(widths) >= 4 and width > 1.8 * ref
            if abs(centre - x_fit) > tol or widened:
                off_rows += 1
                if off_rows >= need:
                    return last_on
            else:
                off_rows = 0
                last_on = float(y)
                widths.append(width)
        return None

    def mask_for(self, d, which):
        """The colour mask that holds this boundary's tape: masks are per COLOUR (left_mask = first colour,
        right_mask = second), not per side; in a lane whose two tapes share a colour both boundaries live
        in the same mask. which = "left" or "right" boundary of the current lane."""
        lane = self._lane if self._lane is not None else d.get("lane", 0)
        lc, rc = lane_pair(lane)
        colour = lc if which == "left" else rc           # "red" = first colour channel, "yellow" = second
        return d.get("left_mask") if colour == "red" else d.get("right_mask")

    def mark_contact(self, line, violet, roi_top, h):
        """2026-12-12: how the followed tape meets the purple corner marker.
        ("ends", row): the tape's straight fit stops at purple (the INSIDE tape of the corner): row = the
        purple's row at the tape, i.e. the corner. ("crosses", row): purple crosses the tape inside the
        fitted run and the tape continues beyond (the OUTSIDE tape). None: no purple near this tape."""
        np = self._np
        if line is None or violet is None:
            return None
        w = violet.shape[1]
        near = int(getattr(config, "CORNER_MARK_NEAR_PX", 14))
        rows_with = []
        for y in range(int(line.y_bottom), max(roi_top, int(line.y_top) - 14) - 1, -1):
            r = y - roi_top
            if r < 0 or r >= violet.shape[0]:
                continue
            xf = int(round(line.x_at(y)))
            a, b = max(0, xf - near), min(w, xf + near + 1)
            if a < b and np.count_nonzero(violet[r, a:b]) >= 3:
                rows_with.append(y)
        if not rows_with:
            return None
        row = max(rows_with)                       # nearest row where purple touches the tape's line
        beyond = int(getattr(config, "CORNER_MARK_BEYOND_ROWS", 8))
        if line.y_top <= row - beyond:
            return ("crosses", float(row))         # the fit goes on past the purple: outside tape
        return ("ends", float(row))                # the fit stops at the purple: inside tape; the corner is where it meets it

    def kink_side(self, line, mask, roi_top, h, row):
        """2026-12-12: at a kink, the side the tape turns to: -1 left, +1 right, 0 = the tape just
        vanishes there (behind a wheel, at the frame edge, a mask gap): NOT a corner. Counts mask pixels
        beyond the straight run on each side in the rows at and just above the kink."""
        np = self._np
        if line is None or mask is None or row is None:
            return 0
        side_px = int(getattr(config, "CORNER_LEG_SIDE_PX", 40))
        need = int(getattr(config, "CORNER_LEG_MIN_PX", 25))
        band = float(getattr(config, "LANE_TAPE_MAX_WIDTH_PX", 45)) / 2.0
        left_n = right_n = 0
        w = mask.shape[1]
        legs = mask > 0
        violet = self.debug.get("violet_mask") if self.debug else None
        if violet is not None and violet.shape == mask.shape:
            legs = legs | (violet > 0)                 # the corner marker colour is a leg too
        for y in range(int(row) - 6, int(row) + 2):
            r = y - roi_top
            if r < 0 or r >= mask.shape[0]:
                continue
            x_fit = line.x_at(y)
            a = int(max(0, x_fit - band - side_px)); b = int(max(0, x_fit - band))
            c = int(min(w, x_fit + band + 1)); d = int(min(w, x_fit + band + side_px + 1))
            left_n += int(np.count_nonzero(legs[r, a:b]))
            right_n += int(np.count_nonzero(legs[r, c:d]))
        if max(left_n, right_n) < need:
            return 0
        if left_n >= 2 * right_n:
            return -1
        if right_n >= 2 * left_n:
            return 1
        return 0

    def _tint_curve_tape(self, out, w, h, d):
        """2026-12-12 (user): tape that is NOT on a fitted straight lane line, i.e. the sideways legs
        and the corner region, tinted blue on the video; the straight parts keep their colour."""
        np = self._np
        roi_top = d.get("roi_top", 0)
        masks = [m for m in (d.get("left_mask"), d.get("right_mask")) if m is not None]
        if not masks:
            return
        tape = np.zeros((h, w), bool)
        violet = d.get("violet_mask")
        for m in masks + ([violet] if violet is not None else []):
            tape[roi_top:roi_top + m.shape[0], :m.shape[1]] |= m > 0
        if not tape.any():
            return
        straight = np.zeros((h, w), bool)
        half = float(getattr(config, "LANE_TAPE_MAX_WIDTH_PX", 45)) / 2.0
        rows = np.arange(h, dtype=float)
        lines = [d.get("left"), d.get("right")] + list(d.get("left_extra", ())) + list(d.get("right_extra", ()))
        flat = float(getattr(config, "CORNER_FLAT_SLOPE", 2.5))
        band = float(getattr(config, "CORNER_TINT_HALF_PX", half))   # full tape width below the kink; nothing above it
        for line in lines:
            if line is None or abs(line.slope) >= flat:
                continue
            mask = self.mask_for(d, "left") if line is d.get("left") else self.mask_for(d, "right") if line is d.get("right") else None
            kink = self.kink_row(line, mask, roi_top, h) if mask is not None else None
            y0 = max(0, int(kink if kink is not None else line.y_top) - 1); y1 = min(h - 1, int(line.y_bottom) + 1)
            xs = line.slope * rows[y0:y1 + 1] + line.intercept
            lo = np.clip(np.floor(xs - band).astype(int), 0, w - 1)
            hi = np.clip(np.ceil(xs + band).astype(int), 0, w - 1)
            for r, a, b in zip(range(y0, y1 + 1), lo, hi):
                straight[r, a:b + 1] = True
        curve = tape & ~straight
        if curve.any():
            out[curve] = (0.35 * out[curve] + np.array([255, 110, 0]) * 0.65).astype(np.uint8)

    def _draw_corner(self, out, w, h, d):
        """2026-12-12 (user): the sighted corner in blue: sideways legs the fitter found, a dot at the
        inside tape's vertex, an arrow the way the course turns, and the distance."""
        cv2 = self._cv2
        blue = (255, 120, 0)
        reading = d.get("corner_net")
        if reading is not None:
            name = {0: "none", -1: "L", 1: "R"}[reading.direction]
            text = f"net {name} {reading.p:.2f}" + (f" {reading.distance_cm / 2.54:.0f} in" if reading.direction else "")
            cv2.putText(out, text, (w - 118, h - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 255, 255), 1, cv2.LINE_AA)
        flat = float(getattr(config, "CORNER_FLAT_SLOPE", 2.5))
        for key in ("left_extra", "right_extra", "left", "right"):
            lines = d.get(key)
            for line in ([lines] if key in ("left", "right") else list(lines or ())):
                if line is not None and abs(line.slope) >= flat and len(line.points) >= 20:
                    xs = [x for _y, x in line.points]
                    y0, y1 = line.y_top, line.y_bottom
                    cv2.line(out, (int(min(xs)), int(round(line.x_at(0) * 0 + (y0 + y1) / 2))),
                             (int(max(xs)), int(round((y0 + y1) / 2))), blue, 2, cv2.LINE_AA)
        direction = d.get("corner_dir") or 0
        sight = d.get("corner_sight")
        if direction == 0 and sight is None:
            return
        inside = d.get("left") if direction < 0 else d.get("right") if direction > 0 else None
        if inside is not None:
            mask = self.mask_for(d, "left" if direction < 0 else "right")
            kink = self.kink_row(inside, mask, d.get("roi_top", 0), h)
            y_v = kink if kink is not None else inside.y_top - float(getattr(config, "CORNER_VERTEX_ROWS", 0.0))
            x_v = inside.x_at(y_v)
            cx, cy = int(round(x_v)), int(round(y_v))
            cv2.circle(out, (cx, cy), 6, blue, 2, cv2.LINE_AA)
            tip = (cx + (-28 if direction < 0 else 28), cy)
            cv2.arrowedLine(out, (cx, cy), tip, blue, 2, cv2.LINE_AA, tipLength=0.4)
            if sight is not None:
                text = f"corner {'L' if direction < 0 else 'R'} {sight.distance_cm / 2.54:.0f} in"
                tx = max(2, min(w - 90, cx - 40))
                cv2.putText(out, text, (tx, max(12, cy - 10)), cv2.FONT_HERSHEY_SIMPLEX, 0.42, blue, 1, cv2.LINE_AA)

    def _draw_curve_start(self, out, w, h, d):
        """2026-12-12 (user: 'paint where the curve starts with another color'): for each followed tape,
        the row where it leaves its straight fit (kink_row) is marked in MAGENTA: a filled dot on the
        tape, a short crossbar, and 'curve' above it. Drawn whenever a kink is found, whether or not a
        corner has been sighted, so the page shows what the finder thinks on every frame."""
        cv2 = self._cv2
        magenta = (255, 0, 255)
        roi_top = d.get("roi_top", 0)
        # 2026-12-14: the marker shows where a tape's straight fit ends; with the bend and corner
        # features off (straight demo course) a covered stretch earns one too, and it means nothing.
        if not (getattr(config, "BEND_PATH", 0) or getattr(config, "CORNER_MARK", 0)
                or getattr(config, "CORNER_TURN", 0)):
            return
        for key in ("left", "right"):
            line = d.get(key)
            if line is None:
                continue
            mask = self.mask_for(d, key)
            kink = self.kink_row(line, mask, roi_top, h) if mask is not None else None
            if kink is None:
                continue
            cx, cy = int(round(line.x_at(kink))), int(round(kink))
            if not (0 <= cx < w and 0 <= cy < h):
                continue
            cv2.line(out, (cx - 12, cy), (cx + 12, cy), magenta, 2, cv2.LINE_AA)
            cv2.circle(out, (cx, cy), 5, magenta, -1, cv2.LINE_AA)
            cv2.circle(out, (cx, cy), 5, (0, 0, 0), 1, cv2.LINE_AA)
            cv2.putText(out, "curve", (max(2, min(w - 40, cx - 18)), max(10, cy - 9)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4, magenta, 1, cv2.LINE_AA)

    def _label(self, img, text, color):
        cv2 = self._cv2
        cv2.rectangle(img, (0, 0), (img.shape[1], 18), (0, 0, 0), -1)
        cv2.putText(img, text, (4, 13), cv2.FONT_HERSHEY_SIMPLEX, 0.42, color, 1,
                    cv2.LINE_AA)
