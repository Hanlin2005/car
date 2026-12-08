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
    lane_index: int           # 0 red|yellow, 1 yellow|yellow, 2 yellow|red
    lane_confirmed: bool      # at least two lines agree on the lane (or both
                              # boundaries seen), not carried over
    lane_pos: float = None    # car's sideways position in lane widths from
                              # the left red line (0..3), from the floor fit
    bend_curvature: float = 0.0  # peak visible tape curvature, in 1/cm
    bend_direction: int = 0      # +1 the tape bends to the right ahead, -1 left, 0 straight/unknown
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

    def x_at(self, y):
        return self.slope * y + self.intercept


class LaneDetector:
    def __init__(self):
        self.expected_pos = None    # the drive loop's idea of the car's position in lane widths, or None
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
        if self._cv2 is not None and config.LANE_USE_NET:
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

        if self._net is not None:
            red_mask, yellow_mask = self._net.masks(roi)    # first and second tape colour
        else:
            # Blur before converting: red's hue wraps from 179 to 0, so blurring
            # in HSV would average red pixels into a nonsense hue.
            hsv = cv2.cvtColor(cv2.GaussianBlur(roi, (5, 5), 0), cv2.COLOR_BGR2HSV)
            if hue_offset:
                hsv[:, :, 0] = (hsv[:, :, 0].astype(np.int16) + hue_offset) % 180
            red_mask = self._mask(hsv, config.LEFT_LINE_HSV_RANGES)      # red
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

        red_mask = self._drop_solid(red_mask)
        yellow_mask = self._drop_solid(yellow_mask)
        find = self._tape_lines if config.LANE_TRACKED_LINES else (
            lambda mask, top: self._fit_lines(mask, top, w))
        reds = find(red_mask, roi_top)
        yellows = find(yellow_mask, roi_top)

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

        self.debug = {"roi_top": roi_top, "left": left, "right": right,
                      "lane": lane_kind, "confirmed": confirmed, "pos": pos,
                      "left_extra": [line for line in reds if line is not left],
                      "right_extra": [line for line in yellows
                                      if line is not left and line is not right],
                      "left_mask": red_mask, "right_mask": yellow_mask,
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
        if left and right and abs(left.slope - right.slope) > 0.05:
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
                        ahead_cm=ahead_cm,
                        lane_map=lane_map,
                        corner=self._corner(red_mask, yellow_mask, roi_top, w, h,
                                            ahead_cm, offset, heading,
                                            *self._turn_direction(left, right, w, h)),
                        tape_observations=tuple((color, u * config.LANE_WIDTH_CM, phi)
                                                for line, color, u, phi in floor or ()
                                                if len(line.points) >= 3))
        self.debug.update({"center_bot": cx_bot, "center_look": cx_look,
                           "y_look": roi_top, "x_vp": x_vp, "info": info})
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
        horizon = self._horizon if self._horizon is not None else config.LANE_HORIZON_FRAC * h
        lane_px = self._lane_px or config.LANE_DEFAULT_WIDTH_FRAC * w
        pose = birdseye.camera_pose(w, h, horizon, lane_px)
        reach = [None, None]
        if pose is not None:
            for i, line in enumerate((left, right)):
                if line is None:
                    continue
                # A tape that leaves the picture through the side has not ended: its samples just
                # stop where the frame does (2026-12-07: the neon edge line of the outer lane runs out
                # of the left of the frame ~35 cm ahead on a straight, which read as "left tape ends
                # first" = a left corner, and the car spun at GO). Its reach is unknown.
                far_y, far_x = line.points[-1]
                if far_x < config.LANE_EDGE_MARGIN_PX or far_x > w - 1 - config.LANE_EDGE_MARGIN_PX:
                    continue
                zs = [p[1] for y, x in line.points
                      if (p := self._to_floor(x, y, w, h, pose)) is not None and 0 < p[1] < 300]
                reach[i] = max(zs) if zs else None
        direction = 0
        if votes:
            direction = 1 if votes > 0 else -1
        elif reach[0] is not None and reach[1] is not None:
            gap = reach[1] - reach[0]         # right tape reaches farther: left tape ends first = left turn
            if abs(gap) >= config.CORNER_INSIDE_SHORTER_CM:
                direction = -1 if gap > 0 else 1
        if direction == 0 or reach[0] is None or reach[1] is None:
            # One tape alone says nothing reliable about the corner (2026-12-07: "outer reach minus a
            # lane width" from a lone line made a 12 cm corner on a straight and the car spun).
            return direction, None
        inner = reach[1] if direction > 0 else reach[0]
        return direction, inner

    def _corner(self, red_mask, yellow_mask, roi_top, w, h, ahead_cm=None, offset=None, heading=None,
                turn_dir=0, inner_reach=None):
        # Only with a learned camera pose: guessed geometry gives guessed corners.
        if not config.CORNER_TURN or self._horizon is None or self._lane_px is None:
            return None
        pose = birdseye.camera_pose(w, h, self._horizon, self._lane_px)
        if pose is None:
            return None
        mask = self._cv2.bitwise_or(red_mask, yellow_mask)
        sight = corner.find(self._cv2, self._np, mask, roi_top, w, h, pose)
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
        return sight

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
        for line in (left, right):
            if line is None or len(line.points) < 4:
                continue
            points = [p for y, x in line.points
                      if (p := self._to_floor(x, y, w, h, pose)) is not None
                      and 0 < p[1] <= config.BEND_LOOKAHEAD_CM]
            if len(points) < 4 or points[-1][1] - points[0][1] < 15.0:
                continue
            xs, zs = self._np.asarray(points).T
            zs = zs - zs[0]
            a, b, _ = self._np.polyfit(zs, xs, 2)
            near_slope, far_slope = b, 2 * a * zs[-1] + b
            min_slope = 0.0 if near_slope * far_slope <= 0 else min(abs(near_slope), abs(far_slope))
            k = abs(2 * a) / (1 + min_slope**2)**1.5
            if k > peak:
                peak = k
                self._bend_direction = 1 if a > 0 else -1      # x grows to the right: a > 0 bends right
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
        for lines, color in ((reds, "red"), (yellows, "yellow")):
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
                out.append((line, color, d / config.LANE_WIDTH_CM, math.atan2(dx, dz)))
        return out or None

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

    def _tape_lines(self, mask, roi_top):
        """Straight lines through the tape-narrow runs of colour (RANSAC).

        Each image row gives the middle of every run no wider than tape. Straight
        lines are then picked out of those points one at a time, so a reflection
        or door touching the tape is outvoted instead of bending or hiding it.
        """
        np = self._np
        # Where each run of colour starts and ends, row by row.
        padded = np.pad(mask > 0, ((0, 0), (1, 1))).astype(np.int8)
        step = np.diff(padded, axis=1)
        rows, starts = np.nonzero(step == 1)
        ends = np.nonzero(step == -1)[1]
        width = ends - starts
        thin = (width >= 2) & (width <= config.LANE_TAPE_MAX_WIDTH_PX)
        ys = rows[thin].astype(float) + roi_top
        xs = (starts[thin] + ends[thin] - 1) / 2.0
        rng = np.random.default_rng(1)             # same picture, same answer
        lines = []
        while len(lines) < config.LANE_TAPE_MAX_LINES and len(ys) >= config.LANE_TAPE_MIN_ROWS:
            a, b = rng.integers(0, len(ys), (2, config.LANE_TAPE_TRIES))
            use = np.abs(ys[a] - ys[b]) >= 6
            if not use.any():
                break
            a, b = a[use], b[use]
            slope = (xs[a] - xs[b]) / (ys[a] - ys[b])
            icept = xs[a] - slope * ys[a]
            off = np.abs(xs[None, :] - slope[:, None] * ys[None, :] - icept[:, None])
            close = off <= config.LANE_TAPE_TOL_PX * np.sqrt(1 + slope[:, None] ** 2)
            best = int(close.sum(axis=1).argmax())
            member = close[best]
            # Tape is unbroken: keep the longest stretch of rows without a big gap.
            on = np.unique(ys[member])
            parts = np.split(on, np.nonzero(np.diff(on) > config.LANE_TAPE_MAX_GAP_ROWS)[0] + 1)
            run = max(parts, key=len)
            if len(run) >= config.LANE_TAPE_MIN_ROWS and len(run) >= 0.6 * (run[-1] - run[0] + 1):
                kept = member & (ys >= run[0]) & (ys <= run[-1])
                m, c = np.polyfit(ys[kept], xs[kept], 1)
                order = np.argsort(-ys[kept])
                lines.append(_Line(float(m), float(c), int(run[0]), int(run[-1]),
                                   tuple(zip(ys[kept][order].tolist(), xs[kept][order].tolist())),
                                   int(kept.sum())))
            ys, xs = ys[~member], xs[~member]
        return lines

    def _fit_lines(self, mask, roi_top, width):
        """Fit every separate line of this color.

        Pixels in a row band split into clusters when a gap is wide enough to
        be two tapes. Clusters are then joined from the bottom of the image
        upward into lines. The caller keeps the line nearest the one followed
        last frame and treats the others as a neighboring lane.
        """
        np = self._np
        if self._cv2.countNonZero(mask) < config.LANE_MIN_PIXELS:
            return []
        rows = mask.shape[0]
        bands = config.LANE_BANDS
        known = self._lane_px if self._lane_px is not None else 0.45 * width
        # Split two tapes, but keep one tape's pixels in a single cluster.
        # Link a tape to itself in the next row band, not across to the next lane.
        # Both gaps are set by the lane width AT THAT ROW: tapes converge
        # toward the horizon, so a gap sized for the bottom row (where the
        # lane is ~known px wide) swallows two tapes near the top, where
        # they are a quarter of that apart. (2026-11-22: this is what made
        # the near tape's fit lean toward the far tape during lane changes.)
        h = roi_top + rows
        y_bot = h - 1
        horizon = self._horizon if self._horizon is not None else config.LANE_HORIZON_FRAC * h
        span = max(1.0, y_bot - horizon)

        def width_at(y):
            return known * max(0.12, (y - horizon) / span)

        band_points = []
        band_gap = []
        for i in range(bands):
            y0 = rows * i // bands
            y1 = rows * (i + 1) // bands
            cols = np.nonzero(mask[y0:y1])[1]
            y = roi_top + (y0 + y1) / 2.0
            split_gap = max(6.0, 0.22 * width_at(y))
            band_points.append(self._cluster_medians(cols, y, split_gap, width))
            band_gap.append(max(10.0, 0.35 * width_at(y)))

        # Bottom band first, so each tape is anchored where the car is.
        # A point joins the track whose PREDICTED x at this row (its last
        # point carried on at its own slope) is nearest, so a tape that
        # leans across the image links to itself rather than to the next
        # tape over. A point that would bend the track more than
        # LANE_LINK_MAX_SLOPE_SWING, or sits more than LANE_LINK_MAX_BAND_SKIP
        # bands above its last point, starts a new track instead: real tape
        # is straight and continuous, a stitch between two tapes is neither.
        band_h = max(1.0, rows / float(bands))
        max_swing = getattr(config, "LANE_LINK_MAX_SLOPE_SWING", 0.5)
        max_skip = getattr(config, "LANE_LINK_MAX_BAND_SKIP", 2)
        tracks = []
        for points, link_gap in zip(reversed(band_points), reversed(band_gap)):
            fresh = []
            for y, x in points:
                best = None
                best_d = link_gap
                for track in tracks:
                    y_last, x_last = track[-1]
                    if (y_last - y) > (max_skip + 0.5) * band_h:
                        continue                       # track ended lower down
                    slope = None
                    if len(track) >= 2:
                        y_prev, x_prev = track[-2]
                        if y_last != y_prev:
                            slope = (x_last - x_prev) / (y_last - y_prev)
                    predicted = x_last if slope is None else x_last + slope * (y - y_last)
                    dist = abs(x - predicted)
                    if dist >= best_d:
                        continue
                    if slope is not None and y != y_last:
                        new_slope = (x - x_last) / (y - y_last)
                        if abs(new_slope - slope) > max_swing:
                            continue                   # would bend the line: another tape
                    best, best_d = track, dist
                if best is None:
                    fresh.append([(y, x)])
                else:
                    best.append((y, x))
            tracks.extend(fresh)

        y_mid = roi_top + rows / 2.0
        lines = []
        for track in tracks:
            if len(track) < 2 or (len(track) < 3 and not any(y >= y_mid for y, _x in track)):
                continue
            # Fit the straight part under the car only. A tape that bends away ahead (a corner,
            # a kink) used to be averaged into one line, which read a heading of 30+ deg and an
            # offset of 10 cm with the car square on the straight part (2026-12-06). Starting from
            # the near end, a sample that leaves the line through the ones before it by more than
            # LANE_FIT_BREAK_FRAC of the lane width at that row ends the fit; the rest of the track
            # stays in `points` for the bend, corner and tape-end estimates.
            used = len(track)
            if len(track) >= 4:
                for n in range(3, len(track)):
                    ys = [p[0] for p in track[:n]]
                    xs = [p[1] for p in track[:n]]
                    s, c = np.polyfit(ys, xs, 1)
                    y, x = track[n]
                    allowed = max(config.LANE_FIT_BREAK_MIN_PX, config.LANE_FIT_BREAK_FRAC * width_at(y))
                    if abs(x - (s * y + c)) > allowed:
                        used = n
                        break
            ys = [p[0] for p in track[:used]]
            xs = [p[1] for p in track[:used]]
            slope, intercept = np.polyfit(ys, xs, 1)
            lines.append(_Line(float(slope), float(intercept), int(min(ys)), int(max(ys)), tuple(track), used))
        return lines

    def _cluster_medians(self, cols, y, gap, width=None):
        """One (y, median x) per cluster of columns separated by more than gap.
        A cluster that touches the image's left or right edge is skipped: that tape runs
        out of the picture, so the median of the part left in view is not on its centre
        and would drag the fitted line off the tape."""
        np = self._np
        if len(cols) < config.LANE_MIN_BAND_PIXELS:
            return []
        cols = np.sort(cols)
        # Split wherever neighbouring columns are more than gap apart (one numpy
        # call; this used to be a Python loop over every pixel, the detector's
        # biggest cost on the Uno Q).
        groups = np.split(cols, np.nonzero(np.diff(cols) > gap)[0] + 1)
        out = []
        for group in groups:
            if len(group) >= config.LANE_MIN_BAND_PIXELS:
                if width is not None and (group[0] <= 0 or group[-1] >= width - 1):
                    continue
                out.append((y, float(np.median(group))))
        return out

    def _width_bounds(self, width):
        if self._lane_px is None:
            return config.LANE_MIN_WIDTH_FRAC * width, config.LANE_MAX_WIDTH_FRAC * width
        return 0.5 * self._lane_px, 1.6 * self._lane_px

    def _choose_pair(self, reds, yellows, y_bot, width):
        """Pick the lane pair being followed.

        Lane 0: red left + yellow right. Lane 1: yellow + yellow.
        Lane 2: yellow left + red right. A pair has to be about one lane
        wide with no other tape between.
        """
        lo, hi = self._width_bounds(width)
        all_lines = list(reds) + list(yellows)
        pairs = []  # (left, right, lane_index)

        for red in reds:
            for yel in yellows:
                gap = yel.x_at(y_bot) - red.x_at(y_bot)
                if gap >= 0:
                    kind = 0           # red on the left
                else:
                    gap = -gap
                    kind = 2           # red on the right
                left_line, right_line = (red, yel) if kind == 0 else (yel, red)
                if lo <= gap <= hi and not self._pair_blocked(
                        left_line, right_line, all_lines, y_bot):
                    pairs.append((left_line, right_line, kind))

        for i, a in enumerate(yellows):
            for b in yellows[i + 1:]:
                y_left, y_right = ((a, b) if a.x_at(y_bot) <= b.x_at(y_bot)
                                   else (b, a))
                gap = y_right.x_at(y_bot) - y_left.x_at(y_bot)
                if lo <= gap <= hi and not self._pair_blocked(
                        y_left, y_right, all_lines, y_bot):
                    pairs.append((y_left, y_right, 1))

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
        for cand in order:
            if not 0 <= cand < config.LANE_COUNT:
                continue
            lc, rc = lane_pair(cand)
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
        """Draw the last detection on a copy of the frame (for the video).

        Red/yellow tint = pixels that matched each color. Thick red/yellow
        lines = the fitted lane lines. Green = lane center. White tick =
        image center (where the car is pointing).
        """
        if frame is None or self._cv2 is None:
            return frame
        cv2, np = self._cv2, self._np
        out = frame.copy()
        h, w = out.shape[:2]
        d = self.debug
        if d is None:
            self._label(out, "NO LANE", (0, 0, 255))
            return out
        y_bot = h - 1
        top = d["roi_top"]

        # Tint the matched pixels so color tuning is easy to see.
        roi = out[top:]
        tint = getattr(config, "TAPE_DISPLAY", {"red": ("", "", (0, 0, 255)), "yellow": ("", "", (0, 255, 255))})
        for mask, color in ((d["left_mask"], tint["red"][2]), (d["right_mask"], tint["yellow"][2])):
            roi[mask > 0] = (0.4 * roi[mask > 0] + 0.6 * np.array(color)).astype(np.uint8)

        cv2.line(out, (0, top), (w, top), (200, 200, 200), 1)
        for line in d.get("left_extra", []):
            cv2.line(out, (int(line.x_at(top)), top),
                     (int(line.x_at(y_bot)), y_bot), (80, 80, 180), 1)
        for line in d.get("right_extra", []):
            cv2.line(out, (int(line.x_at(top)), top),
                     (int(line.x_at(y_bot)), y_bot), (0, 180, 180), 1)
        lane = d.get("lane", 0)
        disp = getattr(config, "TAPE_DISPLAY", {"red": ("red", "#ff6c69", (0, 0, 255)),
                                                 "yellow": ("yellow", "#eaca6e", (0, 255, 255))})
        lc, rc = lane_pair(lane)
        left_color = disp[lc][2]
        right_color = disp[rc][2]
        for line, color in ((d["left"], left_color), (d["right"], right_color)):
            if line:
                cv2.line(out, (int(line.x_at(top)), top),
                         (int(line.x_at(y_bot)), y_bot), color, 3)
                # The tape as sampled, near to far: filled dots where the straight fit used the
                # sample, hollow ones beyond (the tape bends away there). Where the thick fitted
                # line and the dots part is the bend.
                pts = [(int(x), int(y)) for y, x in line.points]
                if len(pts) >= 2:
                    cv2.polylines(out, [np.array(pts, np.int32)], False, (255, 255, 255), 1, cv2.LINE_AA)
                for i, p in enumerate(pts):
                    cv2.circle(out, p, 3, (255, 255, 255), -1 if i < line.fitted else 1, cv2.LINE_AA)
        if "center_bot" in d:
            cv2.line(out, (int(d["center_look"]), d["y_look"]),
                     (int(d["center_bot"]), y_bot), (0, 255, 0), 2)
        cv2.line(out, (w // 2, y_bot - 20), (w // 2, y_bot), (255, 255, 255), 2)

        info = d["info"]
        if info is None:
            self._label(out, "NO LANE", (0, 0, 255))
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

    def _label(self, img, text, color):
        cv2 = self._cv2
        cv2.rectangle(img, (0, 0), (img.shape[1], 18), (0, 0, 0), -1)
        cv2.putText(img, text, (4, 13), cv2.FONT_HERSHEY_SIMPLEX, 0.42, color, 1,
                    cv2.LINE_AA)
