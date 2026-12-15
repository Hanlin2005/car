"""The one place that reads the camera.

A background thread grabs frames, runs lane detection, draws the overlay and
JPEG-encodes it for the web page. Lane following reads the latest result
with latest(). Only one thing may open the camera, so everything else goes
through here.
"""

import json
import math
import tempfile
import copy
import queue
import threading
import time
from pathlib import Path

import config
import birdseye
import lanepath
from motionmap import inertial
from startup_view import lane_coverage

_lock = threading.Lock()
_lane_hint = {"pos": None, "lane": None, "side": None, "t": 0.0}  # position in lane widths, the planner's lane ID,
                                                                  # and which boundary a lone line is (+1 right, -1 left, None = unknown)


def latest_middle():
    """The middle of the white lines for the planner's lane: {time, lane, quality, look}, or None.
    look is the point to steer at, (cm right, cm ahead) of the camera, or None."""
    with _lock:
        return _state.get("middle")


def latest_bend():
    """The lane middle laid down on the wheel-and-gyro map (bend_path.BendPath.update) for the planner's
    lane, plus {time, lane, odometer}: the (wheel cm, gyro yaw) its points are placed for. Or None."""
    with _lock:
        return _state.get("bend")


def set_lane_hint(pos, tracking_lane=None, side=None):
    """Tell the detector where the car is across the course (lane widths from the left edge), or
    None. Fresh for 0.5 s. Used to break the tie when only one tape colour is in view."""
    with _lock:
        _lane_hint["pos"] = None if pos is None else float(pos)
        _lane_hint["lane"] = tracking_lane
        _lane_hint["side"] = side
        _lane_hint["t"] = time.monotonic()
_state = {"id": 0, "time": 0.0, "lane": None, "jpeg": None, "frame": None,
          "birdseye": None, "tapemap": None, "obstacles": [], "obstacle_mask": None,
          "obstacle_debug": {}, "color_preview": None, "brightness": None, "brightness_time": 0.0,
          "scene": None, "obstacle_memory": (), "lidar_map": ()}
_stream_wanted = 0.0      # monotonic time the camera video was last asked for
_birdseye_wanted = 0.0    # monotonic time the top-down view was last asked for
_map_wanted = 0.0         # the same for the tape map
_map_clear = False
_mask_wanted = 0.0        # monotonic time the obstacle mask preview was last asked for
_color_preview_wanted = 0.0
_started = False
_reset_track = False
_calibration_lock = threading.Lock()
_calibration_path = Path(__file__).resolve().parents[1] / "hue-calibration.json"


def _validate_calibration(enabled, offset):
    if type(enabled) is not bool or type(offset) is not int or not -90 <= offset <= 90:
        raise ValueError("Expected a toggle and a hue offset from -90 to 90.")
    return {"enabled": enabled, "offset": offset}


def _load_calibration():
    try:
        saved = json.loads(_calibration_path.read_text(encoding="utf-8"))
        return _validate_calibration(saved["enabled"], saved["offset"])
    except FileNotFoundError:
        pass
    except (OSError, ValueError, KeyError, TypeError) as exc:
        print(f"Could not load hue calibration: {exc}")
    return {"enabled": False, "offset": 0}


_calibration = _load_calibration()


def hue_calibration():
    with _calibration_lock:
        return _calibration.copy()


def set_hue_calibration(enabled, offset):
    global _calibration
    settings = _validate_calibration(enabled, offset)
    with _calibration_lock:
        if settings != _calibration:
            temp_path = None
            try:
                with tempfile.NamedTemporaryFile(
                    mode="w", encoding="utf-8", dir=_calibration_path.parent,
                    prefix=".hue-calibration-", delete=False,
                ) as stream:
                    temp_path = Path(stream.name)
                    json.dump(settings, stream)
                temp_path.replace(_calibration_path)
            finally:
                if temp_path is not None:
                    temp_path.unlink(missing_ok=True)
            _calibration = settings
        return _calibration.copy()


def reset_lane_track():
    """Forget the lines followed last frame. The next frame locks onto the lane ahead."""
    global _reset_track
    with _lock:
        _reset_track = True


def camera_brightness():
    with _lock:
        return _state["brightness"] if time.monotonic() - _state["brightness_time"] < 1.0 else None


def set_obstacle_memory(boxes, lidar_map=()):
    with _lock:
        _state["obstacle_memory"] = boxes
        _state["lidar_map"] = lidar_map


def latest_scene():
    with _lock:
        scene = _state["scene"]
        if scene is None or time.monotonic() - scene["t"] >= 1.0:
            return None
        return {**scene, "remembered_objects": _state["obstacle_memory"], "lidar_map": _state["lidar_map"]}


def _scene_geometry(detector, obstacles, frame, captured_at):
    """Camera-relative locations in centimeters, with +x right and +z forward."""
    h, w = frame.shape[:2]
    horizon = detector.horizon_row
    if horizon is None:
        horizon = config.LANE_HORIZON_FRAC * h
    lane_px = detector.lane_width_px or config.LANE_DEFAULT_WIDTH_FRAC * w
    pose = birdseye.camera_pose(w, h, horizon, lane_px)
    debug = detector.debug
    lane = debug.get("lane")
    from lane_detector import lane_pair
    lc, rc = lane_pair(lane if lane is not None else 0)
    candidates = [(debug.get("left"), lc), (debug.get("right"), rc)]
    candidates.extend((line, "red") for line in debug.get("left_extra", ()))
    candidates.extend((line, "yellow") for line in debug.get("right_extra", ()))
    lines = []
    seen = set()
    if pose is not None:
        for line, color in candidates:
            if line is None or id(line) in seen:
                continue
            seen.add(id(line))
            # 2026-12-09: the traced bend beyond the straight fit, when there is one
            samples = getattr(line, 'curve_points', ()) or line.points or ((line.y_bottom, line.x_at(line.y_bottom)),
                                      (line.y_top, line.x_at(line.y_top)))
            points = [point for y, x in samples
                      if (point := detector._to_floor(x, y, w, h, pose)) is not None
                      and 0 < point[1] <= config.BIRDSEYE_RANGE_CM]
            if len(points) >= 2:
                lines.append({"color": color, "points": points})
    lines.sort(key=lambda line: line["points"][0][0])
    info = debug.get("info")
    lane_guides = []
    if info is not None:
        for index, geometry in info.lane_map.items():
            angle = geometry.angle
            center = geometry.center_cm
            points = [[(center + (z + config.LANE_REF_BEHIND_CAMERA_CM) * math.sin(angle))
                       / math.cos(angle), z]
                      for z in (0, min(65, config.BIRDSEYE_RANGE_CM))]
            lane_guides.append({"index": index, "observed": geometry.observed, "points": points})
    objects = sorted([[obj.lateral_cm, obj.forward_cm] for obj in obstacles
                      if obj.lateral_cm is not None and obj.forward_cm is not None
                      and 0 < obj.forward_cm <= config.BIRDSEYE_RANGE_CM])
    return {"t": captured_at, "lines": lines, "lanes": lane_guides, "objects": objects,
            "lane_coverage": lane_coverage(info, obstacles, w, h),
            "tape_css": {k: v[1] for k, v in getattr(config, "TAPE_DISPLAY", {}).items()},
            "range": config.BIRDSEYE_RANGE_CM,
            "car": [config.CAR_WIDTH_CM, config.CAR_LENGTH_CM]}


def latest():
    """Return (frame_id, frame_time, lane_info_or_None, jpeg_bytes_or_None)."""
    with _lock:
        return _state["id"], _state["time"], _state["lane"], _state["jpeg"]


def latest_frame():
    """The raw camera frame (no overlay) with its id, for recording."""
    with _lock:
        return _state["id"], _state["frame"]


def latest_stream():
    """The newest overlay JPEG for the page's video. Asking keeps it being drawn."""
    global _stream_wanted
    with _lock:
        _stream_wanted = time.monotonic()
        return _state["jpeg"]


def latest_birdseye():
    """The newest top-down view JPEG, or None. Asking keeps it being drawn."""
    global _birdseye_wanted
    with _lock:
        _birdseye_wanted = time.monotonic()
        return _state["birdseye"]


def latest_tapemap():
    """The newest tape-map JPEG. Asking for it keeps it being drawn."""
    global _map_wanted
    with _lock:
        _map_wanted = time.monotonic()
        return _state["tapemap"]


def clear_tapemap():
    global _map_clear
    with _lock:
        _map_clear = True


def latest_obstacles():
    """(frame_time, obstacles nearest first) from the newest frame."""
    with _lock:
        return _state["time"], _state["obstacles"]


def obstacle_debug():
    """Why the last frame's blobs were kept or dropped (for /status)."""
    with _lock:
        return dict(_state["obstacle_debug"])


def latest_obstacle_mask():
    """The newest obstacle-mask preview JPEG, or None. Asking keeps it being drawn."""
    global _mask_wanted
    with _lock:
        _mask_wanted = time.monotonic()
        return _state["obstacle_mask"]


def latest_color_preview():
    """Keep the calibration preview active while the browser is reading it."""
    global _color_preview_wanted
    with _lock:
        _color_preview_wanted = time.monotonic()
        return _state["color_preview"]


def camera_ok():
    with _lock:
        return _state["jpeg"] is not None


def _draw_views(cv2, birdseye, job):
    """The page's pictures for one frame: {_state key: JPEG bytes}."""
    frame, detector, obstacles, lane, model, top_watched, mask_watched, color_watched = job
    def jpeg(image, quality=None):
        ok, buf = cv2.imencode(".jpg", image, [] if quality is None else [int(cv2.IMWRITE_JPEG_QUALITY), quality])
        return buf.tobytes() if ok else None
    views = {}
    if mask_watched:
        views["obstacle_mask"] = jpeg(obstacles.preview(frame), 60)
    if color_watched:
        preview = cv2.convertScaleAbs(frame, alpha=0.2)
        if detector.debug is not None:
            roi = preview[detector.debug["roi_top"]:]
            for mask_name, color in (("left_mask", "red"), ("right_mask", "yellow")):
                roi[detector.debug[mask_name] > 0] = config.TAPE_DISPLAY[color][2]
        if obstacles.mask is not None:
            preview[obstacles.mask > 0] = (0, 140, 255)
        views["color_preview"] = jpeg(preview)
    shown = detector.draw(frame) if config.SHOW_LANES else frame.copy()
    if config.SHOW_OBSTACLES:
        shown = obstacles.draw(shown)
    plan = lanepath.current() if config.PLAN_SHOW else None
    if top_watched:
        # Warped before the camera-only overlays (path, aim, text)
        # go on; the top-down view draws its own: the fitted lane
        # lines carried to the car, then the planned path and aim.
        top_img = birdseye.render(shown, detector)
        lanepath.draw_lane_lines(top_img, detector, birdseye, frame.shape[1], frame.shape[0], lane)
        views["birdseye"] = jpeg(lanepath.draw_birdseye(top_img, plan, birdseye), 60)
    if plan is not None:
        shown = lanepath.draw_camera(shown, plan, detector)
    shown = lanepath.draw_hud(shown, plan, lane, detector)
    shown = lanepath.draw_steer(shown, plan)
    if config.LANE_MODEL_ON_CAMERA and model is not None:
        shown = model.draw(cv2, shown)
    views["jpeg"] = jpeg(shown, 60)
    return views


def _draw_loop(cv2, birdseye, jobs, stats):
    """Draw the newest handed-over frame, off the camera loop."""
    failed = False
    while True:
        job = jobs.get()
        started = time.monotonic()
        try:
            views = _draw_views(cv2, birdseye, job)
            with _lock:
                _state.update({key: value for key, value in views.items() if value is not None})
        except Exception as exc:
            if not failed:
                failed = True
                import traceback
                print(f"Drawing the video failed: {exc}\n" + traceback.format_exc().rstrip())
        stats["drawn"] += 1
        stats["draw"] += time.monotonic() - started


def _loop():
    global _reset_track, _map_clear
    from camera import Camera
    from lane_detector import LaneDetector
    from obstacle_detector import ObstacleDetector
    camera = Camera()
    if not camera.ok:
        return
    import cv2
    cv2.setNumThreads(1)     # on the 4-core board the camera's own image processing already uses the
                             # cores; OpenCV's worker threads just queue behind it (relative-colour step 20 -> 8 ms)
    from birdseye import BirdsEye
    from lane_tracker import LaneTracker
    from middle_line import MiddleLine
    middle_line = MiddleLine()
    from bend_path import BendPath
    bends, bends_failed = BendPath(), False
    from turn_memory import TurnMemory, floor_pose
    import corner
    import numpy as np
    import car_link
    from tapemap import TapeMap
    tapes = TapeMap()
    lane_tracker = LaneTracker(config.LANE_WIDTH_TRUE_CM, config.PURE_PURSUIT_LOOKAHEAD_CM)
    turn_memory = TurnMemory()
    map_failed = False
    last_map = 0.0
    from lane_model import LaneModel
    from tape_lines import TapeLines, FrameLines
    tape_lines, lines_failed = TapeLines(), False
    frame_lines, frame_lines_failed = FrameLines(), False
    model, model_failed = LaneModel(), False
    detector = LaneDetector()
    obstacles = ObstacleDetector()
    birdseye = BirdsEye()
    previous_offset = 0
    last_draw = 0.0
    last_brightness = 0.0
    last_scene = 0.0
    path_lane = None
    stats = {"n": 0, "t0": time.monotonic(), "detect": 0.0, "obst": 0.0,
             "draw": 0.0, "drawn": 0, "since_read": 0.0}
    jobs = queue.Queue(maxsize=1)
    threading.Thread(target=_draw_loop, args=(cv2, birdseye, jobs, stats), daemon=True).start()
    while True:
        try:
            frame = camera.read()
            if frame is None:
                time.sleep(0.1)
                continue
            t_read = time.monotonic()
            if t_read - last_brightness >= 0.2:
                # Sample the upper half of the raw image, away from the brightest
                # part of the headlight beam on the floor immediately ahead.
                upper = frame[:frame.shape[0] // 2:4, ::4]
                brightness = cv2.mean(cv2.cvtColor(upper, cv2.COLOR_BGR2GRAY))[0]
                with _lock:
                    _state["brightness"] = brightness
                    _state["brightness_time"] = t_read
                last_brightness = t_read
            with _lock:
                do_reset = _reset_track
                _reset_track = False
            calibration = hue_calibration()
            offset = calibration["offset"] if calibration["enabled"] else 0
            if offset != previous_offset:
                detector = LaneDetector()
                previous_offset = offset
            elif do_reset:
                detector.reset_track()
            with _lock:
                hint_fresh = time.monotonic() - _lane_hint["t"] < 0.5
                hint = _lane_hint["pos"] if hint_fresh else None
                tracking_lane = _lane_hint["lane"] if hint_fresh else None
                side_hint = _lane_hint["side"] if hint_fresh else None
            detector.expected_pos = hint
            detector.expected_side = side_hint
            lane = detector.detect(frame, hue_offset=offset)
            t_detect = time.monotonic()
            found = obstacles.detect(frame, detector, lane=lane)
            t_obst = time.monotonic()
            inertial.observe(lane, found, t_obst)
            scene = None
            if t_read - last_scene >= 0.10:
                scene = _scene_geometry(detector, found, frame, t_read)
                last_scene = t_read

            # Publish what the controller needs NOW, before any drawing or JPEG
            # work, so lane following never waits on the page's video. The
            # video JPEG is replaced below; until then the old one stays.
            with _lock:
                _state["id"] += 1
                _state["time"] = t_obst
                _state["lane"] = lane
                _state["obstacles"] = found
                _state["obstacle_debug"] = obstacles.debug
                _state["frame"] = frame
                now = time.monotonic()
                video_watched = now - _stream_wanted < 2.0
                top_watched = now - _birdseye_wanted < 2.0
                mask_watched = now - _mask_wanted < 2.0
                color_watched = now - _color_preview_wanted < 2.0
                need_first_jpeg = _state["jpeg"] is None

            # The tape map is only for the page too, but it has to follow every frame to keep its memory.
            # Its own errors must not stop the lane being published.
            try:
                with _lock:
                    if _map_clear:
                        tapes.clear()
                        lane_tracker.clear()
                        turn_memory.clear()
                        tape_lines.clear()
                        frame_lines.clear()
                        bends.clear()
                        _map_clear = False
                    map_watched = now - _map_wanted < 2.0
                if do_reset:
                    lane_tracker.clear()
                    turn_memory.clear()
                    tape_lines.clear()
                    frame_lines.clear()
                    bends.clear()
                tapes.move(car_link.telemetry, inertial.yaw(now), now)
                debug = detector.debug
                if debug is not None:
                    tapes.see(np, (debug["left_mask"], debug["right_mask"]), debug["roi_top"],
                              frame.shape[1], frame.shape[0], (detector.horizon_row, detector.lane_width_px))
                else:
                    tapes.now_seen.clear()
                if scene is not None:
                    # The white lines. From the newest frame when WHITE_LINES_FROM_FRAME; the map's squares and
                    # splines (slower to appear) are then only worked out for the white-line steering.
                    direct = config.WHITE_LINES_FROM_FRAME and config.FLOOR_POSE and not frame_lines_failed
                    traces = []
                    if not direct:
                        traces = tapes.traces(cv2, np)
                        # Kept between frames as splines. A failure falls back to the raw traces.
                        if config.TAPE_LINES_SPLINE and not tapes.note and not lines_failed:
                            try:
                                traces = tape_lines.update(traces, tapes.camera(), tapes.driven)
                            except Exception as exc:
                                lines_failed = True
                                print(f"Spline tape lines stopped working: {exc!r}")
                    shown_lines = traces
                    if direct:
                        try:
                            h, w = frame.shape[:2]
                            masks = None if debug is None else (debug["left_mask"], debug["right_mask"])
                            shown_lines = frame_lines.update(
                                cv2, np, masks, None if debug is None else debug["roi_top"], w, h,
                                floor_pose(w, h), tapes.camera(), tapes.driven)
                        except Exception as exc:
                            frame_lines_failed = True
                            print(f"Frame tape lines stopped working: {exc!r}")
                    if config.LANE_MODEL_SHOW:
                        scene["tape_traces"] = shown_lines
                    geometry = lane.lane_map.get(tracking_lane) if lane else None
                    seed = (-geometry.center_cm, -geometry.angle) if geometry and geometry.observed else None
                    pose = None if tapes.note else tapes.camera()
                    scene["tracked_lane"] = lane_tracker.update(
                        tracking_lane, pose, shown_lines,
                        tapes.fresh_points() if tracking_lane is not None else (), seed, now, tapes.driven)
                    if path_lane != tracking_lane:
                        middle_line.clear()
                        bends.clear()
                        path_lane = tracking_lane
                    bend = None
                    if tracking_lane is None or pose is None:
                        middle_line.clear()
                        bends.clear()
                        middle = None
                    else:
                        # 2026-12-10: the aim follows the white lines the page shows (shown_lines: from the
                        # newest frame when direct), not the map's slower splines.
                        fresh = frame_lines.fresh if direct else tapes.fresh_points()
                        middle = middle_line.update(shown_lines, fresh, config.LANE_WIDTH_TRUE_CM,
                                                    getattr(config, "WHITE_LINE_LOOKAHEAD_CM",
                                                            config.PURE_PURSUIT_LOOKAHEAD_CM))
                        # 2026-12-10: the lane middle laid on the map, followed through bends (bend_path.py).
                        if config.BEND_PATH and not bends_failed:
                            try:
                                bend = bends.update(shown_lines, fresh, pose, config.LANE_WIDTH_TRUE_CM, tapes.driven, now)
                            except Exception as exc:
                                bends_failed = True
                                bends.clear()
                                print(f"Bend path stopped working: {exc!r}")
                    if bend is not None:
                        scene["bend_path"] = {key: bend[key] for key in ("points", "observed", "active", "direction")}
                    with _lock:
                        _state["middle"] = None if middle is None else {**middle, "time": now, "lane": tracking_lane}
                        _state["bend"] = None if bend is None else {**bend, "time": now, "lane": tracking_lane,
                                                                    "odometer": tapes.odometer()}
                    sight = None
                    if tracking_lane is not None and pose is not None and debug is not None:
                        h, w = frame.shape[:2]
                        sight = corner.find(cv2, np, (debug["left_mask"], debug["right_mask"]),
                                            debug["roi_top"], w, h, floor_pose(w, h), range_cm=90.0)
                    scene["mapped_turn"] = turn_memory.update(tracking_lane, pose, sight, seed, now, tapes.driven)
                if map_watched and now - last_map >= 0.2:
                    last_map = now
                    m_ok, m_buf = cv2.imencode(".jpg", tapes.render(cv2, np), [int(cv2.IMWRITE_JPEG_QUALITY), 70])
                    with _lock:
                        _state["tapemap"] = m_buf.tobytes() if m_ok else None
            except Exception as exc:
                if not map_failed:
                    map_failed = True
                    print(f"Tape map stopped working: {exc!r}")

            if scene is not None:
                with _lock:
                    _state["scene"] = scene

            # The original Kalman overlay can still be drawn on the raw camera view.
            if config.LANE_MODEL_SHOW and config.LANE_MODEL_ON_CAMERA and not model_failed:
                try:
                    model.update(car_link.telemetry, inertial.yaw(time.monotonic()), time.monotonic(),
                                 detector.debug, frame.shape[1], frame.shape[0], lane)
                except Exception as exc:
                    model_failed = True
                    print(f"Lane model stopped working: {exc!r}")

            # The overlay and JPEGs are only for the page, so they are made on their own thread
            # (2026-12-10: drawing them here took up to 200 ms a frame and held the next lane
            # reading back). A frame is handed over only when that thread is free; skipped otherwise.
            watched = video_watched or top_watched or mask_watched or color_watched
            if (need_first_jpeg or (watched and now - last_draw >= 1.0 / config.STREAM_FPS)) and jobs.empty():
                last_draw = now
                # Shallow copies: detect() gives these new masks and results each frame rather
                # than changing the old ones, so the copies keep describing this frame.
                jobs.put((frame, copy.copy(detector), copy.copy(obstacles), lane,
                          None if model_failed else copy.copy(model),
                          top_watched, mask_watched, color_watched))
            with _lock:
                # A view nobody is watching is dropped, so it is never shown stale later.
                if not mask_watched:
                    _state["obstacle_mask"] = None
                if not color_watched:
                    _state["color_preview"] = None
                if not top_watched:
                    _state["birdseye"] = None
            t_draw = time.monotonic()

            # One line every 5 s: where each frame's time goes.
            stats["n"] += 1
            stats["detect"] += t_detect - t_read
            stats["obst"] += t_obst - t_detect
            stats["since_read"] += t_obst - t_read
            if t_draw - stats["t0"] >= 5.0:
                n = stats["n"]
                print(f"vision: {n / (t_draw - stats['t0']):.1f} fps | per frame ms: "
                      f"lane {1000 * stats['detect'] / n:.0f}, "
                      f"obstacles {1000 * stats['obst'] / n:.0f}, "
                      f"video drawn {stats['drawn'] / (t_draw - stats['t0']):.1f}/s, "
                      f"{1000 * stats['draw'] / max(stats['drawn'], 1):.0f} ms each on its own thread | "
                      f"frame read -> lane published {1000 * stats['since_read'] / n:.0f} ms | "
                      f"video {'watched' if video_watched else 'idle'}"
                      f"{', birdseye' if top_watched else ''}{', mask' if mask_watched else ''}")
                stats.update(n=0, t0=t_draw, detect=0.0, obst=0.0, draw=0.0, drawn=0, since_read=0.0)
        except Exception as exc:
            import traceback
            # One print: stdout is what the page's log shows (docker logs get NUL-corrupted).
            print(f"Camera read failed: {exc}\n" + traceback.format_exc().rstrip())
            time.sleep(0.5)


def start():
    global _started
    if _started:
        return
    _started = True
    threading.Thread(target=_loop, name="vision", daemon=True).start()
