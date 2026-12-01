"""The one place that reads the camera.

A background thread grabs frames, runs lane detection, draws the overlay and
JPEG-encodes it for the web page. Lane following reads the latest result
with latest(). Only one thing may open the camera, so everything else goes
through here.
"""

import json
import tempfile
import threading
import time
from pathlib import Path

import config
import topview

_lock = threading.Lock()
_state = {"id": 0, "time": 0.0, "lane": None, "jpeg": None, "frame": None, "birdseye": None}
_stream_wanted = 0.0      # monotonic time the camera video was last asked for
_birdseye_wanted = 0.0    # monotonic time the top-down view was last asked for
_overlay = None           # what the follower wants drawn on the video (set_overlay)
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


def set_overlay(info):
    """The follower's numbers for the video: a dict with error, p, i, d, correction, left, right
    (or None to draw nothing)."""
    global _overlay
    _overlay = info


def _draw_overlay(img, info):
    """What the PID wants, drawn big: an arrow and STEER LEFT / STEER RIGHT, which side of the lane
    centre the car is on, and the numbers and a bar along the bottom. info is None: draw nothing."""
    import cv2
    h, w = img.shape[:2]
    cv2.rectangle(img, (0, h - 34), (w, h), (0, 0, 0), -1)
    if info is None:
        return img
    font = cv2.FONT_HERSHEY_SIMPLEX
    corr = info["correction"]
    frac = max(-1.0, min(1.0, corr / max(config.MAX_CORRECTION, 1e-3)))
    # A positive correction speeds up the right wheel: the car turns LEFT. The arrow points that way.
    turn_left = corr > 0
    size = abs(frac)
    straight = abs(corr) < 0.5
    # green when the correction is small, red near the maximum
    color = (0, int(255 - 120 * size), int(60 + 195 * size)) if not straight else (0, 200, 0)
    # the arrow, in a dark panel below the lane label
    cv2.rectangle(img, (0, 20), (w, 82), (0, 0, 0), -1)
    cx, cy = w // 2, 50
    (tw, _), _ = cv2.getTextSize("STEER RIGHT", font, 0.6, 2)
    if straight:
        cv2.arrowedLine(img, (cx, cy + 14), (cx, cy - 14), color, 6, tipLength=0.5)
        label, label_x = "STRAIGHT", cx + 30
    else:
        # The arrow starts at the edge it points to and grows toward the middle; the words sit on the other side.
        length = int(30 + (w - tw - 40 - 30) * size)
        thick = int(4 + 4 * size)
        tip = min(0.6, 20.0 / length)
        if turn_left:
            cv2.arrowedLine(img, (8 + length, cy), (8, cy), color, thick, tipLength=tip)
            label, label_x = "STEER LEFT", w - tw - 6
        else:
            cv2.arrowedLine(img, (w - 8 - length, cy), (w - 8, cy), color, thick, tipLength=tip)
            label, label_x = "STEER RIGHT", 6
    cv2.putText(img, label, (label_x, cy + 7), font, 0.6, color, 2, cv2.LINE_AA)
    err = info["error"]
    where = "on the lane centre" if abs(err) < 0.02 else (
        f"car is {abs(err):.2f} lane RIGHT of centre" if err > 0 else f"car is {abs(err):.2f} lane LEFT of centre")
    cv2.putText(img, where, (6, 77), font, 0.4, (255, 255, 255), 1, cv2.LINE_AA)
    if not info.get("live", True):
        cv2.putText(img, "PREVIEW: wheels off", (w - 130, 33), font, 0.38, (0, 220, 255), 1, cv2.LINE_AA)
    text = (f"P {info['p']:+.1f} I {info['i']:+.1f} D {info['d']:+.1f}  "
            f"L {info['left']:.0f} R {info['right']:.0f}")
    cv2.putText(img, text, (4, h - 21), font, 0.4, (255, 255, 255), 1, cv2.LINE_AA)
    # The correction as a bar along the bottom, pointing the way the car turns.
    mid, y = w // 2, h - 9
    half = w // 2 - 6
    length = -int(half * frac)
    cv2.line(img, (6, y), (w - 6, y), (70, 70, 70), 1)
    cv2.line(img, (mid, y - 5), (mid, y + 5), (200, 200, 200), 1)
    if length:
        cv2.line(img, (mid, y), (mid + length, y), color, 5)
    cv2.putText(img, "turn left", (4, h - 12), font, 0.3, (170, 170, 170), 1, cv2.LINE_AA)
    cv2.putText(img, "turn right", (w - 56, h - 12), font, 0.3, (170, 170, 170), 1, cv2.LINE_AA)
    return img


def camera_ok():
    with _lock:
        return _state["jpeg"] is not None


def _loop():
    global _reset_track
    from camera import Camera
    from lane_detector import LaneDetector
    camera = Camera()
    if not camera.ok:
        return
    import cv2
    cv2.setNumThreads(1)     # on the 4-core board the camera's own image processing already uses the
                             # cores; OpenCV's worker threads just queue behind it (relative-colour step 20 -> 8 ms)
    from birdseye import BirdsEye
    detector = LaneDetector()
    birdseye = BirdsEye()
    previous_offset = 0
    last_draw = 0.0
    stats = {"n": 0, "t0": time.monotonic(), "detect": 0.0, "draw": 0.0, "since_read": 0.0}
    while True:
        try:
            frame = camera.read()
            if frame is None:
                time.sleep(0.1)
                continue
            t_read = time.monotonic()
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
            lane = detector.detect(frame, hue_offset=offset)
            t_detect = time.monotonic()

            # Publish what the follower needs NOW, before any drawing or JPEG
            # work, so lane following never waits on the page's video. The
            # video JPEG is replaced below; until then the old one stays.
            with _lock:
                _state["id"] += 1
                _state["time"] = t_detect
                _state["lane"] = lane
                _state["frame"] = frame
                now = time.monotonic()
                video_watched = now - _stream_wanted < 2.0
                top_watched = now - _birdseye_wanted < 2.0
                need_first_jpeg = _state["jpeg"] is None

            # The overlay and JPEGs are only for the page. Skip them when
            # nothing is watching (the first one is always made, so
            # camera_ok() turns true).
            jpeg = top = None
            draw_due = now - last_draw >= 1.0 / config.STREAM_FPS
            drew = need_first_jpeg or ((video_watched or top_watched) and draw_due)
            if drew:
                last_draw = now
                shown = detector.draw(frame) if config.SHOW_LANES else frame.copy()
                if top_watched:
                    top_img = topview.draw(birdseye.render(shown, detector), detector, birdseye,
                                           frame.shape[1], frame.shape[0], _overlay)
                    top_ok, top_buf = cv2.imencode(".jpg", top_img, [int(cv2.IMWRITE_JPEG_QUALITY), 60])
                    top = top_buf.tobytes() if top_ok else None
                shown = topview.draw_camera(shown, detector, frame.shape[1], frame.shape[0], _overlay)
                shown = _draw_overlay(shown, _overlay)
                ok, buf = cv2.imencode(".jpg", shown, [int(cv2.IMWRITE_JPEG_QUALITY), 60])
                jpeg = buf.tobytes() if ok else None
            t_draw = time.monotonic()
            with _lock:
                if jpeg is not None:
                    _state["jpeg"] = jpeg
                # A watched image keeps its last frame until the next redraw.
                if drew or not top_watched:
                    _state["birdseye"] = top

            # One line every 5 s: where each frame's time goes.
            stats["n"] += 1
            stats["detect"] += t_detect - t_read
            stats["draw"] += t_draw - t_detect
            stats["since_read"] += t_detect - t_read
            if t_draw - stats["t0"] >= 5.0:
                n = stats["n"]
                print(f"vision: {n / (t_draw - stats['t0']):.1f} fps | per frame ms: "
                      f"lane {1000 * stats['detect'] / n:.0f}, "
                      f"overlay+JPEG {1000 * stats['draw'] / n:.0f} | "
                      f"video {'watched' if video_watched else 'idle'}"
                      f"{', birdseye' if top_watched else ''}")
                stats.update(n=0, t0=t_draw, detect=0.0, draw=0.0, since_read=0.0)
        except Exception as exc:
            print(f"Camera read failed: {exc}")
            time.sleep(0.5)


def start():
    global _started
    if _started:
        return
    _started = True
    threading.Thread(target=_loop, name="vision", daemon=True).start()
