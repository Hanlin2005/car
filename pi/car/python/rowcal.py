"""Recorded (image row, real distance) pairs for the camera distance calibration.

The page's "Distance calibration" panel lets you drag a line to the bottom edge of an
object on the camera view, type how far away the object really is, and record the pair.
The pairs are saved here (row-distance-points.json next to the app) so they survive a
restart and can be read back to refit config.OBSTACLE_POSE.
"""

import json
import os
import threading

_lock = threading.Lock()
_PATH = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "row-distance-points.json")


def load():
    with _lock:
        try:
            with open(_PATH) as f:
                data = json.load(f)
        except (OSError, ValueError):
            return []
    return data if isinstance(data, list) else []


def save(points):
    """Keep only well-formed pairs: {'row': 0..240, 'cm': > 0}."""
    clean = []
    for p in points if isinstance(points, list) else []:
        try:
            row, cm = float(p["row"]), float(p["cm"])
        except (KeyError, TypeError, ValueError):
            continue
        if 0 <= row <= 240 and 0 < cm < 2000:
            clean.append({"row": row, "cm": cm, "t": p.get("t")})
    with _lock:
        tmp = _PATH + ".tmp"
        with open(tmp, "w") as f:
            json.dump(clean, f, indent=1)
        os.replace(tmp, _PATH)
    return clean


def csv_text():
    lines = ["row,real_cm"] + [f"{p['row']:g},{p['cm']:g}" for p in load()]
    return "\n".join(lines) + "\n"
