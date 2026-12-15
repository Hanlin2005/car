"""Lidar test: prints the distance to the front, back, left and right
continuously. Run it from the web page: pick "Lidar test", press Run.
"""

import time

import config
from lidar import lidar
_last_warning = 0.0


def _fmt(cm):
    return "  ---  " if cm == float("inf") else f"{cm:5.0f} cm"


def _warn(message):
    global _last_warning
    if time.time() - _last_warning > 3:
        print(message)
        _last_warning = time.time()


def loop():
    s = lidar.stats
    _, scan = lidar.scan()
    if not s["live"]:
        _warn(s["error"] or "Lidar scan is stale")
    elif not s["aligned"]:
        _warn(f"{len(scan)} live points in sensor coordinates. Mount alignment has not been set.")
    else:
        o = lidar.read()
        print(f"{len(scan)} points | car corridor {_fmt(o.front)}")

    time.sleep(0.2)
