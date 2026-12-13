"""Run the exported corner network over a recorded run (or any folder of frames) and print one line
per frame: the network's class/probability/distance next to what the log knew (odometry travel,
the geometry's sighting). Pure OpenCV, so the same thing runs on the Pi.

  python replay.py ../../../car-data/runs/drive-20261212-012503 [--every 3] [--model ../../python/corner_net.onnx]
  python replay.py cal                    # the measured frames: prints truth vs network
"""
import argparse
import csv
import glob
import os
import sys

import cv2

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "python"))
import types
sys.modules.setdefault("config", types.SimpleNamespace(CORNER_NET_THREADS=1))
import corner_net  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("folder")
    ap.add_argument("--every", type=int, default=1)
    ap.add_argument("--model", default=os.path.join(HERE, "..", "..", "python", "corner_net.onnx"))
    a = ap.parse_args()
    net = corner_net.CornerNet(a.model)
    log = {}
    lp = os.path.join(a.folder, "log.csv")
    end = None
    if os.path.exists(lp):
        rows = list(csv.DictReader(open(lp, newline="")))
        log = {r["file"]: r for r in rows}
        tr = [float(r["left_dist"]) for r in rows if r.get("left_dist")]
        end = max(tr) if tr else None
    truth = {}
    tp = os.path.join(a.folder, "truth.csv")
    if os.path.exists(tp):
        for line in open(tp):
            parts = line.strip().split(",")
            if len(parts) >= 3 and parts[2].endswith(".jpg"):
                truth[parts[2]] = float(parts[1])
    files = sorted(glob.glob(os.path.join(a.folder, "*.jpg")))[::a.every]
    tot = 0.0
    for f in files:
        fr = cv2.imread(f)
        if fr is None:
            continue
        r = net.read(fr); tot += r.ms
        name = os.path.basename(f)
        extra = ""
        row = log.get(name)
        if row is not None:
            if end is not None and row.get("left_dist"):
                extra += f" travel-left {end - float(row['left_dist']):5.1f} cm"
            if row.get("corner_seen_cm"):
                extra += f" geometry {float(row['corner_seen_cm']):5.1f} cm dir {row['corner_seen_dir']}"
        if name in truth:
            extra += f" truth {truth[name]:5.1f} cm"
        print(f"{name:14s} {r!r}{extra}")
    print(f"mean {tot / max(len(files), 1):.1f} ms per frame")


if __name__ == "__main__":
    main()
