#!/usr/bin/env python3
"""Save camera photos from the car, for training the obstacle model.

Run on the Mac while moving the box around:  python3 yolo/capture.py
Ctrl+C stops. It only reads pictures and never drives, and it stops by itself if a
driving mode is on (asking for pictures could otherwise keep that mode alive).
"""
import argparse
import json
import time
import urllib.request
from pathlib import Path

parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
parser.add_argument("--car", default="http://10.194.133.68:8080")
parser.add_argument("--count", type=int, default=300, help="photos to take")
parser.add_argument("--every", type=float, default=1.0, help="seconds between photos")
parser.add_argument("--out", type=Path, default=Path(__file__).parent / "photos")
args = parser.parse_args()


def get(path):
    with urllib.request.urlopen(args.car + path, timeout=5) as reply:
        return reply.read()


args.out.mkdir(parents=True, exist_ok=True)
session = time.strftime("%m%d-%H%M%S")
saved = 0
try:
    while saved < args.count:
        running = json.loads(get("/status")).get("running")
        if running:
            print(f'The car is running "{running}". Press Stop on the page, then run this again.')
            break
        (args.out / f"{session}-{saved:04d}.jpg").write_bytes(get("/raw.jpg"))
        saved += 1
        print(f"\r{saved}/{args.count} photos. Keep moving the box.", end="", flush=True)
        time.sleep(args.every)
except KeyboardInterrupt:
    pass
except OSError as error:
    print(f"\nCannot reach the car at {args.car}: {error}")
print(f"\nSaved {saved} photos in {args.out}")
