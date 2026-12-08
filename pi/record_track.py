#!/usr/bin/env python3
"""Save camera photos of the track while you push the car by hand. Runs on the Pi.

    python3 record_track.py             until Ctrl-C (or 600 photos)
    python3 record_track.py --count 1   one photo, to check the camera's aim

Only the camera is used: no motor or servo. Close the car app first, it holds the camera.
The pictures are taken the way the lane detector sees them (320x240, turned 180).
"""

import argparse
import glob
import subprocess
import time
from pathlib import Path

import cv2
import numpy as np

SIZE = (320, 240)
SATURATION = 80          # as CAMERA_SATURATION in car/python/config.py
EVERY_S = 0.5
MIN_CHANGE = 3.0         # mean grey-level change; below this the car has not moved


def open_camera():
    found = sorted(glob.glob("/dev/v4l/by-id/*-video-index0"))
    device = found[0] if found else 0
    cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, SIZE[0])
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, SIZE[1])
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    if not cap.isOpened():
        raise SystemExit("Cannot open the camera. Is it plugged in, and is the car app closed?")
    for control in ("exposure_dynamic_framerate=0", f"saturation={SATURATION}"):
        try:
            subprocess.run(["v4l2-ctl", "-d", str(device), f"--set-ctrl={control}"],
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=3)
        except (OSError, subprocess.SubprocessError):
            pass
    return cap


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--count", type=int, default=600)
    args = parser.parse_args()

    out = Path.home() / "track-photos" / time.strftime("%m%d-%H%M%S")
    cap = open_camera()
    for _ in range(30):              # let the exposure settle
        cap.read()
    out.mkdir(parents=True, exist_ok=True)

    saved, last_grey, next_at = 0, None, 0.0
    print("Push the car slowly along the track. Ctrl-C when done.")
    try:
        while saved < args.count:
            ok, frame = cap.read()   # read every frame so the next one saved is fresh
            if not ok:
                raise SystemExit("\nThe camera stopped sending pictures.")
            if time.monotonic() < next_at:
                continue
            frame = cv2.rotate(frame, cv2.ROTATE_180)
            grey = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY).astype(np.int16)
            if last_grey is not None and np.abs(grey - last_grey).mean() < MIN_CHANGE:
                continue
            cv2.imwrite(str(out / f"{saved:04d}.jpg"), frame, [cv2.IMWRITE_JPEG_QUALITY, 95])
            saved, last_grey, next_at = saved + 1, grey, time.monotonic() + EVERY_S
            print(f"\r{saved} photos", end="", flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        cap.release()
    print(f"\nSaved {saved} photos in {out}")


if __name__ == "__main__":
    main()
