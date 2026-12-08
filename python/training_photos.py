"""Photos for training a lane network later.

While any mode is running, a background thread saves the raw camera picture
(no overlay) a couple of times a second into

    training_photos/<date-time>-<mode>/

next to python/. Pictures that look the same as the last one saved are
skipped, so a car standing still does not fill the folder. Nothing is ever
deleted: at TRAIN_PHOTO_MAX_MB saving stops until photos are copied off.

This only collects pictures. Lane finding still uses colour segmentation.
"""

import os
import shutil
import threading
import time

import config

FOLDER = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                      "training_photos")


def start(mode, stop_event):
    """Collect photos until stop_event or the returned event is set.

    Returns the event; set it when the run ends."""
    done = threading.Event()
    if config.TRAIN_PHOTOS:
        threading.Thread(target=_collect, args=(mode, stop_event, done),
                         name="training-photos", daemon=True).start()
    return done


def _folder_bytes(path):
    total = 0
    for root, _dirs, files in os.walk(path):
        for name in files:
            try:
                total += os.path.getsize(os.path.join(root, name))
            except OSError:
                pass
    return total


def _collect(mode, stop_event, done):
    # A failure here (full disk, no camera) must never disturb the run.
    try:
        _save_run(mode, stop_event, done)
    except Exception as exc:
        print(f"Training photos stopped: {exc}")


def _save_run(mode, stop_event, done):
    import cv2
    import vision

    os.makedirs(FOLDER, exist_ok=True)
    limit = config.TRAIN_PHOTO_MAX_MB * 1_000_000
    used = _folder_bytes(FOLDER)
    run_dir = os.path.join(FOLDER, f"{time.strftime('%Y%m%d-%H%M%S')}-{mode}")
    count = 0
    last_id = None
    last_small = None
    while not (stop_event.is_set() or done.is_set()):
        frame_id, frame = vision.latest_frame()
        if frame is not None and frame_id != last_id:
            last_id = frame_id
            small = cv2.resize(frame, (32, 24), interpolation=cv2.INTER_AREA)
            if last_small is None or cv2.absdiff(small, last_small).mean() >= config.TRAIN_PHOTO_MIN_CHANGE:
                ok, jpeg = cv2.imencode(".jpg", frame,
                                        [int(cv2.IMWRITE_JPEG_QUALITY), config.TRAIN_PHOTO_QUALITY])
                if ok:
                    if used + len(jpeg) > limit or shutil.disk_usage(FOLDER).free < 200_000_000:
                        print("Training photos: no more room. Copy training_photos/ off the car, "
                              "then delete it.")
                        break
                    os.makedirs(run_dir, exist_ok=True)
                    with open(os.path.join(run_dir, f"p{count:05d}.jpg"), "wb") as out:
                        out.write(jpeg.tobytes())
                    used += len(jpeg)
                    count += 1
                    last_small = small
        done.wait(config.TRAIN_PHOTO_PERIOD_S)
    if count:
        print(f"Training photos: saved {count} to {run_dir}")
