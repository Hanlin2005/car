"""Where the corner is, decided by a small trained network (corner_net.onnx).

The network looks at the bottom 60 % of the camera frame and answers, per frame:
  which way the course turns ahead (none / left / right), how far the lens is from the kink
  (cm), and the lane offset / heading the colour detector would have given for the frame.
Trained by train/cornernet/train.py on the tape-measured corner frames, the hand-push run to
the kink and the car's own recordings. Runs in OpenCV (cv2.dnn), no new package on the Pi.
"""

from pathlib import Path

import cv2
import numpy as np

import config

MODEL = Path(__file__).resolve().parent / "corner_net.onnx"
ROI_FRAC = 0.60          # the same crop train.py used
SIZE = (160, 72)         # width, height the network was trained on
DIST_SCALE, OFF_SCALE, HDG_SCALE = 100.0, 20.0, 0.5
NAMES = ("none", "left", "right")


class Reading:
    __slots__ = ("direction", "p", "distance_cm", "offset_cm", "heading", "probs", "ms")

    def __init__(self, direction, p, distance_cm, offset_cm, heading, probs, ms):
        self.direction = direction      # +1 right, -1 left, 0 none
        self.p = p                      # probability of that class
        self.distance_cm = distance_cm  # lens to kink (meaningful when direction != 0)
        self.offset_cm = offset_cm
        self.heading = heading
        self.probs = probs
        self.ms = ms

    def __repr__(self):
        return (f"{NAMES[(0, 2, 1)[self.direction]]} p{self.p:.2f} {self.distance_cm / 2.54:.0f} in "
                f"off {self.offset_cm:.1f} hdg {self.heading:.2f} ({self.ms:.1f} ms)")


class CornerNet:
    def __init__(self, path=MODEL):
        self._net = cv2.dnn.readNetFromONNX(str(path))
        self.last = None

    def read(self, frame):
        """Reading for a full BGR camera frame."""
        t0 = cv2.getTickCount()
        h = frame.shape[0]
        roi = frame[int(round(h * (1 - ROI_FRAC))):]
        blob = cv2.dnn.blobFromImage(roi, 1 / 255.0, SIZE)     # BGR, resized (INTER_LINEAR; trained INTER_AREA)
        self._net.setInput(blob)
        threads = int(getattr(config, "CORNER_NET_THREADS", 1))
        if threads > 1:
            cv2.setNumThreads(threads)
        try:
            out = self._net.forward()[0]
        finally:
            if threads > 1:
                cv2.setNumThreads(1)
        logits = out[:3] - out[:3].max()
        probs = np.exp(logits); probs /= probs.sum()
        k = int(probs.argmax())
        direction = (0, -1, 1)[k]
        ms = (cv2.getTickCount() - t0) * 1000.0 / cv2.getTickFrequency()
        self.last = Reading(direction, float(probs[k]), float(out[3]) * DIST_SCALE,
                            float(out[4]) * OFF_SCALE, float(out[5]) * HDG_SCALE, probs, ms)
        return self.last
