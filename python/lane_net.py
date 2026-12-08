"""Which pixels are tape, decided by a small trained network (lane_net.onnx).

Used by lane_detector.py in place of the colour ranges. It runs in OpenCV, so the Pi needs
no new package. Trained by yolo/train.py on pictures from this car and track, with the tape
repainted in random colours so any colour is found. After a new camera, camera angle or
floor, record new pictures and train it again.
"""

from pathlib import Path

import cv2
import numpy as np

import config

MODEL = Path(__file__).resolve().parent / "lane_net.onnx"
SIZE = (320, 128)          # width, height the network was trained on


class LaneNet:
    def __init__(self, path=MODEL):
        self._net = cv2.dnn.readNetFromONNX(str(path))

    def tape(self, roi):
        """Mask (0 or 255) of tape of any colour, the same size as the lane region `roi` (BGR)."""
        h, w = roi.shape[:2]
        blob = cv2.dnn.blobFromImage(roi, 1 / 255.0, SIZE)     # BGR, resized
        self._net.setInput(blob)
        floor, tape = (cv2.resize(s, (w, h), interpolation=cv2.INTER_LINEAR)
                       for s in self._net.forward()[0])
        return ((tape > floor) * 255).astype(np.uint8)

    def masks(self, roi):
        """The tape split into the two groups the lane code knows: (other colours, yellow-green).

        The network does not care about colour, so this is decided afterwards from the
        picture: each tape pixel goes with the majority of the coloured tape around it.
        Pink, red, orange, blue, purple, white and black all land in the first group.
        """
        tape = self.tape(roi)
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        low, high = config.LANE_NET_YELLOW_HUES
        coloured = (tape > 0) & (hsv[:, :, 1] > 35) & (hsv[:, :, 2] > 40)
        yellow = coloured & (hsv[:, :, 0] >= low) & (hsv[:, :, 0] <= high)
        votes = cv2.boxFilter(yellow.astype(np.float32), -1, (15, 15))
        voters = cv2.boxFilter(coloured.astype(np.float32), -1, (15, 15))
        second = (tape > 0) & (votes > 0.5 * voters)
        return (((tape > 0) & ~second) * 255).astype(np.uint8), (second * 255).astype(np.uint8)
