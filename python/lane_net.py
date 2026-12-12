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
        self._classes = None     # 3-score model: last frame's class per pixel (0 floor, 1 pink, 2 neon)

    def tape(self, roi):
        """Mask (0 or 255) of tape of any colour, the same size as the lane region `roi` (BGR)."""
        h, w = roi.shape[:2]
        blob = cv2.dnn.blobFromImage(roi, 1 / 255.0, SIZE)     # BGR, resized
        self._net.setInput(blob)
        # 2026-12-10: the rest of vision runs OpenCV on one thread (vision.py); the network alone gets
        # LANE_NET_THREADS. Measured on the Pi 4: 1 thread 62 ms, 2 threads 44 ms, 3-4 no faster.
        threads = int(getattr(config, "LANE_NET_THREADS", 1))
        if threads > 1:
            cv2.setNumThreads(threads)
        try:
            out = self._net.forward()[0]
        finally:
            if threads > 1:
                cv2.setNumThreads(1)
        scores = [cv2.resize(s, (w, h), interpolation=cv2.INTER_LINEAR) for s in out]
        if len(scores) == 3:
            # 2026-12-10: model trained with colour (yolo/neon/train3.py): floor, pink, neon
            self._classes = np.argmax(np.stack(scores), axis=0).astype(np.uint8)
            return ((self._classes > 0) * 255).astype(np.uint8)
        self._classes = None
        floor, tape = scores
        return ((tape > floor) * 255).astype(np.uint8)

    def masks(self, roi):
        """The tape split into the two groups the lane code knows: (other colours, yellow-green).

        The network does not care about colour, so this is decided afterwards from the
        picture: each tape pixel goes with the majority of the coloured tape around it.
        Pink, red, orange, blue, purple, white and black all land in the first group.
        """
        tape = self.tape(roi)
        if self._classes is not None:      # the network says which tape it is
            classes = self._piece_vote(self._classes)
            return ((classes == 1) * 255).astype(np.uint8), ((classes == 2) * 255).astype(np.uint8)
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        low, high = config.LANE_NET_YELLOW_HUES
        coloured = (tape > 0) & (hsv[:, :, 1] > 35) & (hsv[:, :, 2] > 40)
        yellow = coloured & (hsv[:, :, 0] >= low) & (hsv[:, :, 0] <= high)
        votes = cv2.boxFilter(yellow.astype(np.float32), -1, (15, 15))
        voters = cv2.boxFilter(coloured.astype(np.float32), -1, (15, 15))
        second = (tape > 0) & (votes > 0.5 * voters)
        return (((tape > 0) & ~second) * 255).astype(np.uint8), (second * 255).astype(np.uint8)


    @staticmethod
    def _piece_vote(classes, minority=0.35):
        """2026-12-10: each connected piece of tape takes its majority colour when the other colour is
        under `minority` of it. The network sometimes calls the washed-out ends of the neon tape pink (and
        the other way round); a line split in two colours is fitted as two short lines that jump."""
        count, parts = cv2.connectedComponents((classes > 0).astype(np.uint8), connectivity=8)
        if count <= 1:
            return classes
        pink = np.bincount(parts[classes == 1], minlength=count)
        neon = np.bincount(parts[classes == 2], minlength=count)
        total = np.maximum(pink + neon, 1)
        colour = np.zeros(count, np.uint8)
        colour[pink >= neon] = 1
        colour[neon > pink] = 2
        clear = np.minimum(pink, neon) < minority * total
        clear[0] = False
        out = classes.copy()
        mask = clear[parts] & (classes > 0)
        out[mask] = colour[parts][mask]
        return out
