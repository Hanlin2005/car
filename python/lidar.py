"""Read the LD19/STL19P UART and publish complete, CRC-checked revolutions."""

import math
import struct
import threading
import time
from dataclasses import dataclass

import config

INF = float("inf")
HEADER = b"\x54\x2c"
PACKET_SIZE = 47
STALE_S = 0.5


@dataclass(frozen=True)
class Obstacles:
    front: float = INF
    back: float = INF
    left: float = INF
    right: float = INF


def _crc_byte(byte):
    for _ in range(8):
        byte = ((byte << 1) ^ (0x4D if byte & 0x80 else 0)) & 0xFF
    return byte


CRC = bytes(_crc_byte(byte) for byte in range(256))


def checksum(data):
    crc = 0
    for byte in data:
        crc = CRC[crc ^ byte]
    return crc


class ScanDecoder:
    def __init__(self):
        self.buffer = bytearray()
        self.nbytes = self.good = self.bad = 0
        self._angle = None
        self._points = []
        self._travel = 0.0

    def feed(self, data):
        """Yield one raw scan per full turn, with angles clockwise from sensor zero."""
        self.nbytes += len(data)
        self.buffer.extend(data)
        while self.buffer:
            start = self.buffer.find(HEADER)
            if start < 0:
                self.buffer[:] = self.buffer[-1:] if self.buffer[-1] == HEADER[0] else b""
                break
            del self.buffer[:start]
            if len(self.buffer) < PACKET_SIZE:
                break
            packet = self.buffer[:PACKET_SIZE]
            if checksum(packet[:-1]) != packet[-1]:
                self.bad += 1
                del self.buffer[:1]
                continue
            del self.buffer[:PACKET_SIZE]
            self.good += 1
            first = struct.unpack_from("<H", packet, 4)[0] / 100
            end = struct.unpack_from("<H", packet, 42)[0] / 100
            step = ((end - first) % 360) / 11
            if not (0 <= first < 360 and 0 <= end < 360 and 0 < step <= 4):
                continue
            for i in range(12):
                angle = (first + step * i) % 360
                distance, intensity = struct.unpack_from("<HB", packet, 6 + i * 3)
                if self._angle is not None:
                    advance = (angle - self._angle) % 360
                    if advance > 25:
                        self._points = []
                        self._travel = 0
                    elif angle < self._angle:
                        if self._travel + advance >= 300 and self._points:
                            yield tuple(self._points)
                        self._points = []
                        self._travel = 0.0
                    else:
                        self._travel += advance
                self._angle = angle
                if (config.LIDAR_MIN_RANGE_CM <= distance / 10 <= config.LIDAR_MAX_RANGE_CM
                        and intensity >= config.LIDAR_MIN_INTENSITY):
                    self._points.append((angle, distance / 10))


class Lidar:
    """One application-owned receiver, shared by the dashboard and planner."""

    def __init__(self):
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None
        self._scan = ()
        self._time = 0.0
        self._stats = {"bytes": 0, "good": 0, "bad": 0, "error": "No scan received"}

    def start(self):
        if self._thread is not None:
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._receive, name="lidar", daemon=True)
        self._thread.start()

    def stop(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.5)
            self._thread = None

    def _receive(self):
        try:
            import serial
        except ImportError:
            with self._lock:
                self._stats["error"] = "Install python3-serial to receive lidar scans"
            return
        decoder = ScanDecoder()
        while not self._stop.is_set():
            try:
                with serial.Serial(config.LIDAR_PORT, config.LIDAR_BAUD, timeout=0.15, exclusive=True) as port:
                    while not self._stop.is_set():
                        data = port.read(port.in_waiting or 1)
                        scans = list(decoder.feed(data))
                        with self._lock:
                            if scans:
                                self._scan, self._time = scans[-1], time.monotonic()
                            self._stats = {"bytes": decoder.nbytes, "good": decoder.good, "bad": decoder.bad,
                                           "error": "" if time.monotonic() - self._time < STALE_S
                                           else "No complete lidar scan on " + config.LIDAR_PORT}
            except (OSError, serial.SerialException) as error:
                with self._lock:
                    self._stats["error"] = str(error)
                self._stop.wait(1.0)

    @property
    def stats(self):
        with self._lock:
            return {**self._stats, "port": config.LIDAR_PORT,
                    "aligned": config.LIDAR_MOUNT is not None,
                    "live": time.monotonic() - self._time < STALE_S}

    def scan(self):
        with self._lock:
            return self._time, self._scan if time.monotonic() - self._time < STALE_S else ()

    def points(self, scan, *, aligned=False):
        """Project range data into sensor or camera coordinates (+x right, +z forward)."""
        if aligned and config.LIDAR_MOUNT is None:
            return ()
        x, z, yaw = config.LIDAR_MOUNT if aligned else (0.0, 0.0, 0.0)
        return tuple((x + d * math.sin(a), z + d * math.cos(a))
                     for angle, d in scan for a in (math.radians(angle + yaw),))

    def read(self):
        # Use a forward strip only, independent of the camera. Side walls are
        # geometry for the map and do not by themselves close an adjacent lane.
        _, scan = self.scan()
        half_width = (config.WHEEL_BASE_CM + config.CAR_WHEEL_WIDTH_CM) / 2
        near = sorted(z for x, z in self.points(scan, aligned=True)
                      if abs(x) <= half_width + 1 and 0 < z <= config.AVOID_DISTANCE_CM)
        pair = next((a for a, b in zip(near, near[1:]) if b - a < 5), INF)
        return Obstacles(front=pair)


lidar = Lidar()
