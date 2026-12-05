"""The turn rate the car is actually making, in rad/s (+ = turning left).

The BNO085's gyroscope is the measurement: it is fast and does not depend on seeing the tape. It
has a small constant offset (bias), which is measured while the wheels are stopped. The camera's
turn rate (the lane heading changing between frames, see controller.py) is the second source:

  * it takes over when the gyro is missing or stale,
  * it is compared with the gyro while both are valid. If they keep disagreeing in SIGN the gyro is
    not trusted any more (feeding a wrong-signed rate to the PID would make the car spin up), the
    camera is used instead, and a message says so.

Nothing here knows about wheel speeds or duty cycles.
"""

import math
import time

import config


class TurnRate:
    def __init__(self):
        self.bias = 0.0              # gyro reading when the car is still, rad/s
        self.have_bias = False
        self.raw = None              # last gyro reading after the sign, before bias removal
        self.rate = None             # the turn rate to use now, None = no usable source
        self.source = "none"         # "imu", "camera" or "none"
        self._filtered = 0.0
        self._have_filtered = False
        # camera vs gyro, for the sign check
        self._dot = 0.0
        self._count = 0
        self._neg = 0
        self._warned = False
        self.gyro_bad = False        # the gyro's sign was caught disagreeing with the camera: not used any more

    def _gyro(self, imu, now):
        """The gyro's turn rate about the vertical (+ = left), or None if it is missing, old, or
        no longer trusted.

        IMU_YAW_AXIS "up" (the default) does not assume how the sensor is mounted: the game rotation
        vector says which way is up in the sensor's own axes, and the turn rate is the gyro's
        component along that. An upside-down or tilted sensor still reads right. "x", "y" or "z"
        take that gyro axis as it is."""
        if self.gyro_bad or not imu.get("ok") or imu.get("t") is None:
            return None
        if now - imu["t"] > config.IMU_MAX_AGE_S:
            return None
        axis = str(config.IMU_YAW_AXIS).lower()
        if axis == "up":
            qw, qx, qy, qz = (float(imu.get(k, 0.0)) for k in ("qw", "qx", "qy", "qz"))
            ux = 2.0 * (qx * qz - qw * qy)
            uy = 2.0 * (qy * qz + qw * qx)
            uz = 1.0 - 2.0 * (qx * qx + qy * qy)
            norm = math.sqrt(ux * ux + uy * uy + uz * uz)
            if norm < 0.5:                       # no usable orientation yet
                return None
            value = (float(imu.get("gx", 0.0)) * ux + float(imu.get("gy", 0.0)) * uy
                     + float(imu.get("gz", 0.0)) * uz) / norm
        else:
            value = float(imu.get({"x": "gx", "y": "gy", "z": "gz"}.get(axis, "gz"), 0.0))
        return config.IMU_YAW_SIGN * value

    def update(self, imu, camera_rate, still, now=None, compare=True):
        """Call once per control tick.

        imu: hardware.imu. camera_rate: the controller's camera turn rate or None. still: the
        wheels are stopped, so the gyro reads only its bias (learn it). compare: the camera's
        heading is trustworthy right now (lane confirmed, not changing lanes), so its turn rate may
        be held against the gyro's sign. Returns the rate or None.
        """
        now = time.monotonic() if now is None else now
        if not compare:
            self._dot, self._count, self._neg = 0.0, 0, 0
        gyro = self._gyro(imu, now)
        self.raw = gyro
        if gyro is not None and still:
            a = 1.0 if not self.have_bias else config.IMU_BIAS_ALPHA
            self.bias += a * (gyro - self.bias)
            self.have_bias = True
        if gyro is not None:
            value = gyro - self.bias
            a = config.GYRO_FILTER if self._have_filtered else 1.0
            self._filtered += a * (value - self._filtered)
            self._have_filtered = True
            self.rate, self.source = self._filtered, "imu"
            if compare and config.GYRO_SIGN_CHECK:
                self._compare(self._filtered, camera_rate)
        elif camera_rate is not None:
            self._have_filtered = False
            self.rate, self.source = camera_rate, "camera"
        else:
            self._have_filtered = False
            self.rate, self.source = None, "none"
        return self.rate

    def _compare(self, gyro_rate, camera_rate):
        """While both agree the car is really turning, their product is positive. If it keeps
        coming out negative the IMU's sign is wrong."""
        if camera_rate is None or abs(camera_rate) < 0.15 or abs(gyro_rate) < 0.15 or self._warned:
            return
        self._dot += gyro_rate * camera_rate
        self._count += 1
        self._neg += gyro_rate * camera_rate < 0
        if self._count >= 30:
            # A wrong sign disagrees on nearly every sample; a few camera heading jumps do not.
            if self._dot < 0 and self._neg >= 0.75 * self._count:
                self._warned = True
                self.gyro_bad = True
                print("IMU turn rate has the OPPOSITE sign to the camera's while turning: NOT using the "
                      "IMU any more this run, the camera turn rate is used instead (check IMU_YAW_AXIS / "
                      "IMU_YAW_SIGN in config.py).")
            self._dot, self._count, self._neg = 0.0, 0, 0
