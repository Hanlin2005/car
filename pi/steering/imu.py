"""BNO085 gyro on the Pi's I2C (address 0x4A), read in its own thread for the page.

Shows nothing but numbers: it never touches a motor or the servo. If the sensor or its library
is missing, `state` says why instead of crashing the app.
"""

import math
import threading
import time

import pins

IMU_ADDRESS = 0x4A
RETRY_S = 1.0
SILENT_S = 0.5               # no new report for this long: start the sensor again

state = {"ok": False, "error": "starting", "gyro_dps": [0.0, 0.0, 0.0],
         "roll": 0.0, "pitch": 0.0, "yaw": 0.0, "accel": [0.0, 0.0, 0.0], "t": 0.0}


def _euler_deg(qx, qy, qz, qw):
    roll = math.atan2(2 * (qw * qx + qy * qz), 1 - 2 * (qx * qx + qy * qy))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (qw * qy - qz * qx))))
    yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


def _connect():
    from adafruit_extended_bus import ExtendedI2C
    from adafruit_bno08x import (BNO_REPORT_GAME_ROTATION_VECTOR, BNO_REPORT_GYROSCOPE,
                                 BNO_REPORT_LINEAR_ACCELERATION)
    from adafruit_bno08x.i2c import BNO08X_I2C
    bno = BNO08X_I2C(ExtendedI2C(pins.IMU_I2C_BUS), address=IMU_ADDRESS)
    bno.enable_feature(BNO_REPORT_GYROSCOPE)
    bno.enable_feature(BNO_REPORT_GAME_ROTATION_VECTOR)
    bno.enable_feature(BNO_REPORT_LINEAR_ACCELERATION)
    return bno


def _run():
    bno = None
    last_gyro, last_report = None, 0.0
    while True:
        now = time.monotonic()
        if bno is None:
            try:
                bno = _connect()
                last_report = now
                state.update(ok=True, error="")
            except Exception as exc:
                state.update(ok=False, error=str(exc) or type(exc).__name__)
                time.sleep(RETRY_S)
                continue
        try:
            gyro = bno.gyro
            qi, qj, qk, qr = bno.game_quaternion
            accel = bno.linear_acceleration
        except Exception as exc:
            state.update(ok=False, error=f"read: {exc}")
            bno = None
            time.sleep(RETRY_S)
            continue
        if gyro != last_gyro:
            last_gyro, last_report = gyro, now
            roll, pitch, yaw = _euler_deg(qi, qj, qk, qr)
            state.update(ok=True, error="", gyro_dps=[round(math.degrees(g), 1) for g in gyro],
                         roll=round(roll, 1), pitch=round(pitch, 1), yaw=round(yaw, 1),
                         accel=[round(a, 2) for a in accel], t=now)
        elif now - last_report > SILENT_S:
            state.update(ok=False, error="no reports")
            bno = None
        time.sleep(0.01)


def start():
    threading.Thread(target=_run, name="imu", daemon=True).start()
