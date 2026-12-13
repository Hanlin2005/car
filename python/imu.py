"""BNO085 read by the Raspberry Pi over I2C (config.IMU_SOURCE = "pi").

The Uno R3 is 5 V and the BNO085 is not, so the IMU moves to the Pi's 3.3 V I2C.
The BNO085 stretches the I2C clock, which the Pi's hardware I2C controller does
not handle, so use the kernel's software I2C on two GPIOs (see pi/README.md:
dtoverlay=i2c-gpio -> /dev/i2c-<IMU_I2C_BUS>).

Fills the same hardware.imu dict and feeds motionmap.inertial exactly as the
Uno Q sketch did, so turnrate.py, modes.py and the page see no difference.
Library: adafruit-circuitpython-bno08x (Blinka).
"""

import threading
import time

import config


def start(imu_state, inertial_sample):
    """Begin the reader thread. imu_state is hardware.imu; inertial_sample is motionmap.inertial.sample."""
    thread = threading.Thread(target=_run, args=(imu_state, inertial_sample), name="imu", daemon=True)
    thread.start()
    return thread


def _open():
    from adafruit_extended_bus import ExtendedI2C
    from adafruit_bno08x import (BNO_REPORT_GYROSCOPE, BNO_REPORT_GAME_ROTATION_VECTOR,
                                 BNO_REPORT_LINEAR_ACCELERATION)
    from adafruit_bno08x.i2c import BNO08X_I2C

    i2c = ExtendedI2C(config.IMU_I2C_BUS)
    bno = BNO08X_I2C(i2c, address=config.IMU_ADDRESS)
    try:
        bno.enable_feature(BNO_REPORT_GYROSCOPE)
    except RuntimeError:
        # 2026-12-13: after a dirty power loss the BNO085 keeps answering (product ID fine) but refuses
        # every enable_feature; its stored calibration (DCD) is corrupt. SH-2 "Clear DCD and Reset"
        # (command 0x0B on the control channel) is the only thing that clears it; a power cycle does not.
        from adafruit_bno08x import _BNO_CHANNEL_CONTROL
        print("BNO085 refuses reports: clearing its stored calibration and resetting.")
        pkt = bytearray(12)
        pkt[0], pkt[2] = 0xF2, 0x0B
        bno._send_packet(_BNO_CHANNEL_CONTROL, pkt)
        time.sleep(4.0)
        bno = BNO08X_I2C(i2c, address=config.IMU_ADDRESS)
        time.sleep(1.5)
        bno.enable_feature(BNO_REPORT_GYROSCOPE)
    bno.enable_feature(BNO_REPORT_GAME_ROTATION_VECTOR)
    bno.enable_feature(BNO_REPORT_LINEAR_ACCELERATION)
    return bno


def _run(imu_state, inertial_sample):
    last_error = ""
    while True:
        try:
            bno = _open()
        except Exception as exc:
            msg = f"BNO085 on /dev/i2c-{config.IMU_I2C_BUS}: {exc}"
            if msg != last_error:
                print(msg)
                last_error = msg
            imu_state["ok"] = False
            time.sleep(2.0)
            continue
        print(f"BNO085 on /dev/i2c-{config.IMU_I2C_BUS} at 0x{config.IMU_ADDRESS:02x}.")
        last_error = ""
        failures = 0
        period = 1.0 / max(1.0, config.IMU_RATE_HZ)
        while True:
            t0 = time.monotonic()
            try:
                gx, gy, gz = bno.gyro
                qx, qy, qz, qw = bno.game_quaternion     # library order is i, j, k, real
                ax, ay, az = bno.linear_acceleration
                failures = 0
            except Exception as exc:                     # the library raises on bad packets now and then
                failures += 1
                if failures >= config.IMU_MAX_FAILURES:
                    print(f"BNO085 stopped answering ({exc}); reopening.")
                    imu_state["ok"] = False
                    break
                time.sleep(0.01)
                continue
            now = time.monotonic()
            imu_state["heard"] = now
            imu_state["ok"] = True
            imu_state["gx"], imu_state["gy"], imu_state["gz"] = float(gx), float(gy), float(gz)
            imu_state["qw"], imu_state["qx"], imu_state["qy"], imu_state["qz"] = float(qw), float(qx), float(qy), float(qz)
            imu_state["count"] += 1
            imu_state["t"] = now
            inertial_sample(now * 1000.0, qw, qx, qy, qz, ax, ay, az)
            dt = time.monotonic() - t0
            if dt < period:
                time.sleep(period - dt)
