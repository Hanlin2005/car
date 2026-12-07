"""The car's sensors on a Raspberry Pi: lidar (UART), BNO085 gyro, VL53L1X distance, BH1750 light.

Every sensor is optional. One that is missing or fails reports "no reading" (the same as the Uno
Q sketch did) and the car still starts. The gyro matters: corners and obstacle passing need it.
"""

import threading
import time

import pins


# ========== Lidar (STL19P / LD19) on the UART ==========
# 47-byte packets at 230400 baud, 12 distance points each. Keeps the latest distance for every
# whole degree; sector() gives the nearest object in a direction.
LIDAR_HALF_WIDTH_DEG = 15       # each direction covers +/- this many degrees
LIDAR_STALE_S = 0.5


def lidar_crc(data):
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ 0x4D) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


class Lidar:
    def __init__(self):
        self.mm = [0] * 360
        self.t = [0.0] * 360
        self.good = self.bad = self.nbytes = 0
        self.error = ""
        self._buf = bytearray()
        self._thread = None

    def start(self):
        try:
            import serial
            self._port = serial.Serial(pins.LIDAR_PORT, pins.LIDAR_BAUD, timeout=0.05)
        except Exception as error:
            self.error = f"lidar serial port: {error}"
            print(f"Lidar off: {error}")
            return
        self._thread = threading.Thread(target=self._run, name="lidar", daemon=True)
        self._thread.start()

    def _run(self):
        while True:
            try:
                data = self._port.read(512)
            except Exception as error:
                self.error = f"lidar read: {error}"
                time.sleep(0.5)
                continue
            if data:
                self.nbytes += len(data)
                self._feed(data)

    def _feed(self, data):
        buf = self._buf
        buf.extend(data)
        while True:
            start = buf.find(b"\x54\x2c")
            if start < 0:
                del buf[:-1]            # keep a lone 0x54 that may start the next packet
                return
            if start:
                del buf[:start]
            if len(buf) < 47:
                return
            packet = bytes(buf[:47])
            if lidar_crc(packet[:46]) == packet[46]:
                self._decode(packet)
                self.good += 1
                del buf[:47]
            else:
                self.bad += 1
                del buf[:1]             # not a real header: look for the next one

    def _decode(self, p):
        start = (p[4] | (p[5] << 8)) / 100.0
        end = (p[42] | (p[43] << 8)) / 100.0
        if end < start:
            end += 360.0
        step = (end - start) / 11.0
        now = time.monotonic()
        for i in range(12):
            angle = int(start + step * i + 0.5) % 360
            self.mm[angle] = p[6 + i * 3] | (p[7 + i * 3] << 8)
            self.t[angle] = now

    def sector(self, center_deg):
        """Nearest valid distance in cm within +/- half-width of center_deg, or -1."""
        now = time.monotonic()
        best = 0
        for off in range(-LIDAR_HALF_WIDTH_DEG, LIDAR_HALF_WIDTH_DEG + 1):
            a = (center_deg + off) % 360
            mm = self.mm[a]
            if mm > 0 and now - self.t[a] < LIDAR_STALE_S:
                if best == 0 or mm < best:
                    best = mm
        return best / 10.0 if best else -1.0


# ========== BNO085 gyro, through Adafruit's library ==========
IMU_RETRY_S = 1.0
IMU_SILENT_S = 0.5      # no report for this long: the sensor dropped out, start it again


class Imu:
    """Latest gyro rates (rad/s about the sensor's own axes) and orientation quaternion."""

    def __init__(self):
        self.ok = False
        self.gx = self.gy = self.gz = 0.0
        self.qw, self.qx, self.qy, self.qz = 1.0, 0.0, 0.0, 0.0
        self.count = 0
        self.linear = (0.0, 0.0, 0.0)
        self.linear_count = 0
        self._bno = None
        self._last_gyro = None
        self._last_linear = None
        self._last_report = 0.0
        self._last_try = 0.0
        self._started = time.monotonic()
        self.error = ""

    def _connect(self):
        import board
        import busio
        from adafruit_bno08x import (BNO_REPORT_GAME_ROTATION_VECTOR, BNO_REPORT_GYROSCOPE,
                                     BNO_REPORT_LINEAR_ACCELERATION)
        from adafruit_bno08x.i2c import BNO08X_I2C
        if pins.IMU_RESET is not None:
            self._reset_pin()
        i2c = busio.I2C(board.SCL, board.SDA, frequency=400000)
        bno = BNO08X_I2C(i2c, address=pins.IMU_ADDRESS)
        bno.enable_feature(BNO_REPORT_GYROSCOPE)
        bno.enable_feature(BNO_REPORT_GAME_ROTATION_VECTOR)
        bno.enable_feature(BNO_REPORT_LINEAR_ACCELERATION)
        self._bno = bno

    def _reset_pin(self):
        import lgpio
        handle = lgpio.gpiochip_open(0)
        lgpio.gpio_claim_output(handle, pins.IMU_RESET, 1)
        lgpio.gpio_write(handle, pins.IMU_RESET, 0)
        time.sleep(0.02)
        lgpio.gpio_write(handle, pins.IMU_RESET, 1)
        time.sleep(0.3)
        lgpio.gpiochip_close(handle)

    def poll(self, now):
        """Call every few ms. Returns True when a new linear-acceleration report arrived."""
        if not self.ok:
            if now - self._started >= 1.5 and now - self._last_try >= IMU_RETRY_S:
                self._last_try = now
                try:
                    self._connect()
                    self.ok = True
                    self._last_report = now
                    self.error = ""
                except Exception as error:
                    self.error = f"gyro: {error}"
            return False
        new_linear = False
        try:
            gyro = self._bno.gyro
            quat = self._bno.game_quaternion      # (i, j, k, real)
            linear = self._bno.linear_acceleration
        except Exception as error:
            self.error = f"gyro read: {error}"
            if now - self._last_report > IMU_SILENT_S:
                self.ok = False
            return False
        if gyro != self._last_gyro:
            self._last_gyro = gyro
            self._last_report = now
            self.gx, self.gy, self.gz = gyro
            self.qx, self.qy, self.qz, self.qw = quat
            self.count += 1
        if linear != self._last_linear:
            self._last_linear = linear
            self._last_report = now
            self.linear = linear
            new_linear = True
        if now - self._last_report > IMU_SILENT_S:
            self.ok = False
        return new_linear


# ========== VL53L1X distance sensor ==========
class Tof:
    STALE_S = 0.2

    def __init__(self):
        self.ok = False
        self.cm = -1.0
        self._last = 0.0
        try:
            import VL53L1X
            sensor = VL53L1X.VL53L1X(i2c_bus=pins.I2C_BUS, i2c_address=pins.TOF_ADDRESS)
            sensor.open()
            sensor.start_ranging(1)        # 1 = short mode, reaches about 130 cm
            self._sensor = sensor
            self.ok = True
        except Exception as error:
            print(f"VL53L1X not found on I2C: {error}")

    def read(self, now):
        if not self.ok:
            self.cm = -1.0
            return self.cm
        try:
            mm = self._sensor.get_distance()
        except Exception:
            mm = -1
        if mm and mm > 0:
            self.cm = mm / 10.0
            self._last = now
        elif now - self._last > self.STALE_S:
            self.cm = -1.0
        return self.cm


# ========== BH1750 light sensor ==========
class LightMeter:
    def __init__(self):
        self.ok = False
        try:
            from smbus2 import SMBus
            self._bus = SMBus(pins.I2C_BUS)
            self._bus.write_byte(pins.LIGHT_ADDRESS, 0x10)     # continuous, high resolution
            self.ok = True
        except Exception as error:
            print(f"BH1750 not found on I2C: {error}")

    def read(self):
        """Lux, or -1 if there is no reading."""
        if not self.ok:
            return -1.0
        try:
            data = self._bus.read_i2c_block_data(pins.LIGHT_ADDRESS, 0x10, 2)
            return ((data[0] << 8) | data[1]) / 1.2
        except Exception:
            return -1.0
