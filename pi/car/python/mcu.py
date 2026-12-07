"""The part of the car that ran on the Uno Q's microcontroller (sketch/sketch.ino), now a thread
here: DRV8833 motors, encoders, lidar, gyro, lamps and the safety stop.

hardware.py sends commands with bridge.notify() and receives telemetry through bridge.emit(),
exactly as it did over the Uno Q's Bridge. The numbers below are the sketch's.
"""

import math
import threading
import time

import bridge
import config
import gpio_io
import pins
import sensors_io
import steering

# ---------- Settings (same as the sketch) ----------
STOP_DISTANCE_CM = 15           # VL53L1X and lidar emergency stop distance (cm)
LIGHT_ON_LUX = 20               # lamps on when darker than this
LIGHT_OFF_LUX = 60              # lamps off when brighter than this
LIGHT_PERIOD_S = 0.2
INDICATOR_HALF_PERIOD_S = 0.35
CAMERA_LIGHT_TIMEOUT_S = 1.0
CAMERA_LIGHT_BRIGHT_DWELL_S = 2.0
CAMERA_LIGHT_HYSTERESIS = 15
CMD_TIMEOUT_S = 0.3             # stop if Python goes quiet
WEB_TIMEOUT_S = 0.75            # manual driving, the page sends slower
CONTROL_PERIOD_S = 0.02         # 50 Hz speed control
TELEMETRY_PERIOD_S = 0.05       # 20 Hz telemetry
IMU_POLL_S = 0.002
IMU_SEND_S = 0.02               # 50 Hz to hardware.py
CM_PER_TICK = config.CM_PER_TICK
KP_STRAIGHT_HOLD = 4.0          # cm/s of trim per cm the wheels differ
SPEED_WINDOW = 5                # control periods the measured speed is averaged over

# Wheel speed -> PWM. See the notes on these numbers in sketch/sketch.ino of the Uno Q version.
FF_CMPS_PER_PCT = 0.95
FF_INTERCEPT_CMPS = -26.8
LEFT_EXTRA_PCT = 8.0
KP_SPEED = 3.0                  # PWM per cm/s of error
KI_SPEED = 2.5                  # PWM per cm/s per second
I_BAND = 8.0                    # cm/s: only integrate inside this error band
I_LIMIT = 50.0                  # max PWM the integral can add


def clamp(value, low, high):
    return max(low, min(high, value))


class Controller:
    def __init__(self):
        self.gpio = gpio_io.Gpio()
        self.motors = gpio_io.Motors(self.gpio)
        self.lamps = gpio_io.Lamps(self.gpio)
        self.left_enc = gpio_io.Encoder(self.gpio, pins.LEFT_ENC_A, pins.LEFT_ENC_B, pins.INVERT_LEFT_ENCODER)
        self.right_enc = gpio_io.Encoder(self.gpio, pins.RIGHT_ENC_A, pins.RIGHT_ENC_B, pins.INVERT_RIGHT_ENCODER)
        self.lidar = sensors_io.Lidar()
        self.imu = sensors_io.Imu()
        self.tof = sensors_io.Tof()
        self.light = sensors_io.LightMeter()
        # The steering servo. Nothing is claimed or sent until a driving command arrives.
        self.steering = steering.Steering(self.gpio.h) if steering.STEERING_SERVO else None
        self.raw_left = self.raw_right = 0.0            # what the driving code asked, for the indicators
        self.differential = steering.Differential()

        self.target_left = self.target_right = 0.0      # cm/s
        self.open_loop = False
        self.duty_left = self.duty_right = 0            # -255..255
        self.speed_left = self.speed_right = 0.0        # cm/s measured
        self.dist_left = self.dist_right = 0.0          # cm travelled
        self.last_cmd = 0.0
        self.estop = False
        self.front_cm = 1000.0
        self.lux = -1.0
        self.lights_on = False
        self.force_lights = False
        self.auto_lights = False
        self.camera_brightness = -1.0
        self.camera_threshold = 45.0
        self.last_camera_light = 0.0
        self.camera_bright_since = 0.0
        self.camera_lights_on = False
        self.indicator_direction = 0
        self.indicator_start = 0.0
        self.run_mode = "idle"
        self.speed_control = False
        self.straight_hold_enabled = False
        self.straight_hold_on = False
        self.straight_ref = 0.0
        self.integral_left = self.integral_right = 0.0
        self.win = [(0, 0, 0.0)] * SPEED_WINDOW
        self.win_index = 0
        self.stop_flag = threading.Event()
        self.thread = None

    # ========== Commands from hardware.py (the sketch's Bridge handlers) ==========
    def set_wheel_speeds(self, left, right):
        self.raw_left, self.raw_right = left, right
        if self.steering is not None:
            # Both wheels drive at the mean speed; the difference becomes the servo angle.
            # A right wheel faster than the left means "turn left". Zero leaves the servo alone.
            if left or right:
                self.steering.set_turn_left((right - left) / steering.STEER_FULL_DIFF_CMPS)
            left = right = (left + right) / 2.0
        self.target_left, self.target_right = left, right
        self.open_loop = False
        self.last_cmd = time.monotonic()

    def set_duty(self, left_pct, right_pct):
        self.raw_left, self.raw_right = left_pct, right_pct
        if self.steering is not None:
            if left_pct or right_pct:
                self.steering.set_turn_left((right_pct - left_pct) / steering.STEER_FULL_DIFF_PCT)
            left_pct = right_pct = (left_pct + right_pct) / 2.0
        self.duty_left = int(left_pct * 255.0 / 100.0)
        self.duty_right = int(right_pct * 255.0 / 100.0)
        self.open_loop = True
        self.last_cmd = time.monotonic()

    def set_steered_duty(self, left_pct, right_pct, turn_left):
        """The driving code's own steering (the turn-rate PID): the servo takes it as it is."""
        self.raw_left = left_pct - 20.0 * turn_left        # only for the turn indicators
        self.raw_right = right_pct + 20.0 * turn_left
        if self.steering is not None and (left_pct or right_pct):
            self.steering.set_turn_left(turn_left)
        self.duty_left = int(left_pct * 255.0 / 100.0)
        self.duty_right = int(right_pct * 255.0 / 100.0)
        self.open_loop = True
        self.last_cmd = time.monotonic()

    def stop_car(self):
        self.target_left = self.target_right = 0.0
        self.open_loop = False
        self.duty_left = self.duty_right = 0
        self.last_cmd = 0.0
        self.straight_hold_on = False

    def set_mode(self, mode):
        if mode == "idle" and self.steering is not None:
            self.steering.release()           # the mode ended: stop the servo signal
        if self.run_mode == "light_test" and mode != "light_test":
            self.auto_lights = False
            self.write_lights(self.force_lights)
        self.run_mode = mode

    def set_all_lights(self, enabled):
        if self.force_lights == enabled:
            return
        self.force_lights = enabled
        if enabled or self.run_mode != "light_test":
            self.write_lights(enabled or self.auto_lights)

    def set_camera_light(self, brightness, threshold):
        self.camera_brightness = brightness
        self.camera_threshold = clamp(threshold, 0.0, 255.0)
        self.last_camera_light = time.monotonic()

    def set_lamps(self, rear1, rear2, head):
        if self.run_mode != "light_test" or self.force_lights:
            return
        self.lamps.set(rear1, rear2, head)
        self.lights_on = bool(rear1 or rear2 or head)

    def set_speed_control(self, enabled):
        self.speed_control = bool(enabled)

    def set_straight_hold(self, enabled):
        self.straight_hold_enabled = bool(enabled)
        if not enabled:
            self.straight_hold_on = False

    # ========== Lamps ==========
    def write_lights(self, on):
        self.lights_on = on
        self.lamps.set(on, on, on)

    def update_lights(self):
        lux = self.light.read()
        self.lux = lux if lux >= 0 else -1.0
        if self.lux < 0 or self.lux > LIGHT_OFF_LUX:
            self.auto_lights = False
        elif self.lux < LIGHT_ON_LUX:
            self.auto_lights = True

    def update_lamp_outputs(self, now, direction):
        camera_fresh = self.camera_brightness >= 0 and now - self.last_camera_light <= CAMERA_LIGHT_TIMEOUT_S
        if not camera_fresh or self.camera_threshold <= 0:
            self.camera_lights_on = False
            self.camera_bright_since = 0.0
        elif self.camera_brightness < self.camera_threshold:
            self.camera_lights_on = True
            self.camera_bright_since = 0.0
        elif self.camera_brightness >= min(255.0, self.camera_threshold + CAMERA_LIGHT_HYSTERESIS):
            if self.camera_bright_since == 0.0:
                self.camera_bright_since = now
            if now - self.camera_bright_since >= CAMERA_LIGHT_BRIGHT_DWELL_S:
                self.camera_lights_on = False
        else:
            self.camera_bright_since = 0.0

        if direction != self.indicator_direction:
            self.indicator_direction = direction
            self.indicator_start = now
        if self.run_mode == "light_test" and not self.force_lights:
            return
        steady = self.force_lights or (self.camera_lights_on if camera_fresh else self.auto_lights)
        flash = int((now - self.indicator_start) / INDICATOR_HALF_PERIOD_S) % 2 == 0
        rear_left = flash if self.indicator_direction < 0 else steady
        rear_right = flash if self.indicator_direction > 0 else steady
        self.lamps.set(rear_left, rear_right, steady)
        self.lights_on = rear_left or rear_right or steady

    def turn_indicator(self, left, right, deadband):
        if self.run_mode not in ("drive", "web", "heading_align"):
            return 0
        difference = right - left
        return -1 if difference > deadband else 1 if difference < -deadband else 0

    # ========== Wheel speed ==========
    def update_measured_speeds(self, dt):
        left = self.left_enc.take_ticks()
        right = self.right_enc.take_ticks()
        self.dist_left += left * CM_PER_TICK
        self.dist_right += right * CM_PER_TICK
        self.win[self.win_index] = (left, right, dt)
        self.win_index = (self.win_index + 1) % SPEED_WINDOW
        sum_l = sum(w[0] for w in self.win)
        sum_r = sum(w[1] for w in self.win)
        sum_dt = sum(w[2] for w in self.win) or dt
        self.speed_left = sum_l * CM_PER_TICK / sum_dt
        self.speed_right = sum_r * CM_PER_TICK / sum_dt

    def speed_to_power(self, is_left, target, measured, dt):
        """Wheel speed (cm/s) -> PWM -255..255, from the measured speed line, plus an optional
        encoder PI on top."""
        if target == 0:
            self._set_integral(is_left, 0.0)
            return 0
        pct = (abs(target) - FF_INTERCEPT_CMPS) / FF_CMPS_PER_PCT
        if is_left:
            pct += LEFT_EXTRA_PCT
        power = clamp(pct, 0.0, 100.0) * 2.55
        if self.speed_control:
            sign = 1.0 if target > 0 else -1.0
            error = target - measured
            integral = self.integral_left if is_left else self.integral_right
            if abs(error) < I_BAND:
                integral = clamp(integral + KI_SPEED * error * dt, -I_LIMIT, I_LIMIT)
            self._set_integral(is_left, integral)
            return int(sign * power + KP_SPEED * error + integral)
        self._set_integral(is_left, 0.0)
        return int(power if target > 0 else -power)

    def _set_integral(self, is_left, value):
        if is_left:
            self.integral_left = value
        else:
            self.integral_right = value

    def hold_straight(self, left, right):
        """While driving straight from the web page, slow the wheel that has gone further."""
        if not self.straight_hold_enabled or self.run_mode != "web" or left != right or left == 0:
            self.straight_hold_on = False
            return left, right
        drift = self.dist_left - self.dist_right
        if not self.straight_hold_on:
            self.straight_ref = drift
            self.straight_hold_on = True
        limit = 0.5 * abs(left)
        trim = clamp(KP_STRAIGHT_HOLD * (drift - self.straight_ref), -limit, limit)
        return left - trim, right + trim

    def apply_differential(self, left_power, right_power, dt):
        """Split the wheels to match the steering angle, for lane following and manual driving.
        The motor and straight-line tests get exactly what they ask for."""
        if (self.steering is None or not steering.DIFFERENTIAL or not self.steering.on
                or self.run_mode not in ("drive", "web")):
            self.differential.reset()
            return left_power, right_power
        return self.differential.split(left_power, right_power, self.steering.us,
                                       self.speed_left, self.speed_right, dt)

    # ========== One 50 Hz control step ==========
    def control_step(self, now, dt):
        front = self.lidar.sector(0)
        self.front_cm = 1000.0 if front < 0 else front
        self.update_measured_speeds(dt)

        # Safety: stop on its own, no matter what Python says. An obstacle brakes; Python going
        # quiet coasts.
        tof_cm = self.tof.read(now)
        tof_close = 0 <= tof_cm < STOP_DISTANCE_CM
        want_estop = self.run_mode in ("drive", "heading_align", "straight_test")
        timeout = WEB_TIMEOUT_S if self.run_mode == "web" else CMD_TIMEOUT_S
        python_silent = self.last_cmd == 0.0 or (now - self.last_cmd) > timeout
        self.estop = want_estop and (tof_close or (0 <= front < STOP_DISTANCE_CM))
        indicator = 0
        if self.estop or python_silent:
            if self.estop:
                self.motors.brake()
            else:
                self.motors.coast()
            self.integral_left = self.integral_right = 0.0
            self.straight_hold_on = False
            self.differential.reset()
        elif self.open_loop:
            indicator = self.turn_indicator(self.raw_left, self.raw_right, 10.0)
            power_left, power_right = self.apply_differential(self.duty_left, self.duty_right, dt)
            self.motors.drive_left(power_left)
            self.motors.drive_right(power_right)
            self.integral_left = self.integral_right = 0.0
        else:
            left, right = self.target_left, self.target_right
            # Manual driving can still reverse. Duty-cycle tests are open loop, so they stay exempt.
            if self.run_mode == "web" and tof_close:
                left = min(left, 0)
                right = min(right, 0)
            indicator = self.turn_indicator(self.raw_left, self.raw_right, 3.0)
            if self.steering is None:
                left, right = self.hold_straight(left, right)
            power_left = self.speed_to_power(True, left, self.speed_left, dt)
            power_right = self.speed_to_power(False, right, self.speed_right, dt)
            power_left, power_right = self.apply_differential(power_left, power_right, dt)
            self.motors.drive_left(power_left)
            self.motors.drive_right(power_right)
        self.update_lamp_outputs(now, indicator)

    # ========== Main loop ==========
    def run(self):
        self.lidar.start()
        last_control = last_telemetry = last_light = last_imu_poll = last_imu_send = time.monotonic()
        while not self.stop_flag.is_set():
            now = time.monotonic()

            if now - last_imu_poll >= IMU_POLL_S:
                last_imu_poll = now
                if self.imu.poll(now):
                    q = self.imu
                    lin = q.linear
                    bridge.emit("inertial", int(now * 1000), q.qw, q.qx, q.qy, q.qz, lin[0], lin[1], lin[2])
            if now - last_imu_send >= IMU_SEND_S:
                last_imu_send = now
                i = self.imu
                bridge.emit("imu", i.ok, i.gx, i.gy, i.gz, i.qw, i.qx, i.qy, i.qz, i.count)

            if now - last_light >= LIGHT_PERIOD_S:
                last_light = now
                self.update_lights()

            if now - last_control >= CONTROL_PERIOD_S:
                dt = now - last_control
                last_control = now
                try:
                    self.control_step(now, dt)
                except Exception as error:      # never leave the wheels running on a bug
                    print(f"Control step failed, wheels stopped: {error!r}")
                    self.motors.coast()

            if now - last_telemetry >= TELEMETRY_PERIOD_S:
                last_telemetry = now
                bridge.emit("telemetry", self.speed_left, self.speed_right, self.dist_left,
                            self.dist_right, self.front_cm, self.estop)
                bridge.emit("sensors", self.tof.cm, self.lux, self.lights_on)
                pd_l, off_l = self.left_enc.take_timing()
                pd_r, off_r = self.right_enc.take_timing()
                bridge.emit("encoder_timing", pd_l, off_l, pd_r, off_r)
                # LD19 angles increase clockwise seen from above: 90 = right, 270 = left.
                # -1 = nothing seen in that direction.
                bridge.emit("lidar", self.lidar.sector(0), self.lidar.sector(180),
                            self.lidar.sector(270), self.lidar.sector(90),
                            self.lidar.good, self.lidar.bad, self.lidar.nbytes)

            time.sleep(0.001)
        self.motors.coast()

    def start(self):
        for name, function in (
            ("set_wheel_speeds", self.set_wheel_speeds), ("set_duty", self.set_duty),
            ("set_steered_duty", self.set_steered_duty),
            ("stop", self.stop_car), ("set_mode", self.set_mode),
            ("set_speed_control", self.set_speed_control), ("set_straight_hold", self.set_straight_hold),
            ("set_lamps", self.set_lamps), ("set_all_lights", self.set_all_lights),
            ("set_camera_light", self.set_camera_light),
        ):
            bridge.handle(name, function)
        self.thread = threading.Thread(target=self.run, name="mcu", daemon=True)
        self.thread.start()

    def close(self):
        self.stop_flag.set()
        if self.thread is not None:
            self.thread.join(timeout=1.0)
        self.motors.coast()
        if self.steering is not None:
            self.steering.release()
        self.left_enc.close()
        self.right_enc.close()
        self.gpio.close()
