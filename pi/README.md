# Raspberry Pi 5 with DRV8833

The Pi runs the car app, drives the two rear motors through the DRV8833,
reads both wheel encoders, and controls the steering servo on GPIO18.
The IMX219 camera connects through CSI. Start the app with
`python3 python/main.py` and open port 8080 on the Pi.

## Wiring

Disconnect power while wiring. The numbers below are **physical header
pins**, with the corresponding BCM GPIO numbers shown separately.

| Device signal | Physical pin | BCM |
| --- | ---: | ---: |
| DRV8833 BIN1, left forward | 11 | 17 |
| DRV8833 BIN2, left reverse | 13 | 27 |
| DRV8833 AIN2, right forward | 15 | 22 |
| DRV8833 AIN1, right reverse | 22 | 25 |
| Left encoder A | 29 | 5 |
| Left encoder B | 31 | 6 |
| Right encoder A | 33 | 13 |
| Right encoder B | 35 | 19 |
| Steering servo signal | 12 | 18 |
| Common ground | 6 | GND |

- Connect the left motor across **BOUT1/BOUT2** and the right motor across
  **AOUT1/AOUT2**. Connect the motor supply positive to **VM** and negative
  to driver GND. Use a supply within the breakout and motor ratings.
  The DRV8833 chip's operating VM range is 2.7–10.8 V.
- Power the Pi over USB-C. Power the servo from a separate regulated
  supply rated for the servo's voltage and stall current. Join Pi GND,
  driver GND, both encoder grounds, and servo supply ground. Keep the power
  rails separate.
- The Pi inputs accept **3.3 V signals only**. Power the encoders from
  3.3 V only if their specification allows it. If the encoders require
  5 V, use an appropriate 5 V-to-3.3 V interface on all four A/B outputs.
  Open-drain outputs can use pull-ups to 3.3 V if the encoder module has
  no pull-ups to 5 V. Verify the output voltage before connecting GPIOs.
- If the breakout needs an external **nSLEEP** drive, tie its logic input
  high at 3.3 V according to the breakout documentation. Breakouts with
  an onboard pull-up can use their existing enable circuit. Fit 10 kΩ
  pull-downs from the four motor inputs to ground to hold them low during
  boot and when the GPIO lines are released.

References for the electrical limits and pin numbering are the
[TI DRV8833 datasheet](https://www.ti.com/lit/ds/symlink/drv8833.pdf)
and [Raspberry Pi GPIO documentation](https://www.raspberrypi.com/documentation/computers/raspberry-pi.html#gpio).

## Running without encoders

Leave the encoder inputs disconnected and set `WHEEL_ENCODERS_ENABLED = False`
in `python/config.py`. Manual driving and individual motor tests use open-loop
control. Lane following, merge tests, and distance or speed calibration tests
are unavailable in this configuration.

## First run

1. Run `bash pi/setup.sh`, then log out and back in. The Pi already on
   the car has the GPIO18 hardware PWM overlay. For a fresh Pi 5, add
   `dtoverlay=pwm,pin=18,func=2` to `/boot/firmware/config.txt` and reboot
   for hardware-timed steering.
2. To use encoders, set `WHEEL_ENCODERS_ENABLED = True`. Leave motor power
   disconnected, start the app, and turn the rear wheels forward by hand. Check that both distances increase in the
   dashboard’s `/status` JSON under `wheel_distance_cm`. If a wheel reads backward, check A/B and the encoder
   direction setting in `python/pi_drive.py`.
3. Raise the wheels clear of the floor before connecting motor power.
   Use a brief low-duty manual command to check each direction. Swap a
   reversed motor's two output leads with power disconnected. Check
   steering centre and clearance at both locks.
4. If using encoders, check encoder distance over a measured roll and adjust `CM_PER_TICK`
   if needed. The speed-to-duty calibration was inherited from the car's
   previous setup. Verify it before using closed-loop speed control.

Motor commands expire after 250 ms and each PWM refresh is a finite
150 ms burst. A stop clears the PWM and lets the wheels coast. The
shield's ToF stop, light sensor and lamp outputs are unavailable with
this wiring. Camera-based obstacle handling still runs in drive mode.

The BNO085 is enabled on bus 1. To reuse the Pi's existing
hardware I²C setup, wire a 3.3 V-compatible breakout to SDA GPIO2
(pin 3), SCL GPIO3 (pin 5) and common ground, install its driver
dependencies, and use `IMU_SOURCE = "pi"` with `IMU_I2C_BUS = 1`. Set
`IMU_SOURCE = "off"` if the sensor is disconnected.

The dashboard reads `drive-settings.json` and `hue-calibration.json`
from the app directory if present. Copy those files from the existing
deployment if you want to carry over its saved dashboard tuning.

## LD19 or STL19P lidar

The UART receiver reads 230400 baud from `/dev/serial0`. On the car's
Pi 5, the header RX signal is **GPIO15, physical pin 10**. Connect the
lidar's verified 3.3 V TX signal there, share ground, and use the power
supply specified for the lidar module. This one-way protocol uses no Pi TX wire.

The dashboard's **Lidar scan** panel shows valid returns in sensor
coordinates. Once the sensor is receiving scans and its position is
measured, set `LIDAR_MOUNT` in `python/config.py` to
`(right_cm, forward_cm, clockwise_yaw_deg)` relative to the camera.
Measure the offset from the camera to the lidar's scan center and the
angle from car forward to the sensor's zero direction. The app then
registers repeated scans on the drive map and checks remembered camera
boxes for nearby lidar returns. Leave `LIDAR_MOUNT = None` while testing
the UART or before measuring the mount.

See the [Raspberry Pi UART documentation](https://www.raspberrypi.com/documentation/computers/configuration.html)
and the [LD19 protocol manual](https://core-electronics.com.au/attachments/localcontent/LD19_Development_Manual_v2_7895434727a.pdf).
