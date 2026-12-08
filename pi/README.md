# Raspberry Pi 4 + Arduino Uno R3

Same program, different boards. The Pi runs `python/main.py` (camera, lane
logic, page on port 8080). The Uno R3 runs `sketch_r3/sketch_r3.ino` (motors,
encoders, VL53L1X stop, BH1750 lamps, BNO085). They talk over the Uno's USB
cable at 115200 baud; the protocol is described at the top of the sketch.
`config.LINK = "serial"` selects this; `"bridge"` is the old Uno Q path.

## Wiring differences from the Uno Q

Pin numbers are unchanged (`sketch_r3/pins.h` is a copy of `sketch/pins.h`),
so the shield plugs into the R3 the same way. Two things differ:

* **The Uno R3 is 5 V logic; the Uno Q was 3.3 V.** The DRV8833 inputs and
  the encoders are fine at 5 V. The VL53L1X and BH1750 stay on the Uno's
  SDA/SCL: power them from the Uno's 3.3V pin (both have 5 V tolerant I2C
  pins on the usual breakout boards, and the Uno's internal pull-ups are
  weak). **The BNO085 moves to the Pi** (next section); it is not 5 V tolerant.
* **No lidar.** D0/D1 are now the USB serial link to the Pi. Nothing else
  may be wired to D0 or D1.
* **PWM is ~977 Hz instead of 20 kHz** (Uno R3 timer limits). The motors
  will whine audibly. The speed feed-forward line in the sketch was measured
  at 20 kHz; if the car runs clearly faster or slower than commanded, redo
  the duty-cycle test and refit `FF_CMPS_PER_PCT` / `FF_INTERCEPT_CMPS`.

## BNO085 on the Pi

The Pi's GPIO is 3.3 V, so the IMU connects directly. The BNO085 stretches
the I2C clock, which the Pi's hardware I2C silently corrupts, so `setup.sh`
adds a software I2C bus on two GPIOs (`dtoverlay=i2c-gpio,bus=3`). Wire:

| BNO085 | Pi header pin |
| --- | --- |
| VIN / 3V3 | pin 1 (3.3 V) |
| GND | pin 6 |
| SDA | pin 16 (GPIO 23) |
| SCL | pin 18 (GPIO 24) |

After the reboot, `i2cdetect -y 3` should show `4a`. `python/imu.py` reads
the gyro, game rotation vector and linear acceleration at 50 Hz and fills
the same fields the sketch used to send, so nothing downstream changes.
`config.IMU_SOURCE`: `"pi"` (this), `"mcu"` (sketch reads it, needs a level
shifter and `IMU_ON_MCU 1` in the sketch), `"off"`. Keep the sensor mounted
the same way as before so `IMU_FORWARD_AXIS` still holds.

Power: the Pi needs 5 V / 3 A on its USB-C (a power bank is fine). The Uno
powers from the Pi's USB. The motor battery goes only to the DRV8833 VM,
with its negative tied to Uno GND.

Camera: the HBV-W202012HD USB webcam plugs into the Pi. It is /dev/video0
unless something else is plugged in (`ls /dev/video*`,
`v4l2-ctl --list-formats-ext -d /dev/video0`). `config.CAMERA_SOURCE = "usb"`.

## Setup

```bash
git clone <repo> ~/car && cd ~/car
bash pi/setup.sh          # apt packages, arduino-cli, AVR core, libraries; adds you to dialout
# log out and back in (group change), then:
bash pi/flash.sh          # compile + upload sketch_r3 to the Uno
python3 python/main.py    # page at http://<pi-ip>:8080
```

`pi/car.service` starts it on boot if you want that.

## Checks

* `python3 -m serial.tools.miniterm /dev/ttyACM0 115200` after flashing:
  you should see `# uno r3 car sketch ready` then `T,...`, `S,...`, `I,...`
  lines streaming. Stop miniterm before running main.py.
* `# VL53L1X not found` / `# BH1750 not found` at boot means that sensor is
  unplugged or on the wrong voltage; the car still drives.
* The page's status shows the link (port, lines received, bad lines).
* Motor test, light test and the duty-cycle test work as before (`MODE` in
  `config.py` or the page).

## Hardware tests

`python3 pi/hwtest/hwtest.py` tests the servo and motors (wheels off the ground, car app stopped; it
replaces the Arduino program, so run `pi/flash.sh` afterwards). `python3 pi/record_track.py` saves
track photos while you push the car by hand.
