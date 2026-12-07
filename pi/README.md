# Raspberry Pi version (no steering servo)

On this branch (`pi-no-steering`) the car app **turns by driving the two back wheels at different
duties**. It has the same lane vision as `pi-steering`, which turns with the front servo instead.
The `steering/` folder is still the separate servo bench test.

Two apps ported from the Arduino Uno Q. The car code is the newest `origin/main` on GitHub
(commit 8811a2e, 2026-12-06: obstacle avoidance with merging); the steering app is `servotest/`.

| Folder | What it is |
| --- | --- |
| `car/` | The lane-following car: camera lane detection, driving modes, lidar, gyro, the web page. `car/python/` is the Uno Q `python/` folder; the microcontroller sketch became `mcu.py`. |
| `steering/` | The servo bench test: camera page, hold-to-drive for two motors, steering servo slider, WASD and arrow keys, gyro readout, optional differential. |

Only one can run at a time (both use port 8080 and the same motor pins).

## What changed from the Uno Q

- No microcontroller. `mcu.py` is the old `sketch.ino` as a thread: 50 Hz speed control, encoder
  counting, emergency stop, lamps, lidar, gyro. `bridge.py` hands commands and telemetry between it
  and `hardware.py` with the same names the Bridge used, so the driving code is untouched.
- Pins are BCM GPIO numbers in `pins.py`. They are suggestions: wire to them or change them.
- Camera: your USB webcam (`CAMERA_SOURCE = "usb"`, white balance off, image turned 180). Change these in `config.py`.
- Motor PWM is 2 kHz, timed in software by lgpio. The Uno Q used 20 kHz in hardware, and the
  speed-to-PWM line in `mcu.py` was measured at 20 kHz, so wheel speeds may be a little off until
  re-measured with the benchmark tests.

## Lane vision

The webcam is upside down on the car (`CAMERA_FLIP = "180"`) and runs at saturation 80. Lane lines
are found as pink and yellow-green tape, steadied over frames, and the number of lanes is counted
from the lines in view while the car is parked. Obstacles are orange only. All settings are in
`car/python/config.py`. `../yolo/capture.py` saves photos from the car's camera.

## Suggested wiring (BCM GPIO number, header pin)

| Signal | GPIO | Pin |
| --- | --- | --- |
| Left motor IN1 / IN2 | 17 / 27 | 11 / 13 |
| Right motor IN1 / IN2 | 22 / 23 | 15 / 16 |
| Left encoder A / B | 5 / 6 | 29 / 31 |
| Right encoder A / B | 16 / 20 | 36 / 38 |
| Rear lamps 1 / 2, headlights | 24 / 25 / 26 | 18 / 22 / 37 |
| Steering servo signal (steering app) | 18 | 12 |
| Lidar TX to Pi RX | 15 (UART RX) | 10 |
| Gyro, distance and light sensors | 2 (SDA), 3 (SCL) | 3, 5 |

The Pi's pins are 3.3 V only. Power the motors (DRV8833 VM) and the servo (MG995, 4.8-7.2 V,
over 1 A) from the battery or their own supply, never from the Pi's pins, and join all grounds.

## Set up the Pi (once)

    pi/deploy.sh car            # or steering; copies the app and ~/setup.sh to the Pi, starts nothing
    ssh -i ~/.ssh/id_car car@10.194.133.68
    sh ~/setup.sh               # installs the libraries, turns on I2C and the serial port
    sudo reboot

For a steady servo (steering app), also turn on hardware PWM on GPIO18 and reboot:

    echo "dtoverlay=pwm,pin=18,func=2" | sudo tee -a /boot/firmware/config.txt

## Run

    cd ~/steering && ~/carenv/bin/python main.py        # steering app
    cd ~/car/python && ~/carenv/bin/python main.py      # car app

Then open `http://10.194.133.68:8080`. Neither app moves anything by itself: the servo gets no
signal until you press Enable servo, and the car app only drives from the page.

## Not tested on real hardware

The two apps were run against a fake GPIO library on the Mac: motor duty, encoder counting and
speed, the stop on silence, and "no signal on the servo pin before Enable" all behaved. Nothing
has run on the Pi's real pins yet. Likely first problems:

- A motor turns the wrong way: swap its IN1/IN2 in `pins.py`.
- An encoder counts the wrong way: flip its `INVERT_` flag in `pins.py` (car app).
- The gyro does not appear: the BNO085 is known to be fussy on the Pi's I2C. Without it, corner
  turns and obstacle passing do not work. Check `i2cdetect -y 1` shows 0x4A.
- Lidar shows nothing: check `/dev/serial0` is the real UART and the console is off.
