# Autonomous Car (Arduino Uno Q)

Lane following with one PID. The camera finds the lane; the PID turns "how far is the lane's
centre from the centre of the image" into a difference between the two wheels' PWM. There is no
speed, no encoder, no pose, no path and no pure pursuit anywhere.

```
camera -> lane_detector.py -> error at the car (lane widths) -> pid.py -> correction > 0: right wheel TURN_PWM, left 0
                                                                        correction < 0: left wheel TURN_PWM, right 0
```

- `python/config.py`: the PID numbers (`KP`, `KI`, `KD`, `TURN_PWM`) and the camera / lane colour settings.
- `python/lane_follow.py`: the error and the two PWM values. `python/pid.py`: the PID. `python/scurve.py`: the lane-change curve.
- `python/drive.py`: Start / Stop, the start delay, manual driving, the safety watchdog, the run log (`runs/*.csv`).
- `python/camera.py`, `lane_detector.py`, `birdseye.py`, `vision.py`: the image processing and the video.
- `python/web.py`: the page. `python/hardware.py`: the link to the microcontroller.
- `sketch/sketch.ino`: the microcontroller. Raw duty per wheel in, motors out, plus the lamps and a
  brake when the VL53L1X or the lidar sees something close in front.

## What plugs in where

Change a pin in `sketch/pins.h`. That file is the one the sketch compiles.
For now Motor1 is the right wheel and Motor2 is the left wheel. Swapping the
left and right values in `pins.h` swaps which physical wheel is left.

The Uno Q header is the classic Uno layout. D0 is the pin closest to the
USB-C connector on the digital row. The VL53L1X and the BH1750 share the
pins labeled SDA and SCL. A4 and A5 are a different I2C bus.

| PCB | Uno Q |
| --- | --- |
| Motor1 forward (DRV8833 BIN1) | D9 (right wheel) |
| Motor1 back (DRV8833 BIN2) | D10 |
| Motor2 forward (DRV8833 AIN1) | D6 (left wheel) |
| Motor2 back (DRV8833 AIN2) | D5 |
| Rear light 1 | D7 |
| Rear light 2 | D8 |
| Headlights (both) | D13 |
| Time-of-flight SDA, SCL | header SDA, SCL |
| Light sensor SDA, SCL | header SDA, SCL |
| Lidar TX | D0 (RX) |

Power the sensors from 3.3V and tie their ground to a Uno Q GND pin. A lamp
pin only switches a MOSFET or the lamp module's enable input. The lamp
current stays on the battery side, and the battery negative ties to Uno GND.

Power the Uno Q from its USB-C supply. The motor battery only goes to the
motor driver. Tie the battery negative to a Uno Q GND pin as well.

The motor driver is a DRV8833. Its VM input takes 2.7 to 10.8 V, so a pack
of 8 alkaline AA or AAA cells (about 12 V fresh) is too much; 6 cells or a
2S Li-ion pack fits. nSLEEP (SLP or EEP on some boards) must be high or
neither wheel turns. Tie it to 3.3V if the board doesn't pull it up. The
left motor goes on AOUT1/AOUT2 and the right motor on BOUT1/BOUT2.

The camera plugs into a MIPI-CSI connector on the UNO Media Carrier with
the 22-pin ribbon cable. The code reads it through libcamera, so run
`cam -l` on the Uno Q first: if it lists no camera, the code won't see one
either. Set `CAMERA_FLIP` and `CAMERA_HFOV_DEG` in `python/config.py` for
how the camera is mounted and which module it is. To go back to a USB
webcam, set `CAMERA_SOURCE = "usb"`.

## Run

In Arduino App Lab, open this folder and press Run. On a computer on the same network, open
`http://10.194.91.71:8080` (`CAR_IP` in `python/config.py`).

Press **Start**: after `START_DELAY_S` the wheels begin to follow the lane. **Stop** (or the page
closing, or the lane being lost for `LOST_STOP_S`) stops them. The page has boxes for Kp, Ki, Kd and the
Turn PWM that apply immediately; put the numbers you settle on into `python/config.py`.

While following, press **Left** or **Right** on the video (the arrows on its edges) to change lanes. The PID
always has one reference. Following, it is the centre of the car's lane. Merging, it is an **S-shaped curve**
(`python/scurve.py`, a quintic with zero sideways speed and acceleration at both ends) that starts at the car's
current position and ends at the centre of the next lane, so the target never jumps. The curve is drawn in white on
the camera view and the top-down view. The car is done when the S has ended, the camera says it is in the new lane
and it has stayed within `MERGE_DONE_WIDTHS` of that lane's centre for `MERGE_SETTLE_S`. A request needs a fresh,
confirmed floor position in the current lane. The merge pauses if the floor position is lost and stops the run if the
car is not settled `MERGE_TIMEOUT_S` after the S ends. The **Merge** slider on the page scales the S's duration
(`MERGE_RAMP_S / slider`).

The S is in time, not distance (there is no odometer), so `MERGE_RAMP_S` has to suit the car's speed: about 80 cm
divided by its forward speed. If the car lags behind the curve and swings across the lane, make it longer (slider
below 1.0). Each run's CSV has `pos`, `target_pos` and `merge_lane` columns, so you can plot the S against where the
car really went. The lane recognition is main's, including its edge-of-image tape fix.

The PID and merge settings in `config.py` are first guesses and have not been tuned on the car. Tune in this
order: Kp until it follows but swings, then Kd until the swing dies, then Ki only if it drifts to one side.
Each run is saved to `runs/run-*.csv` (error, P, I, D, correction, left and right PWM per frame).
