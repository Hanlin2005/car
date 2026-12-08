# Steering calibration: baseline of 2026-12-08

These are the values the code uses now. Change them only from new measurements, and update this
file with them.

## Driven on the floor

Half circles, measured straight across between the start and end marks of the outer rear tyre.

| Servo pulse | Measured | In cm | Wheel angle from it |
| --- | --- | --- | --- |
| 720 us | 32 in | 81.3 | 26.1 deg left |
| 1000 us | 56 in | 142.2 | 14.4 deg left |
| 1600 us | 39 in | 99.1 | 21.2 deg right |
| 1680 us | 42 in | 106.7 | 19.6 deg right |

Straight lines:

* At 1375 us the car pulled 8 in (20.3 cm) right in 40.5 in (102.9 cm): 3.5 deg right.
* At 1310 us it went straight.

Wheel angle = atan(wheelbase / (distance / 2 - track / 2)), with wheelbase 16.5 cm and track
13.97 cm.

## In the code (`python/steering.py`)

| Setting | Value |
| --- | --- |
| `SERVO_CENTER_US` | 1310 |
| `WHEEL_ANGLE_POINTS` (angle to servo pulse) | 720: 26.1, 1000: 14.4, 1310: 0, 1375: -3.5, 1600 and 1680: -20.4 |
| `MAX_STEER_LEFT_DEG` | 26.1 (tightest radius 34 cm) |
| `MAX_STEER_RIGHT_DEG` | 20.4 (tightest radius 44 cm) |

+ is left. 1600 and 1680 differ by less than the measuring error, so both use their average.
The radius is at the middle of the rear axle. `WHEELBASE_CM` and `TRACK_CM` are also at the top of
`sketch_r3/sketch_r3.ino`: change both together.

## Not checked yet

* The circles have not been repeated with these values and the differential on.
* The track width is the old chassis value. Measure it and recompute the angles.
* Corners and obstacle passing have not been driven with front-wheel steering.

## Servo arm readings (not used)

Read by hand with the car standing still and converted with the CAD linkage, they gave much
sharper angles (720: 41.7, 1000: 25.9, 1600: -25.8, 1680: -31.8) than the car drove.

## Measuring again

On the Pi, with the car app stopped: `python3 pi/steer_cal.py`, then open port 8081. Choose a wheel
angle, hold Drive, measure the circle (or the drift, at 0) and save. The page shows the lines to
put in `python/steering.py`.
