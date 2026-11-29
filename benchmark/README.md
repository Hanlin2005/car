# Car Benchmark

A separate Arduino App Lab app for measuring how PWM, encoder speed and real
speed relate. It is not the driving app: stop "Autonomous Car" before starting it
(both use the microcontroller and port 8080).

Open `http://car.local:8080`.

1. Set the PWM % of the left and right motor (slider or type a number).
2. Press **GO**, press **STOP** (or Space). The chip times the run from Go to Stop
   and zeroes the encoder counters at Go.
3. Measure how far the car really went (start to where it stopped) and type it into
   the run's "Real cm" box. The page computes the slip, the real speed and the
   effective cm per encoder tick, and fits lines through the runs.

Every run is saved to `runs/bench-<date>.csv` in the app folder (also downloadable
from the page). Raw encoder ticks are recorded, so any cm-per-tick can be applied later.

`deploy.sh [user@host]` copies this app to the board (and refreshes `sketch/pins.h`
from the car sketch so the pin numbers stay in one place).
