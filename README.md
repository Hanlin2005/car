# Autonomous Car

Raspberry Pi 4 + Arduino Uno R3. The Pi runs `python/main.py` (camera, lane
logic, steering servo, page on port 8080). The Uno R3 runs
`sketch_r3/sketch_r3.ino` (motors and encoders). They talk over USB serial.

Setup, wiring and running: `pi/README.md`. Pin numbers: `sketch_r3/pins.h`.

The older Arduino Uno Q build is on the `uno-q` branch.

## Power

The motor driver is a DRV8833. Its VM input takes 2.7 to 10.8 V, so a pack
of 8 alkaline AA or AAA cells (about 12 V fresh) is too much; 6 cells or a
2S Li-ion pack fits. nSLEEP (SLP or EEP on some boards) must be high or
neither wheel turns. The motor battery only goes to the motor driver, and its
negative ties to the Uno's GND.

A lamp pin only switches a MOSFET or the lamp module's enable input. The lamp
current stays on the battery side.
