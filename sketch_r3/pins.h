// The only place pin numbers are set. sketch_r3/sketch_r3.ino includes this file (same map as sketch/pins.h).
// For now Motor1 is the right wheel and Motor2 is the left wheel.
// To swap which physical motor is left, exchange the left and right values.

// Motor2, left wheel, DRV8833 channel A. Forward is pin 6, back is pin 5.
const int LEFT_IN1 = 9;  // DRV8833 BIN1 (new chassis 2026-12-07: axle turned around, old right motor is now the left wheel, reversed)
const int LEFT_IN2 = 10;  // DRV8833 BIN2
const int LEFT_ENC_A = 4;  // encoder A, the tick
const int LEFT_ENC_B = 3;  // encoder B, the direction
const bool INVERT_LEFT_ENCODER = false;

// Motor1, right wheel, DRV8833 channel B. Forward is pin 10, back is pin 9.
const int RIGHT_IN1 = 5;  // DRV8833 AIN2 (old left motor is now the right wheel, reversed)
const int RIGHT_IN2 = 6;  // DRV8833 AIN1
const int RIGHT_ENC_A = 11;
const int RIGHT_ENC_B = 12;
const bool INVERT_RIGHT_ENCODER = true;  // old left encoder, motor direction reversed

// Rear 1 is the left indicator, rear 2 is the right indicator.
// Swap these pins if the rear lamps are wired the other way around.
const int REAR_LIGHT_1 = 7;
const int REAR_LIGHT_2 = 8;
const int HEADLIGHTS = 13;

// Lidar TX goes to Serial1 RX. A4/A5 are a different I2C bus; the sensors
// use the header pins labeled SDA and SCL, which Wire already owns.
const int LIDAR_RX = 0;
