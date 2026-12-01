// The only place Uno Q pin numbers are set. sketch/sketch.ino includes this file.
// To swap which physical motor is left, exchange the left and right values.

// Left wheel, DRV8833 channel A. Forward is pin 6, back is pin 5.
const int LEFT_IN1 = 6;                // DRV8833 AIN1
const int LEFT_IN2 = 5;                // DRV8833 AIN2

// Right wheel, DRV8833 channel B. Forward is pin 10, back is pin 9.
const int RIGHT_IN1 = 10;              // DRV8833 BIN2
const int RIGHT_IN2 = 9;               // DRV8833 BIN1

// All three follow the light sensor. Headlights are both lamps on one pin.
const int REAR_LIGHT_1 = 7;
const int REAR_LIGHT_2 = 8;
const int HEADLIGHTS = 13;

// Lidar TX goes to Serial1 RX. A4/A5 are a different I2C bus; the sensors
// use the header pins labeled SDA and SCL, which Wire already owns.
const int LIDAR_RX = 0;
