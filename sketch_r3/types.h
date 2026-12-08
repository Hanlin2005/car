// Types used in function signatures. They live here because the Arduino builder
// inserts prototypes for every function above the first line of the .ino.
#pragma once
#include <Arduino.h>

struct EncTiming {
  volatile unsigned long lastA = 0;
  volatile unsigned long pdSum = 0, pdCount = 0;
  volatile unsigned long offSum = 0, offCount = 0;
};

struct SpeedPI { float integral = 0; };

struct PinRef { volatile uint8_t* in; uint8_t mask; };
