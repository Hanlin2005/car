// Uno Q microcontroller: DRV8833 motors from a raw duty cycle, lamps, and the obstacle stop.
// The Linux side (python/main.py) sends a PWM percent for each wheel over the Bridge.
// There are no encoders and no speed control here: the duty goes straight to the motors.

#include <Arduino_RouterBridge.h>
#include <Wire.h>
#include <VL53L1X.h>
#include <BH1750.h>
#include "pins.h"

static_assert(LIDAR_RX == 0, "lidar TX is wired to Serial1 RX");

// ---------- Settings ----------
const float STOP_DISTANCE_CM = 15;         // VL53L1X and lidar emergency stop distance (cm)
const float LIGHT_ON_LUX = 20;             // lamps on when darker than this
const float LIGHT_OFF_LUX = 60;            // lamps off when brighter than this
const unsigned long LIGHT_PERIOD_MS = 200; // BH1750 is read about 5 times a second
const unsigned long CMD_TIMEOUT_MS = 300;  // stop if Python goes quiet while following
const unsigned long WEB_TIMEOUT_MS = 750;  // manual driving, the page sends slower
const unsigned long CONTROL_PERIOD_MS = 20;    // 50 Hz
const unsigned long TELEMETRY_PERIOD_MS = 50;  // 20 Hz telemetry

// ---------- State ----------
int dutyLeft = 0, dutyRight = 0;           // -255..255, from Python
unsigned long lastCmdMs = 0;
bool estop = false;
float frontCm = 1000;
float tofCm = -1;                          // VL53L1X cm, -1 if there is no reading
float lux = -1;                            // BH1750, -1 if there is no reading
bool lightsOn = false;
bool forceLightsOn = false;
bool automaticLightsOn = false;
bool tofOk = false;
bool lightOk = false;
VL53L1X tof;
BH1750 lightMeter;
bool following = false;                    // true: an obstacle brakes. false (manual): forward is blocked.

// ========== Motors ==========
// PWM. analogWrite() on this board is fixed at 500 Hz (PWM_HZ(500) in the board
// definition). For 20 kHz the timer period is set directly with Zephyr's pwm_set_dt(),
// using the same channel list the core builds from the board definition. Index of each
// motor pin in that list (the board's "pwms" order: D2 D3 D5 D6 D7 D8 D9 D10 ...).
#define PWM_SPEC(n, p, i) PWM_DT_SPEC_GET_BY_IDX(n, i),
static const struct pwm_dt_spec pwmSpecs[] = {DT_FOREACH_PROP_ELEM(DT_PATH(zephyr_user), pwms, PWM_SPEC)};

int pwmIndex(int pin) {
  switch (pin) {
    case 5:  return 2;    // TIM1 ch4
    case 6:  return 3;    // TIM3 ch4
    case 9:  return 6;    // TIM4 ch3
    case 10: return 7;    // TIM4 ch4
    default: return -1;
  }
}

// DRV8833 drive style, measured with the Car Benchmark app: fast decay at 20 kHz.
//   fast decay: forward = PWM on IN1 with IN2 low (backward: PWM on IN2, IN1 low);
//               the motor coasts between pulses.
//   slow decay: forward = IN1 high, PWM on IN2 with the duty inverted; brakes between pulses.
// With slow decay the right motor ran at full speed whatever the duty was, so the
// measured speed lines below are for fast decay. Change these two together with them.
const bool FAST_DECAY = true;
const bool PWM_20KHZ = true;       // false: analogWrite's 500 Hz

// value 0..255 as analogWrite. The pin must have had one analogWrite() call first
// (setupMotors does that), which applies the channel's pin mux. If the direct call
// fails, fall back to analogWrite.
void writePwm(int pin, int value) {
  value = constrain(value, 0, 255);
  int idx = pwmIndex(pin);
  if (!PWM_20KHZ || idx < 0) {
    analogWrite(pin, value);
    return;
  }
  const uint32_t period = PWM_USEC(50);                       // 20 kHz
  const uint32_t pulse = (uint32_t)(((uint64_t)period * value) / 255);
  if (pwm_set_dt(&pwmSpecs[idx], period, pulse) != 0) analogWrite(pin, value);
}

void setupMotors() {
  pinMode(LEFT_IN1, OUTPUT);  pinMode(LEFT_IN2, OUTPUT);
  pinMode(RIGHT_IN1, OUTPUT); pinMode(RIGHT_IN2, OUTPUT);
  analogWrite(LEFT_IN1, 0);   analogWrite(LEFT_IN2, 0);       // sets up each pin's PWM channel
  analogWrite(RIGHT_IN1, 0);  analogWrite(RIGHT_IN2, 0);
}

// DRV8833, one IN1/IN2 pair per wheel:
//   IN1  IN2   result
//   1    0     forward drive
//   0    1     backward drive
//   0    0     coast
//   1    1     brake
// The DRV8833 pulls a disconnected input low, so with one wire missing the motor
// can be driven at full speed. Idle and timeouts coast; only the emergency stop brakes.
void driveMotor(int in1, int in2, int power) {  // power: -255..255
  power = constrain(power, -255, 255);
  int duty = abs(power);
  if (power == 0) {
    writePwm(in1, 0);
    writePwm(in2, 0);
  } else if (!FAST_DECAY) {
    if (power > 0) {
      writePwm(in1, 255);
      writePwm(in2, 255 - duty);
    } else {
      writePwm(in1, 255 - duty);
      writePwm(in2, 255);
    }
  } else {
    if (power > 0) {
      writePwm(in1, duty);
      writePwm(in2, 0);
    } else {
      writePwm(in1, 0);
      writePwm(in2, duty);
    }
  }
}

void stopMotors() {  // coast
  writePwm(LEFT_IN1, 0);  writePwm(LEFT_IN2, 0);
  writePwm(RIGHT_IN1, 0); writePwm(RIGHT_IN2, 0);
}

void brakeMotors() {
  writePwm(LEFT_IN1, 255);  writePwm(LEFT_IN2, 255);
  writePwm(RIGHT_IN1, 255); writePwm(RIGHT_IN2, 255);
}

// ========== VL53L1X, BH1750, and lamps ==========
// Both sensors share the header SDA/SCL bus (Wire). A failed distance read
// is -1, which does not trip the stop. A failed light read leaves the lamps off.
const uint8_t BH1750_ADDRESS = 0x23;
const unsigned long TOF_STALE_MS = 200;    // no new VL53L1X sample this long = no reading
unsigned long lastTofMs = 0;
void writeLights(bool on) {
  lightsOn = on;
  digitalWrite(REAR_LIGHT_1, on ? HIGH : LOW);
  digitalWrite(REAR_LIGHT_2, on ? HIGH : LOW);
  digitalWrite(HEADLIGHTS, on ? HIGH : LOW);
}

// True if something acknowledges this I2C address. The sensor libraries' own
// init is only run when it does, so the car still boots and drives with a
// sensor unplugged (its readings stay -1).
const uint8_t TOF_ADDRESS = 0x29;
bool i2cPresent(uint8_t address) {
  Wire.beginTransmission(address);
  return Wire.endTransmission() == 0;
}

void setupSensors() {
  pinMode(REAR_LIGHT_1, OUTPUT);
  pinMode(REAR_LIGHT_2, OUTPUT);
  pinMode(HEADLIGHTS, OUTPUT);
  writeLights(false);

  Wire.begin();
  tof.setBus(&Wire);
  tof.setTimeout(500);
  tofOk = i2cPresent(TOF_ADDRESS) && tof.init();
  if (!tofOk) {
    Serial.println("VL53L1X not found on SDA/SCL");
  } else {
    // Short mode reaches about 130 cm, plenty for the stop distance, and allows
    // the 20 ms minimum budget. The period must be at least the budget.
    tof.setDistanceMode(VL53L1X::Short);
    tof.setMeasurementTimingBudget(20000);
    tof.startContinuous(25);
  }
  lightOk = i2cPresent(BH1750_ADDRESS) &&
            lightMeter.begin(BH1750::CONTINUOUS_HIGH_RES_MODE, BH1750_ADDRESS, &Wire);
  if (!lightOk) Serial.println("BH1750 not found on SDA/SCL");
}

// Non-blocking: called every control tick (20 ms), keeps the last sample
// until the next one is ready.
float readTofFront() {
  if (!tofOk) {
    tofCm = -1;
    return tofCm;
  }
  if (tof.dataReady()) {
    uint16_t mm = tof.read(false);
    lastTofMs = millis();
    // Out of range, low signal, and wrap-around come back as a non-valid
    // status with a meaningless distance (often 0). None is an obstacle.
    if (tof.ranging_data.range_status == VL53L1X::RangeValid) tofCm = mm / 10.0f;
    else tofCm = -1;
  } else if (millis() - lastTofMs > TOF_STALE_MS) {
    tofCm = -1;
  }
  return tofCm;
}

void updateLights() {
  float reading = lightOk ? lightMeter.readLightLevel() : -1;
  lux = reading >= 0 ? reading : -1;
  if (lux < 0 || lux > LIGHT_OFF_LUX) automaticLightsOn = false;
  else if (lux < LIGHT_ON_LUX) automaticLightsOn = true;
  bool on = forceLightsOn || automaticLightsOn;
  if (lightsOn != on) writeLights(on);
}

// ========== Bridge handlers (Python -> MCU) ==========
// Raw duty cycle in percent (-100..100) for each wheel.
void set_duty(float leftPct, float rightPct) {
  dutyLeft = (int)(leftPct * 255.0 / 100.0);
  dutyRight = (int)(rightPct * 255.0 / 100.0);
  lastCmdMs = millis();
}

void stop_car() {
  dutyLeft = dutyRight = 0;
  lastCmdMs = 0;
}

void set_mode(String mode) {
  following = (mode == "follow");
}

void set_all_lights(bool enabled) {
  if (forceLightsOn == enabled) return;
  forceLightsOn = enabled;
  writeLights(enabled || automaticLightsOn);
}

// ========== Lidar (STL19P / LD19) on Serial1: lidar TX -> D0 (RX) ==========
// 47-byte packets at 230400 baud, 12 distance points each. The sketch keeps the
// latest distance for every whole degree and sends the nearest object in each
// direction to Python.
const int LIDAR_ANGLE_OFFSET_DEG = 0;   // rotate if the lidar's 0 deg isn't the car's front
const int LIDAR_HALF_WIDTH_DEG = 15;    // each direction covers +/- this many degrees
const unsigned long LIDAR_STALE_MS = 500;

uint16_t lidarMm[360];
uint32_t lidarMs[360];
uint8_t lidarBuf[47];
int lidarLen = 0;
long lidarGood = 0, lidarBad = 0, lidarBytes = 0;

uint8_t lidarCrc(const uint8_t* d, int n) {
  uint8_t crc = 0;
  for (int i = 0; i < n; i++) {
    crc ^= d[i];
    for (int k = 0; k < 8; k++) crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x4D) : (uint8_t)(crc << 1);
  }
  return crc;
}

void lidarDecode() {
  float startDeg = (lidarBuf[4] | (lidarBuf[5] << 8)) / 100.0;
  float endDeg = (lidarBuf[42] | (lidarBuf[43] << 8)) / 100.0;
  if (endDeg < startDeg) endDeg += 360.0;
  float step = (endDeg - startDeg) / 11.0;
  uint32_t now = millis();
  for (int i = 0; i < 12; i++) {
    int angle = ((int)(startDeg + step * i + 0.5)) % 360;
    lidarMm[angle] = lidarBuf[6 + i * 3] | (lidarBuf[7 + i * 3] << 8);
    lidarMs[angle] = now;
  }
}

// Call often: the serial buffer is small and the lidar sends ~23 KB/s
void lidarPoll() {
  while (Serial1.available()) {
    uint8_t b = Serial1.read();
    lidarBytes++;
    if (lidarLen == 0) {
      if (b == 0x54) lidarBuf[lidarLen++] = b;
    } else if (lidarLen == 1) {
      if (b == 0x2C) lidarBuf[lidarLen++] = b;
      else lidarLen = 0;
    } else {
      lidarBuf[lidarLen++] = b;
      if (lidarLen == 47) {
        if (lidarCrc(lidarBuf, 46) == lidarBuf[46]) { lidarDecode(); lidarGood++; }
        else lidarBad++;
        lidarLen = 0;
      }
    }
  }
}

// Nearest valid distance in cm within +/- half-width of centerDeg, or -1
float lidarSector(int centerDeg) {
  uint32_t now = millis();
  uint16_t best = 0;
  for (int off = -LIDAR_HALF_WIDTH_DEG; off <= LIDAR_HALF_WIDTH_DEG; off++) {
    int a = ((centerDeg + off) % 360 + 360) % 360;
    if (lidarMm[a] > 0 && now - lidarMs[a] < LIDAR_STALE_MS) {
      if (best == 0 || lidarMm[a] < best) best = lidarMm[a];
    }
  }
  return best ? best / 10.0 : -1.0;       // mm -> cm
}

// ========== Main ==========
void setup() {
  Serial.begin(115200);
  Serial1.begin(230400);   // lidar TX on LIDAR_RX (D0). D1 stays free.
  Bridge.begin();
  Bridge.provide("set_duty", set_duty);
  Bridge.provide("stop", stop_car);
  Bridge.provide("set_mode", set_mode);
  Bridge.provide("set_all_lights", set_all_lights);

  setupMotors();
  setupSensors();
}

void loop() {
  lidarPoll();

  static unsigned long lastControl = 0, lastTelemetry = 0, lastLight = 0;
  unsigned long now = millis();

  if (now - lastLight >= LIGHT_PERIOD_MS) {
    lastLight = now;
    updateLights();
  }

  if (now - lastControl >= CONTROL_PERIOD_MS) {
    lastControl = now;

    float front = lidarSector(LIDAR_ANGLE_OFFSET_DEG);
    frontCm = front < 0 ? 1000.0 : front;

    // Safety: stop on its own, no matter what Python says.
    // An obstacle brakes. Python going quiet coasts (see driveMotor).
    readTofFront();
    bool tofClose = tofCm >= 0 && tofCm < STOP_DISTANCE_CM;
    bool blocked = tofClose || (front >= 0 && front < STOP_DISTANCE_CM);
    unsigned long timeout = following ? CMD_TIMEOUT_MS : WEB_TIMEOUT_MS;
    bool pythonSilent = lastCmdMs == 0 || (now - lastCmdMs) > timeout;
    estop = following && blocked;
    if (estop || pythonSilent) {
      if (estop) brakeMotors();
      else stopMotors();
    } else {
      int left = dutyLeft, right = dutyRight;
      // Manual driving can still reverse; forward is blocked.
      if (blocked) {
        if (left > 0) left = 0;
        if (right > 0) right = 0;
      }
      driveMotor(LEFT_IN1, LEFT_IN2, left);
      driveMotor(RIGHT_IN1, RIGHT_IN2, right);
    }
  }

  if (now - lastTelemetry >= TELEMETRY_PERIOD_MS) {
    lastTelemetry = now;
    Bridge.notify("telemetry", frontCm, estop);
    Bridge.notify("sensors", tofCm, lux, lightsOn);
  }
}
