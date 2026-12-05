// Uno Q microcontroller: DRV8833 motors, encoders, lidar, and the safety stop.
// The Linux side (python/main.py) sends target wheel speeds over the Bridge.

#include <Arduino_RouterBridge.h>
#include <Wire.h>
#include <VL53L1X.h>
#include <BH1750.h>
#include <SparkFun_BNO080_Arduino_Library.h>
#include "pins.h"

static_assert(LIDAR_RX == 0, "lidar TX is wired to Serial1 RX");

// ---------- Motor test ----------
// true = ignore Python and just spin the motors back and forth (see motorTest()).
// Set to false for normal driving.
const bool MOTOR_TEST = false;

// ---------- Settings ----------
const float STOP_DISTANCE_CM = 15;         // VL53L1X and lidar emergency stop distance (cm)
const float LIGHT_ON_LUX = 20;             // lamps on when darker than this
const float LIGHT_OFF_LUX = 60;            // lamps off when brighter than this
const unsigned long LIGHT_PERIOD_MS = 200; // BH1750 is read about 5 times a second
const unsigned long INDICATOR_HALF_PERIOD_MS = 350;
const unsigned long CAMERA_LIGHT_TIMEOUT_MS = 1000;
const unsigned long CAMERA_LIGHT_BRIGHT_DWELL_MS = 2000;
const float CAMERA_LIGHT_HYSTERESIS = 15;
const unsigned long CMD_TIMEOUT_MS = 300;  // stop if Python goes quiet
const unsigned long WEB_TIMEOUT_MS = 750;  // manual driving, the page sends slower
const unsigned long CONTROL_PERIOD_MS = 20;    // 50 Hz speed control
const unsigned long TELEMETRY_PERIOD_MS = 50;  // 20 Hz telemetry
const float CM_PER_TICK = 0.098;           // wheel circumference / ticks per rev, in cm. Calibrated 2026-11-19
                                           // from two tape-measured runs (100.5 cm enc -> 191.8 cm at 0.05;
                                           // 101.6 cm enc -> 105.4 cm at 0.095).
const float KP_STRAIGHT_HOLD = 4.0;        // cm/s of trim per cm the wheels differ (same number in m or cm)

// ---------- BNO085 ----------
// Read over I2C at 0x4A on the same bus as the ToF and light sensors, the way the IMU Test app does
// it (which works): wait a moment after boot, call imu.begin(0x4A, Wire) with no probing first, and
// try again every second until it answers. The gyroscope gives the turn rate (python/turnrate.py);
// the game rotation vector gives the orientation for the page.
const uint8_t IMU_ADDRESS = 0x4A;
const unsigned long IMU_START_MS = 1500;   // do not try before this long after boot (the sensor needs time)
const unsigned long IMU_RETRY_MS = 1000;
const unsigned long IMU_SILENT_MS = 500;   // no report for this long: the sensor dropped out, start it again
const unsigned long IMU_POLL_MS = 2;       // look for a new report this often (the chip makes one every 10 ms)
const unsigned long IMU_SEND_MS = 20;      // 50 Hz to the Linux side
BNO080 imu;
bool imuOk = false;
float gyroX = 0, gyroY = 0, gyroZ = 0;     // rad/s about the sensor's own axes
float quatW = 1, quatX = 0, quatY = 0, quatZ = 0;
unsigned long imuCount = 0;                // reports read so far

// ---------- State ----------
float targetLeft = 0, targetRight = 0;     // cm/s from Python
bool openLoop = false;                     // true = raw duty cycle, no speed control
int dutyLeft = 0, dutyRight = 0;           // -255..255, used when openLoop
float speedLeft = 0, speedRight = 0;       // cm/s measured
float distLeft = 0, distRight = 0;         // cm travelled since start
volatile long ticksLeft = 0, ticksRight = 0;
unsigned long lastCmdMs = 0;
bool estop = false;
float frontCm = 1000;
float tofCm = -1;                          // VL53L1X cm, -1 if there is no reading
float lux = -1;                            // BH1750, -1 if there is no reading
bool lightsOn = false;
bool forceLightsOn = false;
bool automaticLightsOn = false;
float cameraBrightness = -1;
float cameraLightThreshold = 45;
unsigned long lastCameraLightMs = 0;
unsigned long cameraBrightSince = 0;
bool cameraLightsOn = false;
int indicatorDirection = 0;  // negative = left, positive = right
unsigned long indicatorStart = 0;
bool tofOk = false;
bool lightOk = false;
VL53L1X tof;
BH1750 lightMeter;
String runMode = "idle";
bool speedControlEnabled = false;  // web page can turn the per-wheel encoder PI on (off: PWM from the measured line only)
bool straightHoldEnabled = false;  // web page can turn encoder straightening on
bool straightHoldOn = false;
float straightRef = 0;

// Speed controller state per wheel. Declared up here, before any function:
// the Arduino builder adds function prototypes above the first function,
// so types used in function parameters must be defined before it.
struct SpeedPI { float integral = 0; };
SpeedPI piLeft, piRight;

// ========== Encoders ==========
// B's level at A's rising edge tells which way the wheel turns.
// If a wheel reads negative while driving forward, flip its +/- in pins.h.
// Encoder timing, same as the scope readings (microseconds):
//   pd  = time between A rising edges (period)
//   2-1 = time from an A rising edge to the next B rising edge
struct EncTiming {
  volatile unsigned long lastA = 0;
  volatile unsigned long pdSum = 0, pdCount = 0;
  volatile unsigned long offSum = 0, offCount = 0;
};
EncTiming timingLeft, timingRight;
const unsigned long MAX_PERIOD_US = 100000;  // ignore gaps longer than this (wheel was stopped)

void recordA(EncTiming& t) {
  unsigned long now = micros();
  if (t.lastA && now - t.lastA < MAX_PERIOD_US) { t.pdSum += now - t.lastA; t.pdCount++; }
  t.lastA = now;
}

void recordB(EncTiming& t) {
  unsigned long now = micros();
  if (t.lastA && now - t.lastA < MAX_PERIOD_US) { t.offSum += now - t.lastA; t.offCount++; }
}

// Average pd and 2-1 (in ms) since the last call; 0 if no edges were seen
void readTiming(EncTiming& t, float& pdMs, float& offMs) {
  noInterrupts();
  pdMs = t.pdCount ? t.pdSum / 1000.0 / t.pdCount : 0;
  offMs = t.offCount ? t.offSum / 1000.0 / t.offCount : 0;
  t.pdSum = t.pdCount = t.offSum = t.offCount = 0;
  interrupts();
}

void onLeftTick() {
  int dir = digitalRead(LEFT_ENC_B) ? 1 : -1;
  if (INVERT_LEFT_ENCODER) dir = -dir;
  ticksLeft += dir;
  recordA(timingLeft);
}
void onRightTick() {
  int dir = digitalRead(RIGHT_ENC_B) ? 1 : -1;
  if (INVERT_RIGHT_ENCODER) dir = -dir;
  ticksRight += dir;
  recordA(timingRight);
}
void onLeftB()  { recordB(timingLeft); }
void onRightB() { recordB(timingRight); }

void setupEncoders() {
  pinMode(LEFT_ENC_A, INPUT_PULLUP);  pinMode(LEFT_ENC_B, INPUT_PULLUP);
  pinMode(RIGHT_ENC_A, INPUT_PULLUP); pinMode(RIGHT_ENC_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(LEFT_ENC_A), onLeftTick, RISING);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_A), onRightTick, RISING);
  attachInterrupt(digitalPinToInterrupt(LEFT_ENC_B), onLeftB, RISING);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_B), onRightB, RISING);
}

// Speed is averaged over the last SPEED_WINDOW control periods (100 ms at
// 50 Hz). One period alone is only ~4 ticks at 20 cm/s, so the speed would
// jump in 5 cm/s steps and the PI gains would have to stay tiny.
const int SPEED_WINDOW = 5;
long winTicksL[SPEED_WINDOW] = {0}, winTicksR[SPEED_WINDOW] = {0};
float winDt[SPEED_WINDOW] = {0};
int winIdx = 0;

void updateMeasuredSpeeds(float dt) {
  noInterrupts();
  long l = ticksLeft, r = ticksRight;
  ticksLeft = ticksRight = 0;
  interrupts();
  distLeft += l * CM_PER_TICK;
  distRight += r * CM_PER_TICK;
  winTicksL[winIdx] = l;
  winTicksR[winIdx] = r;
  winDt[winIdx] = dt;
  winIdx = (winIdx + 1) % SPEED_WINDOW;
  long sumL = 0, sumR = 0;
  float sumDt = 0;
  for (int i = 0; i < SPEED_WINDOW; i++) {
    sumL += winTicksL[i];
    sumR += winTicksR[i];
    sumDt += winDt[i];
  }
  if (sumDt <= 0) sumDt = dt;
  speedLeft = sumL * CM_PER_TICK / sumDt;
  speedRight = sumR * CM_PER_TICK / sumDt;
}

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

// ========== Wheel speed -> PWM ==========
// The speed comes from a line measured with the Car Benchmark app (2026-11-29): the real
// speed of the car over the floor, from a tape-measured distance and the run time, against
// the right motor's PWM percent, with the motors on fast decay at 20 kHz:
//     real speed (cm/s) = FF_CMPS_PER_PCT * percent + FF_INTERCEPT_CMPS     (R2 0.90, 8 runs)
// The left motor needs LEFT_EXTRA_PCT more PWM than the right one for the same speed.
// Measured only from 10 to 21 cm/s (50% to 59%): outside that the line is an
// extrapolation, so add runs with the benchmark app and update these numbers.
// No encoder is read to set the speed. The encoder correction below (KP/KI, on top of
// the line) is off unless the page turns it on.
// 2026-11-30, fresh battery pack: the 11-29 line (1.15, -48.7, measured on a sagging pack)
// gave 1.3-2x the commanded speed and no steering authority. Interim refit from the right
// encoder in three lane-following runs (551 samples, 54-100%, rms 17 cm/s, noisy: the car
// was accelerating). Re-measure with the Car Benchmark app and replace these.
const float FF_CMPS_PER_PCT = 0.95;
const float FF_INTERCEPT_CMPS = -26.8;
const float LEFT_EXTRA_PCT = 1.0;
// Optional encoder correction on top, PI per wheel (speedControlEnabled, off by default).
const float KP_SPEED = 3.0;     // PWM per cm/s of error
const float KI_SPEED = 2.5;     // PWM per cm/s per second
const float I_BAND = 8.0;       // cm/s: only integrate inside this error band (anti-windup)
const float I_LIMIT = 50.0;     // max PWM the integral can add

int speedToPower(SpeedPI& pi, bool isLeft, float target, float measured, float dt) {
  if (target == 0) { pi.integral = 0; return 0; }
  float pct = (fabs(target) - FF_INTERCEPT_CMPS) / FF_CMPS_PER_PCT;
  if (isLeft) pct += LEFT_EXTRA_PCT;
  float power = constrain(pct, 0.0f, 100.0f) * 2.55f;       // percent -> 0..255
  if (speedControlEnabled) {
    float sign = target > 0 ? 1.0f : -1.0f;
    float error = target - measured;
    if (fabs(error) < I_BAND) {
      pi.integral = constrain(pi.integral + KI_SPEED * error * dt, -I_LIMIT, I_LIMIT);
    }
    return (int)(sign * power + KP_SPEED * error + pi.integral);
  }
  pi.integral = 0;
  return (int)(target > 0 ? power : -power);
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
}

void updateLampOutputs(unsigned long now, int direction) {
  const bool cameraFresh = cameraBrightness >= 0 && now - lastCameraLightMs <= CAMERA_LIGHT_TIMEOUT_MS;
  if (!cameraFresh || cameraLightThreshold <= 0) {
    cameraLightsOn = false;
    cameraBrightSince = 0;
  } else if (cameraBrightness < cameraLightThreshold) {
    cameraLightsOn = true;
    cameraBrightSince = 0;
  } else if (cameraBrightness >= min(255.0f, cameraLightThreshold + CAMERA_LIGHT_HYSTERESIS)) {
    if (cameraBrightSince == 0) cameraBrightSince = now;
    if (now - cameraBrightSince >= CAMERA_LIGHT_BRIGHT_DWELL_MS) cameraLightsOn = false;
  } else {
    cameraBrightSince = 0;
  }

  if (direction != indicatorDirection) {
    indicatorDirection = direction;
    indicatorStart = now;
  }
  if (runMode == "light_test" && !forceLightsOn) return;
  const bool steady = forceLightsOn || (cameraFresh ? cameraLightsOn : automaticLightsOn);
  const bool flash = ((now - indicatorStart) / INDICATOR_HALF_PERIOD_MS) % 2 == 0;
  const bool rearLeft = indicatorDirection < 0 ? flash : steady;
  const bool rearRight = indicatorDirection > 0 ? flash : steady;
  digitalWrite(REAR_LIGHT_1, rearLeft ? HIGH : LOW);
  digitalWrite(REAR_LIGHT_2, rearRight ? HIGH : LOW);
  digitalWrite(HEADLIGHTS, steady ? HIGH : LOW);
  lightsOn = rearLeft || rearRight || steady;
}

int turnIndicator(float left, float right, float deadband) {
  if (runMode != "drive" && runMode != "web" && runMode != "heading_align") return 0;
  const float difference = right - left;
  return difference > deadband ? -1 : difference < -deadband ? 1 : 0;
}

// ========== Bridge handlers (Python -> MCU) ==========
void set_wheel_speeds(float left, float right) {
  targetLeft = left;
  targetRight = right;
  openLoop = false;
  lastCmdMs = millis();
}

// Raw duty cycle in percent (-100..100), bypasses speed control. For testing.
void set_duty(float leftPct, float rightPct) {
  dutyLeft = (int)(leftPct * 255.0 / 100.0);
  dutyRight = (int)(rightPct * 255.0 / 100.0);
  openLoop = true;
  lastCmdMs = millis();
}

void stop_car() {
  targetLeft = targetRight = 0;
  openLoop = false;
  dutyLeft = dutyRight = 0;
  lastCmdMs = 0;
  straightHoldOn = false;
}

void set_mode(String mode) {
  if (runMode == "light_test" && mode != "light_test") {
    automaticLightsOn = false;
    writeLights(forceLightsOn);
  }
  runMode = mode;
}

void set_all_lights(bool enabled) {
  if (forceLightsOn == enabled) return;
  forceLightsOn = enabled;
  if (enabled || runMode != "light_test") writeLights(enabled || automaticLightsOn);
}

void set_camera_light(float brightness, float threshold) {
  cameraBrightness = brightness;
  cameraLightThreshold = constrain(threshold, 0.0f, 255.0f);
  lastCameraLightMs = millis();
}

// Light test only. Each argument turns that lamp on or off.
void set_lamps(bool rear1, bool rear2, bool head) {
  if (runMode != "light_test" || forceLightsOn) return;
  digitalWrite(REAR_LIGHT_1, rear1 ? HIGH : LOW);
  digitalWrite(REAR_LIGHT_2, rear2 ? HIGH : LOW);
  digitalWrite(HEADLIGHTS, head ? HIGH : LOW);
  lightsOn = rear1 || rear2 || head;
}

// Web page toggle. Off drives each wheel from feed-forward only.
void set_speed_control(bool enabled) {
  speedControlEnabled = enabled;
}

// Web page toggle. Off leaves the commanded wheel speeds alone.
void set_straight_hold(bool enabled) {
  straightHoldEnabled = enabled;
  if (!enabled) straightHoldOn = false;
}

// While driving straight from the web page, slow the wheel that has gone further.
void holdStraight(float &left, float &right) {
  if (!straightHoldEnabled || runMode != "web" || left != right || left == 0) {
    straightHoldOn = false;
    return;
  }
  float drift = distLeft - distRight;
  if (!straightHoldOn) {
    straightRef = drift;
    straightHoldOn = true;
  }
  float limit = 0.5f * fabs(left);
  float trim = constrain(KP_STRAIGHT_HOLD * (drift - straightRef), -limit, limit);
  left -= trim;
  right += trim;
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
  Bridge.provide("set_wheel_speeds", set_wheel_speeds);
  Bridge.provide("set_duty", set_duty);
  Bridge.provide("stop", stop_car);
  Bridge.provide("set_mode", set_mode);
  Bridge.provide("set_speed_control", set_speed_control);
  Bridge.provide("set_straight_hold", set_straight_hold);
  Bridge.provide("set_lamps", set_lamps);
  Bridge.provide("set_all_lights", set_all_lights);
  Bridge.provide("set_camera_light", set_camera_light);
  Bridge.provide("reset_imu", reset_imu);

  setupMotors();
  setupEncoders();
  setupSensors();
}

// ========== Motor test ==========
// Runs each motor forward and backward, first at full power with plain
// digitalWrite, then at 60% through driveMotor (PWM, same decay mode as
// driving). Prints encoder ticks.
// If nothing moves at full power, check the DRV8833's VM, GND, and nSLEEP.
// If full power works but PWM doesn't, the pins don't support PWM.

// Both inputs low coasts on the DRV8833. Stop with the same method used to
// start, so PWM doesn't keep running.
void coastMotors(bool usePwm) {
  int pins[] = {LEFT_IN1, LEFT_IN2, RIGHT_IN1, RIGHT_IN2};
  for (int pin : pins) {
    if (usePwm) analogWrite(pin, 0);
    else digitalWrite(pin, LOW);
  }
}

void testStep(const char* label, int in1, int in2, int power, bool usePwm) {
  noInterrupts();
  ticksLeft = ticksRight = 0;
  interrupts();

  Serial.print("TEST: ");
  Serial.println(label);
  if (usePwm) {
    driveMotor(in1, in2, power);
  } else {
    pinMode(in1, OUTPUT);  // take the pins back from PWM after a repeat
    pinMode(in2, OUTPUT);
    digitalWrite(in1, power > 0 ? HIGH : LOW);
    digitalWrite(in2, power < 0 ? HIGH : LOW);
  }
  delay(2000);
  coastMotors(usePwm);

  Serial.print("  encoder ticks  left=");
  Serial.print(ticksLeft);
  Serial.print("  right=");
  Serial.println(ticksRight);
  delay(1000);
}

void motorTest() {
  const int PWM_60 = 153;  // 60% of 255

  testStep("LEFT  forward  (full, digital)", LEFT_IN1, LEFT_IN2, 255, false);
  testStep("LEFT  backward (full, digital)", LEFT_IN1, LEFT_IN2, -255, false);
  testStep("RIGHT forward  (full, digital)", RIGHT_IN1, RIGHT_IN2, 255, false);
  testStep("RIGHT backward (full, digital)", RIGHT_IN1, RIGHT_IN2, -255, false);

  testStep("LEFT  forward  (60% PWM)", LEFT_IN1, LEFT_IN2, PWM_60, true);
  testStep("LEFT  backward (60% PWM)", LEFT_IN1, LEFT_IN2, -PWM_60, true);
  testStep("RIGHT forward  (60% PWM)", RIGHT_IN1, RIGHT_IN2, PWM_60, true);
  testStep("RIGHT backward (60% PWM)", RIGHT_IN1, RIGHT_IN2, -PWM_60, true);

  Serial.println("TEST: done, repeating in 3 s");
  delay(3000);
}

// ========== Restart gyro (page button) ==========
volatile bool imuResetAsked = false;       // set by the Bridge, acted on in loop() so I2C stays on one thread
void reset_imu() { imuResetAsked = true; }

void lineLow(int pin) { pinMode(pin, OUTPUT); digitalWrite(pin, LOW); delayMicroseconds(10); }
void lineRelease(int pin) { pinMode(pin, INPUT_PULLUP); delayMicroseconds(10); }   // never driven high

// Reset the gyro chip if its reset pin is wired, then free the I2C lines: a sensor interrupted in
// the middle of a byte holds SDA low until it is clocked on. Wire.begin() takes the pins back.
void restartImuBus() {
  if (IMU_RESET >= 0) {
    lineLow(IMU_RESET);
    delay(10);
    lineRelease(IMU_RESET);
    delay(300);                            // the chip boots
  }
  Wire.end();
  lineRelease(SDA);
  lineRelease(SCL);
  bool sdaWasLow = digitalRead(SDA) == LOW;
  bool sclLow = digitalRead(SCL) == LOW;
  for (int i = 0; i < 9; i++) {
    lineLow(SCL);
    lineRelease(SCL);
  }
  lineLow(SCL);                            // finish with a STOP: SDA rises while SCL is high
  lineLow(SDA);
  lineRelease(SCL);
  lineRelease(SDA);
  bool sdaStillLow = digitalRead(SDA) == LOW;
  Wire.begin();
  Bridge.notify("imu_reset", sdaWasLow, sclLow, sdaStillLow, IMU_RESET >= 0);
}

void loop() {
  lidarPoll();

  if (MOTOR_TEST) {
    motorTest();
    return;
  }

  static unsigned long lastControl = 0, lastTelemetry = 0, lastLight = 0, lastImuPoll = 0, lastImuSend = 0;
  unsigned long now = millis();

  static unsigned long lastImuTry = 0, lastImuReport = 0;
  if (imuResetAsked) {
    imuResetAsked = false;
    restartImuBus();
    imuOk = false;
    gyroX = gyroY = gyroZ = 0;
    now = millis();
    lastImuTry = now;                      // start it again after the usual retry wait
  }
  if (!imuOk && now >= IMU_START_MS && now - lastImuTry >= IMU_RETRY_MS) {
    lastImuTry = now;
    imuOk = imu.begin(IMU_ADDRESS, Wire);
    if (imuOk) {
      imu.enableLinearAccelerometer(40);     // gravity-removed m/s^2 for the inertial map
      imu.enableGyro(10);                    // one report every 10 ms
      imu.enableGameRotationVector(50);      // one report every 50 ms
      lastImuReport = millis();
    }
  }
  if (imuOk && now - lastImuPoll >= IMU_POLL_MS) {
    lastImuPoll = now;
    uint16_t report = imu.getReadings();
    if (report == 0 && millis() - lastImuReport > IMU_SILENT_MS) imuOk = false;
    if (report != 0) {
      lastImuReport = millis();
      gyroX = imu.getGyroX();
      gyroY = imu.getGyroY();
      gyroZ = imu.getGyroZ();
      quatW = imu.getQuatReal();
      quatX = imu.getQuatI();
      quatY = imu.getQuatJ();
      quatZ = imu.getQuatK();
      imuCount++;
      if (report == SENSOR_REPORTID_LINEAR_ACCELERATION) {
        Bridge.notify("inertial", (unsigned long)now, quatW, quatX, quatY, quatZ,
                      imu.getLinAccelX(), imu.getLinAccelY(), imu.getLinAccelZ());
      }
    }
  }
  if (now - lastImuSend >= IMU_SEND_MS) {
    lastImuSend = now;
    Bridge.notify("imu", imuOk, gyroX, gyroY, gyroZ, quatW, quatX, quatY, quatZ, (long)imuCount);
  }

  if (now - lastLight >= LIGHT_PERIOD_MS) {
    lastLight = now;
    updateLights();
  }

  if (now - lastControl >= CONTROL_PERIOD_MS) {
    float dt = (now - lastControl) / 1000.0;
    lastControl = now;

    float front = lidarSector(LIDAR_ANGLE_OFFSET_DEG);
    frontCm = front < 0 ? 1000.0 : front;
    updateMeasuredSpeeds(dt);

    // Safety: stop on its own, no matter what Python says.
    // An obstacle brakes. Python going quiet coasts (see driveMotor).
    readTofFront();
    bool tofClose = tofCm >= 0 && tofCm < STOP_DISTANCE_CM;
    bool wantEstop = runMode == "drive" || runMode == "heading_align" ||
                     runMode == "straight_test";
    unsigned long timeout = runMode == "web" ? WEB_TIMEOUT_MS : CMD_TIMEOUT_MS;
    bool pythonSilent = lastCmdMs == 0 || (now - lastCmdMs) > timeout;
    estop = wantEstop && (tofClose || (front >= 0 && front < STOP_DISTANCE_CM));
    int indicator = 0;
    if (estop || pythonSilent) {
      if (estop) brakeMotors();
      else stopMotors();
      piLeft.integral = piRight.integral = 0;
      straightHoldOn = false;
    } else if (openLoop) {
      indicator = turnIndicator(dutyLeft, dutyRight, 10.0f);
      driveMotor(LEFT_IN1, LEFT_IN2, dutyLeft);
      driveMotor(RIGHT_IN1, RIGHT_IN2, dutyRight);
      piLeft.integral = piRight.integral = 0;
    } else {
      float left = targetLeft, right = targetRight;
      // Manual driving can still reverse. Duty-cycle tests are openLoop, so they stay exempt.
      if (runMode == "web" && tofClose) {
        if (left > 0) left = 0;
        if (right > 0) right = 0;
      }
      indicator = turnIndicator(left, right, 3.0f);
      holdStraight(left, right);
      driveMotor(LEFT_IN1, LEFT_IN2,
                 speedToPower(piLeft, true, left, speedLeft, dt));
      driveMotor(RIGHT_IN1, RIGHT_IN2,
                 speedToPower(piRight, false, right, speedRight, dt));
    }
    updateLampOutputs(now, indicator);
  }

  if (now - lastTelemetry >= TELEMETRY_PERIOD_MS) {
    lastTelemetry = now;
    Bridge.notify("telemetry", speedLeft, speedRight, distLeft, distRight, frontCm, estop);
    Bridge.notify("sensors", tofCm, lux, lightsOn);

    float pdL, offL, pdR, offR;
    readTiming(timingLeft, pdL, offL);
    readTiming(timingRight, pdR, offR);
    Bridge.notify("encoder_timing", pdL, offL, pdR, offR);

    // LD19 angles increase clockwise seen from above: 90 = right, 270 = left
    // -1 = nothing seen in that direction
    Bridge.notify("lidar",
                  lidarSector(LIDAR_ANGLE_OFFSET_DEG + 0),
                  lidarSector(LIDAR_ANGLE_OFFSET_DEG + 180),
                  lidarSector(LIDAR_ANGLE_OFFSET_DEG + 270),
                  lidarSector(LIDAR_ANGLE_OFFSET_DEG + 90),
                  lidarGood, lidarBad, lidarBytes);
  }
}
