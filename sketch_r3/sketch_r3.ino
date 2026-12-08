// Arduino Uno R3 version of the Uno Q sketch (uno-q branch), for the Raspberry Pi + Uno R3 car.
// The Pi (python/main.py, LINK = "serial") talks to this over USB serial at 115200.
// DRV8833 motors, encoders, VL53L1X stop, BH1750 lamps. No lidar. The BNO085 IMU is
// normally on the Pi (IMU_ON_MCU below).
//
// Differences from the Uno Q sketch:
//   - Bridge RPC replaced by one text line each way (see "Serial protocol").
//   - Encoders use pin-change interrupts (the R3 only has attachInterrupt on D2/D3).
//   - PWM is analogWrite at ~977 Hz on all four motor pins (Timer0 can't go to 20 kHz
//     without breaking millis(); Timer1 is set to match). The speed feed-forward line
//     below was measured at 20 kHz, so re-run the duty test and refit if the car
//     drives noticeably faster or slower than commanded.
//   - runMode is a small integer, not a String (2 KB of RAM on the R3).
//
// Serial protocol (ASCII, one record per line):
//   Pi -> Uno, sent ~20 times a second by hardware.pump():
//     D,mode,speedCtl,straightHold,allLights,camBright,camThr,rear1,rear2,head,kind,a,b
//       mode: 0 idle 1 web 2 drive 3 (unused) 4 straight_test 5 light_test 6 other
//       kind 0: stop
//       kind 1: a = speed in cm/s (middle of the rear axle), b = front wheel angle in degrees
//       kind 2: a = duty in percent (-100..100),             b = front wheel angle in degrees
//       kind 3: a = left duty, b = right duty (motor tests only)
//       The angle is + for a left turn. The steering servo is on the Pi (GPIO18), not here: the
//       angle is only used to run the inner rear wheel slower and the outer one faster.
//       A line with the wrong letter or field count is ignored. No valid line for 250 ms stops
//       the motors.
//   Uno -> Pi:
//     T,speedL,speedR,distL,distR,frontCm,estop          20 Hz
//     S,tofCm,lux,lightsOn                               20 Hz
//     E,pdL,offL,pdR,offR                                 5 Hz  encoder timing (ms)
//     I,ok,gx,gy,gz,qw,qx,qy,qz,count                    25 Hz
//     N,ms,qw,qx,qy,qz,ax,ay,az                          when a linear-accel report arrives
//     #...                                               human-readable notes

#include <Wire.h>
#include <VL53L1X.h>
#include <BH1750.h>
#include "pins.h"
// 0: the Raspberry Pi reads the BNO085 on its own 3.3 V I2C (python/imu.py, config.IMU_SOURCE = "pi").
// 1: the BNO085 is on the Uno's I2C (needs a 3.3 V level shifter; set config.IMU_SOURCE = "mcu").
#define IMU_ON_MCU 0
#if IMU_ON_MCU
#include <SparkFun_BNO080_Arduino_Library.h>
#endif
#include "types.h"

// ---------- Settings ----------
const long SERIAL_BAUD = 115200;
const float STOP_DISTANCE_CM = 15;
const float LIGHT_ON_LUX = 20;
const float LIGHT_OFF_LUX = 60;
const unsigned long LIGHT_PERIOD_MS = 200;
const unsigned long INDICATOR_HALF_PERIOD_MS = 350;
const unsigned long CAMERA_LIGHT_TIMEOUT_MS = 1000;
const unsigned long CAMERA_LIGHT_BRIGHT_DWELL_MS = 2000;
const float CAMERA_LIGHT_HYSTERESIS = 15;
const unsigned long CMD_TIMEOUT_MS = 250;   // failsafe: no valid message this long stops the motors

// ---------- Car geometry (same numbers as python/steering.py) ----------
const float WHEELBASE_CM = 16.5;     // front axle to rear axle
const float TRACK_CM = 13.97;        // rear tyre centre to centre. Old chassis value: measure.
const float MAX_STEER_DEG = 30.0;    // angles beyond this are treated as this
// Duty commands: the split starts from the rough motor line and the encoders correct it.
const float DIFF_KP = 0.3;               // percent duty per cm/s of wheel-difference error
const float DIFF_KI = 0.8;               // percent duty per cm/s per second
const float DIFF_I_MAX = 15.0;           // percent
const float DIFF_CORRECTION_MAX = 20.0;  // percent
const float DIFF_MOVING_CMPS = 2.0;      // both encoders must read this before they are believed
const float MIN_WHEEL_PCT = 45.0;        // the inner wheel is not taken below this (or the base, if lower)
const unsigned long CONTROL_PERIOD_MS = 20;
const unsigned long TELEMETRY_PERIOD_MS = 50;
const unsigned long TIMING_PERIOD_MS = 200;
const float CM_PER_TICK = 0.0935;   // 2026-12-08: tape 96.5 cm when the encoders said 101.1 (0.098 x 0.954)
const float KP_STRAIGHT_HOLD = 4.0;

// Modes (must match MODE_CODES in python/hardware.py)
enum { MODE_IDLE = 0, MODE_WEB = 1, MODE_DRIVE = 2, MODE_HEADING = 3,
       MODE_STRAIGHT = 4, MODE_LIGHT_TEST = 5, MODE_OTHER = 6 };

// ---------- BNO085 ----------
const uint8_t IMU_ADDRESS = 0x4A;
const unsigned long IMU_START_MS = 1500;
const unsigned long IMU_RETRY_MS = 1000;
const unsigned long IMU_SILENT_MS = 500;
const unsigned long IMU_POLL_MS = 2;
const unsigned long IMU_SEND_MS = 40;      // 25 Hz to the Pi (serial bandwidth)
#if IMU_ON_MCU
BNO080 imu;
#endif
bool imuOk = false;
float gyroX = 0, gyroY = 0, gyroZ = 0;
float quatW = 1, quatX = 0, quatY = 0, quatZ = 0;
unsigned long imuCount = 0;

// ---------- State ----------
uint8_t cmdKind = 0;                 // 0 stop, 1 speed, 2 duty, 3 raw wheels
float cmdA = 0, cmdB = 0;            // see the protocol above
float diffIntegral = 0;
float speedLeft = 0, speedRight = 0;
float distLeft = 0, distRight = 0;
volatile long ticksLeft = 0, ticksRight = 0;
unsigned long lastCmdMs = 0;
bool estop = false;
float frontCm = 1000;                      // no lidar: always "nothing seen"
float tofCm = -1;
float lux = -1;
bool lightsOn = false;
bool forceLightsOn = false;
bool automaticLightsOn = false;
float cameraBrightness = -1;
float cameraLightThreshold = 45;
unsigned long lastCameraLightMs = 0;
unsigned long cameraBrightSince = 0;
bool cameraLightsOn = false;
int indicatorDirection = 0;
unsigned long indicatorStart = 0;
bool tofOk = false;
bool lightOk = false;
VL53L1X tof;
BH1750 lightMeter;
uint8_t runMode = MODE_IDLE;
bool speedControlEnabled = false;
bool straightHoldEnabled = false;
bool straightHoldOn = false;
float straightRef = 0;

SpeedPI piLeft, piRight;

// ========== Encoders (pin-change interrupts) ==========
EncTiming timingLeft, timingRight;
const unsigned long MAX_PERIOD_US = 100000;

void recordA(EncTiming& t) {
  unsigned long now = micros();
  if (t.lastA && now - t.lastA < MAX_PERIOD_US) { t.pdSum += now - t.lastA; t.pdCount++; }
  t.lastA = now;
}
void recordB(EncTiming& t) {
  unsigned long now = micros();
  if (t.lastA && now - t.lastA < MAX_PERIOD_US) { t.offSum += now - t.lastA; t.offCount++; }
}
void readTiming(EncTiming& t, float& pdMs, float& offMs) {
  noInterrupts();
  pdMs = t.pdCount ? t.pdSum / 1000.0 / t.pdCount : 0;
  offMs = t.offCount ? t.offSum / 1000.0 / t.offCount : 0;
  t.pdSum = t.pdCount = t.offSum = t.offCount = 0;
  interrupts();
}

// Direct port reads: one encoder pin each, resolved once in setup. (PinRef is in types.h
// because the Arduino builder puts function prototypes above everything in this file.)
PinRef pLA, pLB, pRA, pRB;
volatile uint8_t lastLA = 0, lastLB = 0, lastRA = 0, lastRB = 0;

PinRef pinRef(uint8_t pin) {
  PinRef r;
  r.in = portInputRegister(digitalPinToPort(pin));
  r.mask = digitalPinToBitMask(pin);
  return r;
}
inline uint8_t rd(const PinRef& p) { return (*p.in & p.mask) ? 1 : 0; }

void enablePcint(uint8_t pin) {
  *digitalPinToPCMSK(pin) |= _BV(digitalPinToPCMSKbit(pin));
  PCIFR |= _BV(digitalPinToPCICRbit(pin));
  PCICR |= _BV(digitalPinToPCICRbit(pin));
}

// Any masked pin changed: look at all four and act on rising edges.
void encoderScan() {
  uint8_t la = rd(pLA), lb = rd(pLB), ra = rd(pRA), rb = rd(pRB);
  if (la && !lastLA) {
    int dir = lb ? 1 : -1;
    if (INVERT_LEFT_ENCODER) dir = -dir;
    ticksLeft += dir;
    recordA(timingLeft);
  }
  if (lb && !lastLB) recordB(timingLeft);
  if (ra && !lastRA) {
    int dir = rb ? 1 : -1;
    if (INVERT_RIGHT_ENCODER) dir = -dir;
    ticksRight += dir;
    recordA(timingRight);
  }
  if (rb && !lastRB) recordB(timingRight);
  lastLA = la; lastLB = lb; lastRA = ra; lastRB = rb;
}
ISR(PCINT0_vect) { encoderScan(); }
ISR(PCINT1_vect) { encoderScan(); }
ISR(PCINT2_vect) { encoderScan(); }

void setupEncoders() {
  pinMode(LEFT_ENC_A, INPUT_PULLUP);  pinMode(LEFT_ENC_B, INPUT_PULLUP);
  pinMode(RIGHT_ENC_A, INPUT_PULLUP); pinMode(RIGHT_ENC_B, INPUT_PULLUP);
  pLA = pinRef(LEFT_ENC_A);  pLB = pinRef(LEFT_ENC_B);
  pRA = pinRef(RIGHT_ENC_A); pRB = pinRef(RIGHT_ENC_B);
  lastLA = rd(pLA); lastLB = rd(pLB); lastRA = rd(pRA); lastRB = rd(pRB);
  enablePcint(LEFT_ENC_A);  enablePcint(LEFT_ENC_B);
  enablePcint(RIGHT_ENC_A); enablePcint(RIGHT_ENC_B);
}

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
  for (int i = 0; i < SPEED_WINDOW; i++) { sumL += winTicksL[i]; sumR += winTicksR[i]; sumDt += winDt[i]; }
  if (sumDt <= 0) sumDt = dt;
  speedLeft = sumL * CM_PER_TICK / sumDt;
  speedRight = sumR * CM_PER_TICK / sumDt;
}

// ========== Motors ==========
const bool FAST_DECAY = true;

void writePwm(int pin, int value) { analogWrite(pin, constrain(value, 0, 255)); }

void setupMotors() {
  pinMode(LEFT_IN1, OUTPUT);  pinMode(LEFT_IN2, OUTPUT);
  pinMode(RIGHT_IN1, OUTPUT); pinMode(RIGHT_IN2, OUTPUT);
  // Timer1 (D9, D10) to fast PWM 8-bit, /64 = 976.6 Hz, same as Timer0's D5/D6.
  TCCR1A = (TCCR1A & ~(_BV(WGM11) | _BV(WGM10))) | _BV(WGM10);
  TCCR1B = (TCCR1B & ~(_BV(WGM13) | _BV(WGM12) | 0x07)) | _BV(WGM12) | 0x03;
  writePwm(LEFT_IN1, 0);  writePwm(LEFT_IN2, 0);
  writePwm(RIGHT_IN1, 0); writePwm(RIGHT_IN2, 0);
}

void driveMotor(int in1, int in2, int power) {
  power = constrain(power, -255, 255);
  int duty = abs(power);
  if (power == 0) { writePwm(in1, 0); writePwm(in2, 0); }
  else if (!FAST_DECAY) {
    if (power > 0) { writePwm(in1, 255); writePwm(in2, 255 - duty); }
    else           { writePwm(in1, 255 - duty); writePwm(in2, 255); }
  } else {
    if (power > 0) { writePwm(in1, duty); writePwm(in2, 0); }
    else           { writePwm(in1, 0); writePwm(in2, duty); }
  }
}
void stopMotors() {
  writePwm(LEFT_IN1, 0);  writePwm(LEFT_IN2, 0);
  writePwm(RIGHT_IN1, 0); writePwm(RIGHT_IN2, 0);
}
void brakeMotors() {
  writePwm(LEFT_IN1, 255);  writePwm(LEFT_IN2, 255);
  writePwm(RIGHT_IN1, 255); writePwm(RIGHT_IN2, 255);
}

// ========== Wheel speed -> PWM ==========
// Same numbers as the Uno Q sketch (measured at 20 kHz fast decay). See the note at the top.
const float FF_CMPS_PER_PCT = 0.95;
const float FF_INTERCEPT_CMPS = -26.8;
const float LEFT_EXTRA_PCT = 8.0;
const float KP_SPEED = 3.0;
const float KI_SPEED = 2.5;
const float I_BAND = 8.0;
const float I_LIMIT = 50.0;

int speedToPower(SpeedPI& pi, bool isLeft, float target, float measured, float dt) {
  if (target == 0) { pi.integral = 0; return 0; }
  float pct = (fabs(target) - FF_INTERCEPT_CMPS) / FF_CMPS_PER_PCT;
  if (isLeft) pct += LEFT_EXTRA_PCT;
  float power = constrain(pct, 0.0f, 100.0f) * 2.55f;
  if (speedControlEnabled) {
    float sign = target > 0 ? 1.0f : -1.0f;
    float error = target - measured;
    if (fabs(error) < I_BAND) pi.integral = constrain(pi.integral + KI_SPEED * error * dt, -I_LIMIT, I_LIMIT);
    return (int)(sign * power + KP_SPEED * error + pi.integral);
  }
  pi.integral = 0;
  return (int)(target > 0 ? power : -power);
}

// ========== VL53L1X, BH1750, lamps ==========
const uint8_t BH1750_ADDRESS = 0x23;
const uint8_t TOF_ADDRESS = 0x29;
const unsigned long TOF_STALE_MS = 200;
unsigned long lastTofMs = 0;

void writeLights(bool on) {
  lightsOn = on;
  digitalWrite(REAR_LIGHT_1, on ? HIGH : LOW);
  digitalWrite(REAR_LIGHT_2, on ? HIGH : LOW);
  digitalWrite(HEADLIGHTS, on ? HIGH : LOW);
}
bool i2cPresent(uint8_t address) {
  Wire.beginTransmission(address);
  return Wire.endTransmission() == 0;
}
void setupSensors() {
  pinMode(REAR_LIGHT_1, OUTPUT); pinMode(REAR_LIGHT_2, OUTPUT); pinMode(HEADLIGHTS, OUTPUT);
  writeLights(false);
  Wire.begin();
  Wire.setWireTimeout(3000, true);   // 2026-12-08: a held-low SDA/SCL (PCB 3.3 V net fault) froze the sketch before its first print; now the sensor probes just fail
  tof.setBus(&Wire);
  tof.setTimeout(500);
  tofOk = i2cPresent(TOF_ADDRESS) && tof.init();
  if (!tofOk) Serial.println(F("# VL53L1X not found on SDA/SCL"));
  else {
    tof.setDistanceMode(VL53L1X::Short);
    tof.setMeasurementTimingBudget(20000);
    tof.startContinuous(25);
  }
  lightOk = i2cPresent(BH1750_ADDRESS) &&
            lightMeter.begin(BH1750::CONTINUOUS_HIGH_RES_MODE, BH1750_ADDRESS, &Wire);
  if (!lightOk) Serial.println(F("# BH1750 not found on SDA/SCL"));
}
float readTofFront() {
  if (!tofOk) { tofCm = -1; return tofCm; }
  if (tof.dataReady()) {
    uint16_t mm = tof.read(false);
    lastTofMs = millis();
    tofCm = (tof.ranging_data.range_status == VL53L1X::RangeValid) ? mm / 10.0f : -1;
  } else if (millis() - lastTofMs > TOF_STALE_MS) tofCm = -1;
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
  if (!cameraFresh || cameraLightThreshold <= 0) { cameraLightsOn = false; cameraBrightSince = 0; }
  else if (cameraBrightness < cameraLightThreshold) { cameraLightsOn = true; cameraBrightSince = 0; }
  else if (cameraBrightness >= min(255.0f, cameraLightThreshold + CAMERA_LIGHT_HYSTERESIS)) {
    if (cameraBrightSince == 0) cameraBrightSince = now;
    if (now - cameraBrightSince >= CAMERA_LIGHT_BRIGHT_DWELL_MS) cameraLightsOn = false;
  } else cameraBrightSince = 0;

  if (direction != indicatorDirection) { indicatorDirection = direction; indicatorStart = now; }
  if (runMode == MODE_LIGHT_TEST && !forceLightsOn) return;
  const bool steady = forceLightsOn || (cameraFresh ? cameraLightsOn : automaticLightsOn);
  const bool flash = ((now - indicatorStart) / INDICATOR_HALF_PERIOD_MS) % 2 == 0;
  const bool rearLeft = indicatorDirection < 0 ? flash : steady;
  const bool rearRight = indicatorDirection > 0 ? flash : steady;
  digitalWrite(REAR_LIGHT_1, rearLeft ? HIGH : LOW);
  digitalWrite(REAR_LIGHT_2, rearRight ? HIGH : LOW);
  digitalWrite(HEADLIGHTS, steady ? HIGH : LOW);
  lightsOn = rearLeft || rearRight || steady;
}
// Which indicator to flash for a wheel angle (+ = left): -1 left, 1 right.
int turnIndicator(float angleDeg) {
  if (runMode != MODE_DRIVE && runMode != MODE_WEB && runMode != MODE_HEADING) return 0;
  return angleDeg > 6.0f ? -1 : angleDeg < -6.0f ? 1 : 0;
}

// ========== Command handlers (same semantics as the Bridge handlers) ==========
void stop_car() { cmdKind = 0; cmdA = cmdB = 0; lastCmdMs = 0; straightHoldOn = false; diffIntegral = 0; }
void set_mode(uint8_t mode) {
  if (runMode == MODE_LIGHT_TEST && mode != MODE_LIGHT_TEST) { automaticLightsOn = false; writeLights(forceLightsOn); }
  runMode = mode;
}
void set_all_lights(bool enabled) {
  if (forceLightsOn == enabled) return;
  forceLightsOn = enabled;
  if (enabled || runMode != MODE_LIGHT_TEST) writeLights(enabled || automaticLightsOn);
}
void set_camera_light(float brightness, float threshold) {
  cameraBrightness = brightness; cameraLightThreshold = constrain(threshold, 0.0f, 255.0f); lastCameraLightMs = millis();
}
void set_lamps(bool rear1, bool rear2, bool head) {
  if (runMode != MODE_LIGHT_TEST || forceLightsOn) return;
  digitalWrite(REAR_LIGHT_1, rear1 ? HIGH : LOW);
  digitalWrite(REAR_LIGHT_2, rear2 ? HIGH : LOW);
  digitalWrite(HEADLIGHTS, head ? HIGH : LOW);
  lightsOn = rear1 || rear2 || head;
}
void set_speed_control(bool enabled) { speedControlEnabled = enabled; }
void set_straight_hold(bool enabled) { straightHoldEnabled = enabled; if (!enabled) straightHoldOn = false; }

void holdStraight(float &left, float &right) {
  if (!straightHoldEnabled || runMode != MODE_WEB || left != right || left == 0) { straightHoldOn = false; return; }
  float drift = distLeft - distRight;
  if (!straightHoldOn) { straightRef = drift; straightHoldOn = true; }
  float limit = 0.5f * fabs(left);
  float trim = constrain(KP_STRAIGHT_HOLD * (drift - straightRef), -limit, limit);
  left -= trim; right += trim;
}

// ========== Electronic differential ==========
// How much faster the right wheel, and slower the left, rolls at this wheel angle (+ = left turn),
// as a fraction of the speed at the middle of the rear axle.
float wheelSpread(float angleDeg) {
  angleDeg = constrain(angleDeg, -MAX_STEER_DEG, MAX_STEER_DEG);
  return 0.5f * TRACK_CM * tan(angleDeg * DEG_TO_RAD) / WHEELBASE_CM;
}

// One duty command (percent) into two. A PI on the DIFFERENCE of the encoder speeds corrects the
// geometry's first guess; if an encoder reads nothing only the first guess is used.
void splitDuty(float duty, float angleDeg, float dt, float& left, float& right) {
  left = right = duty;
  if (duty == 0) { diffIntegral = 0; return; }
  float sign = duty > 0 ? 1.0f : -1.0f;
  float mean = fabs(duty);
  float spread = wheelSpread(angleDeg);
  float speedGuess = max(0.0f, FF_CMPS_PER_PCT * mean + FF_INTERCEPT_CMPS);
  float shift = speedGuess * spread / FF_CMPS_PER_PCT;
  float ml = fabs(speedLeft), mr = fabs(speedRight);
  if (ml >= DIFF_MOVING_CMPS && mr >= DIFF_MOVING_CMPS) {
    float error = spread * (ml + mr) - (mr - ml);
    diffIntegral = constrain(diffIntegral + DIFF_KI * error * dt, -DIFF_I_MAX, DIFF_I_MAX);
    shift += constrain(DIFF_KP * error + diffIntegral, -DIFF_CORRECTION_MAX, DIFF_CORRECTION_MAX);
  } else diffIntegral = 0;
  float floorPct = min(mean, MIN_WHEEL_PCT);
  left = max(mean - shift, floorPct);
  right = max(mean + shift, floorPct);
  float over = max(left, right) - 100.0f;
  if (over > 0) { left -= over; right -= over; }
  left = sign * max(0.0f, left);
  right = sign * max(0.0f, right);
}

// ========== Serial protocol ==========
char rxBuf[96];
uint8_t rxLen = 0;

// D,mode,speedCtl,straightHold,allLights,camBright,camThr,rear1,rear2,head,kind,a,b
void handleCommand(char* line) {
  if (line[0] != 'D' || line[1] != ',') return;
  float f[12];
  uint8_t n = 0;
  char* save;
  char* tok = strtok_r(line + 1, ",", &save);
  while (tok && n < 12) { f[n++] = atof(tok); tok = strtok_r(NULL, ",", &save); }
  if (n < 12 || tok) return;
  set_mode((uint8_t)constrain((int)f[0], 0, 6));
  set_speed_control(f[1] != 0);
  set_straight_hold(f[2] != 0);
  set_all_lights(f[3] != 0);
  set_camera_light(f[4], f[5]);
  set_lamps(f[6] != 0, f[7] != 0, f[8] != 0);
  int kind = (int)f[9];
  if (kind >= 1 && kind <= 3) {
    cmdKind = kind; cmdA = f[10]; cmdB = f[11]; lastCmdMs = millis();
  } else stop_car();
}

void pollSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (rxLen) { rxBuf[rxLen] = 0; handleCommand(rxBuf); rxLen = 0; }
    } else if (rxLen < sizeof(rxBuf) - 1) rxBuf[rxLen++] = c;
    else rxLen = 0;                        // overlong line: drop it
  }
}

inline void sep() { Serial.print(','); }
void pf(float v, uint8_t digits = 2) { sep(); Serial.print(v, digits); }

// ========== Main ==========
void setup() {
  Serial.begin(SERIAL_BAUD);
  setupMotors();
  setupEncoders();
  setupSensors();
  Serial.println(F("# uno r3 car sketch ready"));
}

void loop() {
  pollSerial();

  static unsigned long lastControl = 0, lastTelemetry = 0, lastTiming = 0, lastLight = 0, lastImuPoll = 0, lastImuSend = 0;
  unsigned long now = millis();

#if IMU_ON_MCU
  static unsigned long lastImuTry = 0, lastImuReport = 0;
  if (!imuOk && now >= IMU_START_MS && now - lastImuTry >= IMU_RETRY_MS) {
    lastImuTry = now;
    imuOk = imu.begin(IMU_ADDRESS, Wire);
    if (imuOk) {
      imu.enableLinearAccelerometer(50);
      imu.enableGyro(10);
      imu.enableGameRotationVector(50);
      lastImuReport = millis();
    }
  }
  if (imuOk && now - lastImuPoll >= IMU_POLL_MS) {
    lastImuPoll = now;
    uint16_t report = imu.getReadings();
    if (report == 0 && millis() - lastImuReport > IMU_SILENT_MS) imuOk = false;
    if (report != 0) {
      lastImuReport = millis();
      gyroX = imu.getGyroX(); gyroY = imu.getGyroY(); gyroZ = imu.getGyroZ();
      quatW = imu.getQuatReal(); quatX = imu.getQuatI(); quatY = imu.getQuatJ(); quatZ = imu.getQuatK();
      imuCount++;
      if (report == SENSOR_REPORTID_LINEAR_ACCELERATION) {
        Serial.print('N'); sep(); Serial.print(now);
        pf(quatW, 4); pf(quatX, 4); pf(quatY, 4); pf(quatZ, 4);
        pf(imu.getLinAccelX()); pf(imu.getLinAccelY()); pf(imu.getLinAccelZ());
        Serial.println();
      }
    }
  }
  if (now - lastImuSend >= IMU_SEND_MS) {
    lastImuSend = now;
    Serial.print('I'); sep(); Serial.print(imuOk ? 1 : 0);
    pf(gyroX, 4); pf(gyroY, 4); pf(gyroZ, 4);
    pf(quatW, 4); pf(quatX, 4); pf(quatY, 4); pf(quatZ, 4);
    sep(); Serial.println(imuCount);
  }
#endif

  if (now - lastLight >= LIGHT_PERIOD_MS) { lastLight = now; updateLights(); }

  if (now - lastControl >= CONTROL_PERIOD_MS) {
    float dt = (now - lastControl) / 1000.0;
    lastControl = now;
    updateMeasuredSpeeds(dt);
    readTofFront();
    bool tofClose = tofCm >= 0 && tofCm < STOP_DISTANCE_CM;
    bool wantEstop = runMode == MODE_DRIVE || runMode == MODE_HEADING || runMode == MODE_STRAIGHT;
    bool pythonSilent = lastCmdMs == 0 || (now - lastCmdMs) > CMD_TIMEOUT_MS;
    estop = wantEstop && tofClose;
    int indicator = 0;
    bool stopped = estop || pythonSilent || cmdKind == 0;
    if (stopped) {
      if (estop) brakeMotors(); else stopMotors();
      piLeft.integral = piRight.integral = 0;
      straightHoldOn = false;
      diffIntegral = 0;
    } else if (cmdKind == 3) {
      driveMotor(LEFT_IN1, LEFT_IN2, (int)(cmdA * 2.55f));
      driveMotor(RIGHT_IN1, RIGHT_IN2, (int)(cmdB * 2.55f));
      piLeft.integral = piRight.integral = 0;
    } else {
      indicator = turnIndicator(cmdB);
      float drive = cmdA;
      if (runMode == MODE_WEB && tofClose && drive > 0) drive = 0;
      if (cmdKind == 2) {
        float left, right;
        splitDuty(drive, cmdB, dt, left, right);
        driveMotor(LEFT_IN1, LEFT_IN2, (int)(left * 2.55f));
        driveMotor(RIGHT_IN1, RIGHT_IN2, (int)(right * 2.55f));
        piLeft.integral = piRight.integral = 0;
      } else {
        float spread = wheelSpread(cmdB);
        float left = drive * (1.0f - spread), right = drive * (1.0f + spread);
        holdStraight(left, right);
        driveMotor(LEFT_IN1, LEFT_IN2, speedToPower(piLeft, true, left, speedLeft, dt));
        driveMotor(RIGHT_IN1, RIGHT_IN2, speedToPower(piRight, false, right, speedRight, dt));
      }
    }
    updateLampOutputs(now, indicator);
  }

  if (now - lastTelemetry >= TELEMETRY_PERIOD_MS) {
    lastTelemetry = now;
    Serial.print('T'); pf(speedLeft); pf(speedRight); pf(distLeft, 1); pf(distRight, 1); pf(frontCm, 0);
    sep(); Serial.println(estop ? 1 : 0);
    Serial.print('S'); pf(tofCm, 1); pf(lux, 0); sep(); Serial.println(lightsOn ? 1 : 0);
  }
  if (now - lastTiming >= TIMING_PERIOD_MS) {
    lastTiming = now;
    float pdL, offL, pdR, offR;
    readTiming(timingLeft, pdL, offL);
    readTiming(timingRight, pdR, offR);
    Serial.print('E'); pf(pdL); pf(offL); pf(pdR); pf(offR); Serial.println();
  }
}
