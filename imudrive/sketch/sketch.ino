// IMU Drive: drives a fixed course by dead reckoning. No camera.
//
// Everything that moves the car runs here, at 100 Hz, next to the IMU. The Linux
// side only sends the settings, Start and Stop, and shows and records what happens.
#include <Arduino_RouterBridge.h>
#include <Wire.h>
#include <SparkFun_BNO080_Arduino_Library.h>
#include "pins.h"
#include "nav.h"

const float CM_PER_TICK = 0.098;             // same calibration as the car app
const uint8_t IMU_ADDRESS = 0x4A;
const unsigned long IMU_POLL_MS = 2;         // as in the car app
const unsigned long CONTROL_MS = 10;         // 100 Hz
const unsigned long REPORT_MS = 50;          // 20 Hz to Linux
const unsigned long ALIVE_TIMEOUT_MS = 800;  // page or Python gone quiet: stop
const unsigned long IMU_TIMEOUT_MS = 200;
const unsigned long STILL_MS = 2000;         // stand still this long before driving, to zero the IMU
const unsigned long BRAKE_MS = 600;

BNO080 imu;
bool imuOk = false;
float gx = 0, gy = 0, gz = 0;                // rad/s, sensor axes
float qw = 1, qx = 0, qy = 0, qz = 0;        // sensor -> world, world z up
float ax = 0, ay = 0, az = 0;                // m/s^2, sensor axes, gravity removed
unsigned long lastImuMs = 0, imuCount = 0;
int imuTries = 0;
bool imuAck = false;                         // something answered at the IMU's address

float forwardX = 0, forwardY = 0, forwardZ = 0;  // the car's forward direction in sensor axes (calibrated)

Nav nav;
volatile long ticksLeft = 0, ticksRight = 0;
long totalLeft = 0, totalRight = 0;

bool arming = false;                         // standing still before a run
int armMode = MODE_ENCODERS;
unsigned long armStart = 0, brakeStart = 0, lastAlive = 0;
float q0w = 1, q0x = 0, q0y = 0, q0z = 0;    // orientation at the start
float yaw = 0, lastWrapped = 0;
float gyroBias = 0, accelBias = 0, rate = 0, accel = 0;
double gyroSum = 0, accelSum = 0;
long stillCount = 0;
long encStartL = 0, encStartR = 0;

// ---------- encoders ----------
void onLeftTick() {
  int dir = digitalRead(LEFT_ENC_B) ? 1 : -1;
  ticksLeft += INVERT_LEFT_ENCODER ? -dir : dir;
}
void onRightTick() {
  int dir = digitalRead(RIGHT_ENC_B) ? 1 : -1;
  ticksRight += INVERT_RIGHT_ENCODER ? -dir : dir;
}

// ---------- motors: DRV8833, fast decay at 20 kHz, as in the car app ----------
#define PWM_SPEC(n, p, i) PWM_DT_SPEC_GET_BY_IDX(n, i),
static const struct pwm_dt_spec pwmSpecs[] = {DT_FOREACH_PROP_ELEM(DT_PATH(zephyr_user), pwms, PWM_SPEC)};

int pwmIndex(int pin) {
  switch (pin) {
    case 5:  return 2;
    case 6:  return 3;
    case 9:  return 6;
    case 10: return 7;
    default: return -1;
  }
}

void writePwm(int pin, int value) {
  value = constrain(value, 0, 255);
  int idx = pwmIndex(pin);
  if (idx < 0) { analogWrite(pin, value); return; }
  const uint32_t period = PWM_USEC(50);
  const uint32_t pulse = (uint32_t)(((uint64_t)period * value) / 255);
  if (pwm_set_dt(&pwmSpecs[idx], period, pulse) != 0) analogWrite(pin, value);
}

void driveMotor(int in1, int in2, float pct) {
  int power = (int)(constrain(pct, -100.0f, 100.0f) * 2.55f);
  writePwm(in1, power > 0 ? power : 0);
  writePwm(in2, power < 0 ? -power : 0);
}

void coast() {
  writePwm(LEFT_IN1, 0);  writePwm(LEFT_IN2, 0);
  writePwm(RIGHT_IN1, 0); writePwm(RIGHT_IN2, 0);
}

void brake() {
  writePwm(LEFT_IN1, 255);  writePwm(LEFT_IN2, 255);
  writePwm(RIGHT_IN1, 255); writePwm(RIGHT_IN2, 255);
}

// ---------- orientation ----------
// Rotation since the start, about the world's vertical: works however the sensor is mounted.
float wrappedYaw() {
  float w = qw * q0w + qx * q0x + qy * q0y + qz * q0z;          // z-part of q * conj(q0)
  float z = -qw * q0z - qx * q0y + qy * q0x + qz * q0w;
  float angle = 2.0f * atan2f(z, w);
  while (angle > PI) angle -= 2 * PI;
  while (angle < -PI) angle += 2 * PI;
  return angle;
}

// Gyro rate about the vertical, + = left.
float verticalRate() {
  float ux = 2.0f * (qx * qz - qw * qy);
  float uy = 2.0f * (qy * qz + qw * qx);
  float uz = 1.0f - 2.0f * (qx * qx + qy * qy);
  return gx * ux + gy * uy + gz * uz;
}

float forwardAccel() { return ax * forwardX + ay * forwardY + az * forwardZ; }

// ---------- from Linux ----------
void set_param(int index, float value) {
  if (index >= 0 && index < P_COUNT && !nav.running() && !arming) nav.p[index] = value;
}
void set_forward(float x, float y, float z) {
  if (!nav.running() && !arming) { forwardX = x; forwardY = y; forwardZ = z; }
}
void start_run(int mode) {
  if (nav.running() || arming || !imuOk) return;
  armMode = mode;
  arming = true;
  armStart = millis();
  lastAlive = millis();
  gyroSum = accelSum = 0;
  stillCount = 0;
}
void stop_run() {
  arming = false;
  if (nav.running()) { nav.abort(ABORT_USER); brakeStart = millis(); }
}
void alive() { lastAlive = millis(); }

bool i2cPresent(uint8_t address);

void setup() {
  Bridge.begin();
  Bridge.provide("set_param", set_param);
  Bridge.provide("set_forward", set_forward);
  Bridge.provide("start_run", start_run);
  Bridge.provide("stop_run", stop_run);
  Bridge.provide("alive", alive);

  pinMode(LEFT_IN1, OUTPUT);  pinMode(LEFT_IN2, OUTPUT);
  pinMode(RIGHT_IN1, OUTPUT); pinMode(RIGHT_IN2, OUTPUT);
  analogWrite(LEFT_IN1, 0);   analogWrite(LEFT_IN2, 0);
  analogWrite(RIGHT_IN1, 0);  analogWrite(RIGHT_IN2, 0);
  pinMode(LEFT_ENC_A, INPUT_PULLUP);  pinMode(LEFT_ENC_B, INPUT_PULLUP);
  pinMode(RIGHT_ENC_A, INPUT_PULLUP); pinMode(RIGHT_ENC_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(LEFT_ENC_A), onLeftTick, RISING);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_A), onRightTick, RISING);
  pinMode(REAR_LIGHT_1, OUTPUT); pinMode(REAR_LIGHT_2, OUTPUT); pinMode(HEADLIGHTS, OUTPUT);
  Wire.begin();
  // The car app looks for its distance and light sensors on this bus before it
  // starts the IMU. Do the same two looks, so the IMU sees the same start.
  i2cPresent(0x29);
  i2cPresent(0x23);
}

bool i2cPresent(uint8_t address) {
  Wire.beginTransmission(address);
  return Wire.endTransmission() == 0;
}

// Set up and read exactly as the car app does, which works: default I2C speed,
// gyro every 10 ms, orientation every 50 ms, one report per look. The only
// addition is linear acceleration, at the slow rate, for the distance estimate.
void readImu(unsigned long now) {
  static unsigned long lastTry = 0, lastPoll = 0;
  // Found but gone quiet: start it again.
  if (imuOk && !nav.running() && now - lastImuMs > 1500) imuOk = false;
  if (!imuOk) {
    if (now < 1500 || now - lastTry < 1000) return;
    lastTry = now;
    imuTries++;
    imuOk = imu.begin(IMU_ADDRESS, Wire);
    imuAck = imuOk || i2cPresent(IMU_ADDRESS);
    if (imuOk) {
      imu.enableGyro(10);
      imu.enableGameRotationVector(50);
      imu.enableLinearAccelerometer(50);
      lastImuMs = millis();
    }
    return;
  }
  if (now - lastPoll < IMU_POLL_MS) return;
  lastPoll = now;
  if (imu.dataAvailable()) {
    gx = imu.getGyroX(); gy = imu.getGyroY(); gz = imu.getGyroZ();
    qw = imu.getQuatReal(); qx = imu.getQuatI(); qy = imu.getQuatJ(); qz = imu.getQuatK();
    ax = imu.getLinAccelX(); ay = imu.getLinAccelY(); az = imu.getLinAccelZ();
    lastImuMs = now;
    imuCount++;
  }
}

void loop() {
  static unsigned long lastControl = 0, lastReport = 0;
  unsigned long now = millis();
  readImu(now);
  now = millis();                              // starting the IMU takes a while

  if (now - lastControl >= CONTROL_MS) {
    float dt = (now - lastControl) / 1000.0f;
    lastControl = now;

    noInterrupts();
    long l = ticksLeft, r = ticksRight;
    ticksLeft = ticksRight = 0;
    interrupts();
    totalLeft += l;
    totalRight += r;

    bool imuFresh = imuOk && now - lastImuMs < IMU_TIMEOUT_MS;
    bool linkAlive = now - lastAlive < ALIVE_TIMEOUT_MS;

    if (arming) {
      coast();
      if (!imuFresh || !linkAlive) {
        arming = false;
      } else {
        float spin = verticalRate();
        if (fabsf(spin) > 0.08f) { armStart = now; gyroSum = accelSum = 0; stillCount = 0; }  // moved: start over
        gyroSum += spin;
        accelSum += forwardAccel();
        stillCount++;
        if (now - armStart >= STILL_MS) {
          gyroBias = gyroSum / stillCount;
          accelBias = accelSum / stillCount;
          q0w = qw; q0x = qx; q0y = qy; q0z = qz;
          yaw = lastWrapped = 0;
          rate = accel = 0;
          encStartL = totalLeft;
          encStartR = totalRight;
          nav.start(armMode);
          arming = false;
        }
      }
    } else if (nav.running()) {
      float wrapped = wrappedYaw();
      float change = wrapped - lastWrapped;
      if (change > PI) change -= 2 * PI;
      if (change < -PI) change += 2 * PI;
      yaw += change;
      lastWrapped = wrapped;
      rate += 0.5f * (verticalRate() - gyroBias - rate);
      accel += 0.3f * (forwardAccel() - accelBias - accel);

      if (!imuFresh) nav.abort(ABORT_IMU);
      else if (!linkAlive) nav.abort(ABORT_LINK);
      else nav.step(dt, yaw, rate, (totalLeft - encStartL) * CM_PER_TICK,
                    (totalRight - encStartR) * CM_PER_TICK, accel);

      if (nav.running()) {
        driveMotor(LEFT_IN1, LEFT_IN2, nav.dutyL);
        driveMotor(RIGHT_IN1, RIGHT_IN2, nav.dutyR);
      } else {
        brakeStart = now;
        brake();
      }
    } else if (brakeStart && now - brakeStart < BRAKE_MS) {
      brake();
    } else {
      brakeStart = 0;
      coast();
    }
    digitalWrite(HEADLIGHTS, arming || nav.running() ? HIGH : LOW);
  }

  if (now - lastReport >= REPORT_MS) {
    lastReport = now;
    Bridge.notify("sensor", imuOk && now - lastImuMs < IMU_TIMEOUT_MS, qw, qx, qy, qz, forwardAccel(), (long)imuCount,
                  totalLeft * CM_PER_TICK, totalRight * CM_PER_TICK);
    Bridge.notify("diag", imuTries, imuOk, imuAck, (long)imuCount);
    Bridge.notify("state", arming ? -1 : nav.phase, nav.mode, nav.abortReason, nav.time,
                  nav.s, nav.sEnc, nav.sImu, yaw, nav.refHeading, nav.cross);
    Bridge.notify("motion", nav.x, nav.y, nav.vEnc, nav.vImu, nav.dutyL, nav.dutyR, nav.wanted, rate);
    Bridge.notify("marks", nav.markEnc[0], nav.markImu[0], nav.markHeading[0],
                  nav.markEnc[1], nav.markImu[1], nav.markHeading[1],
                  nav.markEnc[2], nav.markImu[2], nav.markHeading[2]);
  }
}
