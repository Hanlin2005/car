// Car Benchmark, Uno Q microcontroller.
// Runs the two motors at a fixed PWM duty (percent, set from the web page),
// counts encoder ticks per wheel, and times each run on this chip's clock from
// Go to Stop. Nothing else: no speed control, no sensors, no lidar.
//
// Go resets the tick counters and starts the run. Stop (or losing Python for
// CMD_TIMEOUT_MS) coasts the motors, freezes the run time and remembers the
// ticks at that instant. The ticks keep counting while the car coasts to a
// halt, so Python can also read the final total.

#include <Arduino_RouterBridge.h>
#include "pins.h"

const unsigned long CONTROL_PERIOD_MS = 20;     // speed is measured at 50 Hz
const unsigned long TELEMETRY_PERIOD_MS = 50;   // 20 Hz to Python
const unsigned long CMD_TIMEOUT_MS = 400;       // running, but Python went quiet: stop
const float CM_PER_TICK = 0.098;                // nominal, same as the car app

volatile long ticksLeft = 0, ticksRight = 0;    // signed totals since the last Go
bool running = false;
bool timedOut = false;                          // the last run ended because Python went quiet
unsigned long goMs = 0, stopMs = 0, lastCmdMs = 0;
long stopTicksLeft = 0, stopTicksRight = 0;     // ticks at the moment the run ended
int dutyLeft = 0, dutyRight = 0;                // 0..255
bool fastDecay = false;                         // PWM style of this run (see driveMotor)
bool highFreq = false;                          // PWM frequency of this run: false = 500 Hz (analogWrite), true = 20 kHz

// Speed, averaged over the last 5 control periods (100 ms).
const int WINDOW = 5;
long lastTicksL = 0, lastTicksR = 0;
long winL[WINDOW] = {0}, winR[WINDOW] = {0};
float winDt[WINDOW] = {0};
int winIdx = 0;
float speedLeft = 0, speedRight = 0;            // cm/s, signed

// ========== Encoders ==========
// B's level at A's rising edge tells which way the wheel turns (pins.h has the flips).
void onLeftTick() {
  int dir = digitalRead(LEFT_ENC_B) ? 1 : -1;
  if (INVERT_LEFT_ENCODER) dir = -dir;
  ticksLeft += dir;
}
void onRightTick() {
  int dir = digitalRead(RIGHT_ENC_B) ? 1 : -1;
  if (INVERT_RIGHT_ENCODER) dir = -dir;
  ticksRight += dir;
}

void setupEncoders() {
  pinMode(LEFT_ENC_A, INPUT_PULLUP);  pinMode(LEFT_ENC_B, INPUT_PULLUP);
  pinMode(RIGHT_ENC_A, INPUT_PULLUP); pinMode(RIGHT_ENC_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(LEFT_ENC_A), onLeftTick, RISING);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENC_A), onRightTick, RISING);
}

void readTicks(long& l, long& r) {
  noInterrupts();
  l = ticksLeft;
  r = ticksRight;
  interrupts();
}

void updateSpeeds(float dt) {
  long l, r;
  readTicks(l, r);
  winL[winIdx] = l - lastTicksL;
  winR[winIdx] = r - lastTicksR;
  winDt[winIdx] = dt;
  lastTicksL = l;
  lastTicksR = r;
  winIdx = (winIdx + 1) % WINDOW;
  long sumL = 0, sumR = 0;
  float sumDt = 0;
  for (int i = 0; i < WINDOW; i++) { sumL += winL[i]; sumR += winR[i]; sumDt += winDt[i]; }
  if (sumDt <= 0) sumDt = dt;
  speedLeft = sumL * CM_PER_TICK / sumDt;
  speedRight = sumR * CM_PER_TICK / sumDt;
}

// ========== PWM ==========
// analogWrite() on this board is fixed at 500 Hz (the board definition sets PWM_HZ(500)).
// For 20 kHz the timer period is set directly with Zephyr's pwm_set_dt(), using the
// same PWM channel list the core builds from the board definition. Index of each
// motor pin in that list (the board's "pwms" order: D2 D3 D5 D6 D7 D8 D9 D10 ...):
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

// value 0..255 as analogWrite. highFreq: 20 kHz through the timer directly.
// The pin was set up by an analogWrite() call first (setup does that), which also
// applies the channel's pin mux. If the direct call fails, fall back to analogWrite.
void writePwm(int pin, int value, bool hf) {
  value = constrain(value, 0, 255);
  int idx = pwmIndex(pin);
  if (!hf || idx < 0) {
    analogWrite(pin, value);
    return;
  }
  const uint32_t period = PWM_USEC(50);                       // 20 kHz
  const uint32_t pulse = (uint32_t)(((uint64_t)period * value) / 255);
  if (pwm_set_dt(&pwmSpecs[idx], period, pulse) != 0) analogWrite(pin, value);
}

// ========== Motors (DRV8833, slow decay, same as the car app) ==========
void setupMotors() {
  pinMode(LEFT_IN1, OUTPUT);  pinMode(LEFT_IN2, OUTPUT);
  pinMode(RIGHT_IN1, OUTPUT); pinMode(RIGHT_IN2, OUTPUT);
}

// duty 0..255, forward only. Two ways to chop the supply with the DRV8833:
//   slow decay (what the car app uses): IN1 held high, PWM on IN2 with the duty inverted.
//     Off-time is a brake, so speed is close to linear in duty.
//   fast decay: PWM on IN1, IN2 held low. Off-time is a coast.
void driveMotor(int in1, int in2, int duty, bool fast, bool hf) {
  duty = constrain(duty, 0, 255);
  if (duty == 0) {
    writePwm(in1, 0, hf);
    writePwm(in2, 0, hf);
  } else if (fast) {
    writePwm(in1, duty, hf);
    writePwm(in2, 0, hf);
  } else {
    writePwm(in1, 255, hf);
    writePwm(in2, 255 - duty, hf);
  }
}

// Off, written the same way the run was driven (all four channels at the same period).
void coastMotors() {
  writePwm(LEFT_IN1, 0, highFreq);  writePwm(LEFT_IN2, 0, highFreq);
  writePwm(RIGHT_IN1, 0, highFreq); writePwm(RIGHT_IN2, 0, highFreq);
}

int pctToDuty(float pct) {
  return (int)(constrain(pct, 0.0f, 100.0f) * 255.0f / 100.0f + 0.5f);
}

// ========== Run control ==========
void endRun(bool byTimeout) {
  if (!running) return;
  stopMs = millis();
  readTicks(stopTicksLeft, stopTicksRight);
  running = false;
  timedOut = byTimeout;
  dutyLeft = dutyRight = 0;
  coastMotors();
}

// Bridge handlers (Python -> MCU)
void bench_go(float leftPct, float rightPct, float fast, float hf) {
  if (running) return;
  fastDecay = fast > 0.5f;
  bool newHf = hf > 0.5f;
  if (newHf != highFreq) {      // switch frequency from a clean, all-off state
    coastMotors();
    highFreq = newHf;
    coastMotors();
  }
  noInterrupts();
  ticksLeft = 0;
  ticksRight = 0;
  interrupts();
  lastTicksL = lastTicksR = 0;
  for (int i = 0; i < WINDOW; i++) { winL[i] = winR[i] = 0; winDt[i] = 0; }
  stopTicksLeft = stopTicksRight = 0;
  timedOut = false;
  dutyLeft = pctToDuty(leftPct);
  dutyRight = pctToDuty(rightPct);
  goMs = millis();
  stopMs = goMs;
  lastCmdMs = goMs;
  running = true;
}

// Keep-alive while running. Python repeats the duties every ~50 ms.
void bench_hold(float leftPct, float rightPct) {
  if (!running) return;
  dutyLeft = pctToDuty(leftPct);
  dutyRight = pctToDuty(rightPct);
  lastCmdMs = millis();
}

void bench_stop() { endRun(false); }

void bench_reset() {          // zero the tick counters while stopped
  if (running) return;
  noInterrupts();
  ticksLeft = 0;
  ticksRight = 0;
  interrupts();
  lastTicksL = lastTicksR = 0;
  stopTicksLeft = stopTicksRight = 0;
  goMs = stopMs = millis();
}

void setup() {
  Bridge.begin();
  Bridge.provide("bench_go", bench_go);
  Bridge.provide("bench_hold", bench_hold);
  Bridge.provide("bench_stop", bench_stop);
  Bridge.provide("bench_reset", bench_reset);
  setupMotors();
  setupEncoders();
  coastMotors();
}

void loop() {
  static unsigned long lastControl = 0, lastTelemetry = 0;
  unsigned long now = millis();

  if (now - lastControl >= CONTROL_PERIOD_MS) {
    float dt = (now - lastControl) / 1000.0;
    lastControl = now;
    updateSpeeds(dt);
    if (running && now - lastCmdMs > CMD_TIMEOUT_MS) endRun(true);
    if (running) {
      driveMotor(LEFT_IN1, LEFT_IN2, dutyLeft, fastDecay, highFreq);
      driveMotor(RIGHT_IN1, RIGHT_IN2, dutyRight, fastDecay, highFreq);
    }
  }

  if (now - lastTelemetry >= TELEMETRY_PERIOD_MS) {
    lastTelemetry = now;
    long l, r;
    readTicks(l, r);
    unsigned long runMs = (running ? now : stopMs) - goMs;
    Bridge.notify("bench_a", running ? 1 : 0, (float)runMs, timedOut ? 1 : 0, speedLeft, speedRight);
    Bridge.notify("bench_b", (float)l, (float)r, (float)stopTicksLeft, (float)stopTicksRight);
  }
}
