// Navigation by dead reckoning: straight, a right-hand curve, straight.
// Plain C++ with no Arduino calls, so it can be tested on a computer.
//
// Units: cm, seconds, radians, duty in percent. Heading and turn rate are + to
// the LEFT, 0 = the way the car pointed at the start. A right turn goes to -90 deg.
// The reference path is the LANE CENTER; its heading depends only on the distance
// driven, and the car's sideways error from it is dead reckoned and steered out.
#pragma once
#include <math.h>

enum NavPhase { NAV_IDLE = 0, NAV_LAUNCH, NAV_STRAIGHT1, NAV_CURVE, NAV_STRAIGHT2, NAV_DONE, NAV_ABORT };
enum NavMode { MODE_ENCODERS = 0, MODE_IMU_ONLY = 1 };
enum NavAbort { ABORT_NONE = 0, ABORT_USER, ABORT_TIME, ABORT_STALL, ABORT_HEADING, ABORT_IMU, ABORT_LINK };

// Order matters: python/main.py sends parameters by index.
enum NavParam {
  P_STRAIGHT1 = 0,   // cm to the start of the curve
  P_CURVE,           // cm along the lane center through the curve
  P_ANGLE,           // radians to turn right
  P_STRAIGHT2,       // cm after the curve
  P_CRUISE,          // duty on the straights
  P_CURVE_DUTY,      // duty in the curve
  P_END_DUTY,        // duty on the last stretch
  P_SLOW_BEFORE,     // cm before the curve (and the finish) to slow down
  P_HEADING_GAIN,    // rad/s per rad of heading error
  P_CROSS_GAIN,      // rad of correction per cm of sideways error (through atan)
  P_RATE_FF,         // duty difference per rad/s wanted
  P_RATE_KP,         // duty difference per rad/s of error
  P_RATE_KI,         // duty difference per rad of accumulated error
  P_MAX_REVERSE,     // duty the inside wheel may reverse to
  P_MIN_DUTY,        // below this a motor does not turn
  P_LEAD,            // s: steer for the path this far ahead in time
  P_COAST,           // s: brake this early (times the speed)
  P_LAG_SLOW,        // duty removed per rad the curve is behind
  P_ENC_SCALE,       // multiplies encoder distance
  P_ASSUMED_SPEED,   // cm/s, only for time limits
  P_STOP_EVERY,      // s of driving between stops that re-zero the IMU speed (IMU only), 0 = never
  P_COUNT
};

struct Nav {
  float p[P_COUNT] = {203.2f, 28.2f, 1.5708f, 101.6f, 55, 45, 40, 18, 4.0f, 0.04f,
                      45, 30, 80, 45, 25, 0.15f, 0.10f, 60, 1.0f, 20, 2.0f};  // defaults, same as python
  int phase = NAV_IDLE, mode = MODE_ENCODERS, abortReason = ABORT_NONE;
  float s = 0, sEnc = 0, sImu = 0;       // distance used for control, and both estimates
  float vEnc = 0, vImu = 0, v = 0;       // speeds
  float x = 0, y = 0, cross = 0;         // dead reckoned position (x ahead, y left), error from the path
  float refHeading = 0, wanted = 0;
  float dutyL = 0, dutyR = 0;
  float time = 0, phaseTime = 0;
  // Where each estimate stood when each part ended: curve start, curve end, finish.
  float markEnc[3] = {0}, markImu[3] = {0}, markHeading[3] = {0};

  float integral = 0, launchDuty = 0, stillTime = 0;
  float lastEncL = 0, lastEncR = 0, windowEnc = 0, windowTime = 0;
  int lastSign = 0;
  // Stops that re-zero the IMU speed.
  bool pausing = false;
  float pauseTime = 0, legTime = 0, resumeTime = 10, accelOffset = 0;
  int stops = 0;

  bool running() const { return phase >= NAV_LAUNCH && phase <= NAV_STRAIGHT2; }
  float total() const { return p[P_STRAIGHT1] + p[P_CURVE] + p[P_STRAIGHT2]; }

  float pathHeading(float at) const {
    float into = (at - p[P_STRAIGHT1]) / fmaxf(p[P_CURVE], 1.0f);
    into = fminf(1.0f, fmaxf(0.0f, into));
    return -p[P_ANGLE] * into;
  }

  void start(int newMode) {
    float keep[P_COUNT];
    for (int i = 0; i < P_COUNT; i++) keep[i] = p[i];
    *this = Nav();
    for (int i = 0; i < P_COUNT; i++) p[i] = keep[i];
    mode = newMode;
    phase = NAV_LAUNCH;
    launchDuty = 30;
  }

  void abort(int why) {
    if (!running()) return;
    abortReason = why;
    phase = NAV_ABORT;
    dutyL = dutyR = 0;
  }

  void enter(int next) {
    phase = next;
    phaseTime = 0;
  }

  void mark(int i, float heading) {
    markEnc[i] = sEnc;
    markImu[i] = sImu;
    markHeading[i] = heading;
  }

  // One control step. heading: rad since the start. rate: rad/s. encL, encR: wheel
  // cm since the start. accel: forward acceleration, m/s^2, bias removed.
  void step(float dt, float heading, float rate, float encL, float encR, float accel) {
    if (!running()) return;
    time += dt;
    legTime += dt;
    resumeTime += dt;
    if (!pausing) phaseTime += dt;

    // ---- distance, both ways ----
    float dl = (encL - lastEncL) * p[P_ENC_SCALE], dr = (encR - lastEncR) * p[P_ENC_SCALE];
    lastEncL = encL;
    lastEncR = encR;
    float dEnc = 0.5f * (dl + dr);
    sEnc += dEnc;
    windowEnc += dEnc;
    windowTime += dt;
    if (windowTime >= 0.1f) {
      vEnc += 0.6f * (windowEnc / windowTime - vEnc);
      windowEnc = windowTime = 0;
    }
    vImu += (accel - accelOffset) * 100.0f * dt;
    if (mode == MODE_ENCODERS) vImu = fmaxf(0.0f, vImu);   // never rezeroed there: do not let it run backward
    float dImu = vImu * dt;
    sImu += dImu;
    float ds = mode == MODE_ENCODERS ? dEnc : dImu;
    s += ds;
    v = mode == MODE_ENCODERS ? vEnc : vImu;
    float usable = fminf(45.0f, fmaxf(8.0f, v));

    x += ds * cosf(heading);
    y += ds * sinf(heading);
    refHeading = pathHeading(s);
    cross += ds * sinf(heading - refHeading);

    // ---- stopped on purpose: whatever speed the IMU still shows is drift ----
    if (pausing) {
      pauseTime += dt;
      dutyL = dutyR = 0;
      if (pauseTime < 0.8f) return;
      float residual = vImu;                       // true speed is zero now
      float wrongBy = 0.5f * residual * legTime;   // a steady drift adds up to this much distance
      s -= wrongBy;
      sImu -= wrongBy;
      accelOffset += residual / fmaxf(legTime, 0.5f) / 100.0f;
      vImu = v = 0;
      pausing = false;
      legTime = resumeTime = integral = 0;
      stops++;
      return;
    }

    // ---- getting going: both wheels the same until the car moves ----
    if (phase == NAV_LAUNCH) {
      launchDuty += 40.0f * dt;
      bool moving = mode == MODE_ENCODERS ? (fabsf(encL) >= 0.4f && fabsf(encR) >= 0.4f)
                                          : launchDuty >= p[P_CRUISE];
      if (moving) {
        enter(NAV_STRAIGHT1);
      } else {
        if (phaseTime > 2.5f) { abort(ABORT_STALL); return; }
        dutyL = dutyR = fminf(launchDuty, 75.0f);
        return;
      }
    }

    // ---- which part we are in ----
    float curveStart = p[P_STRAIGHT1], curveEnd = curveStart + p[P_CURVE];
    if (phase == NAV_STRAIGHT1 && s >= curveStart) { mark(0, heading); enter(NAV_CURVE); }
    if (phase == NAV_CURVE && s >= curveEnd) { mark(1, heading); enter(NAV_STRAIGHT2); }
    bool stopping = mode == MODE_IMU_ONLY && p[P_STOP_EVERY] > 0;
    bool arrived = phase == NAV_STRAIGHT2 && total() - s <= fmaxf(0.0f, v) * p[P_COAST];
    // IMU only: check the finish with one more stop, and go on if it turns out short.
    if (stopping && ((arrived && legTime > 0.3f) || (legTime >= p[P_STOP_EVERY] && phase != NAV_CURVE))) {
      pausing = true;
      pauseTime = 0;
      dutyL = dutyR = 0;
      return;
    }
    if (arrived || (stopping && phase == NAV_STRAIGHT2 && total() - s < 3.0f)) {
      mark(2, heading);
      phase = NAV_DONE;
      dutyL = dutyR = 0;
      return;
    }

    // ---- safety limits ----
    float length = phase == NAV_STRAIGHT1 ? p[P_STRAIGHT1] : phase == NAV_CURVE ? p[P_CURVE] : p[P_STRAIGHT2];
    float limit = length / fmaxf(5.0f, p[P_ASSUMED_SPEED]) * 1.5f + (phase == NAV_CURVE ? 4.0f : 2.0f);
    if (phaseTime > limit) { abort(ABORT_TIME); return; }
    if (mode == MODE_ENCODERS) {
      stillTime = fabsf(dl) + fabsf(dr) > 0.01f ? 0 : stillTime + dt;
      if (stillTime > 1.5f) { abort(ABORT_STALL); return; }
    }
    if (fabsf(heading - refHeading) > 1.4f) { abort(ABORT_HEADING); return; }

    // ---- steering ----
    float ahead = s + usable * p[P_LEAD];
    float feedForward = usable * (pathHeading(ahead + 1.0f) - pathHeading(ahead - 1.0f)) / 2.0f;
    float correction = atanf(p[P_CROSS_GAIN] * cross);
    correction = fminf(0.4f, fmaxf(-0.4f, correction));
    float target = pathHeading(ahead) - correction;
    wanted = feedForward + p[P_HEADING_GAIN] * (target - heading);
    wanted = fminf(2.0f, fmaxf(-2.0f, wanted));

    float base = p[P_CRUISE];
    if (s > curveStart - p[P_SLOW_BEFORE] && s < curveEnd) base = p[P_CURVE_DUTY];
    if (total() - s < p[P_SLOW_BEFORE]) base = p[P_END_DUTY];
    if (phase == NAV_CURVE) {
      float behind = heading - refHeading;           // + = not turned far enough
      base = fmaxf(10.0f, base - p[P_LAG_SLOW] * fmaxf(0.0f, behind));
    }
    if (resumeTime < 0.4f) base = fminf(base, 35.0f + (base - 35.0f) * resumeTime / 0.4f);

    int sign = wanted > 0.15f ? 1 : wanted < -0.15f ? -1 : 0;
    if (sign != 0) {
      if (lastSign != 0 && sign != lastSign) integral = 0;
      lastSign = sign;
    }
    float error = wanted - rate;
    integral = fminf(60.0f, fmaxf(-60.0f, integral + p[P_RATE_KI] * error * dt));
    float diff = p[P_RATE_FF] * wanted + p[P_RATE_KP] * error + integral;
    diff = fminf(150.0f, fmaxf(-150.0f, diff));

    float l = base - 0.5f * diff, r = base + 0.5f * diff;
    if (l > 100) { r -= l - 100; l = 100; }
    if (r > 100) { l -= r - 100; r = 100; }
    dutyL = shape(l);
    dutyR = shape(r);
  }

  // Keep a wheel inside the reverse limit and out of the dead zone.
  float shape(float duty) const {
    duty = fminf(100.0f, fmaxf(-p[P_MAX_REVERSE], duty));
    float low = p[P_MIN_DUTY], size = fabsf(duty);
    if (size >= low) return duty;
    if (size < 0.5f * low) return 0;
    return duty > 0 ? low : -low;
  }
};
