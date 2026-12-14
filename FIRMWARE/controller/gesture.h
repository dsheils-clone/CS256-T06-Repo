// gesture.h - turns accelerometer + gyro samples into guard / block / punch.
// Plain C++ (no Arduino calls) so it can be tested on a PC.
//
// Tilt ("pitch") = how far the FORWARD axis points above level, from a slow estimate of gravity.
// Punch = forward acceleration with gravity removed going over PUNCH_G. Its type comes from the pitch just before it
// (the gravity estimate is frozen while the controller is accelerating hard, so the punch itself doesn't change it).
// Block = pitch above BLOCK_ENTER_DEG and held still for BLOCK_HOLD_MS; leave it by dropping below BLOCK_EXIT_DEG.
#pragma once
#include <math.h>
#include <stdint.h>
#include "config.h"
#include "protocol.h"

class GestureDetector {
 public:
  Hold     hold = HOLD_GUARD;
  uint16_t punchId = 0;           // +1 on every punch
  uint8_t  punchType = PUNCH_LOW;
  float    pitchDeg = 0;          // current tilt of the FORWARD axis above level
  float    fwdG = 0;              // current forward acceleration, gravity removed (g)
  float    peakFwdG = 0;          // largest fwdG since resetPeak() - for tuning PUNCH_G

  void begin(const float a[3]) { for (int k = 0; k < 3; k++) g_[k] = a[k]; started_ = true; }

  // a = acceleration in g, w = rotation rate in deg/s (sensor axes). Returns true when a new punch was detected.
  bool update(const float a[3], const float w[3], uint32_t nowMs) {
    if (!started_) begin(a);
    const float amag = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    if (fabsf(amag - 1.0f) < GRAVITY_TOL)
      for (int k = 0; k < 3; k++) g_[k] += GRAVITY_TRACK * (a[k] - g_[k]);

    const float gmag = sqrtf(g_[0] * g_[0] + g_[1] * g_[1] + g_[2] * g_[2]);
    float s = gmag > 0.01f ? FWD_SIGN * g_[FWD_AXIS] / gmag : 0.0f;
    s = s > 1.0f ? 1.0f : (s < -1.0f ? -1.0f : s);
    pitchDeg = asinf(s) * 57.29578f;

    fwdG = FWD_SIGN * (a[FWD_AXIS] - g_[FWD_AXIS]);
    if (fwdG > peakFwdG) peakFwdG = fwdG;

    // punch
    bool punched = false;
    if (!hasPunched_ || (int32_t)(nowMs - lastPunchMs_) >= PUNCH_COOLDOWN_MS) {
      if (fwdG > PUNCH_G) {
        if (++over_ >= PUNCH_MIN_SAMPLES) {
          punchType = pitchDeg >= HIGH_PUNCH_MIN_DEG ? PUNCH_HIGH : PUNCH_LOW;
          punchId++;
          lastPunchMs_ = nowMs;
          hasPunched_ = true;
          over_ = 0;
          punched = true;
        }
      } else {
        over_ = 0;
      }
    }

    // block
    const float wmag = sqrtf(w[0] * w[0] + w[1] * w[1] + w[2] * w[2]);
    const bool still = wmag < STILL_DPS && fabsf(amag - 1.0f) < STILL_G;
    if (hold == HOLD_GUARD) {
      if (pitchDeg >= BLOCK_ENTER_DEG && still) {
        if (!blockCandidate_) { blockCandidate_ = true; blockSince_ = nowMs; }
        else if (nowMs - blockSince_ >= BLOCK_HOLD_MS) { hold = HOLD_BLOCK; blockCandidate_ = false; }
      } else {
        blockCandidate_ = false;
      }
    } else if (pitchDeg < BLOCK_EXIT_DEG) {
      hold = HOLD_GUARD;
    }
    return punched;
  }

  void resetPeak() { peakFwdG = 0; }
  const float* gravity() const { return g_; }

 private:
  float g_[3] = { 0, 0, 1 };
  bool started_ = false;
  int over_ = 0;
  bool hasPunched_ = false;
  uint32_t lastPunchMs_ = 0;
  bool blockCandidate_ = false;
  uint32_t blockSince_ = 0;
};
