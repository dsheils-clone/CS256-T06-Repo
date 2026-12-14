// motion.h - arm motion: poses -> pulses, safety clamps, and the per-arm move player.
// Plain C++ (no Arduino calls) so it can be tested on a PC. robot.ino passes in the function that drives a servo.
#pragma once
#include <math.h>
#include <stdint.h>
#include "config.h"
// Copied from FIRMWARE/robot/motion.h. Only change: Hold / PunchType are defined here, because the
// hand_controller_4 radio packet is different from FIRMWARE/robot/protocol.h.
enum Hold : uint8_t { HOLD_GUARD = 0, HOLD_BLOCK = 1 };
enum PunchType : uint8_t { PUNCH_HIGH = 0, PUNCH_LOW = 1 };

typedef void (*ServoWriteFn)(uint8_t joint, int us);

inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

// Highest allowed elbow angle for a given shoulder angle (forbidden zone).
inline float elbowLimit(float sh) {
  return (sh >= FZ_SH_MIN && sh <= FZ_SH_MAX) ? FZ_A - FZ_B * sh : 1e9f;
}

// Applies joint limits and the forbidden zone. Returns true if the pose had to be changed.
inline bool makeSafe(Pose& p, uint8_t jS, uint8_t jE) {
  const Pose in = p;
  p.sh = clampf(p.sh, JOINTS[jS].minDeg, JOINTS[jS].maxDeg);
  p.el = clampf(p.el, JOINTS[jE].minDeg, JOINTS[jE].maxDeg);
  const float lim = elbowLimit(p.sh);
  if (p.el > lim) p.el = lim;
  return in.sh != p.sh || in.el != p.el;
}

inline int angleToUs(uint8_t j, float deg) {
  const JointCfg& c = JOINTS[j];
  const float us = 1500.0f + c.trimUs + c.dir * (deg - c.centerDeg) * US_PER_DEG;
  return (int)lroundf(clampf(us, (float)PULSE_MIN_US, (float)PULSE_MAX_US));
}

inline Pose lerpPose(const Pose& a, const Pose& b, float t) { return { a.sh + (b.sh - a.sh) * t, a.el + (b.el - a.el) * t }; }

enum ArmMode : uint8_t { ARM_IDLE = 0, ARM_PUNCH, ARM_RETURN, ARM_FLINCH };

class Arm {
 public:
  const char* name = "";
  uint8_t jS = 0, jE = 1;          // joint indices into JOINTS[]
  Pose cur = POSE_GUARD;           // pose being commanded right now (always safe)
  ArmMode mode = ARM_IDLE;
  Hold hold = HOLD_GUARD;          // where to sit when not punching
  uint32_t clampCount = 0;         // how often the safety clamp had to act (should stay 0 for planned moves)

  void begin(const char* n, uint8_t shoulderJoint, uint8_t elbowJoint) {
    name = n; jS = shoulderJoint; jE = elbowJoint; cur = POSE_GUARD; mode = ARM_IDLE; n_ = i_ = 0; holding_ = false;
  }

  bool punching() const { return mode == ARM_PUNCH; }

  // Start a punch from wherever the arm is. Ignored if a punch is already running; it may cut a retract short.
  bool punch(PunchType t, uint32_t now) {
    if (mode == ARM_PUNCH || mode == ARM_FLINCH) return false;
    const Pose* src = (t == PUNCH_HIGH) ? PATH_PUNCH_HIGH : PATH_PUNCH_LOW;
    const uint8_t ns = (t == PUNCH_HIGH) ? sizeof(PATH_PUNCH_HIGH) / sizeof(Pose) : sizeof(PATH_PUNCH_LOW) / sizeof(Pose);
    Pose pts[MAX_PTS];
    uint8_t n = 0;
    // High punch with the arm raised above the forbidden band (e.g. from block): draw back into POSE_CHAMBER_HIGH, then
    // thrust straight out to the punch end. Same safety order as below: elbow down to a safe height first if needed,
    // then shoulder down with the elbow held, then elbow up, so a lagging shoulder can't drag the forearm into the zone.
    if (t == PUNCH_HIGH && cur.sh > FZ_SH_MAX) {
      const float safeEl = fminf(POSE_CHAMBER_HIGH.el, elbowLimit(FZ_SH_MAX) - 13.0f);   // 68 deg with the v1 zone
      if (cur.el > safeEl) pts[n++] = { cur.sh, safeEl };
      pts[n++] = { POSE_CHAMBER_HIGH.sh, fminf(cur.el, safeEl) };
      pts[n++] = POSE_CHAMBER_HIGH;
      pts[n++] = src[ns - 1];
      play(pts, n, PUNCH_SPEED_DPS, ARM_PUNCH, now);
      return true;
    }
    // Arm raised (e.g. punching out of a block): bring the shoulder down first with the elbow held where it is, then
    // raise the elbow. Otherwise a shoulder servo that lags behind the elbow drags the forearm through the forbidden zone.
    if (cur.sh > FZ_SH_MIN - 5.0f && src[0].sh < FZ_SH_MIN && src[0].el > cur.el) pts[n++] = { src[0].sh, cur.el };
    for (uint8_t k = 0; k < ns && n < MAX_PTS; k++) pts[n++] = src[k];
    play(pts, n, PUNCH_SPEED_DPS, ARM_PUNCH, now);
    return true;
  }

  // Guard or block. Moves straight away unless a punch or flinch is running (they return to it when done).
  void setHold(Hold h, uint32_t now) {
    hold = h;
    if (mode == ARM_PUNCH || mode == ARM_FLINCH) return;
    const Pose target = holdPose();
    const bool alreadyThere = (mode == ARM_IDLE && near(cur, target));
    const bool alreadyGoing = (mode == ARM_RETURN && i_ < n_ && near(path_[n_ - 1], target));
    if (!alreadyThere && !alreadyGoing) play(&target, 1, MOVE_SPEED_DPS, ARM_RETURN, now);
  }

  // Hit: recoil into guard. The controller's next packet after the lockout puts it back in block if still held.
  void flinch(uint32_t now) {
    hold = HOLD_GUARD;
    play(PATH_FLINCH, sizeof(PATH_FLINCH) / sizeof(Pose), FLINCH_SPEED_DPS, ARM_FLINCH, now);
  }

  // Jump the command to a pose (console "deg" command). Still clamped.
  void setDirect(Pose p) { n_ = i_ = 0; holding_ = false; mode = ARM_IDLE; cur = p; clampNow(); }

  // Call every few ms: advances the move and drives both servos.
  void update(uint32_t now, ServoWriteFn write) {
    if (i_ < n_) {
      const float t = dur_ ? (float)(now - t0_) / (float)dur_ : 1.0f;
      if (t >= 1.0f) {
        cur = path_[i_++];
        if (i_ < n_) startSegment(now);
        else         pathDone(now);
      } else {
        cur = lerpPose(from_, path_[i_], t);
      }
    } else if (holding_ && (int32_t)(now - holdUntil_) >= 0) {
      holding_ = false;
      const Pose target = holdPose();
      play(&target, 1, RETRACT_SPEED_DPS, ARM_RETURN, now);
    }
    clampNow();
    if (write) {
      write(jS, angleToUs(jS, cur.sh));
      write(jE, angleToUs(jE, cur.el));
    }
  }

  Pose holdPose() const { return hold == HOLD_BLOCK ? POSE_BLOCK : POSE_GUARD; }

 private:
  static const uint8_t MAX_PTS = 8;
  Pose path_[MAX_PTS] = {};
  uint8_t n_ = 0, i_ = 0;
  float speed_ = MOVE_SPEED_DPS;
  Pose from_ = POSE_GUARD;
  uint32_t t0_ = 0, dur_ = 0, holdUntil_ = 0;
  bool holding_ = false;

  static bool near(const Pose& a, const Pose& b) { return fabsf(a.sh - b.sh) < 0.5f && fabsf(a.el - b.el) < 0.5f; }

  void clampNow() {
    if (makeSafe(cur, jS, jE)) clampCount++;
  }

  void play(const Pose* pts, uint8_t n, float speed, ArmMode m, uint32_t now) {
    if (n > MAX_PTS) n = MAX_PTS;
    for (uint8_t k = 0; k < n; k++) path_[k] = pts[k];
    n_ = n; i_ = 0; speed_ = speed; mode = m; holding_ = false;
    startSegment(now);
  }

  void startSegment(uint32_t now) {
    from_ = cur;
    const float d = fmaxf(fabsf(path_[i_].sh - from_.sh), fabsf(path_[i_].el - from_.el));
    dur_ = (uint32_t)(1000.0f * d / speed_);
    t0_ = now;
  }

  void pathDone(uint32_t now) {
    if (mode == ARM_PUNCH) { holding_ = true; holdUntil_ = now + PUNCH_HOLD_MS; return; }   // stays ARM_PUNCH until it pulls back
    const bool wasFlinch = (mode == ARM_FLINCH);
    mode = ARM_IDLE;
    if (wasFlinch && !near(cur, holdPose())) {   // hold was changed during the flinch (console): go there now
      const Pose target = holdPose();
      play(&target, 1, MOVE_SPEED_DPS, ARM_RETURN, now);
    }
  }
};
