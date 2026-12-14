// Host simulation of robot/motion.h: every planned move from every starting state, checked against the forbidden zone,
// both for the commanded path and for real servos that lag behind it at different speeds.
#include <cstdio>
#include <cmath>
#include <vector>
#include <string>
#include <initializer_list>
#include "../robot/motion.h"

static int usOut[NUM_JOINTS];
static void rec(uint8_t j, int us) { usOut[j] = us; }

struct Follower {            // servo model: moves toward the command at a max rate
  float pos, rate;
  void step(float target, float dt) {
    const float d = target - pos, m = rate * dt;
    pos += fabsf(d) <= m ? d : (d > 0 ? m : -m);
  }
};

static float margin(float sh, float el) {   // >0 = clear of the forbidden zone (deg of elbow); 999 outside the band
  const float lim = elbowLimit(sh);
  return lim > 1e8f ? 999.0f : lim - el;
}

struct Result { float cmdMargin = 999, actMargin = 999; uint32_t clamps = 0; int failures = 0; };

// action: 0 punch high, 1 punch low, 2 hold guard, 3 hold block, 4 flinch
static const char* ACT[] = { "punch HIGH", "punch LOW", "-> guard", "-> block", "flinch" };

static void act(Arm& a, int action, uint32_t t) {
  switch (action) {
    case 0: a.punch(PUNCH_HIGH, t); break;
    case 1: a.punch(PUNCH_LOW, t); break;
    case 2: a.setHold(HOLD_GUARD, t); break;
    case 3: a.setHold(HOLD_BLOCK, t); break;
    case 4: a.flinch(t); break;
  }
}

// prep: bring the arm into a starting state, then do the action at a given delay into that state
static Result run(int prepAction, Hold prepHold, uint32_t delayMs, int action, float shRate, float elRate, bool spamHold) {
  Arm a; a.begin("T", J_LS, J_LE);
  Result r;
  uint32_t t = 0;
  a.setHold(prepHold, t);
  for (; t < 1500; t++) a.update(t, rec);                     // settle in the hold pose
  Follower fs{ a.cur.sh, shRate }, fe{ a.cur.el, elRate };
  if (prepAction >= 0) act(a, prepAction, t);
  const uint32_t tAct = t + delayMs;
  for (uint32_t end = t + 2500; t < end; t++) {
    if (t == tAct) act(a, action, t);
    if (spamHold && t % 20 == 0) a.setHold(a.hold, t);       // controller packets keep re-sending the hold
    a.update(t, rec);
    fs.step(a.cur.sh, 0.001f); fe.step(a.cur.el, 0.001f);
    r.cmdMargin = fminf(r.cmdMargin, margin(a.cur.sh, a.cur.el));
    r.actMargin = fminf(r.actMargin, margin(fs.pos, fe.pos));
    for (int j = 0; j < 2; j++) if (usOut[j] < PULSE_MIN_US || usOut[j] > PULSE_MAX_US) r.failures++;
  }
  r.clamps = a.clampCount;
  // must end idle at the hold pose
  const Pose hp = a.holdPose();
  if (a.mode != ARM_IDLE || fabsf(a.cur.sh - hp.sh) > 0.5f || fabsf(a.cur.el - hp.el) > 0.5f) r.failures++;
  return r;
}

int main() {
  int fails = 0;
  // 1. pulses for the named poses with the default joint table
  printf("Pulses (default config, before calibration):\n");
  const Pose poses[] = { POSE_GUARD, POSE_BLOCK, PATH_PUNCH_HIGH[2], PATH_PUNCH_LOW[1] };
  const char* pn[] = { "guard", "block", "high punch end", "low punch end" };
  for (int k = 0; k < 4; k++)
    printf("  %-15s (%4.0f,%4.0f): L %4d/%4d us  R %4d/%4d us\n", pn[k], poses[k].sh, poses[k].el, angleToUs(J_LS, poses[k].sh),
           angleToUs(J_LE, poses[k].el), angleToUs(J_RS, poses[k].sh), angleToUs(J_RE, poses[k].el));

  // 2. every start state x every action x several timings x servo speed models
  const float rates[][2] = { { 600, 600 }, { 450, 600 }, { 600, 450 }, { 300, 900 }, { 900, 300 }, { 250, 1000 } };   // shoulder, elbow deg/s
  float perModel[6]; for (int k = 0; k < 6; k++) perModel[k] = 999;
  Result worst; int runs = 0;
  std::string worstWhat;
  float worstAct = 999;
  for (int ph = 0; ph < 2; ph++)
    for (int prep = -1; prep < 5; prep++)
      for (uint32_t d : { 0u, 50u, 150u, 300u, 450u, 700u })
        for (int action = 0; action < 5; action++)
          for (int m = 0; m < 6; m++)
            for (int spam = 0; spam < 2; spam++) {
              const float* rt = rates[m];
              Result r = run(prep, ph ? HOLD_BLOCK : HOLD_GUARD, d, action, rt[0], rt[1], spam);
              perModel[m] = fminf(perModel[m], r.actMargin);
              runs++;
              fails += r.failures;
              worst.cmdMargin = fminf(worst.cmdMargin, r.cmdMargin);
              worst.clamps += r.clamps;
              if (r.actMargin < worstAct) {
                worstAct = r.actMargin;
                char b[200];
                snprintf(b, sizeof b, "start %s, then %s, then %s after %u ms, servos %.0f/%.0f deg/s", ph ? "block" : "guard",
                         prep < 0 ? "nothing" : ACT[prep], ACT[action], d, rt[0], rt[1]);
                worstWhat = b;
              }
            }
  printf("\n%d simulated sequences, %d failures (pulse out of range or not back at the hold pose)\n", runs, fails);
  printf("Commanded path: closest approach to the forbidden zone %.1f deg of elbow, safety clamp acted %u times\n",
         worst.cmdMargin, worst.clamps);
  printf("Lagging servos: closest approach %.1f deg (%s)\n", worstAct, worstWhat.c_str());
  for (int m = 0; m < 6; m++) printf("   servos shoulder %3.0f / elbow %4.0f deg/s: closest %.1f deg\n", rates[m][0], rates[m][1], perModel[m]);

  // 3. timings
  {
    Arm a; a.begin("T", J_LS, J_LE);
    uint32_t t = 0;
    for (; t < 1000; t++) a.update(t, rec);
    a.punch(PUNCH_HIGH, t);
    const uint32_t t0 = t; uint32_t tExt = 0, tBack = 0;
    for (; t < t0 + 3000; t++) {
      a.update(t, rec);
      if (!tExt && fabsf(a.cur.sh - 112) < 0.5f && fabsf(a.cur.el) < 0.5f) tExt = t - t0;
      if (tExt && !tBack && a.mode == ARM_IDLE) tBack = t - t0;
    }
    printf("\nHigh punch: full extension after %u ms, back in guard after %u ms\n", tExt, tBack);
    a.punch(PUNCH_LOW, t);
    const uint32_t t1 = t; tExt = tBack = 0;
    for (; t < t1 + 3000; t++) {
      a.update(t, rec);
      if (!tExt && fabsf(a.cur.sh - 72) < 0.5f && fabsf(a.cur.el - 10) < 0.5f) tExt = t - t1;
      if (tExt && !tBack && a.mode == ARM_IDLE) tBack = t - t1;
    }
    printf("Low punch:  full extension after %u ms, back in guard after %u ms\n", tExt, tBack);
  }

  // 3b. high punch from block: draw back into the chamber, then a straight thrust to the high punch end, back to block
  {
    Arm a; a.begin("T", J_LS, J_LE);
    uint32_t t = 0;
    a.setHold(HOLD_BLOCK, t);
    for (; t < 1500; t++) a.update(t, rec);
    a.punch(PUNCH_HIGH, t);
    const Pose endP = PATH_PUNCH_HIGH[2];
    const float D2R = 3.14159265f / 180.0f;
    auto fist = [&](const Pose& p, float& x, float& y) {   // equal links of length 1, angles from straight down
      x = sinf(p.sh * D2R) + sinf((p.sh + p.el) * D2R); y = -cosf(p.sh * D2R) - cosf((p.sh + p.el) * D2R);
    };
    const uint32_t t0 = t; uint32_t tExt = 0, tBack = 0;
    bool chambered = false, thrustOk = true; float prevSh = 0, prevEl = 0, maxOff = 0, minMargin = 999;
    for (; t < t0 + 3000; t++) {
      a.update(t, rec);
      minMargin = fminf(minMargin, margin(a.cur.sh, a.cur.el));
      if (!chambered && fabsf(a.cur.sh - POSE_CHAMBER_HIGH.sh) < 0.5f && fabsf(a.cur.el - POSE_CHAMBER_HIGH.el) < 0.5f) {
        chambered = true; prevSh = a.cur.sh; prevEl = a.cur.el;
      } else if (chambered && !tExt) {   // thrust: shoulder only rises, elbow only opens, fist stays on the punch line
        if (a.cur.sh < prevSh - 1e-3f || a.cur.el > prevEl + 1e-3f) thrustOk = false;
        prevSh = a.cur.sh; prevEl = a.cur.el;
        float x, y; fist(a.cur, x, y);
        const float ux = sinf(endP.sh * D2R), uy = -cosf(endP.sh * D2R);
        maxOff = fmaxf(maxOff, fabsf(ux * y - uy * x));
      }
      if (!tExt && fabsf(a.cur.sh - endP.sh) < 0.5f && fabsf(a.cur.el - endP.el) < 0.5f) tExt = t - t0;
      if (tExt && !tBack && a.mode == ARM_IDLE) tBack = t - t0;
    }
    const bool ok = chambered && thrustOk && maxOff < 0.02f && tExt > 0 && tBack > 0 && a.hold == HOLD_BLOCK &&
                    fabsf(a.cur.sh - POSE_BLOCK.sh) < 0.5f && fabsf(a.cur.el - POSE_BLOCK.el) < 0.5f && minMargin >= 13.0f;
    printf("High punch from block: chamber %s, thrust off-line max %.3f arm-lengths, zone margin %.1f deg, extension %u ms, "
           "back in block %u ms  [%s]\n", chambered ? "reached" : "MISSED", maxOff / 2.0f, minMargin, tExt, tBack, ok ? "ok" : "FAIL");
    if (!ok) fails++;
  }

  // 4. clamp works on a bad direct command
  {
    Arm a; a.begin("T", J_LS, J_LE);
    a.setDirect({ 80.0f, 128.0f });
    printf("\nDirect command (80, 128) -> clamped to (%.0f, %.0f), limit at 80 = %.0f\n", a.cur.sh, a.cur.el, elbowLimit(80));
    if (a.cur.el > elbowLimit(80) + 0.01f) fails++;
    a.setDirect({ 150.0f, -20.0f });
    printf("Direct command (150, -20) -> clamped to (%.0f, %.0f)\n", a.cur.sh, a.cur.el);
    if (a.cur.sh != 118.0f || a.cur.el != 0.0f) fails++;
  }
  printf("\n%s\n", fails ? "FAILURES" : "ALL OK");
  return fails ? 1 : 0;
}
