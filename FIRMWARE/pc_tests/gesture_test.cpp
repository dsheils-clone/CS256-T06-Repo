// Host test of controller/gesture.h on synthetic motion: noise, tilts, punches, blocks.
// Frame used here: FORWARD = sensor -X (matches the default FWD_AXIS 0 / FWD_SIGN -1), handle along sensor +Z.
#include <cstdio>
#include <cmath>
#include <random>
#include <vector>
#include <functional>
#include "../controller/gesture.h"

static std::mt19937 rng(1);
static std::normal_distribution<float> N01(0.f, 1.f);

struct Sample { float a[3], w[3]; };

// orientation: fist pitched up by pitch (deg). lin = linear accel along FORWARD (g). rate = pitch rate (deg/s).
static Sample make(float pitch, float lin, float rate, float noiseG, float noiseW) {
  const float p = pitch * 3.14159265f / 180.f;
  const float f[3] = { -1, 0, 0 }, u[3] = { 0, 0, 1 };
  // world-up in sensor frame = cos(p) u + sin(p) f ; world-forward-along-fist = f
  Sample s;
  for (int k = 0; k < 3; k++) s.a[k] = cosf(p) * u[k] + sinf(p) * f[k] + lin * f[k] + noiseG * N01(rng);
  s.w[0] = noiseW * N01(rng); s.w[1] = rate + noiseW * N01(rng); s.w[2] = noiseW * N01(rng);
  return s;
}

struct Run { int punches = 0; std::vector<int> types; std::vector<float> pitches; int blockMs = 0; Hold endHold = HOLD_GUARD; float peak = 0; };

// profile(tMs) -> {pitch, lin, rate}
static Run sim(std::function<void(float, float&, float&, float&)> profile, int ms, float noiseG = 0.04f, float noiseW = 3.f) {
  GestureDetector g;
  Run r;
  for (int i = 0; i < ms / 5; i++) {
    const float t = i * 5.f;
    float pitch, lin, rate;
    profile(t, pitch, lin, rate);
    const Sample s = make(pitch, lin, rate, noiseG, noiseW);
    if (g.update(s.a, s.w, (uint32_t)t)) { r.punches++; r.types.push_back(g.punchType); r.pitches.push_back(g.pitchDeg); }
    if (g.hold == HOLD_BLOCK) r.blockMs += 5;
    if (g.peakFwdG > r.peak) r.peak = g.peakFwdG;
  }
  r.endHold = g.hold;
  return r;
}

// a punch: forward accel half-sine (peak gPeak, 70 ms) then braking half-sine (-gPeak, 70 ms), starting at t0
static float punchLin(float t, float t0, float gPeak) {
  const float d = t - t0;
  if (d < 0 || d >= 140) return 0;
  return d < 70 ? gPeak * sinf(3.14159265f * d / 70.f) : -gPeak * sinf(3.14159265f * (d - 70) / 70.f);
}

static int fails = 0;
static void check(bool ok, const char* what) { printf("  [%s] %s\n", ok ? "ok" : "FAIL", what); if (!ok) fails++; }

int main() {
  printf("Gesture detector, defaults: PUNCH_G %.1f g, high >= %.0f deg, block >= %.0f deg held %d ms\n\n", PUNCH_G,
         HIGH_PUNCH_MIN_DEG, BLOCK_ENTER_DEG, BLOCK_HOLD_MS);

  Run r = sim([](float, float& p, float& l, float& w) { p = 0; l = 0; w = 0; }, 20000, 0.08f, 6.f);
  printf("20 s held level, heavy sensor noise: %d punches, block %d ms\n", r.punches, r.blockMs);
  check(r.punches == 0 && r.blockMs == 0, "no false punches or blocks at rest");

  r = sim([](float t, float& p, float& l, float& w) { p = 0; w = 0; l = 1.2f * sinf(t / 150.f); }, 5000);
  printf("Waving gently (+/-1.2 g): %d punches\n", r.punches);
  check(r.punches == 0, "no punch from gentle movement");

  for (float pitch : { -20.f, 0.f, 10.f, 20.f, 40.f, 55.f }) {
    r = sim([pitch](float t, float& p, float& l, float& w) { p = pitch; w = 0; l = punchLin(t, 500, 4.0f); }, 1500);
    char b[120];
    snprintf(b, sizeof b, "4 g punch at %+3.0f deg -> %d punch, %s (pitch seen %.0f)", pitch, r.punches,
             r.punches ? (r.types[0] == PUNCH_HIGH ? "HIGH" : "LOW") : "-", r.punches ? r.pitches[0] : 0.f);
    const bool wantHigh = pitch >= HIGH_PUNCH_MIN_DEG;
    check(r.punches == 1 && (r.types[0] == PUNCH_HIGH) == wantHigh, b);
  }

  r = sim([](float t, float& p, float& l, float& w) { p = 0; w = 0; l = punchLin(t, 500, 2.0f); }, 1500);
  printf("Weak 2 g push: %d punches (peak %.1f g)\n", r.punches, r.peak);
  check(r.punches == 0, "a 2 g push is below the 2.5 g threshold");

  r = sim([](float t, float& p, float& l, float& w) { p = 0; w = 0; l = punchLin(t, 300, 4.f) + punchLin(t, 600, 4.f); }, 1500);
  check(r.punches == 1, "two punches 300 ms apart -> only the first counts (450 ms cooldown)");
  r = sim([](float t, float& p, float& l, float& w) { p = 0; w = 0; l = punchLin(t, 300, 4.f) + punchLin(t, 800, 4.f); }, 1500);
  check(r.punches == 2, "two punches 500 ms apart -> both count");

  // block: raise to 80 deg over 300 ms, hold 1 s, lower over 300 ms
  auto blockProfile = [](float t, float& p, float& l, float& w) {
    l = 0;
    if (t < 200) { p = 0; w = 0; }
    else if (t < 500) { p = 80.f * (t - 200) / 300.f; w = 80.f / 0.3f; }
    else if (t < 1500) { p = 80; w = 0; }
    else if (t < 1800) { p = 80.f - 80.f * (t - 1500) / 300.f; w = -80.f / 0.3f; }
    else { p = 0; w = 0; }
  };
  r = sim(blockProfile, 2500);
  printf("Raise to 80 deg, hold 1 s, lower: block for %d ms, ends in %s\n", r.blockMs, r.endHold == HOLD_BLOCK ? "BLOCK" : "guard");
  check(r.blockMs > 600 && r.blockMs < 1300 && r.endHold == HOLD_GUARD && r.punches == 0, "block while held up and still, released when lowered");

  r = sim([](float t, float& p, float& l, float& w) { l = 0; p = 75; w = 200.f * sinf(t / 30.f); }, 1500);
  check(r.blockMs == 0, "held up but shaking (200 deg/s) -> no block");

  r = sim([](float t, float& p, float& l, float& w) { w = 0; p = 30; l = punchLin(t, 600, 6.f); }, 1500, 0.04f, 3.f);
  check(r.punches == 1 && r.types[0] == PUNCH_HIGH && fabsf(r.pitches[0] - 30) < 5, "hard 6 g high punch: pitch read from before the punch");

  printf("\n%s\n", fails ? "FAILURES" : "ALL OK");
  return fails ? 1 : 0;
}
