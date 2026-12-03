// config.h - everything on the robot that gets measured or tuned. Values marked TODO are filled in after soldering.
// Sources: FIRMWARE_NOTES.md and ROBOT_LAYOUT.md in the project.
#pragma once
#include <stdint.h>

// ------------------------------------------------------------------ pins
#define PIN_HIT 32            // hit switch: COM + NO between GPIO 32 and GND (INPUT_PULLUP, LOW = pressed)

// ------------------------------------------------------------------ servos (MG90S)
// Pulse = 1500 + trimUs + dir * (angle - centerDeg) * US_PER_DEG, kept inside PULSE_MIN..MAX so a servo never sits on its stop.
#define PULSE_MIN_US 520
#define PULSE_MAX_US 2480
#define US_PER_DEG   11.5f    // bench test: 500-2500 us = about 170-175 deg (MEASUREMENTS S18)

// true  = servos stay limp at power-up until you type "on" in the Serial Monitor (safe for first tests).
// false = servos go straight to guard at power-up (set this once calibration is done, for the demo).
#define START_LIMP false

// true  = stand-alone show reel: from power-on the robot repeats guard, block, L high punch, R low punch, guard, pause
//         (controller packets are ignored; the hit plate still flinches; console "demo off" stops it).
// false = normal game, driven by the controllers. Set false for the real demo.
#define DEMO_LOOP true

struct JointCfg {
  const char* name;
  uint8_t pin;
  float   centerDeg;   // joint angle when the servo gets 1500 us (where the horn was fitted)
  int8_t  dir;         // +1 or -1: which way a bigger pulse moves the joint
  int16_t trimUs;      // fine correction, found with the "deg" / "trim" console commands
  float   minDeg;      // hard limits: the range checked against the chassis and the other arm
  float   maxDeg;
};

enum { J_LS = 0, J_LE, J_RS, J_RE, NUM_JOINTS };

// Angles: shoulder 0 = arm hanging, 90 = pointing forward. Elbow 0 = straight, + = forearm swings forward/up.
// centerDeg: horns were meant to be fitted with the servo at 1500 us and the upper arm ~45 deg forward,
// forearm bent ~65 deg (FIRMWARE_NOTES). Any error is taken up by trimUs.
static JointCfg JOINTS[NUM_JOINTS] = {
  // name          pin  centre  dir  trim  min   max
  { "L_SHOULDER",  13,  45.0f,  -1,    0,  -30.0f, 118.0f },   // Dec 3: horns refitted at 1500 us; dir + trim checked at 90 deg
  { "L_ELBOW",     14,  65.0f,  -1,    0,    0.0f, 128.0f },   // Dec 3: dir + trim checked at 0 deg (arm straight)
  { "R_SHOULDER",  25,  45.0f,  +1, -120,  -30.0f, 118.0f },   // Dec 3: dir + trim checked at 90 deg
  { "R_ELBOW",     26,  65.0f,  +1,    0,    0.0f, 128.0f },   // Dec 3: dir + trim checked at 0 deg
};

// ------------------------------------------------------------------ poses (shoulder deg, elbow deg)
struct Pose { float sh, el; };

static const Pose POSE_GUARD = { -30.0f, 128.0f };   // rest = low guard, forearms level at waist height
static const Pose POSE_BLOCK = { 118.0f,  62.0f };   // high block: upper arm tilted up, forearm straight up
// Punch paths start from wherever the arm is; the last point is full extension.
static const Pose PATH_PUNCH_HIGH[] = { { 40.0f, 110.0f }, { 90.0f, 80.0f }, { 112.0f, 0.0f } };   // lands z 122-135
static const Pose PATH_PUNCH_LOW[]  = { { 20.0f,  70.0f }, { 72.0f, 10.0f } };                    // lands z 60-77
// High punch out of block (Dec 3, user request): draw back into this chamber, then drive straight out to PATH_PUNCH_HIGH's
// last point. Shoulder 50 below the punch line + elbow 2 x 50 keeps the fist on that line (equal-length links), so the
// joint-space move is a straight thrust instead of a downward chop onto the opponent's cap. 15+ deg clear of the zone
// (was 67,90; drawn back further on request. Past about 60,104 it gets within 13 deg of the zone).
static const Pose POSE_CHAMBER_HIGH = { 62.0f, 100.0f };
// Flinch after a hit: snap to guard, small wobble, back to guard.
static const Pose PATH_FLINCH[]     = { { -30.0f, 128.0f }, { -15.0f, 110.0f }, { -30.0f, 128.0f } };

// ------------------------------------------------------------------ forbidden zone (forearm hits its own plate / cap lip)
// While the shoulder is between 50 and 105 deg, the elbow must stay <= 165 - 0.8 * shoulder.
// Checked against chassis v1 (v2.2 plate is lower, so this is if anything conservative). Every command is clamped to it.
#define FZ_SH_MIN 50.0f
#define FZ_SH_MAX 105.0f
#define FZ_A      165.0f
#define FZ_B      0.8f

// ------------------------------------------------------------------ timing
// Moves are interpolated in joint space at these speeds (the joint with the biggest change sets the time),
// so the shoulder and elbow arrive together and the arm can't cut through the forbidden zone.
#define PUNCH_SPEED_DPS   600.0f   // MG90S max is about 600 deg/s unloaded; high punch extends in about 0.33 s
#define RETRACT_SPEED_DPS 400.0f
#define MOVE_SPEED_DPS    250.0f   // guard <-> block
#define FLINCH_SPEED_DPS  500.0f
#define PUNCH_HOLD_MS     120      // pause at full extension before pulling back (auto-retract, hit or miss). Dec 3: 60 -> 120 at the user's request
#define FLINCH_LOCKOUT_MS 500      // controller commands ignored this long after a hit
#define HIT_DEBOUNCE_MS   20
#define HIT_MIN_GAP_MS    300      // two hits closer than this count as one
#define LINK_TIMEOUT_MS   500      // no packet from a controller this long -> that arm goes to guard
#define SERVO_UPDATE_MS   10
