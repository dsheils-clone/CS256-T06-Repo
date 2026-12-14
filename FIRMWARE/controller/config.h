// config.h - controller settings. Flash the SAME sketch to both controllers; only THIS_HAND differs.
// Values marked TODO are filled in after soldering (README.md walks through it).
#pragma once
#include <stdint.h>
#include "protocol.h"

// ------------------------------------------------------------------ identity
#define THIS_HAND HAND_LEFT   // TODO: HAND_LEFT for the left-hand controller, HAND_RIGHT for the right

// The robot prints its MAC on the Serial Monitor at boot (and on the "mac" command). Paste it here.
static const uint8_t ROBOT_MAC[6] = { 0x48, 0xAF, 0xF3, 0x69, 0xAC, 0xC8 };   // robot board, read Dec 3

// ------------------------------------------------------------------ hardware
#define IMU_SDA   21          // gyro SDA -> GPIO 21, SCL -> GPIO 22, VCC -> 3V3, GND -> GND
#define IMU_SCL   22
#define IMU_ADDR  0x68        // AD0 unconnected/low; 0x69 if AD0 is tied high
#define LED_PIN   2           // NodeMCU-32S blue LED: blinks on each punch, stays on while blocking

// ------------------------------------------------------------------ orientation
// FORWARD = the direction your fist punches (away from you). Which gyro axis points that way depends on how the
// board was soldered. Find it with AXIS_FINDER = 1: point your fist straight at the ceiling, and the axis that
// reads about +1.00 g is FORWARD (sign +1); if one reads about -1.00 g, that axis with sign -1.
#define AXIS_FINDER 0         // 1 = only print the gravity reading, for setting the two lines below
#define FWD_AXIS    0         // TODO 0 = X, 1 = Y, 2 = Z
#define FWD_SIGN    (-1)      // TODO +1 or -1

// ------------------------------------------------------------------ gestures (tune with DEBUG_PRINT = 1)
#define PUNCH_G             2.5f   // forward acceleration (in g, gravity removed) that counts as a punch
#define PUNCH_MIN_SAMPLES   2      // ...for at least this many samples in a row (5 ms each)
#define PUNCH_COOLDOWN_MS   450    // no second punch from this hand within this time
#define HIGH_PUNCH_MIN_DEG  15.0f  // fist tilted up at least this much when the punch starts = HIGH, else LOW
#define BLOCK_ENTER_DEG     65.0f  // fist pointed up at least this steeply...
#define BLOCK_HOLD_MS       150    // ...and held still this long = BLOCK
#define BLOCK_EXIT_DEG      50.0f  // drop below this to leave the block
#define STILL_DPS           80.0f  // "still" = turning slower than this (deg/s)...
#define STILL_G             0.30f  // ...and total acceleration within this of 1 g
#define GRAVITY_TRACK       0.05f  // how fast the tilt estimate follows (per 5 ms sample); lower = smoother, slower
#define GRAVITY_TOL         0.25f  // the tilt estimate only updates when total acceleration is within this of 1 g

// ------------------------------------------------------------------ timing / debug
#define SAMPLE_PERIOD_US 5000      // 200 samples per second
#define SEND_PERIOD_MS   20        // packet to the robot 50x per second (plus one immediately on each punch)
#define DEBUG_PRINT      1         // 1 = print tilt / forward acceleration / state to the Serial Monitor 10x per second
