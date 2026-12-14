/*
 * REAL STEEL — Servo Test (no controllers needed)
 * ------------------------------------------------------------
 * Upload this to the ROBOT's ESP32 instead of robot_receiver.ino to check the servos,
 * wiring and power on their own. No WiFi, no ESP-NOW, no hand controllers.
 *
 * Routine (repeats forever):
 *   LEFT arm forward -> hold -> back to GUARD -> pause
 *   RIGHT arm forward -> hold -> back to GUARD -> pause
 *
 * The arms move smoothly (a few degrees at a time) instead of jumping, which keeps the
 * current spikes down. At power-on the servos go to GUARD one at a time.
 *
 * Pins match Wiring Diagram.md and robot_receiver/config.h (13 / 14 / 25 / 26). The ANGLES here
 * are old placeholders, NOT the Dec 3 calibration (that lives in robot_receiver/config.h, which
 * uses trims and the forbidden-zone clamp): run it with the arms clear, or use robot_receiver.ino.
 *
 * Serial Monitor (115200 baud) prints each step. Type p to pause / resume
 * (the arms hold where they are while paused).
 *
 * First run: try it with the arms (or at least the horns) removed, or make sure nothing
 * can hit anything, in case an angle is wrong.
 *
 * Works with ESP32 Arduino core 2.x and 3.x. No extra libraries needed.
 */

#include <Arduino.h>

// ============== SERVO SETTINGS (same as robot_receiver.ino) ==============
#define SERVO_HZ       50     // standard hobby servo refresh rate
#define SERVO_MIN_US   500    // pulse width at 0 degrees
#define SERVO_MAX_US   2500   // pulse width at 180 degrees
#define PWM_BITS       14
// =========================================================================

// ============== ROUTINE SETTINGS ==============
#define STEP_DEG       2      // degrees per step
#define STEP_MS        15     // time between steps (2 deg / 15 ms = about 130 deg/s)
#define HOLD_MS        800    // how long the arm stays forward / back
#define BETWEEN_MS     1000   // pause before switching to the other arm
#define START_DELAY_MS 2000   // wait after reaching GUARD before the routine starts
// ==============================================

// ============== POSES (degrees, 0-180) — same as robot_receiver.ino ==============
struct ArmPose {
  uint8_t shoulder;   // arm up/down
  uint8_t elbow;      // bent/straight
};
static const ArmPose GUARD_POSE   = { 90,  45 };   // back (resting fighting stance)
static const ArmPose FORWARD_POSE = { 90, 170 };   // forward (STRAIGHT PUNCH)
// ================================================================================

// ============== SERVO PINS — same as robot_receiver/config.h / Wiring Diagram.md ==============
struct ServoOut {
  uint8_t pin;
  bool    reversed;   // true = 180 becomes 0 (for a servo mounted the other way round)
  uint8_t channel;    // LEDC channel (only used on core 2.x)
  int     angle;      // last angle written, -1 = never written
};
struct Arm {
  const char *name;
  ServoOut    shoulder, elbow;
};
Arm arms[2] = {
  //                      shoulder              elbow
  /* LEFT  */ { "LEFT",  { 13, false, 0, -1 }, { 14, false, 1, -1 } },
  /* RIGHT */ { "RIGHT", { 25, true,  2, -1 }, { 26, true,  3, -1 } },
};
// =========================================================================================

bool paused = false;

// ============================================================
//                          Servos
// ============================================================
static void servoAttach(ServoOut &s) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(s.pin, SERVO_HZ, PWM_BITS);      // core 3.x picks the channel itself
#else
  ledcSetup(s.channel, SERVO_HZ, PWM_BITS);
  ledcAttachPin(s.pin, s.channel);
#endif
}

static void servoWrite(ServoOut &s, int angle) {
  angle = constrain(angle, 0, 180);
  s.angle = angle;
  if (s.reversed) angle = 180 - angle;
  uint32_t us = map(angle, 0, 180, SERVO_MIN_US, SERVO_MAX_US);
  uint32_t duty = us * ((1UL << PWM_BITS) - 1) / (1000000UL / SERVO_HZ);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(s.pin, duty);
#else
  ledcWrite(s.channel, duty);
#endif
}

// ============================================================
//                      Serial / waiting
// ============================================================
static void checkSerial() {
  while (Serial.available()) {
    char c = tolower(Serial.read());
    if (c == 'p') {
      paused = !paused;
      Serial.println(paused ? "[paused — type p to resume]" : "[resumed]");
    }
  }
}

// Waits ms milliseconds, and stays here while paused
static void waitMs(uint32_t ms) {
  uint32_t t0 = millis();
  while (millis() - t0 < ms || paused) {
    checkSerial();
    delay(5);
  }
}

// ============================================================
//                          Moving
// ============================================================
// Moves one servo STEP_DEG closer to target. Sets done = false if it still had to move.
static void stepToward(ServoOut &s, int target, bool &done) {
  if (s.angle == target) return;
  done = false;
  int a = s.angle < target ? min(s.angle + STEP_DEG, target)
                           : max(s.angle - STEP_DEG, target);
  servoWrite(s, a);
}

// Moves both servos of one arm smoothly to the pose, at the same time
static void moveArm(Arm &arm, const ArmPose &p) {
  while (true) {
    bool done = true;
    stepToward(arm.shoulder, p.shoulder, done);
    stepToward(arm.elbow,    p.elbow,    done);
    if (done) return;
    waitMs(STEP_MS);
  }
}

static void punch(Arm &arm) {
  Serial.printf("%s arm: forward\n", arm.name);
  moveArm(arm, FORWARD_POSE);
  waitMs(HOLD_MS);
  Serial.printf("%s arm: back\n", arm.name);
  moveArm(arm, GUARD_POSE);
  waitMs(HOLD_MS);
}

// ============================================================
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("\n[Real Steel] SERVO TEST (no controllers)");
  Serial.println("Moving to GUARD, one servo at a time...");

  // We don't know where the servos are at power-on, so jump each one to GUARD,
  // one at a time, so they don't all pull current at once.
  for (int h = 0; h < 2; h++) {
    servoAttach(arms[h].shoulder);
    servoWrite(arms[h].shoulder, GUARD_POSE.shoulder);
    delay(400);
    servoAttach(arms[h].elbow);
    servoWrite(arms[h].elbow, GUARD_POSE.elbow);
    delay(400);
  }

  Serial.println("At GUARD. Starting the routine. Type p to pause / resume.");
  waitMs(START_DELAY_MS);
}

void loop() {
  punch(arms[0]);          // LEFT
  waitMs(BETWEEN_MS);
  punch(arms[1]);          // RIGHT
  waitMs(BETWEEN_MS);
}
