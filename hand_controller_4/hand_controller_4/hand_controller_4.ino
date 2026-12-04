/*
 * REAL STEEL — Hand Controller  (same sketch for either hand, one or two boards)
 * ------------------------------------------------------------
 * Hardware per hand: 1 ESP32 + 1 MPU-6050 gyro/accelerometer module. That's it.
 * You grip the ESP32 in your fist. No third "receiver" board needed:
 * plug EITHER hand into the laptop and its Serial Monitor shows BOTH hands
 * (the other hand runs on battery and sends its data over ESP-NOW).
 *
 * By default it prints ONE line each time a hand changes to a different state
 * (STRAIGHT PUNCH, HIGH PUNCH, LOW BLOCK, HIGH BLOCK), using the MOVE rules below.
 * Doing the same state again prints nothing until that hand changes to another one.
 *
 * Type t to also see the live table and motion events:
 *   - live pitch / roll / yaw and estimated hand SPEED of both fists
 *   - POSE: which of the 4 states the angles match right now (even if you're not moving).
 *     Comes only from pitch (angle) + roll (grip). Tune it in STATE RANGES below.
 *   - MOVE: what actually COUNTS. A punch needs hand speed; changing block needs a
 *     little speed or rotation. Tune it in MOVE SPEED SETTINGS below.
 *   - a MOTION EVENT for every hard acceleration spike, with the raw angles before,
 *     at the peak, and after (for measuring only; it doesn't decide moves).
 *
 * ONE OR TWO HANDS — no code change needed:
 *   - One board: it shows just its own fist ("other hand: not connected").
 *   - Two boards: each one finds the other automatically over ESP-NOW and shows both.
 * Which hand a board is: type s in the Serial Monitor to switch LEFT/RIGHT (saved on the board).
 * New boards start as DEFAULT_HAND_ID below. Two boards must be set to DIFFERENT hands.
 *
 * ROBOT: a separate ESP32 running robot_receiver.ino (no sensor needed) gets every
 * counted move over ESP-NOW. Nothing to pair. If you change MovePacket, WIFI_CHANNEL,
 * PLAYER_ID or the order of the states here, change them in robot_receiver.ino too.
 *
 * Wiring (MPU-6050 -> ESP32):
 *   VCC -> 3V3     GND -> GND     SDA -> GPIO 21     SCL -> GPIO 22
 * Tape/glue the MPU-6050 to the ESP32 so they can't shift relative to each other.
 *
 * GRIP CALIBRATION (because every grip holds the board at a different angle):
 *   Runs automatically the first time, then is saved in flash.
 *   To redo it: hold the BOOT button on the ESP32 for 1 second.
 *     Pose 1 (LED blinks slowly): arm straight out in front, fist level,
 *            thumb on top (like a handshake). Hold still.
 *     Pose 2 (LED blinks fast):   arm straight up, knuckles pointing at the ceiling.
 *            Hold still.
 *     LED goes off = saved.
 *   (Instructions also print on the Serial Monitor if it's plugged in.)
 *
 * Angle meanings after calibration (same for any grip):
 *   pitch = fist aimed up (+) / down (-)                          -90..+90
 *   roll  = forearm rotation. 0 = thumb on top (handshake),
 *           about ±90 = palm up / palm down (supinated / pronated)  -180..+180
 *   yaw   = fist turned left (+) / right (-). Gyro-only, drifts slowly; type z to zero.
 *
 * Serial commands (Serial Monitor, 115200 baud):
 *   m = state changes only (default)
 *   t = state changes + motion events + live table of both hands
 *   e = state changes + motion events, no table
 *   z = zero yaw          c = recalibrate grip on THIS hand          h = help
 *   s = switch this board LEFT/RIGHT (saved)          r = raw sensor test
 *   a = accelerometer correction for a bad sensor (saved on this board only):
 *       a = show it, a clear = remove it, a ox oy oz gx gy gz = set it (offset in g, gain)
 *       Each axis becomes (reading - offset) / gain. Redo the grip calibration (c) after.
 *   1 2 3 4 = record YOUR pose for this hand (saved), after a short countdown:
 *             1 = straight punch   2 = high punch   3 = low block   4 = high block
 *   p = show recorded poses       x = erase this hand's recorded poses
 *   Recorded poses are only used if USE_RECORDED_POSES (below) is 1. Then, once all 4
 *   are recorded, they replace STATE RANGES for that hand. Calibrate the grip (c)
 *   BEFORE recording, and record again if you recalibrate.
 *
 * Works with ESP32 Arduino core 2.x and 3.x. No extra libraries needed.
 */

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <Preferences.h>
#include <math.h>

// ============== CONTROLLER SETTINGS ==============
#define DEFAULT_HAND_ID 1  // 0 = LEFT fist, 1 = RIGHT fist. Only used until you press 's'
                           // in the Serial Monitor, which switches hands and saves it on the board.
#define PLAYER_ID   1      // leave at 1 for the 2-hand test
// =================================================
uint8_t HAND_ID = DEFAULT_HAND_ID;   // loaded from flash at startup

// ---- Tunables ----
#define I2C_SDA            21
#define I2C_SCL            22
#define MPU_ADDR           0x68     // 0x69 if the AD0 pin is pulled high
#define BOOT_BUTTON_PIN    0        // the "BOOT" button on ESP32 dev boards
#define LED_PIN            2        // onboard LED on most ESP32 dev boards
#define WIFI_CHANNEL       1        // must match on both hands
#define SAMPLE_HZ          200      // sensor read / filter rate
#define SEND_HZ            50       // packets per second to the other hand
#define TABLE_PERIOD_MS    250      // live table refresh
#define STALE_MS           500      // other hand "offline" after this long silent
#define FILTER_ALPHA       0.98f    // complementary filter: weight given to gyro
#define EVENT_START_G      1.5f     // |accel| - 1g above this starts a motion event
#define EVENT_END_G        0.4f     // ...and must drop below this to end it
#define EVENT_QUIET_MS     120      // how long it must stay quiet to end the event
#define EVENT_MIN_MS       40       // ignore blips shorter than this

// ================= STATE RANGES (degrees) =================
// The measured pitch + roll of each state. Your fist counts as whichever state it is
// CLOSEST to, measured as the real angle between the two fist directions. So each state's
// "range" is every angle that's closer to it than to any other state: no gaps, no overlaps.
// To tune a state, put in its new measured numbers.
//
// This works at any angle, including near pitch ±90 (fist straight up or down), where roll
// jumps around a lot when you tilt a little. Two states closer than about 20 degrees can
// still get mixed up: the two punches (on each hand) are only about 15 degrees apart, so if they do,
// hold the fist differently for one of them and measure it again.
// (POSE_HYSTERESIS below stops the state flickering when you're right between two.)
struct StateRange {
  const char *name;
  float pitch;   // angle: fist up (+) / down (-)
  float roll;    // grip: 0 = thumb on top, ±90 = palm up / down
};

#define NUM_STATES 4
static const StateRange STATE_RANGES[2][NUM_STATES] = {
  { // LEFT hand (0)     pitch   roll     (2026-12-03: punches from where THROWN punches land)
    { "STRAIGHT PUNCH",   88,    -50 },   // lands at pitch 77-89; roll is meaningless that close to 90
    { "HIGH PUNCH",       52,    -52 },   // lands at pitch 47-56, roll -35 to -69
    { "LOW BLOCK",        -1,     -2 },
    { "HIGH BLOCK",       -3,    -86 },
  },
  { // RIGHT hand (1)    pitch   roll     (2026-12-03, held still, on the right board's own calibration)
    { "STRAIGHT PUNCH",   28,   -139 },
    { "HIGH PUNCH",       45,   -175 },
    { "LOW BLOCK",        27,     15 },
    { "HIGH BLOCK",       18,    130 },
  },
};
#define POSE_HYSTERESIS 4.0f   // degrees. Stay in the current state until another is this much closer
// ==========================================================

// ================= POSE RECORDING SETTINGS =================
#define USE_RECORDED_POSES 0      // 0 = always use STATE RANGES, 1 = use recorded poses once all 4 are saved
#define RECORD_WAIT_MS     4000   // time to get into the pose after typing 1-4
#define RECORD_MS          1500   // how long to hold it still
#define RECORD_MAX_MOVE    15.0f  // degrees. Moving more than this means try again
#define POSE_TOO_CLOSE     20.0f  // degrees. Warn if two recorded poses are closer than this
// ===========================================================

// ================= MOVE SPEED SETTINGS =================
// Speed is estimated from the accelerometer, so treat it as approximate.
// Watch the SPEED column / the speed printed with each move, then adjust these.
#define PUNCH_MIN_SPEED    0.7f   // m/s. Raise if slow moves count as punches, lower if punches are missed
#define BLOCK_MIN_SPEED    0.3f   // m/s. A block change needs this much speed...
#define BLOCK_MIN_TURN     60.0f  // deg/s ...OR this much rotation
#define BLOCK_MOTION_MS    400    // the block's speed/rotation must be this recent
#define BLOCK_SETTLE_TURN  40.0f  // deg/s. A block counts once the fist turns slower than this
#define POSE_STEADY_MS     60     // pose must last this long (skips poses you pass through)
#define PUNCH_SETTLE_TURN  200.0f // deg/s. A punch is named once the fist turns slower than this
#define PUNCH_SETTLE_MS    250    // ...and it has this long to settle after slowing down
#define PUNCH_SHOW_MS      1000   // how long a punch stays in the MOVE column
// Speed estimate (you shouldn't need to change these)
#define ACCEL_DEADBAND_G   0.10f  // ignore smaller accelerations (sensor error)
#define STILL_ACCEL_G      0.15f  // below this AND below STILL_TURN...
#define STILL_TURN         30.0f  // deg/s
#define STILL_MS           120    // ...for this long = hand is still, so speed resets to 0
#define SPEED_FADE_S       1.5f   // speed slowly fades to 0, which limits drift
// =======================================================

// ---- Packet (also matches receiver.ino if you ever use a separate receiver) ----
#define PKT_MAGIC 0xA5
enum PacketType : uint8_t { PKT_STREAM = 0, PKT_EVENT = 1 };

struct __attribute__((packed)) HandPacket {
  uint8_t  magic;
  uint8_t  type;          // PKT_STREAM or PKT_EVENT
  uint8_t  player;
  uint8_t  hand;          // 0 left, 1 right
  uint32_t seq;
  uint32_t ms;
  float pitch, roll, yaw;                  // live orientation (deg)
  float ax, ay, az;                        // accel in FIST frame (g): x=forward, y=left, z=thumb
  float gx, gy, gz;                        // gyro in FIST frame (deg/s)
  float linAccel;                          // |accel| - 1g (how hard the fist is moving)
  float startPitch, startRoll, startYaw;   // event: orientation just before motion
  float peakPitch,  peakRoll,  peakYaw;    // event: orientation at accel peak
  float endPitch,   endRoll,   endYaw;     // event: orientation when motion ended
  float peakAccel;                         // event: peak linAccel (g)
  float peakAx, peakAy, peakAz;            // event: accel at peak, fist frame (g)
  uint16_t durationMs;
};

// Speed + counted moves. This is what the robot listens for, so it must stay identical
// to the copy in robot_receiver.ino. Kept separate (and a different size) so HandPacket doesn't
// change: receiver.ino and older boards just ignore this one.
#define MOVE_PKT_MAGIC 0xA6
struct __attribute__((packed)) MovePacket {
  uint8_t  magic;
  uint8_t  player;
  uint8_t  hand;
  int8_t   move;        // last counted move (index into STATE_RANGES), -1 = none yet
  uint32_t moveCount;   // goes up by 1 for every counted move
  uint32_t moveAgeMs;   // how long ago it counted
  float    moveSpeed;   // its peak speed, m/s
  float    moveTurn;    // its peak rotation, deg/s
  float    speed;       // live speed, m/s
};

static const uint8_t BROADCAST_ADDR[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
static const float ACC_LSB_PER_G   = 4096.0f;   // ±8 g
static const float GYR_LSB_PER_DPS = 32.8f;     // ±1000 dps

// ---- Grip calibration: fist axes expressed in sensor coordinates ----
float AX_F[3] = {1, 0, 0};   // forward (out of the knuckles)
float AX_T[3] = {0, 0, 1};   // thumb side (top of fist)
float AX_L[3] = {0, 1, 0};   // left = thumb x forward
Preferences prefs;

float gyroBias[3] = {0, 0, 0};

// Accelerometer correction for THIS board's sensor (saved in flash, set with the 'a' command).
// Some MPU-6050s read the wrong amount of gravity on an axis. Each axis is corrected as
// (reading - offset) / gain. Default = no correction.
float accOff[3]  = {0, 0, 0};   // g
float accGain[3] = {1, 1, 1};
float pitch = 0, roll = 0, yaw = 0, yawOffset = 0;
float ax, ay, az, gx, gy, gz, linAccel;       // fist frame
uint32_t seqNo = 0;

// Motion tracking (this hand). Vectors are in the fist frame.
float grav[3] = {0, 0, 1};                    // gravity as the accelerometer sees it (g)
float vel[3]  = {0, 0, 0};                    // estimated velocity (m/s)
float speedNow = 0, turnNow = 0, moveAccel = 0;   // m/s, deg/s, g with gravity removed
bool     handStill = false;
int      lastMove = -1;                       // last counted move, -1 = none yet
uint32_t moveCount = 0, lastMoveMs = 0;
float    lastMoveSpeed = 0, lastMoveTurn = 0;

// Event tracking (this hand)
bool     inEvent = false;
uint32_t eventStartMs = 0, quietSinceMs = 0;
float    prePitch = 0, preRoll = 0, preYaw = 0;
HandPacket evt;

// Data from the OTHER hand (filled by ESP-NOW callback)
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
HandPacket otherLast;
MovePacket otherMove;
bool otherMoveSeen = false;
volatile uint32_t otherRxMs = 0;
volatile bool otherSeen = false;
uint32_t otherLastEventSeq = 0xFFFFFFFF;
#define EVQ 8
HandPacket evQueue[EVQ];
volatile uint8_t evHead = 0, evTail = 0;

enum Mode { MODE_STATES, MODE_TABLE, MODE_EVENTS };
Mode mode = MODE_STATES;

// ============================================================
//                       MPU-6050
// ============================================================
static bool mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

static bool mpuReadReg(uint8_t reg, uint8_t &val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)1) != 1) return false;
  val = Wire.read();
  return true;
}

// Reset, wake and configure the sensor, then read the settings back to prove they stuck.
// (The MPU-6050 powers up ASLEEP, and a sleeping sensor reads all zeros.)
static bool mpuConfigure() {
  mpuWrite(0x6B, 0x80);   // full reset
  delay(100);
  bool ok = mpuWrite(0x6B, 0x01);   // wake, PLL clock
  delay(50);
  ok &= mpuWrite(0x1A, 0x03);   // DLPF ~44 Hz
  ok &= mpuWrite(0x1B, 0x10);   // gyro ±1000 dps
  ok &= mpuWrite(0x1C, 0x10);   // accel ±8 g
  ok &= mpuWrite(0x19, 0x04);   // 200 Hz
  delay(20);
  uint8_t pwr = 0xFF, gyr = 0xFF, acc = 0xFF;
  ok &= mpuReadReg(0x6B, pwr);
  ok &= mpuReadReg(0x1B, gyr);
  ok &= mpuReadReg(0x1C, acc);
  return ok && pwr == 0x01 && gyr == 0x10 && acc == 0x10;
}

uint32_t readFails = 0, readOks = 0;   // diagnostics
uint32_t zeroReads = 0;                // reads that "worked" but had all-zero accel

// Returns accel (g) and gyro (deg/s, bias removed) in SENSOR coordinates
static bool mpuRead(float a[3], float g[3]) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) { readFails++; return false; }
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)14) != 14) { readFails++; return false; }
  int16_t r[7];
  for (int i = 0; i < 7; i++) {
    uint8_t hi = Wire.read();
    uint8_t lo = Wire.read();
    r[i] = (int16_t)((hi << 8) | lo);
  }

  // Repeated all-zero accel means the sensor is asleep/reset or the wiring is bad.
  static uint8_t zeroRun = 0;
  static uint32_t lastRecoverMs = 0;
  if (r[0] == 0 && r[1] == 0 && r[2] == 0) {
    readFails++; zeroReads++;
    if (zeroRun < 10) zeroRun++;
    if (zeroRun >= 10 && millis() - lastRecoverMs > 2000) {
      Serial.println(" !! Sensor is sending all zeros — restarting it...");
      Serial.println(mpuConfigure() ? "    restart accepted" : "    restart FAILED — check VCC/GND/SDA/SCL");
      lastRecoverMs = millis();
      zeroRun = 0;
    }
    return false;
  }
  zeroRun = 0;
  readOks++;
  for (int i = 0; i < 3; i++) {
    a[i] = (r[i] / ACC_LSB_PER_G - accOff[i]) / accGain[i];
    g[i] = r[i + 4] / GYR_LSB_PER_DPS - gyroBias[i];   // r[3] is temperature
  }
  return true;
}

static bool mpuInit() {
  Wire.beginTransmission(MPU_ADDR);
  if (Wire.endTransmission() != 0) return false;
  bool configured = false;
  for (int tries = 0; tries < 5 && !configured; tries++) configured = mpuConfigure();
  Serial.println(configured ? "Sensor awake and settings verified."
                            : "WARNING: sensor answers but its settings did NOT stick — check wiring/power.");

  // WHO_AM_I: real MPU-6050 = 0x68. Clones/other chips report other values.
  uint8_t who = 0xFF;
  mpuReadReg(0x75, who);
  Serial.printf("Sensor WHO_AM_I = 0x%02X %s\n", who,
                who == 0x68 ? "(MPU-6050, good)" :
                who == 0x70 || who == 0x71 || who == 0x73 ? "(MPU-6500/9250 clone — should still work)" :
                "(unexpected — wrong chip or bad wiring)");
  return true;
}

// Print raw sensor readings (before any calibration math) — 'r' command
static void printRaw() {
  float a[3], g[3];
  Serial.println("RAW sensor (accel g / gyro dps). Tilt the board — numbers should change:");
  for (int i = 0; i < 10; i++) {
    if (mpuRead(a, g))
      Serial.printf("  a %+6.2f %+6.2f %+6.2f   |a| %.2f   g %+7.1f %+7.1f %+7.1f\n",
                    a[0], a[1], a[2], sqrtf(a[0]*a[0] + a[1]*a[1] + a[2]*a[2]), g[0], g[1], g[2]);
    else
      Serial.println("  BAD READ (no reply or all zeros) — check SDA 21 / SCL 22 / power");
    delay(200);
  }
  Serial.printf("Total reads ok: %lu   failed: %lu (all-zero: %lu)\n",
                (unsigned long)readOks, (unsigned long)readFails, (unsigned long)zeroReads);
  uint8_t who = 0xFF, pwr = 0xFF;
  bool whoOk = mpuReadReg(0x75, who), pwrOk = mpuReadReg(0x6B, pwr);
  if (whoOk && pwrOk)
    Serial.printf("WHO_AM_I = 0x%02X   power register = 0x%02X %s\n", who, pwr,
                  (pwr & 0x40) ? "(ASLEEP)" : pwr == 0x01 ? "(awake)" : "(unexpected)");
  else
    Serial.println("Could not read the sensor's ID/power registers — check wiring.");
}

// Average N readings (sensor frame). Returns false if the hand moved too much.
static bool averageStill(float aOut[3], float gOut[3], int n) {
  float a[3], g[3], sa[3] = {0}, sg[3] = {0}, maxDev = 0;
  int got = 0;
  for (int i = 0; i < n; i++) {
    if (mpuRead(a, g)) {
      for (int k = 0; k < 3; k++) { sa[k] += a[k]; sg[k] += g[k]; }
      float m = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
      maxDev = max(maxDev, fabsf(m - 1.0f));
      got++;
    }
    delay(5);
  }
  if (got < n / 2) {
    Serial.println("  not enough valid sensor data (this is a sensor problem, not movement)");
    return false;
  }
  for (int k = 0; k < 3; k++) { aOut[k] = sa[k] / got; gOut[k] = sg[k] / got; }
  return maxDev < 0.25f;
}

static void calibrateGyroBias() {
  Serial.println("Calibrating gyro — hold STILL (or set it down)...");
  float a[3] = {0}, g[3] = {0};   // stays 0 (not random memory) if the sensor gives no data
  for (int k = 0; k < 3; k++) gyroBias[k] = 0;
  bool ok = false;
  for (int tries = 0; tries < 5 && !ok; tries++) {
    ok = averageStill(a, g, 300);
    if (!ok) Serial.println("  moved or bad sensor data — trying again...");
  }
  if (!ok) Serial.println("WARNING: gyro calibration failed. Fix the sensor or hold still, then press EN.");
  for (int k = 0; k < 3; k++) gyroBias[k] = g[k];
}

// ============================================================
//                    Grip calibration
// ============================================================
static float dot3(const float a[3], const float b[3]) { return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]; }
static void cross3(const float a[3], const float b[3], float o[3]) {
  o[0] = a[1]*b[2] - a[2]*b[1];
  o[1] = a[2]*b[0] - a[0]*b[2];
  o[2] = a[0]*b[1] - a[1]*b[0];
}
static bool norm3(float v[3]) {
  float n = sqrtf(dot3(v, v));
  if (n < 1e-3f) return false;
  for (int k = 0; k < 3; k++) v[k] /= n;
  return true;
}

static void blinkFor(uint32_t ms, uint32_t period) {
  uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    digitalWrite(LED_PIN, ((millis() - t0) / (period / 2)) % 2);
    delay(10);
  }
}

static bool capturePose(const char *instructions, uint32_t blinkPeriod, float out[3]) {
  for (int tries = 0; tries < 5; tries++) {
    Serial.println(instructions);
    Serial.println("  ...get into position (3 s)");
    blinkFor(3000, blinkPeriod);
    digitalWrite(LED_PIN, HIGH);
    Serial.println("  recording — hold STILL");
    float g[3];
    bool ok = averageStill(out, g, 200);
    digitalWrite(LED_PIN, LOW);
    if (ok) return true;
    Serial.println("  moved too much or bad sensor data — again.");
  }
  return false;
}

static void resetMoves();         // defined in the move detector below
static void cancelRecording();    // defined in pose recording below
static bool poseRecorded(int i);

static void runGripCalibration() {
  cancelRecording();
  Serial.println("\n=== GRIP CALIBRATION ===");
  float t[3], f[3];
  if (!capturePose("POSE 1: arm straight out in front, fist level, THUMB ON TOP.", 1000, t)) goto fail;
  if (!capturePose("POSE 2: arm straight UP, KNUCKLES pointing at the CEILING.", 250, f)) goto fail;

  // Gravity reads as "up". Pose 1: up = thumb axis. Pose 2: up = forward axis.
  if (!norm3(t)) goto fail;
  {
    float d = dot3(f, t);
    for (int k = 0; k < 3; k++) f[k] -= d * t[k];   // make forward exactly perpendicular to thumb
    // If what's left is small, the two poses were nearly the same — reject
    if (sqrtf(dot3(f, f)) < 0.5f) goto fail;
  }
  if (!norm3(f)) goto fail;

  memcpy(AX_T, t, sizeof(t));
  memcpy(AX_F, f, sizeof(f));
  cross3(AX_T, AX_F, AX_L);   // left = thumb x forward
  norm3(AX_L);

  prefs.begin("realsteel", false);
  prefs.putBytes("F", AX_F, sizeof(AX_F));
  prefs.putBytes("T", AX_T, sizeof(AX_T));
  prefs.putBool("cal", true);
  prefs.end();
  Serial.println("Grip calibration SAVED.\n");
  for (int i = 0; i < NUM_STATES && USE_RECORDED_POSES; i++)
    if (poseRecorded(i)) {
      Serial.println("!! Your recorded poses used the old calibration. Type 1, 2, 3, 4 to record them again.\n");
      break;
    }
  for (int i = 0; i < 3; i++) { digitalWrite(LED_PIN, HIGH); delay(80); digitalWrite(LED_PIN, LOW); delay(80); }
  return;

fail:
  Serial.println("Calibration FAILED (poses too similar or too shaky). Hold BOOT 1 s to retry.\n");
}

static bool loadGripCalibration() {
  prefs.begin("realsteel", true);
  bool have = prefs.getBool("cal", false);
  if (have) {
    float f[3] = {0}, t[3] = {0}, l[3];
    prefs.getBytes("F", f, sizeof(f));
    prefs.getBytes("T", t, sizeof(t));
    // Sanity check: both must be unit-length and perpendicular, otherwise every angle reads 0
    bool ok = fabsf(sqrtf(dot3(f, f)) - 1) < 0.1f && fabsf(sqrtf(dot3(t, t)) - 1) < 0.1f
              && fabsf(dot3(f, t)) < 0.1f;
    if (ok) {
      memcpy(AX_F, f, sizeof(f)); memcpy(AX_T, t, sizeof(t));
      cross3(AX_T, AX_F, l); norm3(l); memcpy(AX_L, l, sizeof(l));
    } else {
      Serial.println("Saved grip calibration is CORRUPT — ignoring it.");
      have = false;
    }
  }
  prefs.end();
  return have;
}

// ============================================================
//              Accelerometer correction (per board)
// ============================================================
// Saved as 6 floats: offset x y z (g), then gain x y z.
static bool accelCalValid(const float c[6]) {
  for (int i = 0; i < 3; i++)
    if (!(fabsf(c[i]) < 0.6f && c[i + 3] > 0.7f && c[i + 3] < 1.4f)) return false;
  return true;
}

static void printAccelCal() {
  bool none = true;
  for (int i = 0; i < 3; i++) if (accOff[i] != 0 || accGain[i] != 1) none = false;
  if (none) { Serial.println("Accel correction: none"); return; }
  Serial.printf("Accel correction: offset %+.3f %+.3f %+.3f g   gain %.3f %.3f %.3f\n",
                accOff[0], accOff[1], accOff[2], accGain[0], accGain[1], accGain[2]);
}

static void loadAccelCal() {
  float c[6];
  prefs.begin("realsteel", true);
  bool have = prefs.getBytesLength("acc") == sizeof(c) && prefs.getBytes("acc", c, sizeof(c)) == sizeof(c);
  prefs.end();
  if (!have) return;
  if (!accelCalValid(c)) { Serial.println("Saved accel correction is CORRUPT — ignoring it."); return; }
  for (int i = 0; i < 3; i++) { accOff[i] = c[i]; accGain[i] = c[i + 3]; }
}

// 'a' command. "a" = show, "a clear" = remove, "a ox oy oz gx gy gz" = set and save.
static void seedAngles();
static void setAccelCal(String args) {
  args.trim();
  if (args.length() == 0) { printAccelCal(); return; }
  float c[6] = {0, 0, 0, 1, 1, 1};
  if (args != "clear") {
    const char *p = args.c_str();
    for (int i = 0; i < 6; i++) {
      char *end;
      c[i] = strtof(p, &end);
      if (end == p) { Serial.println("Usage: a   |   a clear   |   a ox oy oz gx gy gz"); return; }
      p = end;
    }
    if (!accelCalValid(c)) { Serial.println("Those numbers are out of range — not saved."); return; }
  }
  for (int i = 0; i < 3; i++) { accOff[i] = c[i]; accGain[i] = c[i + 3]; }
  prefs.begin("realsteel", false);
  prefs.putBytes("acc", c, sizeof(c));
  prefs.end();
  Serial.print("SAVED. ");
  printAccelCal();
  Serial.println("Angles change with this, so redo the grip calibration (c) and re-check the STATE RANGES.");
  seedAngles();
}

// ============================================================
//                 Orientation filter (fist frame)
// ============================================================

static void seedAngles() {
  float a[3], g[3];
  if (!mpuRead(a, g)) return;
  float f = dot3(a, AX_F), l = dot3(a, AX_L), t = dot3(a, AX_T);
  pitch = atan2f(f, sqrtf(l * l + t * t)) * RAD_TO_DEG;
  roll  = atan2f(l, t) * RAD_TO_DEG;
  yaw = 0; yawOffset = 0;
  prePitch = pitch; preRoll = roll; preYaw = 0;
  grav[0] = f; grav[1] = l; grav[2] = t;
  resetMoves();
}

static float wrap180(float a) {
  while (a > 180) a -= 360;
  while (a < -180) a += 360;
  return a;
}

// Keep a vector pointing the same real-world way while the fist turns. w = rad/s
static void turnWithFist(float v[3], const float w[3], float dt) {
  float angle = sqrtf(dot3(w, w)) * dt;
  if (angle < 1e-6f) return;
  float axis[3] = {w[0] * dt / angle, w[1] * dt / angle, w[2] * dt / angle};
  float c[3];
  cross3(axis, v, c);
  float along = dot3(axis, v), cs = cosf(angle), sn = sinf(angle);
  for (int i = 0; i < 3; i++) v[i] = v[i] * cs - c[i] * sn + axis[i] * along * (1 - cs);
}

// Acceleration minus gravity, added up over time = speed
static void updateSpeed(const float acc[3], const float w[3], float dt) {
  static float stillFor = 0;
  float lin[3] = {acc[0] - grav[0], acc[1] - grav[1], acc[2] - grav[2]};
  moveAccel = sqrtf(dot3(lin, lin));

  turnWithFist(vel, w, dt);
  float fade = expf(-dt / SPEED_FADE_S);
  for (int i = 0; i < 3; i++) {
    if (moveAccel > ACCEL_DEADBAND_G) vel[i] += lin[i] * 9.81f * dt;
    vel[i] *= fade;
  }

  // Small errors add up, so start again from 0 whenever the hand is still
  if (moveAccel < STILL_ACCEL_G && turnNow < STILL_TURN) stillFor += dt;
  else stillFor = 0;
  handStill = stillFor * 1000 >= STILL_MS;
  if (handStill) vel[0] = vel[1] = vel[2] = 0;
  speedNow = sqrtf(dot3(vel, vel));
}

// ============================================================
//                       Move detector
// ============================================================
// ---- Recorded poses (this hand only) ----
// Each pose is saved as the direction of "up" in the fist frame. Comparing directions
// works at any angle. Comparing roll doesn't: near pitch 90, a tiny tilt changes it a lot.
struct SavedPoses {
  uint8_t recorded;               // bit 0 = state 0 is recorded, bit 1 = state 1, ...
  float   dir[NUM_STATES][3];
};
SavedPoses poses = {};
int      recordState = -1;        // the state being recorded, -1 = not recording
uint32_t recordStartMs = 0;
int      recordCount = 0;
float    recordSum[3], recordFirst[3], recordMoved = 0;

static bool poseRecorded(int i) { return poses.recorded & (1 << i); }
static bool allPosesRecorded()  { return poses.recorded == (1 << NUM_STATES) - 1; }
static bool usingRecordedPoses() { return USE_RECORDED_POSES && allPosesRecorded(); }

static void anglesToDir(float p, float r, float out[3]) {
  p *= DEG_TO_RAD; r *= DEG_TO_RAD;
  out[0] = sinf(p);
  out[1] = cosf(p) * sinf(r);
  out[2] = cosf(p) * cosf(r);
}

// Degrees between two unit directions
static float angleBetween(const float a[3], const float b[3]) {
  return acosf(constrain(dot3(a, b), -1.0f, 1.0f)) * RAD_TO_DEG;
}

// Degrees between the fist (pitch p, roll r) and state i. hand: 0 left, 1 right
// If USE_RECORDED_POSES is 1, uses the recorded poses when this board has all 4 for its
// own hand. It doesn't have the other board's recordings, so the live table's POSE for the
// other hand always uses STATE_RANGES (its MOVE is still right).
static float angleToState(uint8_t hand, float p, float r, int i) {
  float d[3], s[3];
  anglesToDir(p, r, d);
  if (hand == HAND_ID && usingRecordedPoses()) memcpy(s, poses.dir[i], sizeof(s));
  else anglesToDir(STATE_RANGES[hand][i].pitch, STATE_RANGES[hand][i].roll, s);
  return angleBetween(d, s);
}

// Turns any pitch (angle) + roll (grip) into the closest of the 4 states.
// Returns its row in STATE_RANGES.
static int stateIndex(uint8_t hand, float p, float r) {
  int best = 0;
  float bestAngle = 1e9f;
  for (int i = 0; i < NUM_STATES; i++) {
    float a = angleToState(hand, p, r, i);
    if (a < bestAngle) { bestAngle = a; best = i; }
  }
  return best;
}

static const char *stateName(uint8_t hand, float p, float r) {
  return STATE_RANGES[hand][stateIndex(hand, p, r)].name;
}

static bool isPunch(int state) { return state == 0 || state == 1; }   // first two rows

// A punch is a burst of speed: WAITING -> FAST (speeding up) -> LANDING (slowing down)
enum PunchPhase { WAITING, FAST, LANDING };
PunchPhase punchPhase = WAITING;
float    slowest = 0;                  // slowest speed since the last burst
float    peakSpeed = 0;
float    peakVel[3]  = {0, 0, 0};      // direction of this burst
float    punchVel[3] = {0, 0, 0};      // direction of the last punch (to spot pulling back)
bool     havePunchVel = false;
uint32_t landingMs = 0, poseSinceMs = 0, lastMotionMs = 0;
int      pose = -1;
bool     hadMotion = false;
bool     enteredPose = false;          // moved into this pose and haven't stopped or counted it yet
float    motionSpeed = 0, motionTurn = 0;   // peaks of the current movement

static void resetMoves() {
  vel[0] = vel[1] = vel[2] = 0;
  speedNow = turnNow = moveAccel = 0;
  punchPhase = WAITING;
  slowest = peakSpeed = 0;
  havePunchVel = hadMotion = enteredPose = false;
  motionSpeed = motionTurn = 0;
  pose = lastMove = -1;
  moveCount = 0;
}

static void countMove(int state, float speed) {
  lastMove = state;
  lastMoveMs = millis();
  lastMoveSpeed = speed;
  lastMoveTurn = motionTurn;
  motionSpeed = motionTurn = 0;
  moveCount++;
}

static void updateMoves(const float w[3], float dt) {
  uint32_t now = millis();
  int newPose = stateIndex(HAND_ID, pitch, roll);
  // Right between two states, a little wobble would flip back and forth between them, and a
  // punch only counts once the state holds still. So only switch if the new one is clearly closer.
  if (pose >= 0 && newPose != pose &&
      angleToState(HAND_ID, pitch, roll, pose) - angleToState(HAND_ID, pitch, roll, newPose) < POSE_HYSTERESIS)
    newPose = pose;
  if (newPose != pose) {
    enteredPose = pose >= 0;   // the pose you start in doesn't count as a move
    pose = newPose;
    poseSinceMs = now;
  }
  bool steady = now - poseSinceMs >= POSE_STEADY_MS;

  // Keep the saved directions pointing the same real-world way as the fist turns
  turnWithFist(peakVel, w, dt);
  turnWithFist(punchVel, w, dt);

  // Track the current movement and its peaks
  if (speedNow >= BLOCK_MIN_SPEED || turnNow >= BLOCK_MIN_TURN) {
    if (!hadMotion || now - lastMotionMs > BLOCK_MOTION_MS) motionSpeed = motionTurn = 0;
    lastMotionMs = now;
    hadMotion = true;
    motionSpeed = max(motionSpeed, speedNow);
    motionTurn  = max(motionTurn, turnNow);
  }

  // ---- Punches: need a burst of speed that ends in a punch pose ----
  if (punchPhase != FAST) slowest = min(slowest, speedNow);
  switch (punchPhase) {
    case WAITING:
      if (speedNow > slowest + PUNCH_MIN_SPEED) { punchPhase = FAST; peakSpeed = 0; }
      break;
    case FAST:
      if (speedNow < 0.6f * peakSpeed) {
        punchPhase = LANDING;
        landingMs = now;
        slowest = speedNow;
      }
      break;
    case LANDING:
      if (isPunch(pose) && steady && turnNow < PUNCH_SETTLE_TURN) {
        float lenBoth = sqrtf(dot3(peakVel, peakVel) * dot3(punchVel, punchVel));
        bool pullingBack = havePunchVel && dot3(peakVel, punchVel) < -0.3f * lenBoth;
        if (pullingBack) {
          havePunchVel = false;        // arm is back, so the next burst can be a punch
        } else {
          countMove(pose, peakSpeed);
          memcpy(punchVel, peakVel, sizeof(punchVel));
          havePunchVel = true;
        }
        punchPhase = WAITING;
      } else if (now - landingMs > PUNCH_SETTLE_MS) {
        punchPhase = WAITING;          // didn't end in a punch pose
      }
      break;
  }
  if (punchPhase == FAST && speedNow > peakSpeed) {
    peakSpeed = speedNow;
    memcpy(peakVel, vel, sizeof(peakVel));
  }

  // ---- Blocks: move into a new block with a little speed or rotation, then settle ----
  if (!isPunch(pose) && steady) {
    havePunchVel = false;              // back in a block, so any punch is over
    bool recentMotion = hadMotion && now - lastMotionMs <= BLOCK_MOTION_MS;
    if (enteredPose && recentMotion && turnNow < BLOCK_SETTLE_TURN) {
      if (pose != lastMove) countMove(pose, motionSpeed);
      enteredPose = false;
    } else if (handStill) {
      enteredPose = false;             // got here too slowly, so it doesn't count
    }
  }
}
// ================== end of move detector ====================

// ============================================================
//                       Pose recording
// ============================================================
static const char *posesKey() { return HAND_ID == 0 ? "posesL" : "posesR"; }

static void loadPoses() {
  memset(&poses, 0, sizeof(poses));
  prefs.begin("realsteel", true);
  if (prefs.getBytesLength(posesKey()) == sizeof(poses)) prefs.getBytes(posesKey(), &poses, sizeof(poses));
  prefs.end();
  poses.recorded &= (1 << NUM_STATES) - 1;
  for (int i = 0; i < NUM_STATES; i++) {
    bool ok = fabsf(sqrtf(dot3(poses.dir[i], poses.dir[i])) - 1) < 0.1f;
    if (!ok) poses.recorded &= ~(1 << i);   // missing or corrupt
  }
}

static void savePoses() {
  prefs.begin("realsteel", false);
  bool ok = prefs.putBytes(posesKey(), &poses, sizeof(poses)) == sizeof(poses);
  prefs.end();
  if (!ok) Serial.println("WARNING: couldn't save the poses. They'll be lost when the board restarts.");
}

static void printPoses() {
  Serial.printf("\nRecorded poses for the %s hand:\n", HAND_ID == 0 ? "LEFT" : "RIGHT");
  for (int i = 0; i < NUM_STATES; i++) {
    const char *name = STATE_RANGES[HAND_ID][i].name;
    if (!poseRecorded(i)) { Serial.printf("  %d %-14s  not recorded\n", i + 1, name); continue; }
    const float *d = poses.dir[i];
    Serial.printf("  %d %-14s  pitch %6.1f   roll %6.1f\n", i + 1, name,
                  atan2f(d[0], sqrtf(d[1] * d[1] + d[2] * d[2])) * RAD_TO_DEG,
                  atan2f(d[1], d[2]) * RAD_TO_DEG);
  }
  for (int i = 0; i < NUM_STATES; i++)
    for (int j = i + 1; j < NUM_STATES; j++) {
      if (!poseRecorded(i) || !poseRecorded(j)) continue;
      float apart = angleBetween(poses.dir[i], poses.dir[j]);
      if (apart < POSE_TOO_CLOSE)
        Serial.printf("  !! %s and %s are only %.0f degrees apart, so they may get mixed up.\n"
                      "     Turn or tilt your fist more differently, then record them again.\n",
                      STATE_RANGES[HAND_ID][i].name, STATE_RANGES[HAND_ID][j].name, apart);
    }
  if (!USE_RECORDED_POSES)
    Serial.println("Using STATE RANGES, not these poses (USE_RECORDED_POSES is 0 in the code).\n");
  else
    Serial.println(allPosesRecorded() ? "All 4 recorded: using YOUR poses.\n"
                                      : "Using STATE RANGES until all 4 are recorded (type 1, 2, 3, 4).\n");
}

static void startRecording(int state) {
  recordState = state;
  recordStartMs = millis();
  recordCount = 0;
  recordMoved = 0;
  digitalWrite(LED_PIN, LOW);
  Serial.printf("\nGet into your %s %s pose and hold it. Recording in %d seconds...\n",
                HAND_ID == 0 ? "LEFT" : "RIGHT", STATE_RANGES[HAND_ID][state].name, RECORD_WAIT_MS / 1000);
}

static void cancelRecording() {
  if (recordState < 0) return;
  recordState = -1;
  digitalWrite(LED_PIN, LOW);
  Serial.println("[recording cancelled]");
}

// Called for every good sensor reading while recording
static void addRecordingSample() {
  uint32_t elapsed = millis() - recordStartMs;
  if (elapsed < RECORD_WAIT_MS || elapsed >= RECORD_WAIT_MS + RECORD_MS) return;
  float d[3] = {grav[0], grav[1], grav[2]};
  if (!norm3(d)) return;
  if (recordCount == 0) {
    Serial.println("  recording, hold STILL");
    digitalWrite(LED_PIN, HIGH);
    memcpy(recordFirst, d, sizeof(d));
    recordSum[0] = recordSum[1] = recordSum[2] = 0;
  }
  recordMoved = max(recordMoved, angleBetween(recordFirst, d));
  for (int k = 0; k < 3; k++) recordSum[k] += d[k];
  recordCount++;
}

// Called from loop(), so a recording still ends if the sensor stops working
static void finishRecording() {
  if (recordState < 0 || millis() - recordStartMs < RECORD_WAIT_MS + RECORD_MS) return;
  int state = recordState;
  recordState = -1;
  digitalWrite(LED_PIN, LOW);
  resetMoves();   // getting into the pose shouldn't count as a move

  if (recordCount < SAMPLE_HZ * RECORD_MS / 1000 / 3) {
    Serial.println("  NOT saved: not enough sensor data. Type r to test the sensor.");
  } else if (recordMoved > RECORD_MAX_MOVE || !norm3(recordSum)) {
    Serial.printf("  NOT saved: your hand moved too much (%.0f degrees). Type %d to try again.\n",
                  recordMoved, state + 1);
  } else {
    memcpy(poses.dir[state], recordSum, sizeof(recordSum));
    poses.recorded |= 1 << state;
    Serial.printf("  %s recorded.\n", STATE_RANGES[HAND_ID][state].name);
    savePoses();
    printPoses();
  }
}

static void readAndFilter(float dt) {
  float a[3], g[3];
  if (!mpuRead(a, g)) return;

  // Rotate into the fist frame: x = forward, y = left, z = thumb
  ax = dot3(a, AX_F); ay = dot3(a, AX_L); az = dot3(a, AX_T);
  gx = dot3(g, AX_F); gy = dot3(g, AX_L); gz = dot3(g, AX_T);

  float mag = sqrtf(ax * ax + ay * ay + az * az);
  linAccel = fabsf(mag - 1.0f);

  // Turn the gravity direction with the gyro. Doing this in 3D keeps pitch and roll
  // correct during fast moves at any grip, not just near roll 0.
  const float toRad = DEG_TO_RAD;
  float w[3] = {gx * toRad, gy * toRad, gz * toRad};
  float acc[3] = {ax, ay, az};
  turnNow = sqrtf(gx * gx + gy * gy + gz * gz);
  turnWithFist(grav, w, dt);
  yaw += gz * dt;

  // Only trust the accelerometer for gravity when the fist isn't accelerating hard,
  // and trust it less if it disagrees with our estimate (probably a real movement)
  if (mag > 0.85f && mag < 1.15f) {
    float d[3] = {ax - grav[0], ay - grav[1], az - grav[2]};
    float k = (1.0f - FILTER_ALPHA) * (sqrtf(dot3(d, d)) < 0.3f ? 1.0f : 0.25f);
    for (int i = 0; i < 3; i++) grav[i] += k * d[i];
  }
  pitch = atan2f(grav[0], sqrtf(grav[1] * grav[1] + grav[2] * grav[2])) * RAD_TO_DEG;
  roll  = atan2f(grav[1], grav[2]) * RAD_TO_DEG;

  updateSpeed(acc, w, dt);
  if (recordState >= 0) addRecordingSample();   // don't count moves while recording a pose
  else updateMoves(w, dt);
  roll = wrap180(roll);
  yaw  = wrap180(yaw);
}

// ============================================================
//                         ESP-NOW
// ============================================================
static void fillCommon(HandPacket &p, PacketType type) {
  p.magic = PKT_MAGIC; p.type = type; p.player = PLAYER_ID; p.hand = HAND_ID;
  p.seq = seqNo++; p.ms = millis();
  p.pitch = pitch; p.roll = roll; p.yaw = wrap180(yaw - yawOffset);
  p.ax = ax; p.ay = ay; p.az = az;
  p.gx = gx; p.gy = gy; p.gz = gz;
  p.linAccel = linAccel;
}

static void sendPacket(const HandPacket &p) {
  esp_now_send(BROADCAST_ADDR, (const uint8_t *)&p, sizeof(p));
}

volatile uint32_t sameHandRxMs = 0;   // last time we heard a board claiming to be OUR hand

static void handlePacket(const uint8_t *data, int len) {
  if (len == (int)sizeof(MovePacket)) {
    MovePacket m;
    memcpy(&m, data, sizeof(m));
    if (m.magic != MOVE_PKT_MAGIC || m.player != PLAYER_ID || m.hand > 1 || m.hand == HAND_ID) return;
    if (m.move < -1 || m.move >= NUM_STATES) return;
    portENTER_CRITICAL(&mux);
    otherMove = m;
    otherMoveSeen = true;
    portEXIT_CRITICAL(&mux);
    return;
  }
  if (len != (int)sizeof(HandPacket)) return;
  HandPacket p;
  memcpy(&p, data, sizeof(p));
  if (p.magic != PKT_MAGIC || p.player != PLAYER_ID || p.hand > 1) return;
  if (p.hand == HAND_ID) { sameHandRxMs = millis(); return; }   // both boards set to the same hand
  portENTER_CRITICAL(&mux);
  if (p.type == PKT_EVENT) {
    if (otherLastEventSeq != p.seq) {       // each event is sent 3x; keep one
      otherLastEventSeq = p.seq;
      uint8_t next = (evHead + 1) % EVQ;
      if (next != evTail) { evQueue[evHead] = p; evHead = next; }
    }
  } else {
    otherLast = p;
    otherRxMs = millis();
    otherSeen = true;
  }
  portEXIT_CRITICAL(&mux);
}

#if ESP_ARDUINO_VERSION_MAJOR >= 3
static void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) { handlePacket(data, len); }
#else
static void onRecv(const uint8_t *mac, const uint8_t *data, int len) { handlePacket(data, len); }
#endif

// ============================================================
//                         Printing
// ============================================================
static const char *handName(uint8_t h) { return h == 0 ? "LEFT " : "RIGHT"; }

static void fillMove(MovePacket &m) {
  m.magic = MOVE_PKT_MAGIC; m.player = PLAYER_ID; m.hand = HAND_ID;
  m.move = lastMove; m.moveCount = moveCount;
  m.moveAgeMs = millis() - lastMoveMs;
  m.moveSpeed = lastMoveSpeed; m.moveTurn = lastMoveTurn;
  m.speed = speedNow;
}

static void printMove(const MovePacket &m) {
  if (mode == MODE_STATES) {          // just the state, no numbers
    Serial.printf("%s %s\n", handName(m.hand), STATE_RANGES[m.hand][m.move].name);
    return;
  }
  Serial.printf("\n***** MOVE: %s %s *****   speed %.1f m/s   rotation %.0f deg/s\n\n",
                handName(m.hand), STATE_RANGES[m.hand][m.move].name, m.moveSpeed, m.moveTurn);
}

// Print a hand's state once, only when it's different from that hand's previous state.
// This compares states, not moveCount, so repeating the same punch prints nothing.
static void printStateChanges() {
  static int shownMine = -1, shownOther = -1;   // -1 = no state yet
  static bool otherKnown = false;
  MovePacket m = {};
  fillMove(m);
  if (m.move != shownMine) {
    shownMine = m.move;
    if (m.move >= 0) printMove(m);
  }
  bool seen;
  portENTER_CRITICAL(&mux);
  m = otherMove; seen = otherMoveSeen;
  portEXIT_CRITICAL(&mux);
  if (!seen) { otherKnown = false; return; }
  if (!otherKnown) { otherKnown = true; shownOther = m.move; }   // skip the state from before we connected
  if (m.move != shownOther) {
    shownOther = m.move;
    if (m.move >= 0) printMove(m);
  }
}

static void printHelp() {
  Serial.println();
  Serial.println("Commands: m = state changes only   t = live table   e = motion events   z = zero yaw");
  Serial.println("          c = recalibrate grip (this hand)   r = raw sensor test   h = help");
  Serial.println("          a = accel correction: a (show)  a clear  a ox oy oz gx gy gz (set, saved)");
  Serial.printf ("          s = switch this board LEFT/RIGHT (now: %s)\n", HAND_ID == 0 ? "LEFT" : "RIGHT");
  Serial.println("          1 2 3 4 = record straight punch / high punch / low block / high block");
  Serial.println("          p = show recorded poses   x = erase this hand's recorded poses");
  Serial.printf ("          poses: %s\n", usingRecordedPoses() ? "using YOUR recorded poses" : "using STATE RANGES");
  Serial.println("pitch: fist up(+)/down(-)   roll: 0 = thumb on top, ±90 = palm up/down");
  Serial.println("yaw: turn left(+)/right(-), drifts — press z to re-zero");
  Serial.println("pose: what the angles match right now   move: what counts (needs speed/motion)");
  Serial.println();
}

static void printEvent(const HandPacket &e) {
  Serial.println();
  Serial.printf(">>> MOTION EVENT  %s fist   peak %.2f g   duration %u ms\n",
                handName(e.hand), e.peakAccel, e.durationMs);
  Serial.println("                PITCH    ROLL     YAW");
  Serial.printf("    before    %7.1f %7.1f %7.1f\n", e.startPitch, e.startRoll, e.startYaw);
  Serial.printf("    at peak   %7.1f %7.1f %7.1f\n", e.peakPitch,  e.peakRoll,  e.peakYaw);
  Serial.printf("    after     %7.1f %7.1f %7.1f\n", e.endPitch,   e.endRoll,   e.endYaw);
  Serial.printf("    change    %+7.1f %+7.1f %+7.1f\n",
                e.endPitch - e.startPitch, wrap180(e.endRoll - e.startRoll), wrap180(e.endYaw - e.startYaw));
  Serial.printf("    push at peak (g): forward %+.2f  left %+.2f  thumb-side %+.2f\n",
                e.peakAx, e.peakAy, e.peakAz);
  Serial.println();
}

// m = that hand's speed/move data, or NULL if it isn't sending any (older code)
static void printRow(const HandPacket &p, const MovePacket *m, const char *status) {
  const char *moveText = "-";
  // Blocks stay up until the next move; punches show briefly
  if (m && m->move >= 0 && (!isPunch(m->move) || m->moveAgeMs < PUNCH_SHOW_MS))
    moveText = STATE_RANGES[p.hand][m->move].name;
  Serial.printf(" %s   %-8s %7.1f %7.1f %7.1f   | %5.2f | %-14s | %s\n",
                handName(p.hand), status, p.pitch, p.roll, p.yaw, m ? m->speed : 0.0f,
                stateName(p.hand, p.pitch, p.roll), moveText);
}

static void printTable() {
  Serial.println("-------------------------------------------------------------------------------");
  Serial.println(" FIST    STATUS      PITCH    ROLL     YAW   | SPEED | POSE           | MOVE");
  HandPacket me = {};
  fillCommon(me, PKT_STREAM);
  seqNo--;                          // don't burn a sequence number on a print
  static uint32_t lastFails = 0;
  if (readFails != lastFails) {
    Serial.printf(" !! SENSOR READS FAILING (%lu so far) — check wiring. Type r to test.\n",
                  (unsigned long)readFails);
    lastFails = readFails;
  }
  MovePacket myMove = {}, theirMove;
  fillMove(myMove);
  HandPacket other; bool seen, moveSeen; uint32_t rx;
  portENTER_CRITICAL(&mux);
  other = otherLast; seen = otherSeen; rx = otherRxMs;
  theirMove = otherMove; moveSeen = otherMoveSeen;
  portEXIT_CRITICAL(&mux);

  // Always list LEFT first
  if (HAND_ID == 0) printRow(me, &myMove, "this");
  if (!seen) Serial.printf(" %s   not connected (single-hand mode)\n", handName(1 - HAND_ID));
  else       printRow(other, moveSeen ? &theirMove : NULL, (millis() - rx) < STALE_MS ? "online" : "OFFLINE");
  if (HAND_ID == 1) printRow(me, &myMove, "this");

  if (sameHandRxMs != 0 && millis() - sameHandRxMs < STALE_MS)
    Serial.printf(" !! Another board is ALSO set to %s. Type s on one of them to switch it.\n",
                  handName(HAND_ID));
}

static void handleSerial() {
  while (Serial.available()) {
    char c = tolower(Serial.read());
    switch (c) {
      case 'm': mode = MODE_STATES; Serial.println("[mode] state changes only"); break;
      case 't': mode = MODE_TABLE;  Serial.println("[mode] state changes + motion events + live table"); break;
      case 'e': mode = MODE_EVENTS; Serial.println("[mode] state changes + motion events"); break;
      case 'z': yawOffset = yaw;    Serial.println("[yaw zeroed on this hand]"); break;
      case 'c': runGripCalibration(); seedAngles(); break;
      case 'r': printRaw(); break;
      case 'a': setAccelCal(Serial.readStringUntil('\n')); break;
      case '1': case '2': case '3': case '4': startRecording(c - '1'); break;
      case 'p': printPoses(); break;
      case 'x':
        cancelRecording();
        memset(&poses, 0, sizeof(poses));
        savePoses();
        resetMoves();
        Serial.println("[this hand's recorded poses erased]");
        break;
      case 's':
        cancelRecording();
        HAND_ID = 1 - HAND_ID;
        prefs.begin("realsteel", false);
        prefs.putUChar("hand", HAND_ID);
        prefs.end();
        portENTER_CRITICAL(&mux);
        otherSeen = false; otherMoveSeen = false; sameHandRxMs = 0;   // old "other hand" data no longer applies
        evHead = evTail = 0;
        portEXIT_CRITICAL(&mux);
        loadPoses();
        resetMoves();
        Serial.printf("[this board is now the %s fist — saved]\n", HAND_ID == 0 ? "LEFT" : "RIGHT");
        break;
      case 'h': printHelp(); break;
      default: break;
    }
  }
}

static void checkBootButton() {
  static uint32_t pressedSince = 0;
  if (digitalRead(BOOT_BUTTON_PIN) == LOW) {
    if (pressedSince == 0) pressedSince = millis();
    if (millis() - pressedSince > 1000) {
      pressedSince = 0;
      while (digitalRead(BOOT_BUTTON_PIN) == LOW) delay(10);   // wait for release
      runGripCalibration();
      seedAngles();
    }
  } else {
    pressedSince = 0;
  }
}

// ============================================================
//                     Motion event detector
// ============================================================
static void updateEventDetector() {
  uint32_t now = millis();
  float yawNow = wrap180(yaw - yawOffset);

  if (!inEvent) {
    if (linAccel > EVENT_START_G) {
      inEvent = true;
      eventStartMs = now;
      quietSinceMs = 0;
      memset(&evt, 0, sizeof(evt));
      evt.startPitch = prePitch; evt.startRoll = preRoll; evt.startYaw = preYaw;
    } else if (linAccel < EVENT_END_G) {
      prePitch = pitch; preRoll = roll; preYaw = yawNow;   // last calm orientation
    }
  }

  if (inEvent) {
    if (linAccel > evt.peakAccel) {
      evt.peakAccel = linAccel;
      evt.peakPitch = pitch; evt.peakRoll = roll; evt.peakYaw = yawNow;
      evt.peakAx = ax; evt.peakAy = ay; evt.peakAz = az;
    }
    if (linAccel < EVENT_END_G) {
      if (quietSinceMs == 0) quietSinceMs = now;
      if (now - quietSinceMs >= EVENT_QUIET_MS) {
        uint32_t dur = quietSinceMs - eventStartMs;
        inEvent = false;
        if (dur >= EVENT_MIN_MS) {
          HandPacket saved = evt;
          fillCommon(evt, PKT_EVENT);
          evt.startPitch = saved.startPitch; evt.startRoll = saved.startRoll; evt.startYaw = saved.startYaw;
          evt.peakPitch  = saved.peakPitch;  evt.peakRoll  = saved.peakRoll;  evt.peakYaw  = saved.peakYaw;
          evt.endPitch = pitch; evt.endRoll = roll; evt.endYaw = yawNow;
          evt.peakAccel = saved.peakAccel;
          evt.peakAx = saved.peakAx; evt.peakAy = saved.peakAy; evt.peakAz = saved.peakAz;
          evt.durationMs = (uint16_t)(dur > 65535 ? 65535 : dur);
          for (int i = 0; i < 3; i++) { sendPacket(evt); delay(2); }   // broadcast isn't guaranteed
          if (mode != MODE_STATES) printEvent(evt);
        }
        prePitch = pitch; preRoll = roll; preYaw = yawNow;
      }
    } else {
      quietSinceMs = 0;
    }
  }
}

// ============================================================
void setup() {
  Serial.setTxBufferSize(2048);   // so printing doesn't pause the sensor readings mid-punch
  Serial.begin(115200);
  delay(300);
  pinMode(BOOT_BUTTON_PIN, INPUT_PULLUP);
  pinMode(LED_PIN, OUTPUT);
  prefs.begin("realsteel", true);
  HAND_ID = prefs.getUChar("hand", DEFAULT_HAND_ID) ? 1 : 0;
  prefs.end();
  loadPoses();
  Serial.printf("\n[Real Steel] %s fist controller  (type s to switch)\n", HAND_ID == 0 ? "LEFT" : "RIGHT");

  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(400000);
  if (!mpuInit()) {
    Serial.println("ERROR: MPU-6050 not found. Check wiring (SDA 21, SCL 22, 3V3, GND).");
    while (true) { digitalWrite(LED_PIN, !digitalRead(LED_PIN)); delay(100); }   // rapid blink = sensor error
  }

  loadAccelCal();
  printAccelCal();
  calibrateGyroBias();
  if (!loadGripCalibration()) {
    Serial.println("No saved grip calibration — starting it now.");
    runGripCalibration();
  } else {
    Serial.println("Loaded saved grip calibration (hold BOOT 1 s to redo).");
  }
  seedAngles();

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK) {
    Serial.println("ERROR: ESP-NOW init failed.");
    while (true) delay(1000);
  }
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, BROADCAST_ADDR, 6);
  peer.channel = WIFI_CHANNEL;
  peer.encrypt = false;
  peer.ifidx   = WIFI_IF_STA;
  esp_now_add_peer(&peer);
  esp_now_register_recv_cb(onRecv);

  printHelp();
}

void loop() {
  static uint32_t lastSampleUs = micros();
  static uint32_t lastSendMs = 0, lastTableMs = 0;

  handleSerial();
  checkBootButton();

  // Print events that came from the other hand
  while (evTail != evHead) {
    HandPacket e;
    portENTER_CRITICAL(&mux);
    e = evQueue[evTail];
    evTail = (evTail + 1) % EVQ;
    portEXIT_CRITICAL(&mux);
    if (mode != MODE_STATES) printEvent(e);   // still emptied from the queue either way
  }

  uint32_t nowUs = micros();
  if (nowUs - lastSampleUs < (1000000UL / SAMPLE_HZ)) return;
  float dt = (nowUs - lastSampleUs) / 1e6f;
  lastSampleUs = nowUs;
  if (dt > 0.1f) dt = 0.1f;   // e.g. after calibration pauses

  readAndFilter(dt);
  finishRecording();
  updateEventDetector();
  printStateChanges();

  // Tell the robot about a new move right away. If this packet gets lost, the regular
  // sends below repeat the same move, and the robot uses moveCount to act on it only once.
  static uint32_t sentMoveCount = 0;
  if (moveCount != sentMoveCount) {
    sentMoveCount = moveCount;
    MovePacket m = {};
    fillMove(m);
    esp_now_send(BROADCAST_ADDR, (const uint8_t *)&m, sizeof(m));
  }

  uint32_t nowMs = millis();
  if (nowMs - lastSendMs >= (1000UL / SEND_HZ)) {
    lastSendMs = nowMs;
    HandPacket p = {};
    fillCommon(p, PKT_STREAM);
    sendPacket(p);
    MovePacket m = {};
    fillMove(m);
    esp_now_send(BROADCAST_ADDR, (const uint8_t *)&m, sizeof(m));
  }
  if (mode == MODE_TABLE && recordState < 0 && nowMs - lastTableMs >= TABLE_PERIOD_MS) {
    lastTableMs = nowMs;
    printTable();
  }
}
