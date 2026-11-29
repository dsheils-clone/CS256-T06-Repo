/*
 * REAL STEEL — Hand Controller  (same sketch for either hand, one or two boards)
 * ------------------------------------------------------------
 * Hardware per hand: 1 ESP32 + 1 MPU-6050 gyro/accelerometer module. That's it.
 * You grip the ESP32 in your fist. No third "receiver" board needed:
 * plug EITHER hand into the laptop and its Serial Monitor shows BOTH hands
 * (the other hand runs on battery and sends its data over ESP-NOW).
 *
 * It does NOT decide what a move means. It only prints angles:
 *   - live pitch / roll / yaw of both fists
 *   - a MOTION EVENT for every punch/block (acceleration spike) with the
 *     exact angles before, at the peak, and after the motion.
 *
 * ONE OR TWO HANDS — no code change needed:
 *   - One board: it shows just its own fist ("other hand: not connected").
 *   - Two boards: each one finds the other automatically over ESP-NOW and shows both.
 * Which hand a board is: type s in the Serial Monitor to switch LEFT/RIGHT (saved on the board).
 * New boards start as DEFAULT_HAND_ID below. Two boards must be set to DIFFERENT hands.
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
 *   t = live table of both hands + events (default)
 *   e = events only (best for recording punch angles)
 *   z = zero yaw          c = recalibrate grip on THIS hand          h = help
 *   s = switch this board LEFT/RIGHT (saved)          r = raw sensor test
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

static const uint8_t BROADCAST_ADDR[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
static const float ACC_LSB_PER_G   = 4096.0f;   // ±8 g
static const float GYR_LSB_PER_DPS = 32.8f;     // ±1000 dps

// ---- Grip calibration: fist axes expressed in sensor coordinates ----
float AX_F[3] = {1, 0, 0};   // forward (out of the knuckles)
float AX_T[3] = {0, 0, 1};   // thumb side (top of fist)
float AX_L[3] = {0, 1, 0};   // left = thumb x forward
Preferences prefs;

float gyroBias[3] = {0, 0, 0};
float pitch = 0, roll = 0, yaw = 0, yawOffset = 0;
float ax, ay, az, gx, gy, gz, linAccel;       // fist frame
uint32_t seqNo = 0;

// Event tracking (this hand)
bool     inEvent = false;
uint32_t eventStartMs = 0, quietSinceMs = 0;
float    prePitch = 0, preRoll = 0, preYaw = 0;
HandPacket evt;

// Data from the OTHER hand (filled by ESP-NOW callback)
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
HandPacket otherLast;
volatile uint32_t otherRxMs = 0;
volatile bool otherSeen = false;
uint32_t otherLastEventSeq = 0xFFFFFFFF;
#define EVQ 8
HandPacket evQueue[EVQ];
volatile uint8_t evHead = 0, evTail = 0;

enum Mode { MODE_TABLE, MODE_EVENTS };
Mode mode = MODE_TABLE;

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
    a[i] = r[i] / ACC_LSB_PER_G;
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

static void runGripCalibration() {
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
}

static float wrap180(float a) {
  while (a > 180) a -= 360;
  while (a < -180) a += 360;
  return a;
}

static void readAndFilter(float dt) {
  float a[3], g[3];
  if (!mpuRead(a, g)) return;

  // Rotate into the fist frame: x = forward, y = left, z = thumb
  ax = dot3(a, AX_F); ay = dot3(a, AX_L); az = dot3(a, AX_T);
  gx = dot3(g, AX_F); gy = dot3(g, AX_L); gz = dot3(g, AX_T);

  float mag = sqrtf(ax * ax + ay * ay + az * az);
  linAccel = fabsf(mag - 1.0f);

  float accPitch = atan2f(ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;
  float accRoll  = atan2f(ay, az) * RAD_TO_DEG;

  pitch += -gy * dt;    // rotating about "left" axis: nose-down is positive, so flip
  roll  +=  gx * dt;
  yaw   +=  gz * dt;

  // Only trust gravity when the fist isn't accelerating hard (not mid-punch)
  if (mag > 0.85f && mag < 1.15f) {
    float dr = wrap180(accRoll - roll);
    roll  += (1.0f - FILTER_ALPHA) * dr;
    pitch  = FILTER_ALPHA * pitch + (1.0f - FILTER_ALPHA) * accPitch;
  }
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

static void printHelp() {
  Serial.println();
  Serial.println("Commands: t = live table   e = events only   z = zero yaw");
  Serial.println("          c = recalibrate grip (this hand)   r = raw sensor test   h = help");
  Serial.printf ("          s = switch this board LEFT/RIGHT (now: %s)\n", HAND_ID == 0 ? "LEFT" : "RIGHT");
  Serial.println("pitch: fist up(+)/down(-)   roll: 0 = thumb on top, ±90 = palm up/down");
  Serial.println("yaw: turn left(+)/right(-), drifts — press z to re-zero");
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

static void printRow(const HandPacket &p, const char *status) {
  Serial.printf(" %s   %-8s %7.1f %7.1f %7.1f   |  %5.2f\n",
                handName(p.hand), status, p.pitch, p.roll, p.yaw, p.linAccel);
}

static void printTable() {
  Serial.println("-------------------------------------------------------");
  Serial.println(" FIST    STATUS      PITCH    ROLL     YAW   | |a|-1g");
  HandPacket me = {};
  fillCommon(me, PKT_STREAM);
  seqNo--;                          // don't burn a sequence number on a print
  static uint32_t lastFails = 0;
  if (readFails != lastFails) {
    Serial.printf(" !! SENSOR READS FAILING (%lu so far) — check wiring. Type r to test.\n",
                  (unsigned long)readFails);
    lastFails = readFails;
  }
  HandPacket other; bool seen; uint32_t rx;
  portENTER_CRITICAL(&mux);
  other = otherLast; seen = otherSeen; rx = otherRxMs;
  portEXIT_CRITICAL(&mux);

  // Always list LEFT first
  if (HAND_ID == 0) printRow(me, "this");
  if (!seen) Serial.printf(" %s   not connected (single-hand mode)\n", handName(1 - HAND_ID));
  else       printRow(other, (millis() - rx) < STALE_MS ? "online" : "OFFLINE");
  if (HAND_ID == 1) printRow(me, "this");

  if (sameHandRxMs != 0 && millis() - sameHandRxMs < STALE_MS)
    Serial.printf(" !! Another board is ALSO set to %s. Type s on one of them to switch it.\n",
                  handName(HAND_ID));
}

static void handleSerial() {
  while (Serial.available()) {
    char c = tolower(Serial.read());
    switch (c) {
      case 't': mode = MODE_TABLE;  Serial.println("[mode] live table + events"); break;
      case 'e': mode = MODE_EVENTS; Serial.println("[mode] events only — punch/block away"); break;
      case 'z': yawOffset = yaw;    Serial.println("[yaw zeroed on this hand]"); break;
      case 'c': runGripCalibration(); seedAngles(); break;
      case 'r': printRaw(); break;
      case 's':
        HAND_ID = 1 - HAND_ID;
        prefs.begin("realsteel", false);
        prefs.putUChar("hand", HAND_ID);
        prefs.end();
        portENTER_CRITICAL(&mux);
        otherSeen = false; sameHandRxMs = 0;   // old "other hand" data no longer applies
        evHead = evTail = 0;
        portEXIT_CRITICAL(&mux);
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
          printEvent(evt);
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
  Serial.begin(115200);
  delay(300);
  pinMode(BOOT_BUTTON_PIN, INPUT_PULLUP);
  pinMode(LED_PIN, OUTPUT);
  prefs.begin("realsteel", true);
  HAND_ID = prefs.getUChar("hand", DEFAULT_HAND_ID) ? 1 : 0;
  prefs.end();
  Serial.printf("\n[Real Steel] %s fist controller  (type s to switch)\n", HAND_ID == 0 ? "LEFT" : "RIGHT");

  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(400000);
  if (!mpuInit()) {
    Serial.println("ERROR: MPU-6050 not found. Check wiring (SDA 21, SCL 22, 3V3, GND).");
    while (true) { digitalWrite(LED_PIN, !digitalRead(LED_PIN)); delay(100); }   // rapid blink = sensor error
  }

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
    printEvent(e);
  }

  uint32_t nowUs = micros();
  if (nowUs - lastSampleUs < (1000000UL / SAMPLE_HZ)) return;
  float dt = (nowUs - lastSampleUs) / 1e6f;
  lastSampleUs = nowUs;
  if (dt > 0.1f) dt = 0.1f;   // e.g. after calibration pauses

  readAndFilter(dt);
  updateEventDetector();

  uint32_t nowMs = millis();
  if (nowMs - lastSendMs >= (1000UL / SEND_HZ)) {
    lastSendMs = nowMs;
    HandPacket p = {};
    fillCommon(p, PKT_STREAM);
    sendPacket(p);
  }
  if (mode == MODE_TABLE && nowMs - lastTableMs >= TABLE_PERIOD_MS) {
    lastTableMs = nowMs;
    printTable();
  }
}
