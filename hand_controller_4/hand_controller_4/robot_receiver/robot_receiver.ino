/*
 * REAL STEEL — Robot Receiver
 * ------------------------------------------------------------
 * Hardware: 1 ESP32 + 4 hobby servos (2 per arm: SHOULDER and ELBOW).
 *
 * Listens over ESP-NOW for moves from the LEFT and RIGHT hand controllers
 * (both run hand_controller_4.ino), prints each one on the Serial Monitor
 * (115200 baud), and moves the matching robot arm:
 *
 *   signal received: LEFT HIGH PUNCH
 *   signal received: RIGHT LOW BLOCK
 *
 *   STRAIGHT PUNCH / HIGH PUNCH -> arm shoots out, holds PUNCH_HOLD_MS, returns to GUARD
 *   LOW BLOCK / HIGH BLOCK      -> arm moves to the block and stays until the next move
 *
 * The LEFT controller drives the robot's LEFT arm, RIGHT drives RIGHT.
 * If a controller disconnects, its arm goes back to GUARD.
 *
 * Works with one hand or both. Every counted move happens once, including the same
 * punch thrown twice in a row. Nothing to pair: just power the boards.
 * The two controllers must be set to DIFFERENT hands (type s in a controller's
 * Serial Monitor to switch it).
 *
 * Servo pins match Wiring Diagram.md. ALL ANGLES BELOW ARE PLACEHOLDERS: tune them on the robot.
 *
 * Wiring (each servo):
 *   signal -> the GPIO in ARMS below
 *   power  -> the 5 V rail, straight from the supply (NOT from an ESP32 pin: servos pull
 *             enough current to reset the board). Supply: 5 V, 3 A or more, with
 *             1000 uF capacitors across the rail.
 *   ground -> the GND rail, shared with the ESP32 (the grounds must be connected)
 * When USB is plugged in for the Serial Monitor, disconnect the rail's +5 V from the
 * ESP32's VIN (keep GND connected), so the board isn't powered from two sources.
 *
 * Serial commands to test the servos without controllers:
 *   1 2 3 4 = LEFT arm:  straight punch / high punch / low block / high block
 *   5 6 7 8 = RIGHT arm: straight punch / high punch / low block / high block
 *   g = both arms to GUARD
 *
 * Works with ESP32 Arduino core 2.x and 3.x. No extra libraries needed
 * (servos are driven with the ESP32's built-in LEDC PWM).
 */

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

// ============== ROBOT SETTINGS ==============
#define PLAYER_ID      1      // must match the controllers
#define WIFI_CHANNEL   1      // must match the controllers
#define MAX_MOVE_AGE_MS 500   // ignore moves older than this (e.g. after losing signal)
#define LOST_MS        1000   // a controller counts as disconnected after this long silent
#define WARN_PERIOD_MS 5000   // how often to repeat the "same hand" warning
#define PUNCH_HOLD_MS  300    // how long a punch stays out before the arm pulls back to GUARD
// ============================================

// ============== SERVO SETTINGS ==============
#define SERVO_HZ       50     // standard hobby servo refresh rate
#define SERVO_MIN_US   500    // pulse width at 0 degrees   (check your servo's datasheet;
#define SERVO_MAX_US   2500   // pulse width at 180 degrees  many use 1000-2000)
#define PWM_BITS       14     // 14 works on every ESP32 type (S2/S3/C3 max out at 14)
// ============================================

// Same numbers as HAND_ID in the controller
enum Hand : uint8_t { LEFT_HAND = 0, RIGHT_HAND, NUM_HANDS };
static const char *HAND_NAMES[NUM_HANDS] = { "LEFT", "RIGHT" };

// Must be in the same order as the rows of STATE_RANGES in the controller
enum Move : int8_t { STRAIGHT_PUNCH = 0, HIGH_PUNCH, LOW_BLOCK, HIGH_BLOCK, NUM_MOVES };
static const char *MOVE_NAMES[NUM_MOVES] = {
  "STRAIGHT PUNCH", "HIGH PUNCH", "LOW BLOCK", "HIGH BLOCK"
};

// ================= ARM POSES (degrees, 0-180) — PLACEHOLDERS =================
// Written for the LEFT arm. The RIGHT arm uses the same numbers; if its servos are
// mounted mirrored, set reversed = true for them in ARMS below instead of
// changing these.
struct ArmPose {
  uint8_t shoulder;   // arm up/down
  uint8_t elbow;      // bent/straight
};
static const ArmPose GUARD_POSE = { 90, 45 };          // resting fighting stance
static const ArmPose MOVE_POSES[NUM_MOVES] = {
  /* STRAIGHT PUNCH */ {  90, 170 },
  /* HIGH PUNCH     */ { 135, 170 },
  /* LOW BLOCK      */ {  60,  30 },
  /* HIGH BLOCK     */ { 150,  30 },
};
// =============================================================================

// ================= SERVO PINS (ARMS) — match Wiring Diagram.md =================
// Good ESP32 output pins: 13, 14, 25, 27, 32, 33 (26 is the chest switch in the diagram).
// Avoid 6-11 (flash), 34-39 (input only), and 0/2/12/15 (boot pins).
struct ServoOut {
  uint8_t pin;
  bool    reversed;   // true = 180 becomes 0 (for a servo mounted the other way round)
  int     lastAngle;  // -1 = never written
};
struct Arm {
  ServoOut shoulder, elbow;
  int8_t   move;          // what the arm is doing now, -1 = GUARD
  uint32_t returnAtMs;    // when a punch pulls back to GUARD
  bool     punching;      // true while a punch is out
};
Arm arms[NUM_HANDS] = {
  //            shoulder             elbow
  /* LEFT  */ { { 13, false, -1 }, { 25, false, -1 }, -1, 0, false },
  /* RIGHT */ { { 14, true,  -1 }, { 27, true,  -1 }, -1, 0, false },
};
// ====================================================================

// Must be identical to MovePacket in the controller
#define MOVE_PKT_MAGIC 0xA6
struct __attribute__((packed)) MovePacket {
  uint8_t  magic;
  uint8_t  player;
  uint8_t  hand;        // 0 left, 1 right
  int8_t   move;        // last counted move, -1 = none yet
  uint32_t moveCount;   // goes up by 1 for every counted move
  uint32_t moveAgeMs;   // how long ago it counted
  float    moveSpeed;   // its peak speed, m/s
  float    moveTurn;    // its peak rotation, deg/s
  float    speed;       // live speed, m/s
};

// One new move, passed from the radio to loop()
struct MoveSignal {
  uint8_t hand;
  int8_t  move;
};
QueueHandle_t moveQueue;

// What we know about each hand's controller
struct HandLink {
  uint8_t  mac[6];               // the board we're listening to (only used by the radio callback)
  uint32_t lastCount;            // its last moveCount (only used by the radio callback)
  volatile bool     heard;       // true once any board has been this hand
  volatile uint32_t lastRxMs;    // its last packet
  volatile bool     extraHeard;  // true once a second board used this hand at the same time
  volatile uint32_t extraRxMs;   // the second board's last packet
};
HandLink links[NUM_HANDS] = {};

// Keep every function below the structs above: the Arduino IDE adds declarations for all
// functions just before the first one, and they need these types to exist already.
static bool isPunch(int8_t move) { return move == STRAIGHT_PUNCH || move == HIGH_PUNCH; }

// ============================================================
//                          Servos
// ============================================================
// LEDC channels (only used on core 2.x): LEFT shoulder 0, LEFT elbow 1, RIGHT shoulder 2, RIGHT elbow 3
static uint8_t shoulderChannel(uint8_t hand) { return hand * 2; }
static uint8_t elbowChannel(uint8_t hand)    { return hand * 2 + 1; }

static void servoAttach(ServoOut &s, uint8_t channel) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)channel;                              // core 3.x picks the channel itself
  ledcAttach(s.pin, SERVO_HZ, PWM_BITS);
#else
  ledcSetup(channel, SERVO_HZ, PWM_BITS);
  ledcAttachPin(s.pin, channel);
#endif
}

static void servoWrite(ServoOut &s, uint8_t channel, int angle) {
  angle = constrain(angle, 0, 180);
  if (angle == s.lastAngle) return;
  s.lastAngle = angle;
  if (s.reversed) angle = 180 - angle;
  uint32_t us = map(angle, 0, 180, SERVO_MIN_US, SERVO_MAX_US);
  uint32_t duty = us * ((1UL << PWM_BITS) - 1) / (1000000UL / SERVO_HZ);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)channel;
  ledcWrite(s.pin, duty);
#else
  ledcWrite(channel, duty);
#endif
}

static void setArmPose(uint8_t hand, const ArmPose &p) {
  servoWrite(arms[hand].shoulder, shoulderChannel(hand), p.shoulder);
  servoWrite(arms[hand].elbow,    elbowChannel(hand),    p.elbow);
}

static void armToGuard(uint8_t hand) {
  arms[hand].move = -1;
  arms[hand].punching = false;
  setArmPose(hand, GUARD_POSE);
}

// ============================================================
//                         ESP-NOW
// ============================================================
// Runs in the WiFi task, so keep it short: no printing and no servo code in here.
static void handlePacket(const uint8_t *mac, const uint8_t *data, int len) {
  if (len != (int)sizeof(MovePacket)) return;   // e.g. the controllers' angle packets
  MovePacket m;
  memcpy(&m, data, sizeof(m));
  if (m.magic != MOVE_PKT_MAGIC || m.player != PLAYER_ID || m.hand >= NUM_HANDS) return;
  if (m.move < -1 || m.move >= NUM_MOVES) return;

  HandLink &link = links[m.hand];
  uint32_t now = millis();

  // Listen to one board per hand. A different board can take over only once the
  // current one goes silent; until then, mixing their moveCounts would cause fake moves.
  bool newBoard = !link.heard || memcmp(link.mac, mac, sizeof(link.mac)) != 0;
  if (newBoard && link.heard && now - link.lastRxMs < LOST_MS) {
    link.extraRxMs = now;
    link.extraHeard = true;
    return;
  }
  if (newBoard) memcpy(link.mac, mac, sizeof(link.mac));
  link.lastRxMs = now;
  link.heard = true;

  // The controller repeats its last move in every packet. Only a changed moveCount is
  // a new move. (It goes back to 0 when the controller restarts, recalibrates or
  // switches hands.) A new board's first packet only sets the starting count.
  if (!newBoard && m.moveCount == link.lastCount) return;
  link.lastCount = m.moveCount;
  if (newBoard || m.moveCount == 0 || m.move < 0) return;
  if (m.moveAgeMs > MAX_MOVE_AGE_MS) return;

  MoveSignal signal = { m.hand, m.move };
  xQueueSend(moveQueue, &signal, 0);
}

#if ESP_ARDUINO_VERSION_MAJOR >= 3
static void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  handlePacket(info->src_addr, data, len);
}
#else
static void onRecv(const uint8_t *mac, const uint8_t *data, int len) { handlePacket(mac, data, len); }
#endif

// ============================================================
//                          Robot
// ============================================================
// Called once for every move (from a controller or a serial test command).
// hand is LEFT_HAND or RIGHT_HAND, move is STRAIGHT_PUNCH, HIGH_PUNCH, etc.
static void onMove(uint8_t hand, int8_t move) {
  Serial.printf("signal received: %s %s\n", HAND_NAMES[hand], MOVE_NAMES[move]);
  Arm &arm = arms[hand];
  arm.move = move;
  setArmPose(hand, MOVE_POSES[move]);
  // Punches pull back on their own; blocks stay up until the next move
  arm.punching = isPunch(move);
  arm.returnAtMs = millis() + PUNCH_HOLD_MS;
}

// Pull punches back to GUARD once they've been out for PUNCH_HOLD_MS
static void updateArms() {
  uint32_t now = millis();
  for (int h = 0; h < NUM_HANDS; h++)
    if (arms[h].punching && (int32_t)(now - arms[h].returnAtMs) >= 0) armToGuard(h);
}

// Print when a controller connects or disconnects, or if two are set to the same hand.
// A disconnected controller's arm goes back to GUARD.
static void checkConnections() {
  static bool wasConnected[NUM_HANDS] = {};
  static uint32_t lastWarnMs[NUM_HANDS] = {};

  for (int h = 0; h < NUM_HANDS; h++) {
    // Read the packet times before millis(), so a packet arriving now can't look old
    uint32_t rx = links[h].lastRxMs, extraRx = links[h].extraRxMs;
    uint32_t now = millis();

    bool connected = links[h].heard && now - rx < LOST_MS;
    if (connected != wasConnected[h]) {
      wasConnected[h] = connected;
      Serial.printf("[%s controller %s]\n", HAND_NAMES[h], connected ? "connected" : "disconnected");
      if (!connected) armToGuard(h);
    }

    bool extra = links[h].extraHeard && now - extraRx < LOST_MS;
    if (connected && extra && now - lastWarnMs[h] >= WARN_PERIOD_MS) {
      lastWarnMs[h] = now;
      Serial.printf("!! Two controllers are set to %s, so one is being ignored.\n", HAND_NAMES[h]);
      Serial.println("   Type s in the Serial Monitor of the one that should be the other hand.");
    }
  }
}

static void handleSerial() {
  while (Serial.available()) {
    char c = tolower(Serial.read());
    if (c >= '1' && c <= '4')      onMove(LEFT_HAND,  c - '1');
    else if (c >= '5' && c <= '8') onMove(RIGHT_HAND, c - '5');
    else if (c == 'g') {
      armToGuard(LEFT_HAND);
      armToGuard(RIGHT_HAND);
      Serial.println("[both arms to GUARD]");
    }
  }
}

// ============================================================
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("\n[Real Steel] robot receiver (both hands)");

  for (int h = 0; h < NUM_HANDS; h++) {
    servoAttach(arms[h].shoulder, shoulderChannel(h));
    servoAttach(arms[h].elbow,    elbowChannel(h));
    armToGuard(h);
  }

  moveQueue = xQueueCreate(16, sizeof(MoveSignal));
  if (moveQueue == NULL) {
    Serial.println("ERROR: could not create the move queue.");
    while (true) delay(1000);
  }

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  WiFi.setSleep(false);   // keep the radio listening so moves aren't missed
  esp_wifi_set_channel(WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK) {
    Serial.println("ERROR: ESP-NOW init failed.");
    while (true) delay(1000);
  }
  esp_now_register_recv_cb(onRecv);

  Serial.println("Ready. Moves happen as soon as they arrive (one controller is enough).");
  Serial.println("Test the servos with 1-4 (LEFT arm), 5-8 (RIGHT arm), g (GUARD).");
}

void loop() {
  checkConnections();
  handleSerial();
  updateArms();
  MoveSignal signal;
  // Waits up to 10 ms, but wakes up immediately when a move arrives
  if (xQueueReceive(moveQueue, &signal, pdMS_TO_TICKS(10)) == pdTRUE) onMove(signal.hand, signal.move);
}
