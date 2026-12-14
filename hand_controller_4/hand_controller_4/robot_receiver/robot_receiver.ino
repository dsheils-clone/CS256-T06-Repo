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
 *   STRAIGHT PUNCH / HIGH PUNCH -> arm punches, holds PUNCH_HOLD_MS, returns to GUARD
 *   LOW BLOCK / HIGH BLOCK      -> arm moves to the pose and stays until the next move
 *
 * The LEFT controller drives the robot's LEFT arm, RIGHT drives RIGHT.
 * If a controller disconnects, its arm goes back to GUARD.
 *
 * Works with one hand or both. Every counted move happens once, including the same
 * punch thrown twice in a row. Nothing to pair: just power the boards.
 * The two controllers must be set to DIFFERENT hands (type s in a controller's
 * Serial Monitor to switch it).
 *
 * Servo pins, offsets (centre / direction / trim) and poses are the Dec 3 calibration from
 * FIRMWARE/robot/config.h, copied into config.h in this folder. motion.h (also copied from
 * FIRMWARE/robot) plays every move as a smooth, interpolated path and clamps every command to the
 * joint limits and the forbidden zone (forearm into its own plate), so a punch from any pose is safe.
 *
 * How the 4 controller moves map onto the calibrated moves:
 *   STRAIGHT PUNCH -> low punch path   (ends shoulder 72, elbow 10)
 *   HIGH PUNCH     -> high punch path  (ends shoulder 112, elbow 0; from a block it draws back first)
 *   LOW BLOCK      -> guard            (shoulder -30, elbow 128: forearms level at waist height)
 *   HIGH BLOCK     -> block            (shoulder 118, elbow 62: forearm straight up)
 * A punch holds PUNCH_HOLD_MS at full extension, then pulls back to GUARD.
 *
 * PINS (match Wiring Diagram.md): L shoulder 13, L elbow 14, R shoulder 25, R elbow 26.
 * They are set in JOINTS[] in config.h.
 *
 * Wiring (each servo):
 *   signal -> the GPIO in JOINTS[] in config.h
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

#include "config.h"   // servo calibration + poses (from FIRMWARE/robot/config.h)
#include "motion.h"   // interpolated, clamped arm moves (from FIRMWARE/robot/motion.h)

// ============== ROBOT SETTINGS ==============
#define PLAYER_ID      1      // must match the controllers
#define WIFI_CHANNEL   1      // must match the controllers
#define MAX_MOVE_AGE_MS 500   // ignore moves older than this (e.g. after losing signal)
#define LOST_MS        1000   // a controller counts as disconnected after this long silent
#define WARN_PERIOD_MS 5000   // how often to repeat the "same hand" warning
// Punch hold time, speeds and poses are in config.h
// ============================================

// ============== SERVO SETTINGS ==============
#define SERVO_HZ       50     // standard hobby servo refresh rate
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

// One arm per hand (motion.h). Index = Hand.
Arm arms[NUM_HANDS];
int lastUs[NUM_JOINTS] = { -1, -1, -1, -1 };   // last pulse sent to each joint, -1 = never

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

// ============================================================
//                          Servos
// ============================================================
// LEDC channel j for joint j (only used on core 2.x): L shoulder 0, L elbow 1, R shoulder 2, R elbow 3
static void servoAttach(uint8_t j) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(JOINTS[j].pin, SERVO_HZ, PWM_BITS);   // core 3.x picks the channel itself
#else
  ledcSetup(j, SERVO_HZ, PWM_BITS);
  ledcAttachPin(JOINTS[j].pin, j);
#endif
}

// Sends one pulse width (microseconds) to joint j. motion.h has already applied the
// calibration and clamped it to PULSE_MIN_US..PULSE_MAX_US.
static void writeServo(uint8_t j, int us) {
  if (us == lastUs[j]) return;
  lastUs[j] = us;
  uint32_t duty = (uint32_t)us * ((1UL << PWM_BITS) - 1) / (1000000UL / SERVO_HZ);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(JOINTS[j].pin, duty);
#else
  ledcWrite(j, duty);
#endif
}

static void armToGuard(uint8_t hand) {
  arms[hand].setHold(HOLD_GUARD, millis());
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
  Arm &arm = arms[hand];
  uint32_t now = millis();
  bool ignored = false;
  switch (move) {
    case STRAIGHT_PUNCH:
    case HIGH_PUNCH:
      // A punch can't start while this arm's last punch is still out. Once it's out, the arm
      // pulls back to GUARD after PUNCH_HOLD_MS (not back into a block).
      if (arm.punch(move == HIGH_PUNCH ? PUNCH_HIGH : PUNCH_LOW, now)) arm.hold = HOLD_GUARD;
      else ignored = true;
      break;
    case LOW_BLOCK:  arm.setHold(HOLD_GUARD, now); break;   // blocks stay until the next move
    case HIGH_BLOCK: arm.setHold(HOLD_BLOCK, now); break;
  }
  Serial.printf("signal received: %s %s%s\n", HAND_NAMES[hand], MOVE_NAMES[move],
                ignored ? " (ignored: that arm's punch is still out)" : "");
}

// Advances both arms' moves and drives the servos, every SERVO_UPDATE_MS
static void updateArms() {
  static uint32_t lastUpdateMs = 0;
  uint32_t now = millis();
  if (now - lastUpdateMs < SERVO_UPDATE_MS) return;
  lastUpdateMs = now;
  for (int h = 0; h < NUM_HANDS; h++) arms[h].update(now, writeServo);
  for (int h = 0; h < NUM_HANDS; h++) {
    static uint32_t reportedClamps[NUM_HANDS] = {};
    if (arms[h].clampCount != reportedClamps[h]) {   // should never happen for the planned moves
      reportedClamps[h] = arms[h].clampCount;
      Serial.printf("!! %s arm: a command was clamped to the safe range (%lu times so far)\n",
                    HAND_NAMES[h], (unsigned long)arms[h].clampCount);
    }
  }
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

  arms[LEFT_HAND].begin("LEFT", J_LS, J_LE);
  arms[RIGHT_HAND].begin("RIGHT", J_RS, J_RE);
  for (uint8_t j = 0; j < NUM_JOINTS; j++) servoAttach(j);
  for (int h = 0; h < NUM_HANDS; h++) arms[h].update(millis(), writeServo);   // straight to GUARD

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
