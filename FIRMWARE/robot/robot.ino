// robot.ino - Real Steel robot (NodeMCU-32S). Arduino IDE, board "ESP32 Dev Module" (or "NodeMCU-32S").
// Library: ESP32Servo (Library Manager). Works with ESP32 board package 2.x and 3.x.
//
// What it does:
//  - listens for the two controllers over ESP-NOW (each controller drives one arm: guard / high block / punches)
//  - plays punches as interpolated moves, auto-retracts after each punch, clamps every command to the safe range
//  - hit switch on the chest plate: counts the hit, both arms flinch, commands ignored for FLINCH_LOCKOUT_MS
//  - Serial Monitor console (115200, "Newline") for calibration and testing without controllers - type "help"
//
// Calibration: type "help" in the Serial Monitor. "config" prints JOINTS[]: paste it into config.h here
// and into hand_controller_4/hand_controller_4/robot_receiver/config.h.

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_idf_version.h>
#include <ESP32Servo.h>
#include <string.h>
#include <stdlib.h>

#include "protocol.h"
#include "config.h"
#include "motion.h"

// ------------------------------------------------------------------ servos
Servo servos[NUM_JOINTS];
bool  servosOn = false;
bool  manualJoint[NUM_JOINTS] = { false, false, false, false };   // "us" command takes a joint over until "auto"
int   lastUs[NUM_JOINTS] = { 1500, 1500, 1500, 1500 };

void writeServo(uint8_t j, int us) {
  if (manualJoint[j]) return;
  lastUs[j] = us;
  if (servosOn) servos[j].writeMicroseconds(us);
}

void servosAttach() {
  if (servosOn) return;
  for (uint8_t j = 0; j < NUM_JOINTS; j++) {
    servos[j].setPeriodHertz(50);
    servos[j].attach(JOINTS[j].pin, 500, 2500);
    servos[j].writeMicroseconds(lastUs[j]);
  }
  servosOn = true;
}

void servosDetach() {
  for (uint8_t j = 0; j < NUM_JOINTS; j++) servos[j].detach();
  servosOn = false;
}

// ------------------------------------------------------------------ arms
Arm arms[2];   // index = Hand (HAND_LEFT, HAND_RIGHT)

// ------------------------------------------------------------------ radio (ESP-NOW)
struct Link {
  CtrlPacket pkt;
  volatile bool fresh = false;
  uint32_t lastMs = 0;
  uint32_t received = 0, lost = 0;
  bool seen = false;          // got at least one packet since boot
  uint16_t lastSeq = 0, lastPunchId = 0;
};
Link links[2];
portMUX_TYPE radioMux = portMUX_INITIALIZER_UNLOCKED;
bool radioEnabled = true;
bool verbose = true;
uint32_t badPackets = 0;

// Runs in the Wi-Fi task: copy the packet and get out.
static void handlePacket(const uint8_t* data, int len) {
  if (len != (int)sizeof(CtrlPacket)) { badPackets++; return; }
  CtrlPacket p;
  memcpy(&p, data, sizeof(p));
  if (p.team != RS_TEAM_ID || p.ver != RS_PROTO_VER || p.hand > HAND_RIGHT) { badPackets++; return; }
  portENTER_CRITICAL(&radioMux);
  links[p.hand].pkt = p;
  links[p.hand].fresh = true;
  portEXIT_CRITICAL(&radioMux);
}

#if ESP_IDF_VERSION_MAJOR >= 5     // ESP32 board package 3.x
void onRecv(const esp_now_recv_info_t* info, const uint8_t* data, int len) { (void)info; handlePacket(data, len); }
#else                              // ESP32 board package 2.x
void onRecv(const uint8_t* mac, const uint8_t* data, int len) { (void)mac; handlePacket(data, len); }
#endif

void printMac() {
  uint8_t m[6];
  esp_wifi_get_mac(WIFI_IF_STA, m);
  Serial.printf("Robot MAC: %02X:%02X:%02X:%02X:%02X:%02X\n", m[0], m[1], m[2], m[3], m[4], m[5]);
  Serial.printf("  for the controller:  ROBOT_MAC[6] = { 0x%02X, 0x%02X, 0x%02X, 0x%02X, 0x%02X, 0x%02X };\n",
                m[0], m[1], m[2], m[3], m[4], m[5]);
}

void radioBegin() {
  WiFi.mode(WIFI_STA);
  esp_wifi_set_channel(RS_WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK) { Serial.println("ESP-NOW init FAILED - radio off"); return; }
  esp_now_register_recv_cb(onRecv);
}

// ------------------------------------------------------------------ game state
uint32_t hits = 0;
uint32_t lockoutUntil = 0;
bool hitRaw = false, hitStable = false;
uint32_t hitChangedMs = 0, lastHitMs = 0;

static bool lockedOut(uint32_t now) { return (int32_t)(now - lockoutUntil) < 0; }

// ------------------------------------------------------------------ stand-alone demo loop (DEMO_LOOP / "demo on")
// Uses the normal arm API (setHold / punch), so every move is planned and clamped exactly like a controller's.
enum DemoAct : uint8_t { D_GUARD, D_BLOCK, D_L_HIGH, D_R_LOW };
struct DemoStep { DemoAct act; uint16_t waitMs; };   // do act, then wait before the next step
static const DemoStep DEMO_STEPS[] = { { D_GUARD, 1500 }, { D_BLOCK, 1500 }, { D_L_HIGH, 1500 }, { D_R_LOW, 1500 }, { D_GUARD, 3000 } };
static const uint8_t DEMO_N = sizeof(DEMO_STEPS) / sizeof(DEMO_STEPS[0]);
bool demoOn = DEMO_LOOP;
uint8_t demoIdx = 0;
uint32_t demoNextMs = 1000;   // first step 1 s after boot

void pollDemo(uint32_t now) {
  if (!demoOn || !servosOn || lockedOut(now) || (int32_t)(now - demoNextMs) < 0) return;   // a hit pauses it
  const DemoStep& s = DEMO_STEPS[demoIdx];
  switch (s.act) {
    case D_GUARD:  arms[HAND_LEFT].setHold(HOLD_GUARD, now); arms[HAND_RIGHT].setHold(HOLD_GUARD, now); break;
    case D_BLOCK:  arms[HAND_LEFT].setHold(HOLD_BLOCK, now); arms[HAND_RIGHT].setHold(HOLD_BLOCK, now); break;
    case D_L_HIGH: arms[HAND_LEFT].punch(PUNCH_HIGH, now); break;
    case D_R_LOW:  arms[HAND_RIGHT].punch(PUNCH_LOW, now); break;
  }
  demoNextMs = now + s.waitMs;
  demoIdx = (uint8_t)((demoIdx + 1) % DEMO_N);
}

void onHit(uint32_t now) {
  hits++;
  lockoutUntil = now + FLINCH_LOCKOUT_MS;
  arms[HAND_LEFT].flinch(now);
  arms[HAND_RIGHT].flinch(now);
  Serial.printf("HIT! total %lu\n", (unsigned long)hits);
}

void pollHitSwitch(uint32_t now) {
  const bool raw = digitalRead(PIN_HIT) == LOW;
  if (raw != hitRaw) { hitRaw = raw; hitChangedMs = now; }
  if (raw != hitStable && now - hitChangedMs >= HIT_DEBOUNCE_MS) {
    hitStable = raw;
    if (hitStable && now - lastHitMs >= HIT_MIN_GAP_MS) { lastHitMs = now; onHit(now); }
  }
}

void pollRadio(uint32_t now) {
  for (uint8_t h = 0; h < 2; h++) {
    Link& L = links[h];
    if (L.fresh) {
      CtrlPacket p;
      portENTER_CRITICAL(&radioMux);
      p = L.pkt;
      L.fresh = false;
      portEXIT_CRITICAL(&radioMux);

      if (L.seen) {
        const uint16_t gap = (uint16_t)(p.seq - L.lastSeq);
        if (gap > 1 && gap < 1000) L.lost += gap - 1;
      }
      L.lastSeq = p.seq;
      L.lastMs = now;
      L.received++;

      const bool newPunch = L.seen && p.punchId != L.lastPunchId;   // first packet after boot never fires a punch
      L.lastPunchId = p.punchId;
      if (!L.seen) {
        L.seen = true;
        Serial.printf("%s controller connected\n", h == HAND_LEFT ? "LEFT" : "RIGHT");
      }
      if (!radioEnabled || lockedOut(now)) continue;   // punches during a flinch are dropped, not saved for later

      arms[h].setHold((Hold)p.hold, now);
      if (newPunch) {
        const bool started = arms[h].punch((PunchType)p.punchType, now);
        if (verbose)
          Serial.printf("%s punch %s (pitch %d)%s\n", h == HAND_LEFT ? "LEFT" : "RIGHT",
                        p.punchType == PUNCH_HIGH ? "HIGH" : "LOW", p.pitchDeg, started ? "" : " - ignored, arm busy");
      }
    } else if (L.seen && now - L.lastMs > LINK_TIMEOUT_MS && arms[h].hold != HOLD_GUARD) {
      arms[h].setHold(HOLD_GUARD, now);   // controller went quiet: drop to guard
      Serial.printf("%s controller lost - guard\n", h == HAND_LEFT ? "LEFT" : "RIGHT");
    }
  }
}

// ------------------------------------------------------------------ console
// Commands (Serial Monitor, 115200, line ending "Newline"):
//   help | status | mac | on | off | config
//   center                  every joint to 1500 us (where the horns were fitted) - the safe first pose for calibration
//   us <joint> <pulse>      raw pulse to one joint (takes it over from the motion code until "auto")
//   auto                    hand all joints back to the motion code
//   deg <joint> <angle>     move one joint to an angle (limits + forbidden zone still apply)
//   trim <joint> <us>       set a joint's trim (live; "config" prints the table to paste into config.h)
//   dir <joint> <1|-1>      set a joint's direction
//   pose <l|r|b> <guard|block>
//   punch <l|r> <high|low>
//   hit                     pretend the plate was hit
//   radio <on|off>          ignore / obey the controllers
//   demo <on|off>           stand-alone show reel (see DEMO_LOOP in config.h); on ignores the controllers
//   verbose <on|off>
// <joint> = 0..3 or ls / le / rs / re
char line[64];
uint8_t lineLen = 0;

int parseJoint(const char* s) {
  if (!s) return -1;
  if (!strcasecmp(s, "ls")) return J_LS;
  if (!strcasecmp(s, "le")) return J_LE;
  if (!strcasecmp(s, "rs")) return J_RS;
  if (!strcasecmp(s, "re")) return J_RE;
  if (s[0] >= '0' && s[0] <= '3' && s[1] == 0) return s[0] - '0';
  return -1;
}

int parseArms(const char* s) {   // bit 0 = left, bit 1 = right
  if (!s) return 0;
  if (s[0] == 'l' || s[0] == 'L') return 1;
  if (s[0] == 'r' || s[0] == 'R') return 2;
  if (s[0] == 'b' || s[0] == 'B') return 3;
  return 0;
}

Arm& armOf(int j) { return (j == J_LS || j == J_LE) ? arms[HAND_LEFT] : arms[HAND_RIGHT]; }

void printConfig() {
  Serial.println("// paste over JOINTS[] in config.h:");
  for (uint8_t j = 0; j < NUM_JOINTS; j++) {
    const JointCfg& c = JOINTS[j];
    Serial.printf("  { \"%s\", %u, %.1ff, %+d, %d, %.1ff, %.1ff },\n", c.name, (unsigned)c.pin, c.centerDeg, c.dir, c.trimUs, c.minDeg, c.maxDeg);
  }
}

void printStatus(uint32_t now) {
  Serial.printf("servos %s, radio %s, hits %lu, bad packets %lu%s\n", servosOn ? "ON" : "limp", radioEnabled ? "on" : "IGNORED",
                (unsigned long)hits, (unsigned long)badPackets, lockedOut(now) ? ", LOCKED OUT" : "");
  for (uint8_t h = 0; h < 2; h++) {
    const Link& L = links[h];
    const Arm& a = arms[h];
    Serial.printf("  %s arm: (%.0f, %.0f) mode %d hold %s clamps %lu | controller: ", h == HAND_LEFT ? "LEFT " : "RIGHT",
                  a.cur.sh, a.cur.el, (int)a.mode, a.hold == HOLD_BLOCK ? "BLOCK" : "guard", (unsigned long)a.clampCount);
    if (!L.seen) Serial.println("never heard");
    else Serial.printf("last %lu ms ago, %lu packets, %lu lost, pitch %d\n", (unsigned long)(now - L.lastMs),
                       (unsigned long)L.received, (unsigned long)L.lost, L.pkt.pitchDeg);
  }
  for (uint8_t j = 0; j < NUM_JOINTS; j++)
    Serial.printf("  %-10s pin %2u  %4d us%s\n", JOINTS[j].name, (unsigned)JOINTS[j].pin, lastUs[j], manualJoint[j] ? "  (manual)" : "");
}

void runCommand(char* s, uint32_t now) {
  char* cmd = strtok(s, " \t");
  if (!cmd) return;
  char* a1 = strtok(nullptr, " \t");
  char* a2 = strtok(nullptr, " \t");

  if (!strcasecmp(cmd, "help")) {
    Serial.println("help status mac on off config center auto hit | us <j> <pulse> | deg <j> <angle> | trim <j> <us> | dir <j> <1|-1>");
    Serial.println("pose <l|r|b> <guard|block> | punch <l|r> <high|low> | radio <on|off> | demo <on|off> | verbose <on|off>   (j = ls le rs re)");
  } else if (!strcasecmp(cmd, "status")) printStatus(now);
  else if (!strcasecmp(cmd, "mac")) printMac();
  else if (!strcasecmp(cmd, "on")) { servosAttach(); Serial.println("servos ON"); }
  else if (!strcasecmp(cmd, "off")) { servosDetach(); Serial.println("servos limp"); }
  else if (!strcasecmp(cmd, "config")) printConfig();
  else if (!strcasecmp(cmd, "auto")) { for (uint8_t j = 0; j < NUM_JOINTS; j++) manualJoint[j] = false; Serial.println("all joints automatic"); }
  else if (!strcasecmp(cmd, "hit")) onHit(now);
  else if (!strcasecmp(cmd, "center")) {   // every joint to 1500 us = the pose the horns were fitted at
    for (uint8_t j = 0; j < NUM_JOINTS; j++) { manualJoint[j] = true; lastUs[j] = 1500; if (servosOn) servos[j].writeMicroseconds(1500); }
    Serial.println("all joints 1500 us (manual) - type 'on' if the servos are limp");
  }
  else if (!strcasecmp(cmd, "us")) {
    const int j = parseJoint(a1);
    if (j < 0 || !a2) { Serial.println("usage: us <ls|le|rs|re> <pulse>"); return; }
    const int us = (int)clampf((float)atoi(a2), (float)PULSE_MIN_US, (float)PULSE_MAX_US);
    manualJoint[j] = true;
    lastUs[j] = us;
    if (servosOn) servos[j].writeMicroseconds(us);
    Serial.printf("%s -> %d us (manual; 'auto' to release)\n", JOINTS[j].name, us);
  } else if (!strcasecmp(cmd, "deg")) {
    const int j = parseJoint(a1);
    if (j < 0 || !a2) { Serial.println("usage: deg <ls|le|rs|re> <angle>"); return; }
    manualJoint[j] = false;
    Arm& a = armOf(j);
    Pose p = a.cur;
    if (j == J_LS || j == J_RS) p.sh = atof(a2); else p.el = atof(a2);
    a.setDirect(p);
    Serial.printf("%s arm now (%.0f, %.0f)\n", a.name, a.cur.sh, a.cur.el);
  } else if (!strcasecmp(cmd, "trim")) {
    const int j = parseJoint(a1);
    if (j < 0 || !a2) { Serial.println("usage: trim <ls|le|rs|re> <us>"); return; }
    JOINTS[j].trimUs = (int16_t)atoi(a2);
    Serial.printf("%s trim %d us\n", JOINTS[j].name, JOINTS[j].trimUs);
  } else if (!strcasecmp(cmd, "dir")) {
    const int j = parseJoint(a1);
    if (j < 0 || !a2) { Serial.println("usage: dir <ls|le|rs|re> <1|-1>"); return; }
    JOINTS[j].dir = atoi(a2) < 0 ? -1 : 1;
    Serial.printf("%s dir %+d\n", JOINTS[j].name, JOINTS[j].dir);
  } else if (!strcasecmp(cmd, "pose")) {
    const int m = parseArms(a1);
    if (!m || !a2) { Serial.println("usage: pose <l|r|b> <guard|block>"); return; }
    const Hold h = (a2[0] == 'b' || a2[0] == 'B') ? HOLD_BLOCK : HOLD_GUARD;
    if (m & 1) arms[HAND_LEFT].setHold(h, now);
    if (m & 2) arms[HAND_RIGHT].setHold(h, now);
  } else if (!strcasecmp(cmd, "punch")) {
    const int m = parseArms(a1);
    if (!m || !a2) { Serial.println("usage: punch <l|r> <high|low>"); return; }
    const PunchType t = (a2[0] == 'h' || a2[0] == 'H') ? PUNCH_HIGH : PUNCH_LOW;
    if (m & 1) arms[HAND_LEFT].punch(t, now);
    if (m & 2) arms[HAND_RIGHT].punch(t, now);
  } else if (!strcasecmp(cmd, "radio")) {
    radioEnabled = a1 && !strcasecmp(a1, "on");
    Serial.printf("radio commands %s\n", radioEnabled ? "obeyed" : "IGNORED");
  } else if (!strcasecmp(cmd, "demo")) {
    demoOn = a1 && !strcasecmp(a1, "on");
    radioEnabled = !demoOn;
    demoIdx = 0; demoNextMs = now;
    if (!demoOn) { arms[HAND_LEFT].setHold(HOLD_GUARD, now); arms[HAND_RIGHT].setHold(HOLD_GUARD, now); }
    Serial.printf("demo loop %s (radio %s)\n", demoOn ? "ON" : "off", radioEnabled ? "obeyed" : "IGNORED");
  } else if (!strcasecmp(cmd, "verbose")) {
    verbose = a1 && !strcasecmp(a1, "on");
  } else {
    Serial.println("unknown command - type help");
  }
}

void pollConsole(uint32_t now) {
  while (Serial.available() > 0) {
    const char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      line[lineLen] = 0;
      runCommand(line, now);
      lineLen = 0;
    } else if (lineLen < sizeof(line) - 1) {
      line[lineLen++] = c;
    }
  }
}

// ------------------------------------------------------------------ main
uint32_t lastServoMs = 0;

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("\nReal Steel robot - type 'help'");

  pinMode(PIN_HIT, INPUT_PULLUP);
  arms[HAND_LEFT].begin("LEFT", J_LS, J_LE);
  arms[HAND_RIGHT].begin("RIGHT", J_RS, J_RE);
  arms[HAND_LEFT].update(millis(), writeServo);    // fills lastUs[] with the guard pose
  arms[HAND_RIGHT].update(millis(), writeServo);

  radioBegin();
  printMac();

  if (demoOn) { radioEnabled = false; Serial.println("DEMO_LOOP: running the show reel, controllers ignored. 'demo off' stops it."); }
  if (START_LIMP) Serial.println("Servos are LIMP (START_LIMP). Type 'on' to power them.");
  else servosAttach();
}

void loop() {
  const uint32_t now = millis();
  pollConsole(now);
  pollRadio(now);
  pollHitSwitch(now);
  pollDemo(now);
  if (now - lastServoMs >= SERVO_UPDATE_MS) {
    lastServoMs = now;
    arms[HAND_LEFT].update(now, writeServo);
    arms[HAND_RIGHT].update(now, writeServo);
  }
}
