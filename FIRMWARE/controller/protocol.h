// protocol.h - the radio packet shared by the robot and the controllers.
// KEEP THIS FILE IDENTICAL in robot/ and controller/ (Arduino IDE can't share one file between sketches).
#pragma once
#include <stdint.h>

#define RS_TEAM_ID   0x5A   // any byte; the robot ignores packets without it. Change it if another team uses 0x5A.
#define RS_PROTO_VER 1      // bump if CtrlPacket changes, and reflash everything
#define RS_WIFI_CHANNEL 1   // robot and controllers must use the same Wi-Fi channel (1-13)

enum Hand : uint8_t { HAND_LEFT = 0, HAND_RIGHT = 1 };

// What the arm should do while no punch is running (the controller decides this from its tilt).
enum Hold : uint8_t { HOLD_GUARD = 0, HOLD_BLOCK = 1 };

enum PunchType : uint8_t { PUNCH_HIGH = 0, PUNCH_LOW = 1 };

// Each controller sends one of these about 50 times a second, even when nothing changes.
// Punches are sent as a counter (punchId): the robot starts a punch whenever the counter changes.
// So a lost packet never loses a punch - the next packet carries the same counter.
struct __attribute__((packed)) CtrlPacket {
  uint8_t  team;       // RS_TEAM_ID
  uint8_t  ver;        // RS_PROTO_VER
  uint8_t  hand;       // Hand
  uint8_t  hold;       // Hold
  uint16_t seq;        // +1 every packet (lets the robot count lost packets)
  uint16_t punchId;    // +1 for every detected punch
  uint8_t  punchType;  // PunchType of the most recent punch
  int8_t   pitchDeg;   // controller pitch, for debugging on the robot's serial monitor
};
