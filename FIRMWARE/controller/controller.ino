// controller.ino - Real Steel gesture controller (NodeMCU-32S + GY-521 MPU6050). Arduino IDE, board "ESP32 Dev Module".
// No extra libraries: the MPU6050 is read directly over I2C. Works with ESP32 board package 2.x and 3.x.
//
// Reads the gyro 200x per second, detects guard / high block / high punch / low punch (gesture.h), and sends the result
// to the robot over ESP-NOW 50x per second. Set THIS_HAND, ROBOT_MAC and the FORWARD axis in config.h first.
// Hold the controller still for about a second after switching it on (gyro calibration).

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <string.h>

#include "protocol.h"
#include "config.h"
#include "gesture.h"

// ------------------------------------------------------------------ MPU6050 (raw registers)
const float ACC_LSB_PER_G   = 2048.0f;   // +/-16 g range
const float GYRO_LSB_PER_DPS = 16.4f;    // +/-2000 deg/s range
bool imuOk = false;
float gyroBias[3] = { 0, 0, 0 };

bool imuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

int imuReadByte(uint8_t reg) {
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom((uint8_t)IMU_ADDR, (uint8_t)1) != 1) return -1;
  return Wire.read();
}

// a in g, w in deg/s (bias removed)
bool imuRead(float a[3], float w[3]) {
  Wire.beginTransmission(IMU_ADDR);
  Wire.write(0x3B);                                  // ACCEL_XOUT_H, then accel, temp, gyro
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)IMU_ADDR, (uint8_t)14) != 14) return false;
  int16_t r[7];
  for (int k = 0; k < 7; k++) {
    const uint8_t hi = Wire.read(), lo = Wire.read();
    r[k] = (int16_t)((hi << 8) | lo);
  }
  for (int k = 0; k < 3; k++) {
    a[k] = r[k] / ACC_LSB_PER_G;
    w[k] = r[k + 4] / GYRO_LSB_PER_DPS - gyroBias[k];
  }
  return true;
}

bool imuBegin() {
  Wire.begin(IMU_SDA, IMU_SCL, 400000);
  const int who = imuReadByte(0x75);                 // WHO_AM_I: 0x68 on genuine parts, clones differ (0x70, 0x72, 0x98...)
  if (who < 0) { Serial.println("MPU6050 not answering on I2C - check SDA 21 / SCL 22 / 3V3 / GND"); return false; }
  Serial.printf("MPU6050 WHO_AM_I = 0x%02X\n", who);
  bool ok = imuWrite(0x6B, 0x01);                    // wake up, clock from gyro X
  delay(50);
  ok &= imuWrite(0x1A, 0x02);                        // low-pass filter ~94 Hz
  ok &= imuWrite(0x19, 0x04);                        // sample rate 1 kHz / 5 = 200 Hz
  ok &= imuWrite(0x1B, 0x18);                        // gyro +/-2000 deg/s
  ok &= imuWrite(0x1C, 0x18);                        // accel +/-16 g
  return ok;
}

void calibrateGyro() {
  Serial.println("Hold still - calibrating gyro...");
  float sum[3] = { 0, 0, 0 }, a[3], w[3];
  int n = 0;
  for (int k = 0; k < 200; k++) {
    if (imuRead(a, w)) { for (int i = 0; i < 3; i++) sum[i] += w[i]; n++; }
    delay(5);
  }
  if (n > 0) for (int i = 0; i < 3; i++) gyroBias[i] = sum[i] / n;
  Serial.printf("gyro bias %.1f %.1f %.1f deg/s\n", gyroBias[0], gyroBias[1], gyroBias[2]);
}

// ------------------------------------------------------------------ radio
bool radioOk = false;
CtrlPacket pkt;
uint32_t sendFails = 0;

void radioBegin() {
  WiFi.mode(WIFI_STA);
  esp_wifi_set_channel(RS_WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK) { Serial.println("ESP-NOW init FAILED"); return; }
  esp_now_peer_info_t peer;
  memset(&peer, 0, sizeof(peer));
  memcpy(peer.peer_addr, ROBOT_MAC, 6);
  peer.channel = RS_WIFI_CHANNEL;
  peer.ifidx = WIFI_IF_STA;
  peer.encrypt = false;
  if (esp_now_add_peer(&peer) != ESP_OK) { Serial.println("Could not add the robot as a peer - is ROBOT_MAC set?"); return; }
  radioOk = true;
}

void sendPacket(const GestureDetector& g) {
  pkt.team = RS_TEAM_ID;
  pkt.ver = RS_PROTO_VER;
  pkt.hand = THIS_HAND;
  pkt.hold = g.hold;
  pkt.seq++;
  pkt.punchId = g.punchId;
  pkt.punchType = g.punchType;
  const float p = g.pitchDeg;
  pkt.pitchDeg = (int8_t)(p > 127 ? 127 : (p < -127 ? -127 : p));
  if (radioOk && esp_now_send(ROBOT_MAC, (const uint8_t*)&pkt, sizeof(pkt)) != ESP_OK) sendFails++;
}

// ------------------------------------------------------------------ main
GestureDetector gesture;
uint32_t lastSampleUs = 0, lastSendMs = 0, lastPrintMs = 0, ledOffMs = 0;

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.printf("\nReal Steel controller - %s hand\n", THIS_HAND == HAND_LEFT ? "LEFT" : "RIGHT");
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  imuOk = imuBegin();
  if (imuOk) {
    calibrateGyro();
    float a[3], w[3];
    if (imuRead(a, w)) gesture.begin(a);
  } else {
    for (int k = 0; k < 6; k++) { digitalWrite(LED_PIN, k % 2 == 0); delay(150); }   // 3 blinks = gyro problem
  }
  radioBegin();
  memset(&pkt, 0, sizeof(pkt));
}

void loop() {
  const uint32_t nowUs = micros();
  const uint32_t now = millis();

  if (imuOk && nowUs - lastSampleUs >= SAMPLE_PERIOD_US) {
    lastSampleUs = nowUs;
    float a[3], w[3];
    if (imuRead(a, w)) {
      if (AXIS_FINDER) {
        if (now - lastPrintMs >= 200) {
          lastPrintMs = now;
          Serial.printf("gravity  X %+.2f g   Y %+.2f g   Z %+.2f g\n", a[0], a[1], a[2]);
        }
        return;
      }
      if (gesture.update(a, w, now)) {
        sendPacket(gesture);                               // send the punch right away
        lastSendMs = now;
        digitalWrite(LED_PIN, HIGH);
        ledOffMs = now + 150;
        if (DEBUG_PRINT) Serial.printf(">>> PUNCH %s  (pitch %.0f, fwd %.1f g)\n",
                                       gesture.punchType == PUNCH_HIGH ? "HIGH" : "LOW", gesture.pitchDeg, gesture.fwdG);
      }
    }
  }

  if (now - lastSendMs >= SEND_PERIOD_MS) {               // heartbeat: current hold + last punch counter
    lastSendMs = now;
    sendPacket(gesture);
  }

  if ((int32_t)(now - ledOffMs) >= 0) digitalWrite(LED_PIN, gesture.hold == HOLD_BLOCK ? HIGH : LOW);

  if (DEBUG_PRINT && !AXIS_FINDER && now - lastPrintMs >= 100) {
    lastPrintMs = now;
    Serial.printf("pitch %+4.0f  fwd %+5.2f g  peak %5.2f g  %s  punches %u  send fails %lu\n", gesture.pitchDeg,
                  gesture.fwdG, gesture.peakFwdG, gesture.hold == HOLD_BLOCK ? "BLOCK" : "guard", gesture.punchId,
                  (unsigned long)sendFails);
    gesture.resetPeak();
  }
}
