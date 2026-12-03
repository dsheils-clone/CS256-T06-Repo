#pragma once
#include <stdint.h>
#include <stddef.h>
struct TwoWire {
  bool begin(int sda, int scl, uint32_t freq = 0);
  void beginTransmission(uint16_t addr);
  size_t write(uint8_t b);
  uint8_t endTransmission(bool stop = true);
  uint8_t requestFrom(uint8_t addr, uint8_t n);
  int read();
};
extern TwoWire Wire;
