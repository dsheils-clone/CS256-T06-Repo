#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include <strings.h>
#include <stdlib.h>
#include <math.h>
#define INPUT_PULLUP 0x05
#define OUTPUT 0x03
#define LOW 0
#define HIGH 1
uint32_t millis(); uint32_t micros(); void delay(uint32_t);
void pinMode(uint8_t, uint8_t); int digitalRead(uint8_t); void digitalWrite(uint8_t, uint8_t);
struct HardwareSerial {
  void begin(unsigned long) {}
  int available() { return 0; }
  int read() { return -1; }
  size_t println(const char* s = "") { return ::printf("%s\n", s); }
  size_t print(const char* s) { return ::printf("%s", s); }
  size_t printf(const char* f, ...) __attribute__((format(printf, 2, 3)));
};
extern HardwareSerial Serial;
typedef struct { int owner; } portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED {0}
#define portENTER_CRITICAL(m) ((void)(m))
#define portEXIT_CRITICAL(m) ((void)(m))
