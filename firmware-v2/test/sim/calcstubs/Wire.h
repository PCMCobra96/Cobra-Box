#pragma once
#include <cstdint>
struct WireStub {
  void beginTransmission(int) {} int endTransmission(bool = true) { return 2; } size_t write(uint8_t) { return 1; }
  int requestFrom(int, int) { return 0; } int read() { return -1; }
};
static WireStub Wire;
#define OUTPUT 1
#define HIGH 1
#define LOW 0
inline void pinMode(int, int) {}
inline void digitalWrite(int, int) {}
