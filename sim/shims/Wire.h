#pragma once
#include <cstdint>
struct HostWire {
  void begin(int, int) {}
  void setClock(int) {}
  void beginTransmission(uint8_t) {}
  int endTransmission() { return 1; }   // the diagnostic scan finds nothing
};
extern HostWire Wire;
