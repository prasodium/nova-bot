#pragma once
// Minimal host-side stand-in for the parts of the Arduino-ESP32 API that the
// main controller uses. Implemented in sim/firmware_host.cpp.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <string>
#include <algorithm>
using std::isfinite;
using std::min;

typedef std::string String;

#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1
#define CHANGE 3
#define ADC_11db 3
#define IRAM_ATTR
#define constrain(amt, low, high) ((amt) < (low) ? (low) : ((amt) > (high) ? (high) : (amt)))
#define digitalPinToInterrupt(p) (p)

uint32_t millis();
uint32_t micros();
void delay(uint32_t ms);
void pinMode(int pin, int mode);
void digitalWrite(int pin, int level);
int digitalRead(int pin);
void attachInterrupt(int pin, void (*isr)(), int mode);
inline void noInterrupts() {}
inline void interrupts() {}
void ledcSetup(int ch, int freq, int bits);
void ledcAttachPin(int pin, int ch);
void ledcWrite(int ch, int duty);
void analogReadResolution(int bits);
void analogSetPinAttenuation(int pin, int att);
uint32_t analogReadMilliVolts(int pin);

struct HostSerial {            // serial output goes to stderr with SIM_VERBOSE=1
  void begin(int) {}
  void print(const char *s);
  void println(const char *s);
  void printf(const char *fmt, ...);
};
extern HostSerial Serial;
struct HostEsp { void restart() { std::exit(3); } };
extern HostEsp ESP;
