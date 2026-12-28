// =====================================================================
//  Host build of the main-controller firmware for software safety tests.
//
//  Links the REAL firmware sources (main, motors, encoders, imu, distance,
//  comms) against the shims in sim/shims and a small physics model, then
//  drives setup()/loop() from commands on stdin. Only audio, the OLED and
//  the radio are replaced.
//
//  The vehicle model is approximate (constants below are assumptions, not
//  measurements of a real robot). It is meant for checking control and
//  reflex LOGIC, not for predicting stopping distances.
//
//  Commands (one per line)        Reply (one line of JSON)
//    step <ms>                      state + messages the firmware sent
//    cmd <json>                     (delivered on the next loop)
//    set <key> <value>              see setKey()
// =====================================================================
#include <Adafruit_MPU6050.h>
#include <Arduino.h>
#include <WebSocketsClient.h>
#include <WiFi.h>
#include <Wire.h>

#include <cstdarg>
#include <deque>
#include <iostream>
#include <sstream>
#include <vector>

#include "audio.h"
#include "config.h"
#include "display.h"

void setup();
void loop();

HostSerial Serial;
HostEsp ESP;
HostWire Wire;
HostWiFi WiFi;

namespace {
// ---- vehicle model: ASSUMED values, not measured on hardware ----
const double WHEEL_RADIUS_CM = 2.15, TRACK_CM = 10.0;
const double RPM_AT_FULL_DUTY = 205.0;   // so PWM_MAX_DUTY gives ~100 rpm
const double MOTOR_TAU_S = 0.08;

uint64_t nowUs = 0;
bool booted = false;

struct World {
  double wallCm = 1000;      // wall across the +x axis, measured from the start
  double accelG = 1.0;       // total acceleration the IMU sees
  double tiltDeg = 0;
  bool jammed = false;       // wheels cannot turn
  bool link = true;
  bool imu = true;
} world;

struct Wheel {
  int in1, in2, pwmPin, encA, encB;
  double rpm = 0, tickFrac = 0;
  int phase = 0;
} left{PIN_AIN1, PIN_AIN2, PIN_PWMA, PIN_ENC_LA, PIN_ENC_LB},
  right{PIN_BIN1, PIN_BIN2, PIN_PWMB, PIN_ENC_RA, PIN_ENC_RB};

double x = 0, y = 0, theta = 0, omega = 0;   // cm, rad, rad/s
int pins[64] = {0}, chDuty[16] = {0}, pinCh[64];
void (*isr[64])() = {nullptr};

WebSocketsClient::Handler wsHandler = nullptr;
bool wsUp = false;
std::deque<std::string> inbox;
std::vector<std::string> outbox;

double wheelDuty(const Wheel &w) {   // signed -1..1, as the TB6612 would see it
  if (!pins[PIN_STBY] || pins[w.in1] == pins[w.in2]) return 0;
  double d = chDuty[pinCh[w.pwmPin]] / (double)PWM_MAX;
  return pins[w.in1] ? d : -d;
}

void spin(Wheel &w, double dt) {
  double target = world.jammed ? 0 : wheelDuty(w) * RPM_AT_FULL_DUTY;
  w.rpm = world.jammed ? 0 : w.rpm + (target - w.rpm) * dt / MOTOR_TAU_S;
  w.tickFrac += w.rpm / 60.0 * dt * ENC_TICKS_PER_REV;
  static const int A[4] = {0, 1, 1, 0}, B[4] = {0, 0, 1, 1};
  while (std::fabs(w.tickFrac) >= 1.0) {       // feed real quadrature edges
    int dir = w.tickFrac > 0 ? 1 : -1;
    w.tickFrac -= dir;
    w.phase = (w.phase + dir + 4) % 4;
    int pin = pins[w.encA] != A[w.phase] ? w.encA : w.encB;
    pins[w.encA] = A[w.phase];
    pins[w.encB] = B[w.phase];
    if (isr[pin]) isr[pin]();
  }
}

double frontCm() {           // distance from the front of the robot to the wall
  double c = std::cos(theta), gap = world.wallCm - x;
  if (gap <= 0) return 0;
  return c > 0.05 ? gap / c : 1000;
}

void physics(double dt) {
  spin(left, dt);
  spin(right, dt);
  double k = 2 * M_PI * WHEEL_RADIUS_CM / 60.0;
  double vl = left.rpm * k, vr = right.rpm * k, v = (vl + vr) / 2;
  omega = (vr - vl) / TRACK_CM;
  theta += omega * dt;
  x += v * std::cos(theta) * dt;
  y += v * std::sin(theta) * dt;
}

void advance(uint32_t us) {
  nowUs += us;
  physics(us / 1e6);
}

bool setKey(const std::string &k, double v) {
  if (k == "wall_cm") world.wallCm = x + v;     // relative to where we are now
  else if (k == "accel_g") world.accelG = v;
  else if (k == "tilt_deg") world.tiltDeg = v;
  else if (k == "jammed") world.jammed = v != 0;
  else if (k == "link") world.link = v != 0;
  else if (k == "imu") world.imu = v != 0;      // only meaningful before boot
  else return false;
  return true;
}

void boot() {
  if (booted) return;
  booted = true;
  setup();
}

void reply() {
  std::ostringstream o;
  o << "{\"t_ms\":" << nowUs / 1000 << ",\"duty_l\":" << wheelDuty(left)
    << ",\"duty_r\":" << wheelDuty(right) << ",\"rpm_l\":" << left.rpm
    << ",\"rpm_r\":" << right.rpm << ",\"x_cm\":" << x << ",\"y_cm\":" << y
    << ",\"heading_deg\":" << theta * 180 / M_PI << ",\"front_cm\":" << frontCm()
    << ",\"sent\":[";
  for (size_t i = 0; i < outbox.size(); i++) o << (i ? "," : "") << outbox[i];
  o << "]}";
  outbox.clear();
  std::cout << o.str() << std::endl;
}
}  // namespace

// ---------------------------------------------------------------- Arduino API
uint32_t millis() { return (uint32_t)(nowUs / 1000); }
uint32_t micros() { return (uint32_t)nowUs; }
void delay(uint32_t ms) { for (uint32_t i = 0; i < ms; i++) advance(1000); }
void pinMode(int, int) {}
void digitalWrite(int pin, int level) { pins[pin] = level; }
int digitalRead(int pin) { return pins[pin]; }
void attachInterrupt(int pin, void (*fn)(), int) { isr[pin] = fn; }
void ledcSetup(int, int, int) {}
void ledcAttachPin(int pin, int ch) { pinCh[pin] = ch; }
void ledcWrite(int ch, int duty) { chDuty[ch] = duty; }
void analogReadResolution(int) {}
void analogSetPinAttenuation(int, int) {}
uint32_t analogReadMilliVolts(int) {   // inverse of the curve in distance.cpp
  double d = std::fmax(frontCm(), 3.0);
  return (uint32_t)(1000.0 * std::pow(12.08 / d, 1.0 / 1.058));
}
static bool verbose() { static bool v = std::getenv("SIM_VERBOSE") != nullptr; return v; }
void HostSerial::print(const char *s) { if (verbose()) std::fputs(s, stderr); }
void HostSerial::println(const char *s) { if (verbose()) std::fprintf(stderr, "%s\n", s); }
void HostSerial::printf(const char *fmt, ...) {
  if (!verbose()) return;
  va_list a; va_start(a, fmt); std::vfprintf(stderr, fmt, a); va_end(a);
}

// ---------------------------------------------------------------- IMU
bool Adafruit_MPU6050::begin(int) { return world.imu; }
void Adafruit_MPU6050::getEvent(sensors_event_t *a, sensors_event_t *g, sensors_event_t *) {
  double t = world.tiltDeg * M_PI / 180, m = world.accelG * 9.80665;
  a->acceleration.x = (float)(m * std::sin(t));
  a->acceleration.y = 0;
  a->acceleration.z = (float)(m * std::cos(t));
  g->gyro.z = (float)omega;
}

// ---------------------------------------------------------------- WebSocket
void WebSocketsClient::onEvent(Handler h) { wsHandler = h; }
void WebSocketsClient::loop() {
  if (world.link != wsUp) {
    wsUp = world.link;
    wsHandler(wsUp ? WStype_CONNECTED : WStype_DISCONNECTED, nullptr, 0);
  }
  while (wsUp && !inbox.empty()) {
    std::string m = inbox.front();
    inbox.pop_front();
    wsHandler(WStype_TEXT, (uint8_t *)&m[0], m.size());
  }
}
void WebSocketsClient::sendTXT(String &s) { outbox.push_back(s); }

// ---------------------------------------------------------------- audio / OLED (not simulated)
void audio::beginOutput() {}
void audio::beginInput() {}
void audio::beep(int, int) {}
void audio::dizzySound() {}
void audio::snoreSound() {}
size_t audio::queuePCM16(const uint8_t *, size_t n) { return n; }
bool audio::isPlaying() { return false; }
size_t audio::readMic(int16_t *, size_t) { return 0; }
bool display::begin() { return true; }
void display::showBoot(const char *, const char *) {}
void display::showFace(Mood, bool, bool) {}
display::Mood display::moodFromName(const char *) { return Mood::NEUTRAL; }

int main() {
  std::string line;
  while (std::getline(std::cin, line)) {
    std::istringstream in(line);
    std::string op;
    in >> op;
    if (op == "step") {
      boot();
      int ms = 0;
      in >> ms;
      for (int i = 0; i < ms; i++) { loop(); advance(1000); }
      reply();
    } else if (op == "cmd") {
      if (world.link) inbox.push_back(line.substr(4));   // lost while the link is down
    } else if (op == "set") {
      std::string k;
      double v = 0;
      in >> k >> v;
      if (!setKey(k, v)) { std::cerr << "unknown key: " << k << "\n"; return 2; }
    } else if (!op.empty()) {
      std::cerr << "unknown command: " << op << "\n";
      return 2;
    }
  }
  return 0;
}
