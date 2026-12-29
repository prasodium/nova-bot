// Jumping quadruped: Arduino UNO Q + PCA9685 servo driver + MPU6050.
// Edit config.h, not this file. Type "help" in the Serial Monitor for the commands.
#include <Arduino_RouterBridge.h>
#include <Wire.h>
#include "config.h"
#include "robot_core.h"

using namespace quad;

const uint8_t PCA_ADDR = 0x40, MPU_ADDR = 0x68;
const char *const LEG_NAME[4] = {"fr", "fl", "rr", "rl"};
const char *const JOINT_NAME[3] = {"roll", "hip", "knee"};

// ---------------------------------------------------------------------------
// Shared between the motion task and the commands. Guarded by `lock`.
// ---------------------------------------------------------------------------
enum Mode : uint8_t { IDLE, BENCH, CENTRE, LIVE };
struct k_mutex lock;
struct Guard { Guard() { k_mutex_lock(&lock, K_FOREVER); } ~Guard() { k_mutex_unlock(&lock); } };

Robot robot;
Mode mode = IDLE;
int8_t servoSign[12];
float trimDeg[12];
int imuTurn = IMU_TURN;
float levelX = IMU_LEVEL_X, levelY = IMU_LEVEL_Y;

float benchAngle[12], benchTarget[12];
bool benchOn[12];
bool benchBlocked = false;
int centreChannel = -1;

float boardAcc[3] = {0, 0, 1};
bool sensorOk = false, driverOk = false, sensorLost = false;
uint32_t worstMs = 0, i2cErrors = 0;

// ---------------------------------------------------------------------------
// Chips
// ---------------------------------------------------------------------------
bool writeReg(uint8_t dev, uint8_t reg, uint8_t value) {
  Wire.beginTransmission(dev);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool startDriver() {
  bool ok = writeReg(PCA_ADDR, 0xFD, 0x10);   // every output off
  ok &= writeReg(PCA_ADDR, 0x00, 0x10);       // sleep, to set the speed
  ok &= writeReg(PCA_ADDR, 0xFE, 121);        // 50 Hz from its 25 MHz clock
  ok &= writeReg(PCA_ADDR, 0x00, 0x20);       // wake, step through registers by itself
  k_msleep(1);
  ok &= writeReg(PCA_ADDR, 0x01, 0x04);
  return ok;
}

bool startSensor() {
  bool ok = writeReg(MPU_ADDR, 0x6B, 0x01);   // wake
  ok &= writeReg(MPU_ADDR, 0x1A, 0x03);       // smooth out vibration above 44 Hz
  ok &= writeReg(MPU_ADDR, 0x1B, 0x10);       // gyro up to 1000 deg/s
  ok &= writeReg(MPU_ADDR, 0x1C, 0x08);       // accelerometer up to 4 g
  return ok;
}

bool readSensor(float acc[3], float gyro[3]) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write((uint8_t)0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, (size_t)14) != 14) return false;
  int16_t v[7];
  for (int i = 0; i < 7; i++) { int hi = Wire.read(); v[i] = (int16_t)((hi << 8) | Wire.read()); }
  for (int i = 0; i < 3; i++) { acc[i] = v[i] / 8192.0f; gyro[i] = v[4 + i] / 32.8f; }
  return true;
}

// Sensor board axes to body axes: quarter turns, then the small level correction.
void toBody(const float in[3], float out[3], int turn, float lx, float ly) {
  float x = in[0], y = in[1], z = in[2];
  for (int i = 0; i < (turn & 3); i++) { float t = x; x = -y; y = t; }
  out[0] = x - lx * z; out[1] = y - ly * z; out[2] = z + lx * x + ly * y;
}

// us < 0 means no pulse: the servo goes soft.
bool writeServos(const float us[16]) {
  bool ok = true;
  for (int block = 0; block < 4; block++) {
    Wire.beginTransmission(PCA_ADDR);
    Wire.write((uint8_t)(0x06 + 16 * block));
    for (int c = 4 * block; c < 4 * block + 4; c++) {
      int ticks = us[c] < 0 ? 0x1000 : (int)(us[c] * 4096.0f / 20000.0f + 0.5f);
      Wire.write((uint8_t)0); Wire.write((uint8_t)0);
      Wire.write((uint8_t)(ticks & 0xFF)); Wire.write((uint8_t)(ticks >> 8));
    }
    ok &= Wire.endTransmission() == 0;
  }
  return ok;
}

// ---------------------------------------------------------------------------
// Motion task: every 10 ms, whatever the Serial Monitor is doing
// ---------------------------------------------------------------------------
void moveBench() {
  float next[12];
  for (int i = 0; i < 12; i++) next[i] = benchAngle[i] + clampf(benchTarget[i] - benchAngle[i], -0.4f, 0.4f);  // 40 deg/s
  if (legsClear(next)) memcpy(benchAngle, next, sizeof next);
  else { memcpy(benchTarget, benchAngle, sizeof benchAngle); benchBlocked = true; }
}

void motionTask(void *, void *, void *) {
  uint32_t next = k_uptime_get_32(), onSince = 0;
  int missed = 0, retry = 0;
  bool wasOn = false;
  while (true) {
    uint32_t begun = k_uptime_get_32();
    float acc[3], gyro[3], a[3], g[3], us[16];
    bool got = sensorOk && readSensor(acc, gyro);
    missed = got ? 0 : missed + 1;
    for (int c = 0; c < 16; c++) us[c] = -1;
    {
      Guard hold;
      if (got) {
        memcpy(boardAcc, acc, sizeof acc);
        toBody(acc, a, imuTurn, levelX, levelY);
        toBody(gyro, g, imuTurn, levelX, levelY);
        robot.step(a, g);
      } else if (sensorOk) {
        i2cErrors++;
      }
      // Without its sense of balance, going soft is better than guessing.
      if (missed > 10 && mode == LIVE) { robot.stop(); mode = IDLE; sensorLost = true; }
      if (mode == BENCH) moveBench();
      if (mode == CENTRE && centreChannel >= 0) us[centreChannel] = 1500;

      // Wake the servos one after another, so that they don't all pull current at once.
      bool on = mode == LIVE && robot.powered;
      if (on && !wasOn) onSince = begun;
      wasOn = on;
      for (int i = 0; i < 12; i++) {
        bool live = on && begun - onSince >= 60u * i;
        if (live || (mode == BENCH && benchOn[i]))
          us[SERVO_CHANNEL[i]] = pulse(live ? robot.angle[i] : benchAngle[i], SERVO_MIDDLE[i], trimDeg[i],
                                       servoSign[i], US_PER_DEG, US_MIN, US_MAX);
      }
    }
    if (driverOk && !writeServos(us)) { Guard hold; i2cErrors++; }
    if ((missed > 10 || !driverOk) && ++retry >= 100) {  // look for lost chips once a second
      retry = 0;
      if (!driverOk) driverOk = startDriver();
      sensorOk = startSensor();
    }
    uint32_t took = k_uptime_get_32() - begun;
    if (took > worstMs) worstMs = took;
    next += 10;
    int32_t wait = (int32_t)(next - k_uptime_get_32());
    if (wait < 1) { next = k_uptime_get_32() + 1; wait = 1; }
    k_msleep(wait);
  }
}

struct k_thread motionThread;

// ---------------------------------------------------------------------------
// Commands
// ---------------------------------------------------------------------------
void say(const char *text) { Monitor.println(text); }

// One decimal place, without relying on printf for fractions.
String num(float v) {
  long t = lroundf(fabsf(v) * 10);
  return String(v < 0 && t ? "-" : "") + String(t / 10) + "." + String(t % 10);
}
String num3(float v) {
  long t = lroundf(fabsf(v) * 1000);
  String f = String(t % 1000);
  while (f.length() < 3) f = "0" + f;
  return String(v < 0 && t ? "-" : "") + String(t / 1000) + "." + f;
}

void help() {
  say("BENCH, feet off the ground:");
  say("  centre 0..14        hold one servo channel at its middle, to fit its horn");
  say("  pose                move all legs to the standing shape");
  say("  set fr knee 90      move one joint   (fr fl rr rl / roll hip knee)");
  say("  trim fr knee 3      add degrees until the real joint matches");
  say("  flip fr knee        reverse a joint that moves the wrong way");
  say("  imu                 find how the motion sensor sits");
  say("  show                print the lines to paste into config.h");
  say("LIVE, on the floor, after CALIBRATED is true:");
  say("  start               stand up; it now gets up by itself after a fall");
  say("  go | back | left | right  [seconds, up to 10]");
  say("  bow | sit | sway | hop | roll");
  say("  stop                stop walking");
  say("ANY TIME:  off (or x) = servos soft      status      help");
}

int findName(const String &s, const char *const *names, int n) {
  for (int i = 0; i < n; i++) if (s == names[i]) return i;
  return -1;
}

void show() {
  String signs, trims;
  int turn; float lx, ly;
  {
    Guard hold;
    for (int i = 0; i < 12; i++) {
      String gap = i == 11 ? "" : i % 3 == 2 ? ",   " : ", ";
      signs += String((int)servoSign[i]) + gap;
      trims += num(trimDeg[i]) + "f" + gap;
    }
    turn = imuTurn; lx = levelX; ly = levelY;
  }
  say("Paste over the same lines in config.h:");
  Monitor.println("static const int8_t SERVO_SIGN[12] = {" + signs + "};");
  Monitor.println("static const float SERVO_TRIM[12] = {" + trims + "};");
  Monitor.println("#define IMU_TURN " + String(turn));
  Monitor.println("#define IMU_LEVEL_X " + num3(lx) + "f");
  Monitor.println("#define IMU_LEVEL_Y " + num3(ly) + "f");
}

void status() {
  String s;
  {
    Guard hold;
    s = String("State: ") + stateName(robot.state) + "   lean " + num(robot.lean()) + " deg   heading off by " + num(robot.yaw) +
        " deg   tries " + String(robot.tries) + "\nMotion sensor " + (sensorOk ? "OK" : "NOT FOUND") + "   servo driver " +
        (driverOk ? "OK" : "NOT FOUND") + "   slowest step " + String(worstMs) + " ms   wiring errors " + String(i2cErrors);
    worstMs = 0;
  }
  Monitor.println(s);
}

void averageAcc(float out[3]) {
  out[0] = out[1] = out[2] = 0;
  for (int n = 0; n < 100; n++) {
    { Guard hold; for (int i = 0; i < 3; i++) out[i] += boardAcc[i] / 100; }
    delay(10);
  }
}

void findSensor() {
  if (!sensorOk) { say("Motion sensor not found. Check its VCC, GND, SDA and SCL wires."); return; }
  say("1/2  Rest the body level and still, right way up ...");
  delay(3000);
  float flat[3], tail[3];
  averageAcc(flat);
  if (flat[2] < 0.8f) { say("It isn't level, or the sensor is mounted upside down. Nothing changed."); return; }
  say("2/2  Lift the TAIL (USB end) about 45 deg, nose down, and hold it ...");
  delay(5000);
  averageAcc(tail);
  int best = 0; float bestY = -9, side = 0;
  for (int t = 0; t < 4; t++) {
    float b[3];
    toBody(tail, b, t, 0, 0);
    if (b[1] > bestY) { bestY = b[1]; side = b[0]; best = t; }
  }
  if (bestY < 0.35f || fabsf(side) > 0.6f * bestY) { say("That wasn't a clear nose-down tilt. Nothing changed. Try imu again."); return; }
  float b[3];
  toBody(flat, b, best, 0, 0);
  { Guard hold; imuTurn = best; levelX = b[0] / b[2]; levelY = b[1] / b[2]; }
  say("Found it.");
  show();
}

void bench() {  // call with the lock held
  if (mode == BENCH) return;
  robot.stop();
  const float rest[3] = {0, 42, 80};
  for (int i = 0; i < 12; i++) { benchAngle[i] = benchTarget[i] = rest[i % 3]; benchOn[i] = false; }
  mode = BENCH;
}

void allOff() { Guard hold; robot.stop(); mode = IDLE; centreChannel = -1; }

void jointCommand(const String &what, String *w) {
  int leg = findName(w[1], LEG_NAME, 4), joint = findName(w[2], JOINT_NAME, 3);
  if (leg < 0 || joint < 0 || (what != "flip" && !w[3].length())) { say("Like this:  set fr knee 90   (fr fl rr rl, roll hip knee)"); return; }
  int i = 3 * leg + joint;
  float v = w[3].toFloat(), clipped = limitJoint(i, v);
  Guard hold;
  if (mode == LIVE) { say("Type off first."); return; }
  if (what == "trim") { trimDeg[i] = clampf(v, -25, 25); return; }
  if (what == "flip") { benchOn[i] = false; servoSign[i] = -servoSign[i]; say("Reversed. The servo is soft now: move it with set."); return; }
  bench();
  benchOn[i] = true; benchTarget[i] = clipped;
  if (clipped != v) say("Held at the joint's limit.");
}

void live(const String &c, float seconds) {
  if (!CALIBRATED) { say("Locked. Check every joint and run imu, then set CALIBRATED to true in config.h and upload again."); return; }
  if (!sensorOk || !driverOk) { say("Can't start: the motion sensor or the servo driver isn't answering. Type status."); return; }
  bool done = true;
  {
    Guard hold;
    if (c == "start") { if (mode != LIVE) { robot.stop(); mode = LIVE; } robot.start(); }
    else if (mode != LIVE || robot.state != READY) done = false;
    else if (c == "go") robot.walk(1, 0, seconds);
    else if (c == "back") robot.walk(-1, 0, seconds);
    else if (c == "left") robot.walk(0, 1, seconds);
    else if (c == "right") robot.walk(0, -1, seconds);
    else if (c == "bow") done = robot.trick(BOW);
    else if (c == "sit") done = robot.trick(SIT);
    else if (c == "sway") done = robot.trick(SWAY);
    else if (c == "hop") done = robot.trick(HOP);
    else if (c == "roll") done = robot.rollOver();
  }
  if (!done) say("Not now: it must be standing still. Type start, or wait a moment.");
}

void run(String line) {
  line.trim();
  line.toLowerCase();
  String w[4];
  int n = 0;
  for (unsigned i = 0; i < line.length() && n < 4; i++) {
    if (line[i] != ' ') w[n] += line[i];
    else if (w[n].length()) n++;
  }
  const String &c = w[0];
  if (!c.length()) return;
  if (c == "x" || c == "off") { allOff(); say("Off. Servos are soft."); }
  else if (c == "help") help();
  else if (c == "status") status();
  else if (c == "show") show();
  else if (c == "imu") { allOff(); findSensor(); }
  else if (c == "centre" || c == "center") {
    int ch = w[1].length() ? w[1].toInt() : -1;
    if (ch < 0 || ch > 15) { say("Like this:  centre 0"); return; }
    { Guard hold; robot.stop(); mode = CENTRE; centreChannel = ch; }
    Monitor.println("Channel " + String(ch) + " is held at its middle. Type off when done.");
  }
  else if (c == "pose") {
    { Guard hold; if (mode == LIVE) return; mode = IDLE; bench(); }
    for (int i = 0; i < 12; i++) { { Guard hold; if (mode != BENCH) return; benchOn[i] = true; } delay(150); }
  }
  else if (c == "set" || c == "trim" || c == "flip") jointCommand(c, w);
  else if (c == "stop") { Guard hold; robot.halt(); }
  else if (c == "start" || c == "go" || c == "back" || c == "left" || c == "right" || c == "bow" || c == "sit" || c == "sway" ||
           c == "hop" || c == "roll") live(c, w[1].length() ? clampf(w[1].toFloat(), 0, 10) : 2);
  else say("Unknown. Type help.");
}

// ---------------------------------------------------------------------------
void setup() {
  k_mutex_init(&lock);
  memcpy(servoSign, SERVO_SIGN, sizeof servoSign);
  memcpy(trimDeg, SERVO_TRIM, sizeof trimDeg);
  Wire.begin();
  Wire.setClock(400000);
  driverOk = startDriver();   // servos stay soft until a command
  sensorOk = startSensor();
  k_thread_stack_t *stack = k_thread_stack_alloc(4096, 0);
  k_thread_create(&motionThread, stack, 4096, motionTask, NULL, NULL, NULL, -1, K_FP_REGS, K_NO_WAIT);
  Monitor.begin();
  say("Quadruped ready. Servos are soft. Type help.");
  status();
}

void loop() {
  static String line;
  while (Monitor.available() > 0) {
    char c = Monitor.read();
    if (c == '\n' || c == '\r') { run(line); line = ""; }
    else if (line.length() < 60) line += c;
  }

  // Say what it is doing whenever that changes
  static State said = OFF;
  static uint32_t calmSince = 0;
  State now; bool lost, blocked, calm;
  {
    Guard hold;
    now = robot.state;
    lost = sensorLost; sensorLost = false;
    blocked = benchBlocked; benchBlocked = false;
    calm = mode == IDLE && robot.state == OFF && robot.uz > 0.9f && sensorOk && driverOk;
  }
  if (lost) say("Lost the motion sensor, so the servos went soft. Check its wires.");
  if (blocked) say("Stopped: a front and a rear leg would touch. Move the other leg away first.");
  if (now != said) {
    Monitor.println(String("> ") + stateName(now));
    if (now == GAVE_UP) say("It could not get up. Servos are soft. Free its legs, then type start.");
    said = now;
  }

  // Optional: stand up by itself, once after power-on
  static bool stood = false;
  if (!calm) calmSince = millis();
  if (CALIBRATED && AUTO_STAND && !stood && millis() - calmSince > 5000) { stood = true; live("start", 0); }
  delay(20);
}
