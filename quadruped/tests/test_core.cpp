// Checks the robot's brain on a PC, without hardware:
//   g++ -std=c++17 -Wall -Wextra -o /tmp/test_core quadruped/tests/test_core.cpp && /tmp/test_core
#include <cstdio>
#include <initializer_list>
#include "../quadruped_robot/config.h"
#include "../quadruped_robot/robot_core.h"
using namespace quad;

static int failed = 0;
#define CHECK(x) do { if (!(x)) { printf("FAILED line %d: %s\n", __LINE__, #x); failed++; } } while (0)

static void run(Robot &r, float x, float y, float z, float seconds, float shake = 0) {
  for (int i = 0; i < seconds * 100; i++) {
    float a[3] = {x, y, z}, g[3] = {i % 2 ? shake : -shake, 0, 0}, before[12];
    for (int j = 0; j < 12; j++) before[j] = r.angle[j];
    r.step(a, g);
    for (int j = 0; j < 12; j++) {
      CHECK(r.angle[j] >= LIMIT_LOW[j % 3] && r.angle[j] <= LIMIT_HIGH[j % 3]);
      CHECK(fabsf(r.angle[j] - before[j]) <= 7.6f);  // never faster than the servo
    }
  }
}

int main() {
  { Robot r; run(r, 0, 0, 1, 2); CHECK(!r.powered && r.state == OFF); }           // soft until told
  { Robot r; r.start(); run(r, 0, 0, 1, 4); CHECK(r.state == READY && fabsf(r.angle[2] - 80) < 1);
    r.walk(1, 0, 1); float most = 0;                                               // walks ...
    for (int i = 0; i < 100; i++) { run(r, 0, 0, 1, 0.01f); most = fmaxf(most, fabsf(r.angle[1] - 42)); }
    CHECK(most > 8);
    run(r, 0, 0, 1, 3); CHECK(fabsf(r.angle[1] - 42) < 1);                         // ... and stops by itself
    for (Trick t : {BOW, SIT, SWAY, HOP}) { CHECK(r.trick(t)); run(r, 0, 0, 1, 4); CHECK(r.state == READY); }
    r.stop(); CHECK(!r.powered); }
  { Robot r; r.start(); run(r, 0, 0, -1, 2.5f, 30); CHECK(r.state == TUCKED);      // held in a hand: waits
    run(r, 0, 0, -1, 2); CHECK(r.state == MOVE);                                   // put down: gets up
    run(r, 0, 0, -1, 1.2f); CHECK(r.state == REST && !r.powered);                  // jammed: servos go soft
    run(r, 0, 0, -1, 90); CHECK(r.state == GAVE_UP && !r.powered);                 // and it doesn't try forever
    r.start(); CHECK(r.state == TUCKED && r.powered); }
  { float a[12]; for (int i = 0; i < 12; i++) a[i] = (i % 3 == 0) ? 0 : (i % 3 == 1) ? 42 : 80;
    CHECK(legsClear(a)); a[7] = -40; CHECK(!legsClear(a)); a[1] = -60; a[8] = 20; CHECK(legsClear(a)); }
  { bool used[16] = {};
    for (int i = 0; i < 12; i++) {
      CHECK(SERVO_CHANNEL[i] < 16 && !used[SERVO_CHANNEL[i]]); used[SERVO_CHANNEL[i]] = true;
      for (float d : {LIMIT_LOW[i % 3], LIMIT_HIGH[i % 3]}) {                       // the whole travel fits in 180 deg
        float us = 1500 + (d - SERVO_MIDDLE[i]) * US_PER_DEG;
        CHECK(us >= US_MIN - 1 && us <= US_MAX + 1);
      }
    } }
  printf(failed ? "%d checks failed\n" : "All checks passed\n", failed);
  return failed ? 1 : 0;
}
