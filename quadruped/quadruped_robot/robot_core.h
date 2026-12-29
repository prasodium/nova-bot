// The robot's "brain": motion sensor readings in, 12 joint angles out.
// No Arduino code in here, so the same file also runs in a simulator on a PC.
//
// Body axes: +x = robot's right side as you FACE it, +y = tail, -y = nose, +z = up.
// Joint angles in degrees: roll + = foot outward, hip + = foot to the tail,
// knee 0 = straight, + = folded. Legs in the order FR, FL, RR, RL.
#pragma once
#include <math.h>
#include <stdint.h>

namespace quad {

const float DT = 0.01f;  // step() must be called every 10 ms
const float RAD = 0.01745329f;
const float LIMIT_LOW[3] = {-20, -90, 0};
const float LIMIT_HIGH[3] = {30, 90, 125};
const float TUCK[3] = {0, 60, 125};
const float STAND_KNEE = 80;
const float SLOWER = 0.12f;   // each new pair of tries at getting up runs this much slower
const float HOP_FRONT = 70, HOP_REAR = 55, HOP_HIP = 4, HOP_TIME = 0.12f;  // knee angles and hip push
const float HIP_SHARE = 0.525f;  // hip angle per knee angle that keeps the foot under the hip

inline float clampf(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }
inline float limitJoint(int joint, float deg) { return clampf(deg, LIMIT_LOW[joint % 3], LIMIT_HIGH[joint % 3]); }

// A key frame: angles for FR, FL, RR, RL, held for `t` seconds.
struct Frame { float t; int8_t a[12]; };

// Moves found by trial in the physics simulation. Tune the times on the real robot.
const Frame FLIP_A[] = {
  {0.12f, {-20, -22, 72, -20, -22, 72, 19, -31, 83, 19, -31, 83}},
  {0.12f, {15, -84, 51, 15, -84, 51, -1, -87, 125, -1, -87, 125}},
  {0.72f, {-8, 90, 0, -8, 90, 0, 29, -86, 11, 29, -86, 11}},
  {0.58f, {6, 38, 22, 6, 38, 22, 10, -28, 118, 10, -28, 118}},
  {0.64f, {3, 35, 52, 3, 35, 52, 18, 32, 101, 18, 32, 101}},
  {0.51f, {-13, 54, 113, -13, 54, 113, 23, 10, 50, 23, 10, 50}},
  {0.55f, {19, 88, 93, 19, 88, 93, 9, 64, 125, 9, 64, 125}}};
const Frame FLIP_B[] = {
  {0.12f, {4, -22, 76, 4, -22, 76, 12, -36, 75, 12, -36, 75}},
  {0.12f, {18, -90, 45, 18, -90, 45, 20, -82, 122, 20, -82, 122}},
  {0.69f, {-18, 90, 3, -18, 90, 3, 20, -89, 15, 20, -89, 15}},
  {0.55f, {0, 2, 9, 0, 2, 9, 8, -18, 125, 8, -18, 125}},
  {0.70f, {27, 90, 125, 27, 90, 125, -2, 71, 109, -2, 71, 109}},
  {0.50f, {0, 14, 101, 0, 14, 101, 30, 60, 62, 30, 60, 62}},
  {0.43f, {-17, -20, 80, -17, -20, 80, 4, 16, 103, 4, 16, 103}}};
const Frame PUSH[] = {
  {0.35f, {-20, 0, 60, -20, 0, 60, -20, 0, 60, -20, 0, 60}},
  {0.25f, {30, 60, 0, 30, 60, 0, 30, 60, 0, 30, 60, 0}}};
const Frame ROLL_OVER[] = {
  {0.36f, {8, 37, 74, 12, 44, 52, 19, -38, 72, 15, -42, 50}},
  {0.41f, {-4, 3, 51, 16, 20, 101, 29, 38, 38, 4, 47, 35}},
  {0.56f, {20, 38, 22, 11, 54, 96, 18, 51, 62, 20, 28, 38}},
  {0.56f, {6, -9, 59, 18, 13, 59, 13, -10, 59, 16, 90, 113}}};

enum State : uint8_t { READY, TUCKED, MOVE, RETUCK, RISE, REST, TRICK, GAVE_UP, OFF };
enum Trick : uint8_t { NO_TRICK, BOW, SIT, SWAY, HOP };

inline const char *stateName(State s) {
  static const char *const N[] = {"ready", "waiting to lie still", "getting up", "tucking", "standing up",
                                  "resting servos", "rolling over", "GAVE UP", "off"};
  return N[s];
}

class Robot {
 public:
  // Results
  float angle[12];        // joint angles to send now
  bool powered = false;   // false: servos must be relaxed
  float ux = 0, uy = 0, uz = 1;  // which way is up, in body axes
  float yaw = 0;          // degrees away from the heading it is holding
  State state = OFF;
  int tries = 0;
  float lean() const { return acosf(clampf(uz, -1, 1)) / RAD; }

  Robot() { for (int i = 0; i < 12; i++) angle[i] = TUCK[i % 3]; }

  // Commands
  void start() { if (state == OFF || state == GAVE_UP) { powered = true; tries = 0; holdHeading(); go(TUCKED); } }
  void stop() { powered = false; stand0(); go(OFF); }
  void walk(float forward, float turn, float seconds) {   // -1..1 each; turn + = to the robot's own left
    if (state != READY) return;
    fwd_ = clampf(forward, -1, 1); turn_ = clampf(turn, -1, 1); walk_ = seconds;
  }
  void halt() { walk_ = 0; }
  bool trick(Trick t) { if (state != READY || amp_ > 0 || trick_ != NO_TRICK) return false; trick_ = t; trickT_ = 0; return true; }
  bool rollOver() { if (state != READY || amp_ > 0 || trick_ != NO_TRICK) return false; slow_ = 1; go(TRICK); return true; }
  void holdHeading() { hx_ = 0; hy_ = 1; hz_ = 0; yaw = 0; }

  // Call every 10 ms. Accelerometer in g, gyro in deg/s, both in body axes.
  void step(const float acc[3], const float gyroRaw[3]) {
    float g[3];
    feel(acc, gyroRaw, g);
    if (state == OFF || state == GAVE_UP) return;
    think();
    aim();
  }

 private:
  float ck_ = 0, still_ = 0, stable_ = 0, stuck_ = 0, gyro_ = 0;
  bool first_ = true, second_ = false, onBack_ = false;
  float bias_[3] = {0, 0, 0}, quiet_ = 0, sum_[3] = {0, 0, 0};
  float hx_ = 0, hy_ = 1, hz_ = 0;
  float lx_ = 0, ly_ = 0, amp_ = 0, gait_ = 0, dir_ = 1;
  float fwd_ = 0, turn_ = 0, walk_ = 0, f_ = 0, t_ = 0;
  bool correcting_ = false;
  Trick trick_ = NO_TRICK; float trickT_ = 0;
  float slow_ = 1;

  void stand0() { lx_ = ly_ = amp_ = gait_ = stable_ = walk_ = 0; trick_ = NO_TRICK; correcting_ = false; }
  void go(State s) {
    if (s != state) ck_ = 0;
    if (s != READY) stand0();
    stuck_ = 0; state = s;
  }

  // ---- which way is up, and which way it faces ----
  void feel(const float a[3], const float raw[3], float g[3]) {
    float am = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    // While nothing moves, learn the gyro's false reading. This stops the drift at rest.
    float r = 0;
    for (int i = 0; i < 3; i++) { g[i] = raw[i] - bias_[i]; r = fmaxf(r, fabsf(g[i])); }
    bool resting = fabsf(am - 1) < 0.08f && amp_ <= 0 && trick_ == NO_TRICK &&
                   (state == READY || state == OFF || state == GAVE_UP) && r < (state == READY ? 1.5f : 6.0f);
    quiet_ = resting ? quiet_ + DT : 0;
    if (quiet_ <= 0) sum_[0] = sum_[1] = sum_[2] = 0;
    else for (int i = 0; i < 3; i++) sum_[i] += raw[i];
    if (quiet_ >= 1.0f) {
      float n = quiet_ / DT;
      for (int i = 0; i < 3; i++) { bias_[i] += 0.5f * (sum_[i] / n - bias_[i]); sum_[i] = 0; }
      quiet_ = 0;
    }
    gyro_ = sqrtf(g[0] * g[0] + g[1] * g[1] + g[2] * g[2]);

    float k = first_ ? 1 : (gyro_ < 12 && fabsf(am - 1) < 0.05f) ? 0.15f : fabsf(am - 1) < 0.15f ? 0.02f : 0;
    if (am < 0.2f) k = 0; else first_ = false;
    const float w = DT * RAD;
    float nx = ux - (g[1] * uz - g[2] * uy) * w, ny = uy - (g[2] * ux - g[0] * uz) * w, nz = uz - (g[0] * uy - g[1] * ux) * w;
    nx += k * (a[0] - nx); ny += k * (a[1] - ny); nz += k * (a[2] - nz);
    float n = fmaxf(sqrtf(nx * nx + ny * ny + nz * nz), 0.01f);
    ux = nx / n; uy = ny / n; uz = nz / n;

    float mx = hx_ - (g[1] * hz_ - g[2] * hy_) * w, my = hy_ - (g[2] * hx_ - g[0] * hz_) * w, mz = hz_ - (g[0] * hy_ - g[1] * hx_) * w;
    float e = mx * ux + my * uy + mz * uz;
    mx -= e * ux; my -= e * uy; mz -= e * uz;
    n = fmaxf(sqrtf(mx * mx + my * my + mz * mz), 0.01f);
    hx_ = mx / n; hy_ = my / n; hz_ = mz / n;
    yaw = atan2f(hx_, hy_) / RAD;

    still_ = (gyro_ < 20 && fabsf(am - 1) < 0.15f) ? still_ + DT : 0;
  }

  // ---- what to do next ----
  static float total(const Frame *f, int n) { float t = 0; for (int i = 0; i < n; i++) t += f[i].t; return t; }
  const Frame *moveFrames(int &n) const {
    if (state == TRICK) { n = 4; return ROLL_OVER; }
    if (!onBack_) { n = 2; return PUSH; }
    n = 7; return second_ ? FLIP_B : FLIP_A;
  }
  void beginMove() {
    if (tries >= 8) { powered = false; go(GAVE_UP); return; }
    // Each failed pair of tries is repeated a little slower, in case the servos could not keep up.
    slow_ = 1 + SLOWER * ((tries / 2) % 3);
    onBack_ = uz < -0.5f;
    second_ = onBack_ ? tries % 2 == 1 : tries % 4 == 3 ? ux > 0 : ux < 0;
    tries++; go(MOVE);
  }
  // Something is jammed or it keeps failing: let the servos go soft before trying again.
  void rest() { powered = false; go(REST); }

  void think() {
    // At first, and after a knock, wait until it lies still (so not in a hand). Stop waiting after 5 s.
    ck_ += (state == TUCKED && ck_ < 0.005f && still_ < 0.2f) ? 0.00001f : DT;
    int n; const Frame *f;
    switch (state) {
      case READY:
        if (uz < 0.6f || (uz < 0.88f && still_ > 0.8f)) { if (uz > 0.6f) tries++; go(TUCKED); break; }
        stable_ = (uz > 0.9f && gyro_ < (amp_ > 0 || trick_ != NO_TRICK ? 600 : 150)) ? stable_ + DT : 0;
        if (stable_ > 2) tries = 0;
        break;
      case TUCKED:
        if (ck_ > 1.5f && (still_ > 0.5f || ck_ > 5)) { if (uz > 0.6f) go(RISE); else beginMove(); }
        break;
      case MOVE: case TRICK:
        // No turning at all in the middle of a move means that the legs are jammed.
        stuck_ = gyro_ < 6 ? stuck_ + DT : 0;
        if (stuck_ > 1.0f) { rest(); break; }
        f = moveFrames(n);
        if (ck_ > total(f, n) * slow_) go(state == TRICK ? TUCKED : RETUCK);
        break;
      case RETUCK: if (ck_ > 0.4f) go(uz > 0.6f ? RISE : TUCKED); break;
      case RISE: if (uz < 0.3f) go(TUCKED); else if (ck_ > 1) { go(READY); } break;
      case REST: if (ck_ > 3) { powered = true; go(TUCKED); } break;
      default: break;
    }
  }

  // ---- angles for this moment ----
  void aim() {
    float to[12], rate = 520;
    for (int i = 0; i < 12; i++) to[i] = TUCK[i % 3];
    if (state == READY || state == RISE) { stance(to); rate = state == RISE ? 140 : 400; }
    else if (state == RETUCK) rate = 300;
    else if (state == MOVE || state == TRICK) {
      int n; const Frame *f = moveFrames(n); int k = 0; float t = f[0].t * slow_;
      while (k < n - 1 && ck_ >= t - 1e-4f) t += f[++k].t * slow_;
      bool mirrored = state == MOVE && !onBack_ && second_;
      for (int i = 0; i < 12; i++) to[i] = f[k].a[mirrored ? (i + 3) % 6 + i / 6 * 6 : i];
      if (state == MOVE && onBack_ && k > 2) rate = 260;
    } else if (state == TUCKED && ck_ > 0.005f && ck_ < 1 && (tries > 0 || uz < 0.6f)) {
      // Uncross the legs: slide the two legs of a side apart, then swing them apart.
      for (int l = 0; l < 4; l++) {
        float fore = l < 2 ? 1 : -1; bool out = (tries % 2 == 1) == (l < 2);
        to[3 * l] = out ? 30 : 5;
        to[3 * l + 1] = ck_ < 0.4f ? 20 * fore : -85 * fore;
        to[3 * l + 2] = ck_ < 0.4f ? 60 : 10;
      }
    }
    if (trick_ == HOP) rate = trickT_ < 0.7f ? 200 : 750;
    for (int i = 0; i < 12; i++) {
      float d = limitJoint(i, to[i]) - angle[i];
      angle[i] += clampf(d, -rate * DT, rate * DT);
    }
  }

  static float wave(float p) { p -= floorf(p); return p < 0.5f ? 4 * p - 1 : 3 - 4 * p; }

  void stance(float to[12]) {
    float bow = 0, sit = 0, sway = 0, crouch = 0; bool push = false;
    if (state == READY) {
      // Tricks
      if (trick_ != NO_TRICK) {
        trickT_ += DT;
        float len = trick_ == HOP ? 1.3f : 2.4f;
        float ramp = clampf(fminf(trickT_, len - trickT_) / 0.4f, 0, 1);
        if (trick_ == BOW) bow = ramp;
        if (trick_ == SIT) sit = ramp;
        if (trick_ == SWAY) sway = ramp * 14 * sinf(trickT_ / len * 4 * 3.14159265f);
        if (trick_ == HOP) { crouch = trickT_ < 0.7f || trickT_ >= 0.7f + HOP_TIME; push = !crouch; if (trickT_ > 0.7f + HOP_TIME) crouch = 0; }
        if (trickT_ >= len) trick_ = NO_TRICK;
      } else if (stable_ > 0.6f) {  // keep the body level
        lx_ = clampf(lx_ + 0.342f * ux, -9, 9);
        ly_ = clampf(ly_ + 0.342f * uy, -9, 9);
      }
      // Walking, turning, and turning back to the held heading
      bool asked = walk_ > 0;
      if (asked) { walk_ -= DT; f_ = fwd_; t_ = turn_; }
      if (asked && fabsf(turn_) > 0.05f) holdHeading();
      correcting_ = !asked && trick_ == NO_TRICK && stable_ > 0.6f && fabsf(yaw) > (correcting_ ? 4 : 15);
      if (correcting_) { f_ = 0; t_ = yaw > 0 ? -1 : 1; }
      else if (asked && fabsf(turn_) <= 0.05f) t_ = clampf(-yaw * 0.08f, -0.6f, 0.6f);
      bool go_ = correcting_ || (asked && stable_ > 0.6f);
      amp_ = clampf(amp_ + (go_ ? 0.03f : -0.04f), 0, 1);
      gait_ = amp_ > 0 ? fmodf(gait_ + DT / 0.36f, 1) : 0;
    }
    for (int l = 0; l < 4; l++) {
      float side = l % 2 ? -1 : 1, fore = l < 2 ? 1 : -1;
      float p = gait_ + (l == 1 || l == 2 ? 0.5f : 0); p -= floorf(p);
      float knee = STAND_KNEE + amp_ * 20 * fmaxf(sinf(p * 6.2831853f), 0) + side * lx_ - fore * ly_;
      knee += fore > 0 ? 36 * bow - 16 * sit : 44 * sit - 10 * bow;
      if (crouch > 0) knee = 118;
      if (push) knee = l < 2 ? HOP_FRONT : HOP_REAR;
      to[3 * l] = side * sway;
      to[3 * l + 1] = knee * HIP_SHARE + (push ? HOP_HIP : 0) + amp_ * 12 * wave(p) * clampf(-f_ + side * t_, -1, 1);
      to[3 * l + 2] = knee;
    }
  }
};

// ---- bench moves only: keep the front and rear leg of a side apart ----
const float THIGH = 60, SHIN = 65, HIP_GAP = 111.2f;  // mm

struct Point { float y, z; };
inline float pointToLine(Point p, Point a, Point b) {
  float dy = b.y - a.y, dz = b.z - a.z;
  float t = clampf(((p.y - a.y) * dy + (p.z - a.z) * dz) / (dy * dy + dz * dz), 0, 1);
  return hypotf(p.y - a.y - t * dy, p.z - a.z - t * dz);
}
inline float cross(Point a, Point b, Point c) { return (b.y - a.y) * (c.z - a.z) - (b.z - a.z) * (c.y - a.y); }
inline float lineToLine(Point a, Point b, Point c, Point d) {
  if (cross(a, b, c) * cross(a, b, d) < 0 && cross(c, d, a) * cross(c, d, b) < 0) return 0;
  return fminf(fminf(pointToLine(a, c, d), pointToLine(b, c, d)), fminf(pointToLine(c, a, b), pointToLine(d, a, b)));
}
// Smallest distance in mm between the middle lines of a front leg and the rear leg behind it.
inline float legGap(float hipF, float kneeF, float hipR, float kneeR) {
  Point p[2][3];
  for (int i = 0; i < 2; i++) {
    float h = (i ? hipR : hipF) * RAD, s = h - (i ? kneeR : kneeF) * RAD;
    p[i][0] = {i ? HIP_GAP : 0, 0};
    p[i][1] = {p[i][0].y + THIGH * sinf(h), -THIGH * cosf(h)};
    p[i][2] = {p[i][1].y + SHIN * sinf(s), p[i][1].z - SHIN * cosf(s)};
  }
  float g = 1e9f;
  for (int i = 0; i < 2; i++) for (int j = 0; j < 2; j++) g = fminf(g, lineToLine(p[0][i], p[0][i + 1], p[1][j], p[1][j + 1]));
  return g;
}
const float SAFE_GAP = 32;
// Checked against the 3D shapes: 4,800 random poses that pass this did not touch.
inline bool legsClear(const float a[12]) {
  for (int l = 0; l < 4; l++)
    if (fabsf(a[3 * l]) > 1)  // with a leg rolled out or in, every hip must stay near standing
      for (int k = 0; k < 4; k++) if (a[3 * k + 1] < 20 || a[3 * k + 1] > 60) return false;
  return legGap(a[1], a[2], a[7], a[8]) >= SAFE_GAP && legGap(a[4], a[5], a[10], a[11]) >= SAFE_GAP;
}

// Joint angle to servo pulse in microseconds.
inline float pulse(float deg, float middle, float trim, int sign, float usPerDeg, float lo, float hi) {
  return clampf(1500 + sign * (deg + trim - middle) * usPerDeg, lo, hi);
}

}  // namespace quad
