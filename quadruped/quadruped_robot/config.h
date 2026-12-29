// Settings for YOUR robot. This is the only file you should need to edit.
// The "show" command prints the calibration lines below, ready to paste over these.
#pragma once
#include <stdint.h>

// ---------------------------------------------------------------------------
// 1. Safety lock
// ---------------------------------------------------------------------------
// While this is false, only the bench commands work (centre, set, trim, imu).
// Set it to true after you have checked every joint and the motion sensor.
#define CALIBRATED false

// true: with no command, stand up after 5 s of lying still the right way up.
// Leave false until the robot has worked on the bench many times.
#define AUTO_STAND false

// ---------------------------------------------------------------------------
// 2. Servos.   Order everywhere:  roll, hip, knee   of  FR, FL, RR, RL
// ---------------------------------------------------------------------------
// "Right" is the side on your right when the robot's nose points AT YOU,
// as in the 3D design (the battery slides out on that side).
static const uint8_t SERVO_CHANNEL[12] = {0, 1, 2,   4, 5, 6,   8, 9, 10,   12, 13, 14};

// Which way each servo turns. Swap 1 and -1 if a joint moves the wrong way.
static const int8_t SERVO_SIGN[12] = {1, 1, 1,   -1, -1, -1,   -1, 1, 1,   1, -1, -1};

// Degrees added so that the real joint matches the commanded angle.
static const float SERVO_TRIM[12] = {0, 0, 0,   0, 0, 0,   0, 0, 0,   0, 0, 0};

// Joint angle when the servo is at its middle (1500 us). Set by how the horns go on.
static const float SERVO_MIDDLE[12] = {0, 0, 62.5f,   0, 0, 62.5f,   0, 0, 62.5f,   0, 0, 62.5f};

// Pulse change per degree. 2000 us over 180 deg = 11.11. Copies differ: if a
// joint told to move 45 deg moves only 40, use 11.11 * 45 / 40.
#define US_PER_DEG 11.11f
#define US_MIN 500
#define US_MAX 2500

// ---------------------------------------------------------------------------
// 3. Motion sensor.   The "imu" command finds these.
// ---------------------------------------------------------------------------
#define IMU_TURN 1        // quarter turns between the sensor board and the body
#define IMU_LEVEL_X 0.0f  // small tilt of the sensor when the body is level
#define IMU_LEVEL_Y 0.0f
