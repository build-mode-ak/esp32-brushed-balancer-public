// The tilt of the body from the MPU-6500.
//
// Two sensors measure it and both are wrong in their own way. The accelerometer sees the direction of gravity, so it is
// right on average, but every jolt shows up as a false tilt. The gyroscope sees how fast the tilt changes. Summed up,
// that follows quick motion cleanly, but its small constant error is summed up too and the angle drifts away.
//
// A complementary filter takes the quick part from the gyroscope and the slow part from the accelerometer:
//
//     theta += omega * dt                     a step with the gyroscope
//     theta += k * (theta_acc - theta)        a small step toward the accelerometer
//     k = dt / (tau + dt)
//
// Motion quicker than tau (2 s) comes from the gyroscope, slower motion from the accelerometer.

#pragma once

#include <Arduino.h>

#include "drivers/mpu6500.h"

constexpr float ATTITUDE_TAU_S = 2.0f;

struct Attitude {
    float theta;            // deg: the tilt, > 0 leans forward
    float thetaAcc;         // deg: the tilt by the accelerometer alone
    float omegaPitch;       // deg/s: how fast theta grows
    float omegaYaw;         // deg/s: turn rate about the vertical, > 0 to the left
    float gyroBiasDps[3];   // deg/s: the gyroscope's constant error, per axis
    uint32_t biasCount;     // how many times it has been measured; the robot does not start before the first time
};

// Forgets everything, the bias too.
void attitudeReset();

// The next sample sets theta from the accelerometer again. For when samples did not come for a while and the robot
// may have been moved.
void attitudeReseed();

// How far the module is rolled about the robot's forward axis, degrees. See attitudeUpdate().
void attitudeSetRoll(float deg);

// One sample. With the motors off, a second of standing still also measures the gyroscope's bias.
void attitudeUpdate(const ImuSample &sample, bool motorsOff);

const Attitude &attitudeGet();
