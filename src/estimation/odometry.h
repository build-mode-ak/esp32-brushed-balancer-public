// The robot's speed and the distance it has rolled, from the wheel encoders.
//
// The encoders sit on the motors, so they measure how the wheels turn against the body, not against the floor. When the
// body tips forward while the wheels stand still, they count backward. The speed over the floor is therefore
//
//     v = v_encoders + r * omega          (r is the wheel radius, omega the tilt rate in rad/s)
//
// and the distance is x = x_encoders + r * (theta - theta at the start).

#pragma once

#include <Arduino.h>

// v_encoders is the travel of the last steps over the time they took. A longer window gives a smoother speed, but a
// later one: it lags by half the window.
constexpr float ODOMETRY_WINDOW_MAX_MS = 200.0f;

void odometryReset();

// Call once per step with the sum of both encoder counts. Returns the speed, m/s.
//   omegaPitch   tilt rate, deg/s
//   windowMs     the averaging window; it may change at any step
//   dt           the length of a step, s
float odometryUpdate(int32_t encoderSum, float omegaPitch, float windowMs, float dt);

// The speed over another window, after odometryUpdate() of the same step. The LQR uses a shorter window than the PID
// cascade. With omegaPitch = 0 it is the speed of the wheels against the body.
float odometrySpeedOver(float windowMs, float omegaPitch, float dt);

// The distance since the last odometryZero(), m. It comes from the counts and not from summing up the speed, so it does
// not drift.
void odometryZero(int32_t encoderSum, float theta);
float odometryDistance(int32_t encoderSum, float theta);
