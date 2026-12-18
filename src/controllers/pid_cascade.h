// Controller 1: three PID loops, one inside the other. Each loop tells the next one what to aim at.
//
//      position loop (20 Hz)        speed loop (100 Hz)           angle loop (500 Hz)
//
//   x_ref -> [ P ] -> v_ref -> [ PI ] -> lean, + theta_ref -> [ PID ] -> u, the command to the motors
//              ^                  ^                              ^
//              x                  v                         theta, omega
//
// The motors can only turn the wheels, so speed and position are controlled through the tilt. To stop, the robot leans
// back and the angle loop makes the wheels follow.
//
// Every output has a limit (v_max, theta_max, u_max) and every integral stays inside the same limit, so a long push
// does not wind it up. A gain of zero switches a loop off. That is also the order to tune them in: the angle loop
// first, with the other two at zero.

#pragma once

#include <Arduino.h>

#include "app/params.h"

// Clears both integrals. At every start of balancing.
void pidReset();

// Returns the speed to go back to the point with, m/s.
float pidPositionLoop(float xRef, float x, const Params &p);

// Returns the lean that corrects the speed, degrees. dt is this loop's own step in seconds.
// holdIntegral: the integral keeps its value at this step. Used while a hand carries the robot away: an integral that
// kept growing would remember the whole way and throw the robot past its point afterwards.
float pidSpeedLoop(float vRef, float v, const Params &p, float dt, bool holdIntegral);

// Returns the command to the motors, %.
float pidAngleLoop(float theta, float omegaPitch, float thetaTarget, const Params &p, float dt);

// Takes over from another controller: call it right after pidAngleLoop(). It sets the integral so that the output
// equals u, the command the wheels have now, and returns the command it gives.
float pidTakeOver(float u, const Params &p);

// Turning and driving straight. Returns the command, %, to take off the left wheel and add to the right one.
//   wheelsDifference   left encoder minus right encoder, counts
//   headingTarget      what that difference should be, counts (a left turn lowers it)
//   turnRate           the turn rate asked for, deg/s, left positive
float pidHeadingLoop(int32_t wheelsDifference, float headingTarget, float turnRate, const Params &p);
