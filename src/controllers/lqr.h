// Controller 2: an LQR (linear-quadratic regulator), one formula in place of the three PID loops.
//
// The command is a weighted sum of everything that describes the robot's state, plus an integral of the position error:
//
//     u = k_th * (theta - theta_ref)      tilt, deg
//       + k_om * omega                    tilt rate, deg/s
//       + k_x  * (x - x_ref)              position error, m
//       + k_v  * (v - v_ref)              speed error, m/s
//       + I                               I += k_i * (x - x_ref) * dt
//
// All gains are positive, which looks wrong for the position at first: a robot ahead of its point is told to drive
// forward. But driving forward tips the body back, and then the tilt term makes the wheels roll back farther than they
// came. It is the same with a broom balanced on a hand.
//
// The gains are not tuned by hand. tools/lqr_design.py builds a model of the robot from its mass, size and motors and
// finds the gains with the lowest cost: the squared errors of the state plus rho times the squared command, summed
// over time. A smaller rho makes the robot stiffer.
//
// With this formula alone the motors rattle at about 20 Hz, because the gears have about 2 degrees of free play. Two
// additions in the .cpp cure that: speedForLaw() and rateGain().
//
// One step goes in three calls. The neural network (controller 3) replaces the middle one and shares the rest:
//
//     features = lqrFeatures(...)          filters the measurements
//     sum      = lqrStaticLaw(features)    the weighted sum, without I
//     lqrFinish(features, sum, ...)        adds I and applies the limit

#pragma once

#include <Arduino.h>

#include "app/params.h"

// Whether the gains are set (k_th is not 0).
bool lqrReady(const Params &p);

// Clears the integral and the filters. At every start of balancing.
void lqrReset();

// What the law is made of at this step. These are also the inputs of the neural network.
struct LqrFeatures {
    float tilt;             // deg:    theta - theta_ref
    float rate;             // deg/s:  omega
    float position;         // m:      x - x_ref, limited to +-x_lim
    float speed;            // m/s:    v - v_ref
    float rateGain;         // % per deg/s: k_om at this step...
    float rateGainShare;    // ...and where it stands between k_om_lo (0) and k_om (1)
};

struct LqrCommand {
    float u;                // %: within +-u_max
    float unlimited;        // %: before that limit
};

// Runs the filters. Call it exactly once per step.
//   positionError   x less the point to hold, m
//   speed           from the encoders, m/s
//   speedRef        the speed asked for, m/s; 0 at rest
//   motorPull       how hard the motors pulled at the last step, % of command
LqrFeatures lqrFeatures(float theta, float omegaPitch, float positionError, float speed, float speedRef,
                        float motorPull, const Params &p, float dt);

// The weighted sum, %. It has no memory.
float lqrStaticLaw(const LqrFeatures &f, const Params &p);

// Adds the integral and the limit. Call it exactly once per step.
//   lqrStatic, networkStatic   the two sums; the network's is used only if `network` is not null
//   feedforward                %, added as it is
//   follow                     the PID cascade's command while it leads, otherwise NAN
//   calm                       the robot rests at its point
//   lqr, network               receive the two commands
void lqrFinish(const LqrFeatures &f, float lqrStatic, float networkStatic, float feedforward, float follow, bool calm,
               const Params &p, float dt, LqrCommand *lqr, LqrCommand *network);

// Takes over from another controller: call it after lqrFinish(). It adds an offset that makes the command equal u, the
// command the wheels have now, and returns the command it gives. The offset fades in half a second.
// network: the network takes over, not the LQR.
float lqrTakeOver(float u, const Params &p, bool network);

// The command of this step once more, with the offset as it is now.
LqrCommand lqrCommand(bool network, const Params &p);
