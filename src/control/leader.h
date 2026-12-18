// Runs the three controllers side by side and decides which one drives the motors.
//
// The PID cascade is computed at every step, and so are the LQR and the neural network if they are ready. Only one of
// them, the leader, has its command sent to the motors. The others keep computing, so the lead can change hands at any
// moment: the new leader starts from the command the wheels have right now, and the robot does not twitch.
//
// The PID cascade is the one to fall back to. The LQR gives the lead back when the robot leans farther than lqr_fb
// from its balance angle, or when its command has been on the limit for 0.3 s. The network has three more reasons: its
// output is not a number, its command has been away from the LQR's (which it has learned to imitate) for too long, or
// the gears rattle.

#pragma once

#include <Arduino.h>

#include "app/params.h"
#include "control/control.h"

// What the robot is doing at this step.
struct LeaderInput {
    float theta;                // deg
    float omegaPitch;           // deg/s
    float x;                    // m
    float v;                    // m/s, the PID cascade's speed estimate
    bool driving;               // the driver asks for a speed...
    float driveSpeed;           // ...this one, m/s
    float xHold;                // m: the point to hold while not driving
    float uPid;                 // %: the PID cascade's command at this step
    float lastCommand;          // %: what the motors got at the last step
    float vBat;                 // V
    Controller selected;        // the controller that was asked for
};

struct LeaderOutput {
    float u = 0;                            // %: the leader's command
    Controller leader = Controller::Pid;
    float uPid = NAN;                       // %: what each controller asks for; NAN if it was not computed
    float uLqr = NAN;
    float uNetwork = NAN;
    bool fellBack = false;                  // the lead went back to the PID cascade because of trouble
};

// At every change of mode: the PID cascade leads.
void leaderReset();

// One step while balancing, after the PID cascade.
LeaderOutput leaderStep(const LeaderInput &in, const Params &p);

// Plays the leader's own beeps whenever the leader changes. Outside balancing it is the controller that will lead
// from the start.
void leaderAnnounce(Mode mode, Controller selected, const Params &p, uint32_t nowUs);

uint32_t leaderLqrFallbacks();
uint32_t leaderNetworkFallbacks();
NetworkFallback leaderNetworkFallbackReason();
