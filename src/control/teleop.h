// Driving: turns what the driver asks for into set points that the balance loops can follow.
//
// The driver sends a speed and a turn rate about 20 times a second. A balancing robot cannot change its speed at once,
// it has to lean first, so both are limited and ramped here. Once the controls are let go, the robot holds the place
// where it stopped.
//
// Two rules keep driving safe. If the commands stop coming while they ask for motion, the robot stops by itself (the
// "deadman"). And after every start the controls are ignored until they have been at rest once, so a stick that is
// held over does not make the robot leap.

#pragma once

#include <Arduino.h>

#include "app/params.h"

// The newest command from the controls.
struct DriveInput {
    float v;            // m/s, forward positive
    float w;            // deg/s, left positive
    uint32_t atUs;      // micros() when it arrived
    bool seen;          // false until the first command ever
    bool newTurn;       // a turn by an angle was asked for since the last step...
    float turnDeg;      // ...by this much, left positive
};

// The heading is kept in encoder counts: the left wheel's count minus the right one's. It stays the same while the
// robot drives straight, and a left turn lowers it.
struct Teleop {
    float speed = 0;                // m/s, after the ramp
    float turnRate = 0;             // deg/s, after the ramp
    int32_t headingZero = 0;        // counts: the difference of the wheels when balancing began
    float headingTarget = 0;        // counts from headingZero: where the difference should be now
    float turnGoal = NAN;           // counts from headingZero: where a turn by an angle ends; NAN if there is none
    float xHold = 0;                // m: the point to hold while not driving
    bool driving = false;
    bool commandsFresh = false;     // commands were arriving at the last step...
    bool commandsMoving = false;    // ...and the last one asked for motion
    bool waitingForZero = true;     // commands are ignored until one asks for no motion
    uint32_t deadmanTrips = 0;      // how often commands stopped while they asked for motion
};

// At every change of mode: at rest, holding this place and this heading, waiting for the controls to be let go.
void teleopReset(Teleop &t, int32_t wheelsDifference);

// One step while balancing.
//   sampleUs        when this step's IMU sample came
//   x               the robot's position, m
//   speedLoopStep   the speed loop of the PID cascade runs at this step
void teleopStep(Teleop &t, const DriveInput &in, const Params &p, uint32_t sampleUs, float x, bool speedLoopStep);

// How many encoder counts of difference between the wheels turn the robot by one degree.
float teleopCountsPerDegree(const Params &p);
