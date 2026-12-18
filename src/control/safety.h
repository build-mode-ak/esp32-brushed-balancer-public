// The modes of the robot and every rule that switches the motors off.
//
//      IDLE  --START-->  ARMED  --held upright for 0.2 s-->  BALANCING
//        ^                 |                                     |
//        +------STOP-------+----------STOP, or any cut-----------+
//
// The motors run only in BALANCING. They are cut when the robot falls, when the IMU stops answering or too many of its
// samples are missed, when the IMU is found to be set up wrong, when the battery is switched off, and when the
// watchdog fires.
//
// A cut always ends in IDLE, never in ARMED: after a fall the robot must not start by itself in the hands that pick
// it up.

#pragma once

#include <Arduino.h>

#include "control/control.h"
#include "control/mailbox.h"

struct SafetyInput {
    float theta;                    // deg
    float fallAngle;                // deg: the parameter `fall`
    bool gyroBiasTaken;
    bool packOff;
    uint32_t missedSamples;         // samples that came and went unread before this one
    uint32_t lateSamplesInARow;     // steps in a row at which the sample was already waiting
    bool firstStep;                 // the first sample since boot
    Request request;
};

// The rules of one step, right after the tilt is known. The mode may change here.
void safetyStep(const SafetyInput &in);

// The same when no sample came. Returns true if it switched the motors off.
bool safetyNoSample(Request request);

Mode safetyMode();
SensorFault safetySensorFault();

// Whether something happened at this step: the mode changed, a START was refused, the IMU turned out to be at fault.
// A beep that was asked for then waits one step, so that it is not lost among the sounds of the event.
void safetyClearEvent();
bool safetyEventThisStep();
