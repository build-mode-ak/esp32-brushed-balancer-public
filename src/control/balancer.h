// One step of the control loop: from a fresh IMU sample to the commands of the two motors.

#pragma once

#include <Arduino.h>

#include "control/control.h"
#include "drivers/mpu6500.h"

// How the sample of this step came.
struct SampleTiming {
    uint32_t sampleUs;              // micros() when it was seen
    uint32_t missedSamples;         // samples that came and went unread before it
    uint32_t lateSamplesInARow;     // steps in a row at which the sample was already waiting
    bool first;                     // the first one since boot
};

void balancerStep(const ImuSample &sample, const SampleTiming &timing);

// No sample came (a timeout or a bus fault). The motors must not run blind.
void balancerNoSample();

// Called by safety.cpp at the moment the mode changes: all loops start afresh.
void balancerOnModeChange(Mode mode);

void balancerSetBattery(float volts, bool packOff);

// Fills in what the robot is doing and what the controllers ask for.
void balancerFillState(ControlState &state);
