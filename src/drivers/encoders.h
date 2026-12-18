// Two quadrature Hall encoders on the motor shafts, counted by the ESP32's pulse counter hardware (PCNT).
//
// Every edge of both signals is counted ("x4"), 1320 counts per turn of the wheel. The hardware does the counting, so
// no pulse is lost while the CPU is busy.

#pragma once

#include <Arduino.h>

#include "drivers/wheel.h"

// Starts both counters from zero. Returns false if they cannot be set up.
bool encodersInit();

// Adds what the 16-bit hardware counters have moved since the last call to the 32-bit counts. Call it at least once a
// second: a counter must not move by more than half its range in between. Any task may call it.
void encodersUpdate();

// Counts since encodersInit(), as of the last encodersUpdate(). They grow while the robot rolls forward.
int32_t encoderCount(Wheel wheel);
