// The last line of defence: a hardware timer that switches the motors off if the control task gets stuck.
//
// A stuck I2C bus can hold the task inside the bus driver for a whole second with the motors still powered. So every
// sample that is read restarts this timer, and if none is read for 10 ms its interrupt pulls the drivers' EN line low
// without waiting for the task.

#pragma once

#include <Arduino.h>

// Call from the control task, so that the interrupt lands on its CPU core.
bool watchdogBegin();

// A sample was read: start counting again.
void watchdogRestart();

// True after the watchdog has switched the motors off, until watchdogClear().
bool watchdogFired();
void watchdogClear();
