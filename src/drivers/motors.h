// Two brushed gear motors through two BTS7960 (IBT_2) H-bridge modules.
//
// Each module has two PWM inputs, one per direction: the PWM goes to one of them and the other stays low. Both modules
// share the enable line EN. With EN low the bridges are off and the wheels turn freely. That is the state at reset, in
// idle and after every safety cut.

#pragma once

#include <Arduino.h>

#include "drivers/wheel.h"

// Sets EN low and starts the PWM at zero on all four inputs. Returns false if the PWM cannot be set up.
bool motorsInit();

// On: the bridges follow the PWM. Off: the motors coast.
void motorsEnable(bool on);
bool motorsEnabled();

// Switches the motors off from an interrupt (control/watchdog.cpp). Returns true if they were on.
bool motorsCutFromIsr();

// The command to one wheel, -100..100 % of the battery voltage, positive forward. While EN is high, zero brakes the
// motor: both its ends are connected to ground.
void motorDrive(Wheel wheel, float percent);
