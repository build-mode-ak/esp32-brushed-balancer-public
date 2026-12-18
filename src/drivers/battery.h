// The voltage of the battery pack, read through a resistor divider.
//
// It tells whether the pack is switched on (the board may be running from USB alone), and the LQR needs it to turn a
// wheel speed into percent of the battery voltage.

#pragma once

#include <Arduino.h>

// Sets up the ADC. Call before the control task starts.
void batteryBegin();

// One reading in volts, not smoothed. Only the control task calls it.
float batteryRead();
