// Detects rattling gears: the motors bounce back and forth inside the free play of the gearbox.
//
// The body hardly moves while this happens, so no limit on the tilt would notice it. What gives it away is a command
// that keeps jumping between plus and minus while the tilt rate shakes. Both are watched over the last second.

#pragma once

#include <Arduino.h>

void rattleReset();

// Call at every control step, with the command (%) and the tilt rate (deg/s). Returns true once the gears have been
// rattling for 0.8 s.
bool rattleDetected(float u, float omegaPitch);
