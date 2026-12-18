// The screen and the two buttons on the board.
//
// START button (GPIO35)
//   idle         the robot starts one second after the button is let go, with three beeps. Hold it upright: it begins
//                to balance once it has been near upright for a moment.
//   otherwise    STOP at once. A press during that second calls the start off.
//
// SELECT button (GPIO0)
//   idle         picks a setting: kp, ki, kd, ... Turn either wheel by hand to change it, forward for more. The new
//                value works at once and is saved by itself.
//   balancing    a test push, two seconds after the button is let go, with two beeps.

#pragma once

#include <Arduino.h>

void uiBegin();

// Buttons, settings and messages. Call at every pass of the main loop.
void uiUpdate(uint32_t nowMs);

// Draws what has changed. 20 times a second is enough.
void uiDraw(uint32_t nowMs);
