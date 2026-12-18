// Everything that passes between the control task and the rest of the firmware.
//
// The screen, the buttons and the web server run in other tasks and never touch the control loop's variables. They
// leave a request here (the functions of control.h do that) and the control task takes it at its next step. The other
// way, the control task leaves a copy of its state after every step and everybody reads that copy.

#pragma once

#include <Arduino.h>

#include "control/control.h"
#include "control/teleop.h"

enum class Request : uint8_t { None, Arm, Stop };

// The requests, as the control task takes them. Taking one empties its place.
Request mailboxTakeRequest();
bool mailboxTakeKick();
const uint16_t *mailboxTakeBeep();          // nullptr if none waits
DriveInput mailboxTakeDrive();              // the newest drive command; a turn is handed over once

// The controller that was asked for. The control task sets it back to the PID after a fallback.
Controller mailboxSelected();
void mailboxSelect(Controller controller);

void mailboxPostBeep(const uint16_t *pattern);

// What the control task reports.
void mailboxReportCut(Cut why, bool byWatchdog);
void mailboxReportRefusal(Refusal why);
void mailboxReportTimerFailure();

// Puts the state where other tasks can read it. Fills in the cuts and refusals reported above.
void mailboxPublish(ControlState &state);
