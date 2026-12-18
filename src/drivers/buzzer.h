// The buzzer. You can hear when the robot is about to start, when a test push is coming, and which controller has just
// taken over.

#pragma once

#include <Arduino.h>

// Sound patterns in milliseconds: on, off, on, ... with a 0 at the end.
constexpr uint16_t BEEP_START[]  = {80, 80, 80, 80, 80, 0};                         // three short: about to balance
constexpr uint16_t BEEP_PUSH[]   = {80, 80, 80, 0};                                 // two short: a test push follows
constexpr uint16_t BEEP_SENSOR[] = {500, 200, 500, 200, 500, 0};                    // three long: the IMU is at fault
constexpr uint16_t BEEP_PID[]    = {350, 200, 350, 0};                              // two long: the PID cascade leads
constexpr uint16_t BEEP_LQR[]    = {50, 60, 50, 60, 50, 60, 50, 60, 50, 0};         // five very short: the LQR leads
constexpr uint16_t BEEP_NN[]     = {150, 120, 150, 120, 150, 0};                    // three medium: the network leads

// Makes the pin an output, silent.
void buzzerInit();

// One beep. Returns when it is over, so it is only for the start of the firmware.
void buzzerBeep(uint32_t ms);

// Starts a pattern and returns at once. buzzerUpdate() plays it on and has to be called often. Once the control task
// runs, only it may call these two; everybody else uses controlBeep().
void buzzerPlay(const uint16_t *pattern, uint32_t nowUs);
void buzzerUpdate(uint32_t nowUs);
