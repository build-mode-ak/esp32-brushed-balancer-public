// A hardware timer of the ESP32 used as an alarm clock: it counts microseconds and calls a function at a given count.
//
// The alarm is one-shot on purpose. The timer driver can reload itself, but its interrupt handler then re-arms the
// alarm on its own, and an alarm that fires while the next one is being set comes a whole period late.

#pragma once

#include <Arduino.h>
#include <driver/timer.h>

constexpr timer_group_t ALARM_TIMER_GROUP = TIMER_GROUP_0;

// Starts the timer from zero. onAlarm runs in an interrupt, on the CPU core that called this function.
// armed: whether the first alarm, at alarmUs, is switched on already.
bool alarmTimerBegin(timer_idx_t timer, uint64_t alarmUs, bool armed, timer_isr_t onAlarm);
