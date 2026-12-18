#include "control/watchdog.h"

#include "config.h"
#include "drivers/alarm_timer.h"
#include "drivers/motors.h"

constexpr timer_idx_t TIMER = TIMER_1;

static volatile bool fired = false;

// With EN already low this does nothing, so an alarm while the robot is idle is harmless.
static bool IRAM_ATTR onAlarm(void *) {
    if (motorsCutFromIsr()) {
        fired = true;
    }
    return false;
}

bool watchdogBegin() {
    return alarmTimerBegin(TIMER, EN_WATCHDOG_US, false, onAlarm);
}

void watchdogRestart() {
    timer_set_counter_value(ALARM_TIMER_GROUP, TIMER, 0);
    timer_set_alarm(ALARM_TIMER_GROUP, TIMER, TIMER_ALARM_EN);      // an alarm that fires switches itself off
}

bool watchdogFired() {
    return fired;
}

void watchdogClear() {
    fired = false;
}
