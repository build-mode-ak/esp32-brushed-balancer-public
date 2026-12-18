#include "drivers/alarm_timer.h"

constexpr uint32_t DIVIDER = 80;        // the 80 MHz bus clock down to 1 MHz

bool alarmTimerBegin(timer_idx_t timer, uint64_t alarmUs, bool armed, timer_isr_t onAlarm) {
    timer_config_t c = {};
    c.alarm_en = armed ? TIMER_ALARM_EN : TIMER_ALARM_DIS;
    c.counter_en = TIMER_PAUSE;
    c.intr_type = TIMER_INTR_LEVEL;
    c.counter_dir = TIMER_COUNT_UP;
    c.auto_reload = TIMER_AUTORELOAD_DIS;
    c.divider = DIVIDER;

    return timer_init(ALARM_TIMER_GROUP, timer, &c) == ESP_OK &&
           timer_set_counter_value(ALARM_TIMER_GROUP, timer, 0) == ESP_OK &&
           timer_set_alarm_value(ALARM_TIMER_GROUP, timer, alarmUs) == ESP_OK &&
           timer_isr_callback_add(ALARM_TIMER_GROUP, timer, onAlarm, nullptr, 0) == ESP_OK &&
           timer_enable_intr(ALARM_TIMER_GROUP, timer) == ESP_OK &&
           timer_start(ALARM_TIMER_GROUP, timer) == ESP_OK;
}
