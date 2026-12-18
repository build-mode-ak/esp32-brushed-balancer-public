#include "control/sample_clock.h"

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <math.h>

#include "config.h"
#include "drivers/alarm_timer.h"
#include "drivers/mpu6500.h"

constexpr timer_idx_t TIMER = TIMER_0;

constexpr float   NOMINAL_PERIOD_US = 1e6f / IMU_RATE_HZ;
constexpr float   PERIOD_MIN_US = 1900.0f;      // the measured period stays within 5 % of the nominal one
constexpr float   PERIOD_MAX_US = 2100.0f;
constexpr int32_t EARLY_US      = 150;          // wake this long before the sample is expected: a poll takes 120 us
constexpr int32_t LATE_STEP_US  = 50;           // after a late wake, expect the next sample this much earlier
constexpr int32_t MIN_ALARM_US  = 50;           // an alarm nearer than this is moved out to it
constexpr int32_t RETRY_US      = 500;          // after a failure, look again this soon

constexpr uint32_t   TIMEOUT_US = 3 * 1000000 / IMU_RATE_HZ;    // no sample this long after a wake: give up
constexpr TickType_t WAIT_TICKS = pdMS_TO_TICKS(10);            // in case an alarm never comes

static TaskHandle_t task = nullptr;         // the task to wake
static float periodUs = NOMINAL_PERIOD_US;  // the sensor's sample period
static uint32_t sampleUs = 0;               // when the latest sample came, by our estimate
static bool locked = false;                 // false: the next sample starts the estimate afresh

static bool IRAM_ATTR onAlarm(void *) {
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(task, &woken);
    return woken == pdTRUE;
}

bool sampleClockBegin() {
    task = xTaskGetCurrentTaskHandle();
    return alarmTimerBegin(TIMER, (uint64_t)NOMINAL_PERIOD_US, true, onAlarm);
}

float sampleClockPeriodUs() {
    return periodUs;
}

bool sampleClockWait(SampleArrival &arrival) {
    arrival = {};
    ulTaskNotifyTake(pdTRUE, WAIT_TICKS);
    const uint32_t wokeUs = micros();
    for (;;) {
        arrival.readyPollUs = micros();
        const ImuRead answer = mpuPollReady();
        arrival.seenUs = micros();
        if (answer == ImuRead::Fresh) {
            return true;
        }
        if (answer == ImuRead::Fault || arrival.seenUs - wokeUs >= TIMEOUT_US) {
            return false;
        }
        arrival.emptyPollUs = arrival.readyPollUs;
        arrival.inTime = true;
    }
}

// The two functions below count how many periods have passed since the last sample. It is more than one if samples were
// missed, and the estimate stays locked through that.

// The sample appeared between two polls, so we know when it came. The estimate of the phase moves a quarter of the way
// to the measurement and the period a 256th, which averages out the jitter of the polls.
static void followMeasured(uint32_t measuredUs) {
    const int32_t since = (int32_t)(measuredUs - sampleUs);
    const int32_t periods = max((int32_t)lroundf(since / periodUs), (int32_t)1);
    const uint32_t expectedUs = sampleUs + lroundf(periods * periodUs);
    const int32_t error = (int32_t)(measuredUs - expectedUs);

    sampleUs = expectedUs + error / 4;
    periodUs = constrain(periodUs + error / (256.0f * periods), PERIOD_MIN_US, PERIOD_MAX_US);
}

// The sample was already there at the first poll: it came some unknown time before. We expect the next one a little
// earlier each time, until the wake is in front of it again. If in doubt we count one period too few: a sample expected
// too early is simply found by the polls, one expected too late is lost.
static void followLate(uint32_t pollUs) {
    const int32_t since = (int32_t)(pollUs - sampleUs);
    const int32_t periods = max((int32_t)floorf(since / periodUs), (int32_t)1);
    const uint32_t expectedUs = sampleUs + lroundf(periods * periodUs);
    const bool expectedLater = (int32_t)(pollUs - expectedUs) < 0;

    sampleUs = (expectedLater ? pollUs : expectedUs) - LATE_STEP_US;
}

// Sets the alarm for the moment micros() reaches targetUs.
//
// The order matters. The old alarm goes off first, so that it cannot fire while the new one is being set. A wake that
// it has already given is taken back before the new alarm is on, or it could swallow the new one's wake. And an alarm
// set behind the counter may never fire, so in that case the task wakes itself.
static void wakeAt(uint32_t targetUs) {
    timer_set_alarm(ALARM_TIMER_GROUP, TIMER, TIMER_ALARM_DIS);
    ulTaskNotifyTake(pdTRUE, 0);

    uint64_t counter = 0;
    timer_get_counter_value(ALARM_TIMER_GROUP, TIMER, &counter);
    const int32_t inUs = max((int32_t)(targetUs - micros()), MIN_ALARM_US);
    const uint64_t alarmAt = counter + inUs;
    timer_set_alarm_value(ALARM_TIMER_GROUP, TIMER, alarmAt);
    timer_set_alarm(ALARM_TIMER_GROUP, TIMER, TIMER_ALARM_EN);

    timer_get_counter_value(ALARM_TIMER_GROUP, TIMER, &counter);
    if (counter >= alarmAt) {
        timer_set_alarm(ALARM_TIMER_GROUP, TIMER, TIMER_ALARM_DIS);
        xTaskNotifyGive(task);
    }
}

void sampleClockFollow(const SampleArrival &arrival) {
    // Both polls read the status at the same point of their transfer, so the sample came halfway between their starts,
    // give or take half a poll.
    const uint32_t halfwayUs = arrival.emptyPollUs + (arrival.readyPollUs - arrival.emptyPollUs) / 2;
    if (!locked) {
        sampleUs = arrival.inTime ? halfwayUs : arrival.readyPollUs - LATE_STEP_US;
        locked = true;
    } else if (arrival.inTime) {
        followMeasured(halfwayUs);
    } else {
        followLate(arrival.readyPollUs);
    }

    // The next sample cannot come later than one period after this one was seen.
    const uint32_t targetUs = sampleUs + lroundf(periodUs) - EARLY_US;
    const uint32_t latestUs = arrival.seenUs + lroundf(periodUs) - EARLY_US;
    const bool tooLate = (int32_t)(targetUs - latestUs) > 0;
    wakeAt(tooLate ? latestUs : targetUs);
}

void sampleClockRetry() {
    locked = false;
    wakeAt(micros() + RETRY_US);
}
