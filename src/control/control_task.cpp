// The task that runs the control loop: one step for every sample of the IMU.
//
// It has CPU core 1 almost to itself, at a priority above everything else there, and Wi-Fi stays on core 0. The loop
// must never wait for the screen, the flash or the network.

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <math.h>

#include "app/telemetry.h"
#include "config.h"
#include "control/balancer.h"
#include "control/control.h"
#include "control/mailbox.h"
#include "control/sample_clock.h"
#include "control/watchdog.h"
#include "drivers/battery.h"
#include "drivers/buzzer.h"
#include "drivers/motors.h"
#include "drivers/mpu6500.h"
#include "estimation/attitude.h"
#include "estimation/odometry.h"

constexpr UBaseType_t TASK_PRIORITY = 10;       // Arduino's loop() runs at 1 on the same core
constexpr uint32_t    TASK_STACK    = 4096;
constexpr BaseType_t  TASK_CORE     = 1;

constexpr uint32_t BATTERY_EVERY  = 5;          // steps: 10 ms
constexpr uint32_t PACK_OFF_READS = 2;          // low readings in a row: one glitch of the ADC is not an empty pack

static ControlState state = {};                 // the task's own copy of what it publishes

static uint32_t lastSeenUs = 0;                 // when the previous sample was seen
static bool haveLast = false;
static uint32_t lateSamplesInARow = 0;

// The longest gap between two samples and the longest way from a sample to the motors are kept per second.
static uint32_t healthSteps = 0;
static uint32_t longestGapUs = 0;               // of the second that is running now
static uint32_t longestLatencyUs = 0;

// Compares the sample with the one before: how long ago was that, and were any missed in between?
static SampleTiming timeSample(const SampleArrival &arrival, uint32_t *gapUs) {
    SampleTiming timing = {};
    timing.sampleUs = arrival.seenUs;
    timing.first = !haveLast;

    const uint32_t gap = haveLast ? arrival.seenUs - lastSeenUs : 0;
    const float periodUs = sampleClockPeriodUs();
    if (gap > 1.5f * periodUs) {
        timing.missedSamples = lroundf(gap / periodUs) - 1;
    }
    const bool inTime = arrival.inTime || timing.missedSamples > 0;
    lateSamplesInARow = inTime ? 0 : lateSamplesInARow + 1;
    timing.lateSamplesInARow = lateSamplesInARow;

    lastSeenUs = arrival.seenUs;
    haveLast = true;
    *gapUs = gap;
    return timing;
}

static void updateHealth(uint32_t missed, uint32_t gapUs, uint32_t latencyUs) {
    state.samples++;
    state.missedSamples += missed;
    longestGapUs = max(longestGapUs, gapUs);
    longestLatencyUs = max(longestLatencyUs, latencyUs);
    if (++healthSteps >= IMU_RATE_HZ) {
        healthSteps = 0;
        state.longestGapUs = longestGapUs;
        state.longestLatencyUs = longestLatencyUs;
        longestGapUs = 0;
        longestLatencyUs = 0;
    }
}

static void readBattery() {
    static uint32_t steps = 0;
    static uint32_t lowReads = 0;
    if (++steps < BATTERY_EVERY) {
        return;
    }
    steps = 0;
    const float volts = batteryRead();
    lowReads = volts < NO_POWER_V ? lowReads + 1 : 0;
    balancerSetBattery(volts, lowReads >= PACK_OFF_READS);
}

static void processSample(const ImuSample &sample, const SampleArrival &arrival) {
    uint32_t gapUs = 0;
    const SampleTiming timing = timeSample(arrival, &gapUs);
    balancerStep(sample, timing);
    updateHealth(timing.missedSamples, gapUs, micros() - arrival.seenUs);

    readBattery();              // after the motors have their command, so it adds nothing to the delay
}

// A point for the charts of the web page, every few steps.
static void sendToCharts() {
    static uint32_t steps = 0;
    if (++steps >= CHART_EVERY_STEPS) {
        steps = 0;
        telemetryPush(state.samples, state);
    }
}

static void controlTask(void *) {
    if (!sampleClockBegin() || !watchdogBegin()) {
        mailboxReportTimerFailure();
        vTaskDelete(nullptr);
        return;
    }
    for (;;) {
        SampleArrival arrival;
        ImuSample sample;
        const bool fresh = sampleClockWait(arrival) && mpuReadData(sample);
        if (fresh) {
            watchdogRestart();
            processSample(sample, arrival);
        } else {
            balancerNoSample();
            state.busFaults++;
        }
        buzzerUpdate(micros());

        if (fresh) {
            sampleClockFollow(arrival);
        } else {
            sampleClockRetry();
        }

        balancerFillState(state);
        mailboxPublish(state);
        if (fresh) {
            sendToCharts();
        }
    }
}

void controlBegin() {
    motorsEnable(false);
    batteryBegin();
    attitudeReset();
    odometryReset();
    xTaskCreatePinnedToCore(controlTask, "control", TASK_STACK, nullptr, TASK_PRIORITY, nullptr, TASK_CORE);
}
