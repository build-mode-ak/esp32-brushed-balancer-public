// Keeps the control task in step with the IMU.
//
// The MPU-6500 makes a sample every 2 ms, but by its own oscillator, which drifts against the ESP32's clock. A loop on
// a plain 2 ms timer would slowly slide across the samples and read some late and some twice. The usual answer is the
// sensor's INT pin, but this board has no free pin for it.
//
// So the task follows the sensor. A hardware timer wakes it a little before the next sample is due, and the task asks
// the sensor "ready?" until the answer is yes. That shows when the sample really came, which corrects the guess for
// the next one.

#pragma once

#include <Arduino.h>

// How the latest sample was found. All times are micros().
struct SampleArrival {
    uint32_t emptyPollUs;       // the start of the last poll that found nothing
    uint32_t readyPollUs;       // the start of the poll that found the sample
    uint32_t seenUs;            // the end of that poll
    bool inTime;                // false: the sample was already waiting at the first poll
};

// Call from the control task: the timer wakes the task that called this.
bool sampleClockBegin();

// Sleeps until the next sample is due, then polls the sensor until it is there. Returns false if no sample came or
// the bus failed.
bool sampleClockWait(SampleArrival &arrival);

// After a sample: corrects the estimate of the sensor's clock and sets the next wake.
void sampleClockFollow(const SampleArrival &arrival);

// After a failure: forgets the sensor's phase and looks again soon.
void sampleClockRetry();

// The sensor's sample period as measured, microseconds.
float sampleClockPeriodUs();
