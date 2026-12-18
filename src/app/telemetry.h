// Live data for the charts of the web page.
//
// The control task must never wait for the network. So it drops a point into a ring buffer 100 times a second and goes
// on, and the web task picks the points up when it has time. One task writes and one reads, so no lock is needed. If
// the reader is too slow, it skips the oldest points.

#pragma once

#include <Arduino.h>

#include "control/control.h"

// One point, as it travels to the page: little-endian, no gaps. web/index.html and tools/record.py read this layout.
struct __attribute__((packed)) ChartSample {
    uint32_t step;          // the control step, 2 ms each
    int16_t theta;          // 0.01 deg
    int16_t thetaTarget;    // 0.01 deg
    int16_t omegaPitch;     // 0.1 deg/s
    int16_t u;              // 0.01 %: the command to the wheels
    int16_t uPid;           // 0.01 %: what each controller asked for, CHART_NONE if it was not computed
    int16_t uLqr;
    int16_t uNetwork;
    int16_t v;              // mm/s
    int16_t vRef;           // mm/s
    int16_t omegaYaw;       // 0.1 deg/s
    int16_t wRef;           // 0.1 deg/s
    uint8_t flags;          // bits 0-1 the mode, bits 2-3 the leader, bit 4 motors on, bit 5 driving
    uint8_t reserved;
};
static_assert(sizeof(ChartSample) == 28, "the web page reads this layout");

constexpr int16_t CHART_NONE = INT16_MIN;
constexpr uint32_t CHART_EVERY_STEPS = 5;       // 100 points a second

// Called by the control task.
void telemetryPush(uint32_t step, const ControlState &state);

// Copies up to `max` points, oldest first. *dropped is how many were skipped. Only one task may call it.
size_t telemetryRead(ChartSample *out, size_t max, uint32_t *dropped);
