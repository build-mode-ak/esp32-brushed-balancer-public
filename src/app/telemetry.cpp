#include "app/telemetry.h"

#include <atomic>
#include <math.h>

constexpr uint32_t RING = 64;       // points: 0.64 s; a power of two

static ChartSample ring[RING];
static std::atomic<uint32_t> written{0};    // points written since boot
static uint32_t readSoFar = 0;              // points read or skipped since boot

// A float as a scaled 16-bit integer.
static int16_t scaled(float value, float scale) {
    if (isnan(value)) {
        return CHART_NONE;
    }
    const float x = value * scale;
    return (int16_t)constrain(lroundf(x), -32767L, 32767L);
}

void telemetryPush(uint32_t step, const ControlState &s) {
    const uint32_t index = written.load(std::memory_order_relaxed);
    ChartSample &c = ring[index % RING];
    c.step = step;
    c.theta = scaled(s.theta, 100.0f);
    c.thetaTarget = scaled(s.thetaTarget, 100.0f);
    c.omegaPitch = scaled(s.omegaPitch, 10.0f);
    c.u = scaled(s.u, 100.0f);
    c.uPid = scaled(s.uPid, 100.0f);
    c.uLqr = scaled(s.uLqr, 100.0f);
    c.uNetwork = scaled(s.uNetwork, 100.0f);
    c.v = scaled(s.v, 1000.0f);
    c.vRef = scaled(s.vRef, 1000.0f);
    c.omegaYaw = scaled(s.omegaYaw, 10.0f);
    c.wRef = scaled(s.wRef, 10.0f);
    c.flags = (uint8_t)s.mode | ((uint8_t)s.leader << 2) | (s.motorsOn ? 0x10 : 0) | (s.driving ? 0x20 : 0);
    c.reserved = 0;
    // Counted only when it is complete, so the reader never sees half a point.
    written.store(index + 1, std::memory_order_release);
}

size_t telemetryRead(ChartSample *out, size_t max, uint32_t *dropped) {
    const uint32_t head = written.load(std::memory_order_acquire);
    uint32_t skipped = 0;
    // If the writer has gone round the ring, the oldest points are lost. One more is skipped, because the writer may be
    // working on it right now.
    if (head - readSoFar > RING - 1) {
        skipped = head - readSoFar - (RING - 1);
        readSoFar = head - (RING - 1);
    }
    size_t n = 0;
    while (readSoFar != head && n < max) {
        out[n++] = ring[readSoFar % RING];
        readSoFar++;
    }
    if (dropped != nullptr) {
        *dropped = skipped;
    }
    return n;
}
