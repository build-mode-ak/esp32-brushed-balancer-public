#include "control/rattle.h"

#include <math.h>

constexpr uint32_t SAMPLE_EVERY = 5;        // control steps: 100 samples a second are enough
constexpr uint32_t WINDOW       = 100;      // samples: 1 s
constexpr uint32_t WINDOW_MIN   = 25;       // samples needed before a verdict
constexpr float    DEAD_BAND    = 2.0f;     // %: the command must cross from -2 to +2 (or back) to count as a flip
constexpr uint32_t FLIPS_MIN    = 12;       // flips in the window
constexpr float    SPREAD_MIN   = 6.0f;     // deg/s: standard deviation of the tilt rate in the window
constexpr uint32_t HOLD         = 80;       // samples in a row that show the rattle: 0.8 s

// The window is a ring: the newest sample replaces the oldest.
static uint8_t flips[WINDOW];               // 1 where the command changed its sign
static float rates[WINDOW];                 // the tilt rate at the same samples
static uint32_t filled = 0;                 // samples in the window so far
static uint32_t next = 0;                   // where the next sample goes

static int8_t side = 0;                     // the side of zero the command was last on: +1, -1, or 0 at the start
static uint32_t phase = 0;                  // control steps since the last sample
static uint32_t rattling = 0;               // samples in a row that showed the rattle

void rattleReset() {
    filled = 0;
    next = 0;
    side = 0;
    phase = 0;
    rattling = 0;
}

static void addSample(float u, float omegaPitch) {
    int8_t newSide = side;                  // inside the dead band the command keeps its side
    if (u > DEAD_BAND) {
        newSide = 1;
    } else if (u < -DEAD_BAND) {
        newSide = -1;
    }
    flips[next] = side != 0 && newSide != side ? 1 : 0;
    rates[next] = omegaPitch;
    side = newSide;
    next = (next + 1) % WINDOW;
    filled = min(filled + 1, WINDOW);
}

static uint32_t countFlips() {
    uint32_t count = 0;
    for (uint32_t i = 0; i < filled; i++) {
        count += flips[i];
    }
    return count;
}

// The standard deviation of the tilt rate in the window.
static float rateSpread() {
    float sum = 0;
    for (uint32_t i = 0; i < filled; i++) {
        sum += rates[i];
    }
    const float mean = sum / filled;

    float squares = 0;
    for (uint32_t i = 0; i < filled; i++) {
        squares += (rates[i] - mean) * (rates[i] - mean);
    }
    return sqrtf(squares / filled);
}

bool rattleDetected(float u, float omegaPitch) {
    if (++phase >= SAMPLE_EVERY) {
        phase = 0;
        addSample(u, omegaPitch);
        const bool shaking = filled >= WINDOW_MIN && countFlips() >= FLIPS_MIN && rateSpread() >= SPREAD_MIN;
        rattling = shaking ? rattling + 1 : 0;
    }
    return rattling > HOLD;
}
