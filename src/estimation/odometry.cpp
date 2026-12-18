#include "estimation/odometry.h"

#include "config.h"

constexpr float  RAD_PER_DEG = PI / 180.0f;
constexpr size_t RING = 128;        // steps; the longest window is 100 of them

// The sum of both counts at each of the last steps. The travel over a window is the difference of two entries, so the
// window can change at any step.
static int32_t sums[RING];
static uint32_t filled = 0;         // steps stored so far
static uint32_t head = 0;           // where the next one goes

static int32_t zeroSum = 0;
static float zeroTheta = 0;
static bool zeroed = false;

void odometryReset() {
    filled = 0;
    head = 0;
    zeroed = false;
}

static uint32_t windowSteps(float windowMs, float dt) {
    return max(lroundf(min(windowMs, ODOMETRY_WINDOW_MAX_MS) / (dt * 1000.0f)), 1L);
}

// Half the sum of two counts is their mean.
static float travelMeters(int32_t sumDifference) {
    return sumDifference * 0.5f * METERS_PER_COUNT;
}

// The speed of the wheels' rim that comes from the body's own rotation, m/s.
static float bodySpeed(float omegaPitch) {
    return WHEEL_RADIUS_M * omegaPitch * RAD_PER_DEG;
}

float odometryUpdate(int32_t encoderSum, float omegaPitch, float windowMs, float dt) {
    if (!zeroed) {
        zeroSum = encoderSum;
        zeroed = true;
    }
    float encoderSpeed = 0;
    if (filled > 0) {
        const uint32_t n = min(windowSteps(windowMs, dt), min(filled, (uint32_t)RING - 1));
        const int32_t past = sums[(head + RING - n) % RING];
        encoderSpeed = travelMeters(encoderSum - past) / (n * dt);
    }
    sums[head] = encoderSum;
    head = (head + 1) % RING;
    filled = min(filled + 1, (uint32_t)RING);
    return encoderSpeed + bodySpeed(omegaPitch);
}

float odometrySpeedOver(float windowMs, float omegaPitch, float dt) {
    float encoderSpeed = 0;
    if (filled > 1) {
        const uint32_t newest = (head + RING - 1) % RING;
        const uint32_t n = min(windowSteps(windowMs, dt), min(filled - 1, (uint32_t)RING - 1));
        const int32_t past = sums[(newest + RING - n) % RING];
        encoderSpeed = travelMeters(sums[newest] - past) / (n * dt);
    }
    return encoderSpeed + bodySpeed(omegaPitch);
}

void odometryZero(int32_t encoderSum, float theta) {
    zeroSum = encoderSum;
    zeroTheta = theta;
    zeroed = true;
}

float odometryDistance(int32_t encoderSum, float theta) {
    const float wheelTravel = travelMeters(encoderSum - zeroSum);
    const float bodyRotation = WHEEL_RADIUS_M * (theta - zeroTheta) * RAD_PER_DEG;
    return wheelTravel + bodyRotation;
}
