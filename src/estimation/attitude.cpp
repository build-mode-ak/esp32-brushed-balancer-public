#include "estimation/attitude.h"

#include <math.h>

#include "config.h"

constexpr float DEG_PER_RAD = 180.0f / (float)PI;
constexpr float ACCEL_SHARE = IMU_DT / (ATTITUDE_TAU_S + IMU_DT);       // k of the filter

// The robot stands still if no axis changes by more than this over a second. A hand cannot hold it that still, so a
// slow turn in somebody's hands is not mistaken for the gyroscope's bias. To keep the sensor's noise out, means of
// 10 samples are compared, not single samples.
constexpr int   REST_SAMPLES         = IMU_RATE_HZ;
constexpr int   REST_BLOCK           = 10;
constexpr float REST_GYRO_SPREAD_DPS = 1.0f;
constexpr float REST_ACCEL_SPREAD_G  = 0.02f;
static_assert(REST_SAMPLES % REST_BLOCK == 0, "a window must hold whole blocks");

// One second of samples, in raw sensor units.
struct RestWindow {
    int n;                                      // samples so far
    int32_t gyroSum[3];                         // over the whole window
    int32_t blockGyro[3], blockAccel[3];        // over the block being filled
    int32_t gyroMin[3], gyroMax[3];             // the smallest and largest block sums
    int32_t accelMin[3], accelMax[3];
};

static Attitude att = {};
static bool seeded = false;         // false: the next sample sets theta from the accelerometer
static RestWindow window;
static float rollDeg = 0;
static float rollCos = 1;
static float rollSin = 0;

static float wrapDeg(float deg) {
    while (deg > 180.0f) deg -= 360.0f;
    while (deg < -180.0f) deg += 360.0f;
    return deg;
}

// --- The gyroscope's bias ---

static void windowReset(RestWindow &w) {
    w = RestWindow{};
    for (int axis = 0; axis < 3; axis++) {
        w.gyroMin[axis] = w.accelMin[axis] = INT32_MAX;
        w.gyroMax[axis] = w.accelMax[axis] = INT32_MIN;
    }
}

static void windowAdd(RestWindow &w, const ImuSample &s) {
    for (int axis = 0; axis < 3; axis++) {
        w.gyroSum[axis] += s.gyro[axis];
        w.blockGyro[axis] += s.gyro[axis];
        w.blockAccel[axis] += s.accel[axis];
    }
    w.n++;
    if (w.n % REST_BLOCK != 0) {
        return;
    }
    for (int axis = 0; axis < 3; axis++) {      // the block is full
        w.gyroMin[axis] = min(w.gyroMin[axis], w.blockGyro[axis]);
        w.gyroMax[axis] = max(w.gyroMax[axis], w.blockGyro[axis]);
        w.accelMin[axis] = min(w.accelMin[axis], w.blockAccel[axis]);
        w.accelMax[axis] = max(w.accelMax[axis], w.blockAccel[axis]);
        w.blockGyro[axis] = w.blockAccel[axis] = 0;
    }
}

static bool windowStill(const RestWindow &w) {
    int32_t gyroSpread = 0;
    int32_t accelSpread = 0;
    for (int axis = 0; axis < 3; axis++) {
        gyroSpread = max(gyroSpread, w.gyroMax[axis] - w.gyroMin[axis]);
        accelSpread = max(accelSpread, w.accelMax[axis] - w.accelMin[axis]);
    }
    const float gyroSpreadDps = gyroSpread / (float)REST_BLOCK / GYRO_LSB_PER_DPS;
    const float accelSpreadG = accelSpread / (float)REST_BLOCK / ACCEL_LSB_PER_G;
    return gyroSpreadDps < REST_GYRO_SPREAD_DPS && accelSpreadG < REST_ACCEL_SPREAD_G;
}

static void learnBias(const ImuSample &s, bool motorsOff) {
    if (!motorsOff) {
        windowReset(window);
        return;
    }
    windowAdd(window, s);
    if (window.n < REST_SAMPLES) {
        return;
    }
    if (windowStill(window)) {
        for (int axis = 0; axis < 3; axis++) {
            att.gyroBiasDps[axis] = (float)window.gyroSum[axis] / window.n / GYRO_LSB_PER_DPS;
        }
        att.biasCount++;
    }
    windowReset(window);
}

// --- The filter ---

void attitudeReset() {
    att = {};
    seeded = false;
    windowReset(window);
}

void attitudeReseed() {
    seeded = false;
}

void attitudeSetRoll(float deg) {
    if (deg == rollDeg) {
        return;
    }
    rollDeg = deg;
    rollCos = cosf(deg / DEG_PER_RAD);
    rollSin = sinf(deg / DEG_PER_RAD);
}

void attitudeUpdate(const ImuSample &sample, bool motorsOff) {
    // The module sits with its X axis up and its Y axis forward. When the body leans forward by theta, gravity shows as
    // cos(theta) on X and as -sin(theta) on Y.
    att.thetaAcc = atan2f(-(float)sample.accel[1], (float)sample.accel[0]) * DEG_PER_RAD;

    const float gx = sample.gyro[0] / GYRO_LSB_PER_DPS - att.gyroBiasDps[0];
    const float gz = sample.gyro[2] / GYRO_LSB_PER_DPS - att.gyroBiasDps[2];

    // The module's Z axis lies along the wheel axle, but not exactly: it is rolled by a small angle r about the forward
    // axis, so a part of the turn rate shows up in the pitch rate. Both gyroscope axes see a mix:
    //     gx = yaw * cos(r) - pitch * sin(r)
    //     gz = yaw * sin(r) + pitch * cos(r)
    // Turning the pair back by r separates them.
    att.omegaPitch = gz * rollCos - gx * rollSin;
    att.omegaYaw = gx * rollCos + gz * rollSin;

    if (seeded) {
        att.theta = wrapDeg(att.theta + att.omegaPitch * IMU_DT);
        att.theta = wrapDeg(att.theta + ACCEL_SHARE * wrapDeg(att.thetaAcc - att.theta));
    } else {
        att.theta = att.thetaAcc;
        seeded = true;
    }

    learnBias(sample, motorsOff);
}

const Attitude &attitudeGet() {
    return att;
}
