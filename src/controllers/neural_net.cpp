#include "controllers/neural_net.h"

#include <esp_attr.h>
#include <math.h>
#include <string.h>

#include "controllers/nn_weights.h"

// %: the PC and the ESP32 both compute in 32-bit floats, so only the last bits may differ.
constexpr float SELF_TEST_TOLERANCE = 1e-3f;

static float selfTestError = NAN;
static float selfTestMicros = NAN;

// The weights are copied from flash to RAM. The other code of the firmware keeps pushing them out of the flash cache,
// and then one pass takes 150 us. From RAM it takes 30 us.
static float w0[NN_INPUTS][NN_HIDDEN1];
static float b0[NN_HIDDEN1];
static float w1[NN_HIDDEN1][NN_HIDDEN2];
static float b1[NN_HIDDEN2];
static float w2[NN_HIDDEN2];
static float b2;
static float inputOffset[NN_INPUTS];
static float inputScaleInverse[NN_INPUTS];      // a multiplication is cheaper than a division

// exp(-2a) for 0 <= a < 9, as 2^y with y = -2a / ln 2.
//
// y is split into a whole number k and a rest f between -0.5 and 0.5. 2^k only sets the exponent bits of a float. 2^f
// is a polynomial: the series of exp(f * ln 2), with the higher coefficients adjusted a little to spread the error.
static inline __attribute__((always_inline)) float expMinusTwice(float a) {
    const float y = a * -2.88539008f;
    const int k = (int)(y - 0.5f);              // y is never positive, so this rounds to the nearest
    const float f = y - (float)k;

    float p = 0.000153375775f;
    p = p * f + 0.00133998599f;
    p = p * f + 0.00961851981f;
    p = p * f + 0.0555032901f;
    p = p * f + 0.240226462f;
    p = p * f + 0.693147182f;
    p = p * f + 1.0f;

    union {
        int32_t bits;
        float value;
    } twoToK;
    twoToK.bits = (k + 127) << 23;
    return p * twoToK.value;
}

// 1 / d for 1 < d <= 2, by Newton's method. The first guess is a straight line, off by 1/17 at most, and every round
// squares the error. Three rounds are enough for a float.
static inline __attribute__((always_inline)) float reciprocal(float d) {
    float r = 24.0f / 17.0f - (8.0f / 17.0f) * d;
    r += r * (1.0f - d * r);
    r += r * (1.0f - d * r);
    r += r * (1.0f - d * r);
    return r;
}

// tanh(a) = (1 - t) / (1 + t) with t = exp(-2a).
//
// The library's tanhf() sits in flash and divides in software, which made the pass too slow. This one is within 1.4e-7
// of the exact value.
static inline __attribute__((always_inline)) float fastTanh(float x) {
    const float a = fabsf(x);
    if (a >= 9.0f) {
        return x < 0 ? -1.0f : 1.0f;            // a float cannot tell tanh(9) from 1
    }
    const float t = expMinusTwice(a);
    const float h = (1.0f - t) * reciprocal(1.0f + t);
    return x < 0 ? -h : h;
}

// One pass of the network. It runs from RAM (IRAM_ATTR) and calls nothing that sits in flash.
static float IRAM_ATTR forward(const float *features) {
    float z[NN_INPUTS];
    for (int i = 0; i < NN_INPUTS; i++) {
        z[i] = (features[i] - inputOffset[i]) * inputScaleInverse[i];
    }

    float h1[NN_HIDDEN1];
    for (int c = 0; c < NN_HIDDEN1; c++) {
        float sum = 0;
        for (int r = 0; r < NN_INPUTS; r++) {
            sum += z[r] * w0[r][c];
        }
        h1[c] = fastTanh(sum + b0[c]);
    }

    float h2[NN_HIDDEN2];
    for (int c = 0; c < NN_HIDDEN2; c++) {
        float sum = 0;
        for (int r = 0; r < NN_HIDDEN1; r++) {
            sum += h1[r] * w1[r][c];
        }
        h2[c] = fastTanh(sum + b1[c]);
    }

    float y = 0;
    for (int r = 0; r < NN_HIDDEN2; r++) {
        y += h2[r] * w2[r];
    }
    return 100.0f * (y + b2);
}

static void copyWeights() {
    memcpy(w0, NN_W0, sizeof w0);
    memcpy(b0, NN_B0, sizeof b0);
    memcpy(w1, NN_W1, sizeof w1);
    memcpy(b1, NN_B1, sizeof b1);
    for (int r = 0; r < NN_HIDDEN2; r++) {
        w2[r] = NN_W2[r][0];
    }
    b2 = NN_B2[0];
    for (int i = 0; i < NN_INPUTS; i++) {
        inputOffset[i] = NN_OFFSET[i];
        inputScaleInverse[i] = 1.0f / NN_SCALE[i];
    }
}

static void runSelfTest() {
    float worst = 0;
    const uint32_t startCycles = ESP.getCycleCount();
    for (int k = 0; k < NN_TESTS; k++) {
        const float difference = fabsf(forward(NN_TEST_IN[k]) - NN_TEST_OUT[k]);
        worst = isfinite(difference) ? max(worst, difference) : INFINITY;
    }
    const uint32_t cycles = ESP.getCycleCount() - startCycles;
    selfTestMicros = cycles / (float)ESP.getCpuFreqMHz() / NN_TESTS;
    selfTestError = worst;
}

void nnBegin() {
    copyWeights();
    runSelfTest();
}

bool nnSelfTestPassed() {
    return selfTestError <= SELF_TEST_TOLERANCE;        // false as well before nnBegin(): the error is NAN then
}

float nnSelfTestError() {
    return selfTestError;
}

float nnSelfTestMicros() {
    return selfTestMicros;
}

uint32_t nnWeightsId() {
    return NN_ID;
}

static bool same(float value, float trainedOn) {
    return fabsf(value - trainedOn) <= 1e-4f * fabsf(trainedOn);
}

static bool trainedOnTheseGains(const Params &p) {
    return same(p.lqrKth, NN_TEACHER_K_TH) && same(p.lqrKom, NN_TEACHER_K_OM) &&
           same(p.lqrKomLo, NN_TEACHER_K_OM_LO) && same(p.lqrKx, NN_TEACHER_K_X) && same(p.lqrKv, NN_TEACHER_K_V);
}

bool nnReady(const Params &p) {
    return lqrReady(p) && nnSelfTestPassed() && trainedOnTheseGains(p);
}

float nnForward(const LqrFeatures &f) {
    const float features[NN_INPUTS] = {f.tilt, f.rate, f.position, f.speed, f.rateGainShare};
    return forward(features);
}
