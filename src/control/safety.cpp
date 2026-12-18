#include "control/safety.h"

#include <math.h>

#include "config.h"
#include "control/balancer.h"
#include "control/watchdog.h"
#include "drivers/buzzer.h"
#include "drivers/motors.h"
#include "drivers/mpu6500.h"
#include "estimation/attitude.h"

// The control task wakes just before each sample is due, so it normally finds nothing at the first look. If the sample
// is already there this many times in a row (about a second), the sensor runs faster than the 500 Hz it was set to.
constexpr uint32_t LATE_SAMPLES_LIMIT = 500;

static Mode mode = Mode::Idle;
static SensorFault sensorFault = SensorFault::None;     // stays until a reboot
static int uprightSamples = 0;                          // armed: samples near upright in a row
static uint32_t missedInRun = 0;                        // missed samples in the latest run of gaps
static uint32_t stepsSinceMiss = MISSED_SAMPLES_RUN_STEPS;      // counts up to that and stops
static bool event = false;

static void setMode(Mode newMode) {
    mode = newMode;
    uprightSamples = 0;
    event = true;
    balancerOnModeChange(newMode);
}

static void cut(Cut why) {
    const bool byWatchdog = watchdogFired();
    motorsEnable(false);
    watchdogClear();
    setMode(Mode::Idle);
    mailboxReportCut(why, byWatchdog);
}

static void refuse(Refusal why) {
    event = true;
    mailboxReportRefusal(why);
}

static void setSensorFault(SensorFault why) {
    sensorFault = why;
    event = true;
    buzzerPlay(BEEP_SENSOR, micros());
}

// Reads the sensor's settings back and compares them with what mpuInit() wrote. Returns false if the bus failed,
// which says nothing about the settings.
static bool checkSensorConfig() {
    MpuConfig config = {};
    if (!mpuReadConfig(config)) {
        return false;
    }
    if (!mpuConfigOk(config) && sensorFault == SensorFault::None) {
        setSensorFault(SensorFault::Config);
    }
    return true;
}

static void checkSensor(const SafetyInput &in) {
    if (in.firstStep) {
        checkSensorConfig();
    }
    if (sensorFault == SensorFault::None && in.lateSamplesInARow >= LATE_SAMPLES_LIMIT) {
        checkSensorConfig();
        if (sensorFault == SensorFault::None) {
            setSensorFault(SensorFault::Rate);      // the settings are right, and still it runs too fast
        }
    }
}

// Balancing rides a short gap out: a cut there is a certain fall, and one late step is not. In the other modes any
// missed sample cuts.
static void checkMissedSamples(uint32_t missed) {
    // Gaps that follow each other closely make one run, and their missed samples add up.
    if (missed > 0) {
        const bool sameRun = stepsSinceMiss < MISSED_SAMPLES_RUN_STEPS;
        missedInRun = sameRun ? missedInRun + missed : missed;
        stepsSinceMiss = 0;
    } else if (stepsSinceMiss < MISSED_SAMPLES_RUN_STEPS) {
        stepsSinceMiss++;
    }

    const bool shortGap = missed <= MISSED_SAMPLES_GAP_MAX && missedInRun <= MISSED_SAMPLES_RUN_MAX;
    const bool riddenOut = mode == Mode::Balancing && shortGap;
    if (watchdogFired() || (missed > 0 && mode != Mode::Idle && !riddenOut)) {
        cut(Cut::SamplesMissed);
    }
}

static void tryToArm(const SafetyInput &in) {
    if (sensorFault == SensorFault::None && !checkSensorConfig()) {
        refuse(Refusal::NoSample);
    } else if (sensorFault != SensorFault::None) {
        refuse(Refusal::SensorFault);
    } else if (!in.gyroBiasTaken) {
        refuse(Refusal::NoGyroBias);
    } else if (in.packOff) {
        refuse(Refusal::NoPower);
    } else {
        setMode(Mode::Armed);
    }
}

static void handleRequest(const SafetyInput &in) {
    if (in.request == Request::Arm && mode == Mode::Idle) {
        tryToArm(in);
    } else if (in.request == Request::Stop && mode != Mode::Idle) {
        setMode(Mode::Idle);
    }
}

// Armed: balancing begins once the robot has been held near upright for START_DWELL_SAMPLES in a row.
static void waitForUpright(float theta) {
    if (fabsf(theta) >= START_WINDOW_DEG) {
        uprightSamples = 0;
    } else if (++uprightSamples >= START_DWELL_SAMPLES) {
        setMode(Mode::Balancing);
    }
}

void safetyStep(const SafetyInput &in) {
    checkSensor(in);
    checkMissedSamples(in.missedSamples);
    handleRequest(in);

    if (in.packOff && mode != Mode::Idle) {
        cut(Cut::NoPower);
    }
    if (sensorFault != SensorFault::None && mode != Mode::Idle) {
        cut(Cut::SensorFault);
    }
    if (mode == Mode::Armed) {
        waitForUpright(in.theta);
    } else if (mode == Mode::Balancing && fabsf(in.theta) > in.fallAngle) {
        cut(Cut::Fall);
    }
}

bool safetyNoSample(Request request) {
    attitudeReseed();               // the robot may have been moved by the time samples come back

    const bool mustCut = watchdogFired() || mode != Mode::Idle;
    if (mustCut) {
        cut(Cut::SampleLost);
    }
    if (request == Request::Arm) {
        refuse(Refusal::NoSample);
    }
    return mustCut;
}

Mode safetyMode() {
    return mode;
}

SensorFault safetySensorFault() {
    return sensorFault;
}

void safetyClearEvent() {
    event = false;
}

bool safetyEventThisStep() {
    return event;
}
