// The settings that can be changed while the robot runs. The control loop, the web page and the screen share them.
//
// A change works at once: the control task takes a fresh copy at every step. It goes to flash a little later, and only
// while the motors are off, because writing to flash stops both CPU cores for milliseconds.
//
// The first values are the DEFAULT_ constants of config.h.

#pragma once

#include <Arduino.h>

struct Params {
    // PID cascade, angle loop
    float kp;           // % per degree
    float ki;           // % per degree-second
    float kd;           // % per deg/s
    float thetaRef;     // deg: what theta reads when the robot is in balance

    // PID cascade, speed loop
    float kv;           // degrees per m/s
    float kvi;          // degrees per metre
    float thetaMax;     // deg: the largest lean
    float vWin;         // ms: averaging window of the speed

    // PID cascade, position loop
    float kx;           // m/s per metre
    float vMax;         // m/s: the fastest way back to the point

    // Limits
    float uMax;         // %: the largest command
    float fall;         // deg: beyond this tilt the motors are switched off

    // Test push
    float kickU;        // %
    float kickMs;       // ms

    // Driving and turning
    float driveVMax;    // m/s
    float driveAcc;     // m/s^2
    float wMax;         // deg/s
    float wAcc;         // deg/s^2
    float driveHold;    // ms without a command before the robot stops by itself
    float kYaw;         // % per encoder count of heading error
    float kWff;         // % per deg/s of turn rate
    float turnLimit;    // %: the most that turning may change the command of a wheel
    float bEff;         // m: the distance between the wheels; 0 switches turning off
    float imuRoll;      // deg: how far the IMU is rolled about the forward axis

    // LQR
    float lqrKth;       // k_th, % per degree; 0 switches the LQR (and the network) off
    float lqrKom;       // k_om, % per deg/s, while the motors pull
    float lqrKomLo;     // k_om_lo, % per deg/s, while they pull nothing
    float lqrKx;        // k_x, % per metre
    float lqrKv;        // k_v, % per m/s
    float lqrKi;        // k_i, % per metre-second
    float xLim;         // m: a larger position error counts as this much
    float lqrVTc;       // ms: slower motion is measured by the encoders, quicker by the IMU; 0: encoders only
    float momA;         // ms: angular momentum, see controllers/lqr.cpp
    float momB;         // degree-seconds per m/s: the same
    float lqrLoad;      // %: from this pull of the motors on, k_om counts in full; 0: always
    float lqrHold;      // ms: how long it stays up after the motors let go
    float lqrVff;       // the share of the back-EMF added to the command while driving
    float lqrFb;        // deg: beyond this the PID cascade takes over; 0: never

    // Neural network: when the PID cascade takes over
    float nnFb;         // deg: beyond this tilt
    float nnDu;         // %: farther than this from the LQR's command...
    float nnDuMs;       // ms: ...for longer than this
};

// A row of the table: where the value is, its range and how the web page shows it.
struct ParamInfo {
    const char *key;            // its name on the web page and in flash, 15 characters at most
    float Params::*field;
    float min;
    float max;
    float def;
    float step;                 // one click of the +/- buttons, or of a wheel turned by hand
    const char *group;          // its heading on the page
    const char *label;          // what it is, with the unit
};

extern const ParamInfo PARAM_INFO[];
extern const size_t PARAM_COUNT;

// Loads the values kept in flash. Call once, before the control task starts.
void paramsBegin();

// Copies all of them. Returns a number that grows with every change, so a reader can tell that its copy is old.
// Any task may call it.
uint16_t paramsGet(Params &p);

// Changes one, within its range. Returns false if there is no such key or the value is not a number. Any task may call
// it.
bool paramsSet(const char *key, float value);

// Back to the values of config.h.
void paramsRestoreDefaults();

// Whether a change has not been written to flash yet.
bool paramsUnsaved();

// Writes one changed value to flash, a second after the last change. Call it regularly, and only while the robot is
// idle. It is one value per call so that the caller can check the mode before each write.
void paramsSaveStep();
