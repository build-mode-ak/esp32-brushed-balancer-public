// The MPU-6500 accelerometer and gyroscope.
//
// It is set to +-4 g, +-500 deg/s and 500 samples a second, with its 184 Hz low-pass filter on (2.9 ms of delay). Its
// INT pin is not connected, so the firmware asks the status register whether a new sample is ready.

#pragma once

#include <Arduino.h>

constexpr uint8_t MPU_ADDRESS      = 0x68;      // the module pulls its AD0 pin down
constexpr uint8_t MPU_WHO_AM_I     = 0x70;      // what an MPU-6500 answers in its WHO_AM_I register

// Raw readings to physical units, for the ranges set in mpuInit().
constexpr float ACCEL_LSB_PER_G   = 8192.0f;    // +-4 g
constexpr float GYRO_LSB_PER_DPS  = 65.5f;      // +-500 deg/s

// One sample, raw, each axis in the sensor's own frame: [0] = X, [1] = Y, [2] = Z.
struct ImuSample {
    int16_t accel[3];
    int16_t temp;
    int16_t gyro[3];
};

enum class ImuRead : uint8_t {
    None,       // no new sample yet
    Fresh,      // a new sample waits
    Fault,      // the bus failed, or nobody drove it (the bytes are all 0x00 or all 0xFF)
};

// Resets the sensor and sets it up, after i2cBegin(). Returns false if it is not an MPU-6500 or does not answer; *who
// is what it said (0 if nothing).
bool mpuInit(uint8_t *who);

// mpuPollReady() reads one byte, so it can be repeated quickly until the sample is there. It reports each sample as
// Fresh exactly once. mpuReadData() then reads the sample itself.
ImuRead mpuPollReady();
bool mpuReadData(ImuSample &sample);

// The registers that set the rate and the scale of the samples, as read back from the sensor.
struct MpuConfig {
    uint8_t smplrtDiv;      // 0x19
    uint8_t config;         // 0x1A
    uint8_t gyroConfig;     // 0x1B
    uint8_t accelConfig;    // 0x1C
    uint8_t accelConfig2;   // 0x1D
    uint8_t intEnable;      // 0x38
    uint8_t pwrMgmt1;       // 0x6B
};

// A loose wire or a dip in the supply can reset the sensor while the ESP32 runs on. It still answers then, but at
// another rate and scale, and the robot would fall. So its settings are read back before every start. mpuReadConfig()
// returns false if the bus failed, which says nothing about the settings.
bool mpuReadConfig(MpuConfig &config);
bool mpuConfigOk(const MpuConfig &config);
