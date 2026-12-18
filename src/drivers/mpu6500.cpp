#include "drivers/mpu6500.h"

#include "config.h"
#include "drivers/i2c_bus.h"

// Register addresses, from the MPU-6500 register map.
constexpr uint8_t REG_SMPLRT_DIV      = 0x19;
constexpr uint8_t REG_CONFIG          = 0x1A;
constexpr uint8_t REG_GYRO_CONFIG     = 0x1B;
constexpr uint8_t REG_ACCEL_CONFIG    = 0x1C;
constexpr uint8_t REG_ACCEL_CONFIG2   = 0x1D;
constexpr uint8_t REG_INT_PIN_CFG     = 0x37;
constexpr uint8_t REG_INT_ENABLE      = 0x38;
constexpr uint8_t REG_INT_STATUS      = 0x3A;
constexpr uint8_t REG_ACCEL_XOUT_H    = 0x3B;
constexpr uint8_t REG_SIGNAL_PATH_RST = 0x68;
constexpr uint8_t REG_PWR_MGMT_1      = 0x6B;
constexpr uint8_t REG_PWR_MGMT_2      = 0x6C;
constexpr uint8_t REG_WHO_AM_I        = 0x75;

constexpr uint8_t RAW_DATA_READY = 0x01;    // the same bit in INT_ENABLE and in INT_STATUS

constexpr uint8_t GYRO_RANGE_500_DPS = 1;   // FS_SEL
constexpr uint8_t ACCEL_RANGE_4_G    = 1;   // AFS_SEL

// The same code sets the low-pass filter of the gyroscope and of the accelerometer. With the filter on the sensor
// samples at 1 kHz inside, and the divider brings that down to 500 Hz.
constexpr uint8_t LOW_PASS_184_HZ = 1;
constexpr int     INTERNAL_RATE_HZ = 1000;
constexpr uint8_t SAMPLE_RATE_DIVIDER = INTERNAL_RATE_HZ / IMU_RATE_HZ - 1;
static_assert(INTERNAL_RATE_HZ % IMU_RATE_HZ == 0, "the output rate must divide the sensor's internal 1 kHz");

constexpr size_t SAMPLE_BYTES = 14;         // ACCEL_XOUT_H .. GYRO_ZOUT_L

// The sensor sends each value as two bytes, the high one first.
static int16_t bigEndian16(const uint8_t *bytes) {
    return (int16_t)((bytes[0] << 8) | bytes[1]);
}

// Returns false if the bytes are all 0x00 or all 0xFF. That is what the bus reads when no device is there.
static bool parseSample(const uint8_t *data, ImuSample &sample) {
    bool allZero = true;
    bool allOnes = true;
    for (size_t i = 0; i < SAMPLE_BYTES; i++) {
        allZero &= data[i] == 0x00;
        allOnes &= data[i] == 0xFF;
    }
    if (allZero || allOnes) {
        return false;
    }
    // The order: accelerometer X Y Z, temperature, gyroscope X Y Z.
    for (int axis = 0; axis < 3; axis++) {
        sample.accel[axis] = bigEndian16(data + 2 * axis);
        sample.gyro[axis] = bigEndian16(data + 8 + 2 * axis);
    }
    sample.temp = bigEndian16(data + 6);
    return true;
}

bool mpuInit(uint8_t *who) {
    *who = 0;
    delay(100);                                             // the sensor needs up to 100 ms after power-up

    // A few tries: the first one after power-up sometimes gets no answer.
    bool answered = false;
    for (int attempt = 0; attempt < 3 && !answered; attempt++) {
        answered = i2cReadRegs(MPU_ADDRESS, REG_WHO_AM_I, who, 1);
        if (!answered) {
            delay(10);
        }
    }
    if (!answered || *who != MPU_WHO_AM_I) {
        return false;
    }

    i2cWriteReg(MPU_ADDRESS, REG_PWR_MGMT_1, 0x80);         // reset the device
    delay(100);
    i2cWriteReg(MPU_ADDRESS, REG_SIGNAL_PATH_RST, 0x07);    // reset the gyro, accel and temperature signal paths
    delay(100);

    bool ok = i2cWriteReg(MPU_ADDRESS, REG_PWR_MGMT_1, 0x01);                       // awake, clock from the gyro PLL
    ok &= i2cWriteReg(MPU_ADDRESS, REG_PWR_MGMT_2, 0x00);                           // all six axes on
    ok &= i2cWriteReg(MPU_ADDRESS, REG_CONFIG, LOW_PASS_184_HZ);
    ok &= i2cWriteReg(MPU_ADDRESS, REG_SMPLRT_DIV, SAMPLE_RATE_DIVIDER);
    ok &= i2cWriteReg(MPU_ADDRESS, REG_GYRO_CONFIG, GYRO_RANGE_500_DPS << 3);
    ok &= i2cWriteReg(MPU_ADDRESS, REG_ACCEL_CONFIG, ACCEL_RANGE_4_G << 3);
    ok &= i2cWriteReg(MPU_ADDRESS, REG_ACCEL_CONFIG2, LOW_PASS_184_HZ);
    ok &= i2cWriteReg(MPU_ADDRESS, REG_INT_PIN_CFG, 0x00);                          // the INT pin is not wired
    ok &= i2cWriteReg(MPU_ADDRESS, REG_INT_ENABLE, RAW_DATA_READY);                 // flag a new sample
    delay(50);                                              // the gyroscope needs 35 ms to start
    return ok;
}

ImuRead mpuPollReady() {
    uint8_t status;
    if (!i2cReadRegs(MPU_ADDRESS, REG_INT_STATUS, &status, 1)) {
        return ImuRead::Fault;
    }
    // All ones means that nobody answered: the top bit of this register is never set.
    if (status == 0xFF) {
        return ImuRead::Fault;
    }
    return status & RAW_DATA_READY ? ImuRead::Fresh : ImuRead::None;
}

bool mpuReadData(ImuSample &sample) {
    uint8_t data[SAMPLE_BYTES];
    return i2cReadRegs(MPU_ADDRESS, REG_ACCEL_XOUT_H, data, SAMPLE_BYTES) && parseSample(data, sample);
}

bool mpuReadConfig(MpuConfig &config) {
    uint8_t block[REG_ACCEL_CONFIG2 - REG_SMPLRT_DIV + 1];
    if (!i2cReadRegs(MPU_ADDRESS, REG_SMPLRT_DIV, block, sizeof(block)) ||
        !i2cReadRegs(MPU_ADDRESS, REG_INT_ENABLE, &config.intEnable, 1) ||
        !i2cReadRegs(MPU_ADDRESS, REG_PWR_MGMT_1, &config.pwrMgmt1, 1)) {
        return false;
    }
    config.smplrtDiv = block[0];
    config.config = block[1];
    config.gyroConfig = block[2];
    config.accelConfig = block[3];
    config.accelConfig2 = block[4];
    // All ones means that nobody answered.
    return !(config.smplrtDiv == 0xFF && config.pwrMgmt1 == 0xFF);
}

bool mpuConfigOk(const MpuConfig &config) {
    return config.smplrtDiv == SAMPLE_RATE_DIVIDER && config.config == LOW_PASS_184_HZ &&
           config.gyroConfig == GYRO_RANGE_500_DPS << 3 && config.accelConfig == ACCEL_RANGE_4_G << 3 &&
           config.accelConfig2 == LOW_PASS_184_HZ && config.intEnable == RAW_DATA_READY && config.pwrMgmt1 == 0x01;
}
