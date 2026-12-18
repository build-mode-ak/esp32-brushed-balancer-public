// The I2C bus of the IMU. Once the robot runs, only the control task may use it.

#pragma once

#include <Arduino.h>

// The fastest the MPU-6500 can do. Reading one register still takes about 120 us.
constexpr uint32_t I2C_CLOCK_HZ = 400000;

// Frees a stuck bus, then starts it. Returns false if the bus cannot be started.
bool i2cBegin();

// If the ESP32 was reset in the middle of a transfer, the sensor still holds SDA low and waits for the rest of its
// byte. Up to nine clocks let it finish. Returns how many it took, or -1 if SDA is still low. i2cBegin() does this
// first.
int i2cRecover();

bool i2cWriteReg(uint8_t address, uint8_t reg, uint8_t value);

// Reads n registers in a row, starting at reg.
bool i2cReadRegs(uint8_t address, uint8_t reg, uint8_t *buffer, size_t n);
