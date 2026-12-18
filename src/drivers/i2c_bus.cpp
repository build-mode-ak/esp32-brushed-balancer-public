#include "drivers/i2c_bus.h"

#include <Wire.h>

#include "config.h"

constexpr uint32_t RECOVER_HALF_PERIOD_US = 5;      // the recovery clocks run at 100 kHz

// On an I2C bus a line is either pulled low or let go, and a resistor pulls it up.
static void release(int pin) {
    pinMode(pin, INPUT_PULLUP);
}

static void pullLow(int pin) {
    digitalWrite(pin, LOW);
    pinMode(pin, OUTPUT);
}

int i2cRecover() {
    release(PIN_I2C_SDA);
    release(PIN_I2C_SCL);
    delayMicroseconds(RECOVER_HALF_PERIOD_US);

    // Clock the device until it lets SDA go: at most one byte and its acknowledge bit.
    int clocks = 0;
    while (digitalRead(PIN_I2C_SDA) == LOW && clocks < 9) {
        pullLow(PIN_I2C_SCL);
        delayMicroseconds(RECOVER_HALF_PERIOD_US);
        release(PIN_I2C_SCL);
        delayMicroseconds(RECOVER_HALF_PERIOD_US);
        clocks++;
    }

    // A STOP condition: SDA rises while SCL is high.
    pullLow(PIN_I2C_SDA);
    delayMicroseconds(RECOVER_HALF_PERIOD_US);
    release(PIN_I2C_SDA);
    delayMicroseconds(RECOVER_HALF_PERIOD_US);
    return digitalRead(PIN_I2C_SDA) == HIGH ? clocks : -1;
}

bool i2cBegin() {
    Wire.end();
    i2cRecover();
    return Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, I2C_CLOCK_HZ);
}

bool i2cWriteReg(uint8_t address, uint8_t reg, uint8_t value) {
    Wire.beginTransmission(address);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;
}

bool i2cReadRegs(uint8_t address, uint8_t reg, uint8_t *buffer, size_t n) {
    Wire.beginTransmission(address);
    Wire.write(reg);
    // No STOP here: a repeated START goes between the register address and the read.
    if (Wire.endTransmission(false) != 0) {
        return false;
    }
    if (Wire.requestFrom(address, n, true) != n) {
        return false;
    }
    for (size_t i = 0; i < n; i++) {
        buffer[i] = Wire.read();
    }
    return true;
}
