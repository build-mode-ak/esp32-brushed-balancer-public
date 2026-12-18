// A self-balancing robot on two brushed DC motors, with three ways to balance: PID, LQR and a small neural network.
//
//   config.h        pins, mechanics and gains of this robot
//   drivers/        the hardware: IMU, motors, encoders, battery, buzzer, display
//   estimation/     tilt and speed from the raw sensor readings
//   controllers/    the PID cascade, the LQR and the neural network
//   control/        the control loop, 500 times a second, and its safety rules
//   app/            settings, screen and buttons, Wi-Fi and the web page
//
// To see how the robot balances, start with balancerStep() in control/balancer.cpp.
//
// setup() starts two tasks: the control loop on CPU core 1 and the web server on core 0. loop() does what can wait: the
// screen, the buttons and saving settings to flash.

#include <Arduino.h>

#include "app/params.h"
#include "app/ui.h"
#include "app/web_server.h"
#include "config.h"
#include "control/control.h"
#include "controllers/neural_net.h"
#include "drivers/buzzer.h"
#include "drivers/display.h"
#include "drivers/encoders.h"
#include "drivers/i2c_bus.h"
#include "drivers/motors.h"
#include "drivers/mpu6500.h"

constexpr uint32_t REDRAW_MS = 50;

static bool running = false;        // false: something did not start, the screen shows what

static void showFault(const char *line1, const char *line2) {
    showError(line1, line2);
    Serial.printf("[balancer] HALT: %s, %s\n", line1, line2);
}

static bool startImu() {
    i2cBegin();
    uint8_t whoAmI = 0;
    if (mpuInit(&whoAmI)) {
        return true;
    }
    char detail[40];
    snprintf(detail, sizeof(detail), "no MPU-6500 on I2C (answer 0x%02X)", whoAmI);
    showFault("IMU", detail);
    return false;
}

// Returns false if a part does not work.
static bool startHardware() {
    const bool motorsOk = motorsInit();         // first of all: it switches the motors off
    buzzerInit();
    buzzerBeep(100);
    Serial.begin(115200);
    pinMode(PIN_BUTTON_START, INPUT);
    displayBegin();

    if (!motorsOk) {
        showFault("MOTOR PWM", "the PWM timers could not be set up");
        return false;
    }
    if (!encodersInit()) {
        showFault("ENCODERS", "the pulse counters could not be set up");
        return false;
    }
    pinMode(PIN_BUTTON_SELECT, INPUT_PULLUP);
    return startImu();
}

static void startNetwork() {
    nnBegin();
    Serial.printf("[balancer] neural network %08lx: self-test %s, error %.5f %%, %.0f us a pass\n",
                  (unsigned long)nnWeightsId(), nnSelfTestPassed() ? "passed" : "FAILED", nnSelfTestError(),
                  nnSelfTestMicros());
}

void setup() {
    if (!startHardware()) {
        return;
    }
    paramsBegin();
    startNetwork();
    controlBegin();
    webBegin();
    uiBegin();
    running = true;
    Serial.println("[balancer] ready: press START, hold the robot upright");
}

// Writing to flash stops both CPU cores for milliseconds, so it has to wait until the motors are off.
static void saveParamsIfIdle() {
    ControlState state;
    controlGetState(state);
    if (state.mode == Mode::Idle) {
        paramsSaveStep();
    }
}

void loop() {
    if (!running) {
        delay(100);
        return;
    }
    const uint32_t now = millis();
    uiUpdate(now);

    static uint32_t drawnAt = 0;
    if (now - drawnAt >= REDRAW_MS) {
        drawnAt = now;
        uiDraw(now);
    }
    saveParamsIfIdle();
    delay(1);
}
