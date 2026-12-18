#include "drivers/motors.h"

#include <soc/gpio_struct.h>

#include "config.h"

constexpr uint32_t PWM_FULL_DUTY = 1u << MOTOR_PWM_BITS;    // 2048 steps
constexpr float    MAX_PERCENT   = 100.0f;
static_assert(MOTOR_PWM_HZ <= 25000, "the BTS7960 takes up to 25 kHz");

struct MotorPins {
    int rpwm, lpwm;
    uint8_t channelR, channelL;     // LEDC channels; channels 2n and 2n+1 share one timer
    bool reversed;                  // true: a positive command goes to LPWM
};

// Indexed by Wheel. The motors are mounted mirrored, so the same voltage turns the wheels in opposite directions along
// the floor. One of them is reversed here, and for the rest of the code a positive command means forward on both.
//
// If a wheel of your robot runs the wrong way, flip its flag or swap its two motor wires.
static const MotorPins MOTORS[] = {
    {PIN_LEFT_MOTOR_RPWM, PIN_LEFT_MOTOR_LPWM, 0, 1, false},
    {PIN_RIGHT_MOTOR_RPWM, PIN_RIGHT_MOTOR_LPWM, 2, 3, true},
};

static bool pwmReady = false;
static volatile bool enabled = false;   // also written from the watchdog's interrupt

bool motorsInit() {
    // EN first: until the PWM is set up, a floating input could turn a motor on.
    pinMode(PIN_MOTOR_EN, OUTPUT);
    digitalWrite(PIN_MOTOR_EN, LOW);
    enabled = false;
    for (const MotorPins &m : MOTORS) {
        if (ledcSetup(m.channelR, MOTOR_PWM_HZ, MOTOR_PWM_BITS) == 0 ||
            ledcSetup(m.channelL, MOTOR_PWM_HZ, MOTOR_PWM_BITS) == 0) {
            return false;
        }
    }
    for (const MotorPins &m : MOTORS) {
        ledcAttachPin(m.rpwm, m.channelR);
        ledcAttachPin(m.lpwm, m.channelL);
        ledcWrite(m.channelR, 0);
        ledcWrite(m.channelL, 0);
    }
    pwmReady = true;
    return true;
}

void motorsEnable(bool on) {
    if (!pwmReady) {
        return;
    }
    digitalWrite(PIN_MOTOR_EN, on ? HIGH : LOW);
    enabled = on;
}

bool motorsEnabled() {
    return enabled;
}

// Writes the GPIO register directly: digitalWrite() is not meant for interrupts.
bool IRAM_ATTR motorsCutFromIsr() {
    if (!enabled) {
        return false;
    }
    GPIO.out_w1tc = 1u << PIN_MOTOR_EN;
    enabled = false;
    return true;
}

void motorDrive(Wheel wheel, float percent) {
    if (!pwmReady) {
        return;
    }
    const MotorPins &m = MOTORS[static_cast<size_t>(wheel)];
    percent = constrain(percent, -MAX_PERCENT, MAX_PERCENT);

    const uint32_t duty = lroundf(PWM_FULL_DUTY * fabsf(percent) / 100.0f);
    const bool forwardOnR = (percent >= 0) != m.reversed;
    const uint8_t driven = forwardOnR ? m.channelR : m.channelL;
    const uint8_t idle   = forwardOnR ? m.channelL : m.channelR;

    // The idle input goes low first, so that the two are never high together when the direction changes.
    ledcWrite(idle, 0);
    ledcWrite(driven, duty);
}
