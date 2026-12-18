#include "drivers/encoders.h"

#include <driver/pcnt.h>
#include <freertos/FreeRTOS.h>

#include "config.h"

// The hardware counter starts again from 0 when it reaches this limit, up or down.
constexpr int16_t COUNTER_LIMIT = 32767;

// Pulses shorter than this many cycles of the 80 MHz clock are ignored: 12.8 us, the most the filter can do. It is
// needed on the ESP32: GPIO36 and GPIO39 show 80 ns glitches when some other peripherals start (a known chip bug).
// Real edges are never closer than about 137 us, at full speed.
constexpr uint16_t FILTER_CLOCK_CYCLES = 1023;

struct EncoderPins {
    int a, b;
    pcnt_unit_t unit;
    bool reversed;          // true: the count falls while signal A leads signal B
};

// Indexed by Wheel. The encoders are mounted mirrored like the motors, so one of them counts backward and is reversed
// here.
//
// If a count of your robot falls when you roll it forward by hand, flip its flag or swap the encoder's A and B wires.
static const EncoderPins ENCODERS[] = {
    {PIN_LEFT_ENCODER_A, PIN_LEFT_ENCODER_B, PCNT_UNIT_0, true},
    {PIN_RIGHT_ENCODER_A, PIN_RIGHT_ENCODER_B, PCNT_UNIT_1, false},
};

// Several tasks call encodersUpdate(). Reading the counter and adding it up happen under one lock, so that an older
// reading is never added after a newer one.
static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
static int16_t lastRaw[2] = {0, 0};
static int32_t counts[2] = {0, 0};
static bool ready = false;

// Quadrature decoding. Each of the unit's two channels counts the edges of one signal and takes the direction from the
// level of the other: every edge adds one while A leads B, and takes one away while B leads A.
static bool configureUnit(const EncoderPins &pins) {
    pcnt_config_t c = {};
    c.unit = pins.unit;
    c.counter_h_lim = COUNTER_LIMIT;
    c.counter_l_lim = -COUNTER_LIMIT;

    c.channel = PCNT_CHANNEL_0;         // edges of A; B low at a rising edge of A means that A leads
    c.pulse_gpio_num = pins.a;
    c.ctrl_gpio_num = pins.b;
    c.pos_mode = PCNT_COUNT_DEC;
    c.neg_mode = PCNT_COUNT_INC;
    c.lctrl_mode = PCNT_MODE_REVERSE;
    c.hctrl_mode = PCNT_MODE_KEEP;
    if (pcnt_unit_config(&c) != ESP_OK) {
        return false;
    }

    c.channel = PCNT_CHANNEL_1;         // edges of B; A high at a rising edge of B means that A leads
    c.pulse_gpio_num = pins.b;
    c.ctrl_gpio_num = pins.a;
    c.pos_mode = PCNT_COUNT_INC;
    c.neg_mode = PCNT_COUNT_DEC;
    if (pcnt_unit_config(&c) != ESP_OK) {
        return false;
    }

    if (pcnt_set_filter_value(pins.unit, FILTER_CLOCK_CYCLES) != ESP_OK || pcnt_filter_enable(pins.unit) != ESP_OK) {
        return false;
    }
    pcnt_counter_pause(pins.unit);
    pcnt_counter_clear(pins.unit);
    pcnt_counter_resume(pins.unit);
    return true;
}

bool encodersInit() {
    for (const EncoderPins &pins : ENCODERS) {
        if (!configureUnit(pins)) {
            return false;
        }
    }
    ready = true;
    return true;
}

void encodersUpdate() {
    if (!ready) {
        return;
    }
    portENTER_CRITICAL(&lock);
    for (size_t i = 0; i < 2; i++) {
        int16_t raw;
        if (pcnt_get_counter_value(ENCODERS[i].unit, &raw) != ESP_OK) {
            continue;
        }
        // A step of more than half the range means that the counter went through its limit and started again from 0.
        int32_t delta = (int32_t)raw - lastRaw[i];
        if (delta > COUNTER_LIMIT / 2) {
            delta -= COUNTER_LIMIT;
        } else if (delta < -COUNTER_LIMIT / 2) {
            delta += COUNTER_LIMIT;
        }
        lastRaw[i] = raw;
        counts[i] += ENCODERS[i].reversed ? -delta : delta;
    }
    portEXIT_CRITICAL(&lock);
}

int32_t encoderCount(Wheel wheel) {
    portENTER_CRITICAL(&lock);
    const int32_t count = counts[static_cast<size_t>(wheel)];
    portEXIT_CRITICAL(&lock);
    return count;
}
