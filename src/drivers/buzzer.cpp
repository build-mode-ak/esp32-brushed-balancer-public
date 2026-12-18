#include "drivers/buzzer.h"

#include "config.h"

static const uint16_t *playing = nullptr;   // the pattern's current element; nullptr: silent
static bool sounding = false;
static uint32_t elementEndUs = 0;

void buzzerInit() {
    digitalWrite(PIN_BUZZER, LOW);          // the level is set before the pin starts to drive it
    pinMode(PIN_BUZZER, OUTPUT);
}

void buzzerBeep(uint32_t ms) {
    digitalWrite(PIN_BUZZER, HIGH);
    delay(ms);
    digitalWrite(PIN_BUZZER, LOW);
}

void buzzerPlay(const uint16_t *pattern, uint32_t nowUs) {
    playing = pattern;
    sounding = true;
    elementEndUs = nowUs + *pattern * 1000u;
    digitalWrite(PIN_BUZZER, HIGH);
}

void buzzerUpdate(uint32_t nowUs) {
    // The signed difference stays right when the microsecond clock wraps around.
    if (playing == nullptr || (int32_t)(nowUs - elementEndUs) < 0) {
        return;
    }
    playing++;
    if (*playing == 0) {
        playing = nullptr;
        sounding = false;
    } else {
        sounding = !sounding;
        elementEndUs += *playing * 1000u;
    }
    digitalWrite(PIN_BUZZER, sounding ? HIGH : LOW);
}
