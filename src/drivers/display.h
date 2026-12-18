// The 135x240 screen on the board.

#pragma once

#include <Arduino.h>
#include <TFT_eSPI.h>

extern TFT_eSPI tft;

// A text field. Drawing takes milliseconds, so a field is drawn again only when its text or colour has changed. x is
// its left edge, or its right edge if it is right-aligned.
struct TextField {
    int16_t x;
    int16_t y;
    int16_t width;
    uint8_t font;
    bool rightAligned;
    uint16_t color;
    char text[40];
};

void displayBegin();

void drawField(TextField &field, uint16_t color, const char *format, ...) __attribute__((format(printf, 3, 4)));

// Clears the screen and shows an error in two lines.
void showError(const char *line1, const char *line2);
