#include "drivers/display.h"

#include <stdarg.h>

TFT_eSPI tft = TFT_eSPI();

void displayBegin() {
    tft.init();
    tft.setRotation(1);             // landscape, 240 x 135
    tft.fillScreen(TFT_BLACK);
}

void drawField(TextField &field, uint16_t color, const char *format, ...) {
    char text[sizeof(field.text)];
    va_list args;
    va_start(args, format);
    vsnprintf(text, sizeof(text), format, args);
    va_end(args);
    if (color == field.color && strcmp(text, field.text) == 0) {
        return;
    }
    strcpy(field.text, text);
    field.color = color;
    tft.setTextDatum(field.rightAligned ? TR_DATUM : TL_DATUM);
    tft.setTextColor(color, TFT_BLACK);
    tft.setTextPadding(field.width);        // wipes what a longer text left behind
    tft.drawString(text, field.x, field.y, field.font);
    tft.setTextPadding(0);
}

void showError(const char *line1, const char *line2) {
    tft.fillScreen(TFT_BLACK);
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(TFT_RED, TFT_BLACK);
    tft.drawString(line1, tft.width() / 2, tft.height() / 2 - 14, 4);
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.drawString(line2, tft.width() / 2, tft.height() / 2 + 16, 2);
}
