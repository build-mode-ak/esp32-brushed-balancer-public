// The two JSON messages the robot sends to the web page: its status and the table of parameters.

#pragma once

#include <Arduino.h>

// Everything the page shows that is not a chart. Sent four times a second. Returns the length of the text, or 0 if it
// does not fit.
size_t statusMessage(char *out, size_t size);

// All parameters with their ranges, names and present values. The page builds its settings panel from it. Returns the
// length of the text, or 0 if it does not fit.
size_t paramsMessage(char *out, size_t size);
