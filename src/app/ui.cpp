#include "app/ui.h"

#include "app/params.h"
#include "app/web_server.h"
#include "app/wifi_setup.h"
#include "config.h"
#include "control/control.h"
#include "controllers/neural_net.h"
#include "drivers/buzzer.h"
#include "drivers/display.h"
#include "drivers/encoders.h"

constexpr uint32_t DEBOUNCE_MS      = 50;
constexpr uint32_t START_DELAY_MS   = 1000;     // after the button is let go: pressing it has tilted the robot
constexpr uint32_t PUSH_DELAY_MS    = 2000;
constexpr uint32_t PICK_LAPSE_MS    = 20000;    // a picked setting lets go if nobody touches it for this long
constexpr int32_t  COUNTS_PER_CLICK = 20;       // encoder counts per step of a setting: more than the gears' free play
constexpr uint32_t NOTE_MS          = 3000;     // how long a message stays
constexpr uint32_t PAGE_MS          = 2000;     // in idle one line shows other values in turn

// The settings that SELECT goes through. Their ranges and steps come from the table in params.cpp.
struct Setting {
    const char *key;
    const char *label;
    int decimals;
};
static const Setting SETTINGS[] = {
    {"kp", "kp", 1},         {"ki", "ki", 1},       {"kd", "kd", 2},
    {"kv", "kv", 1},         {"kvi", "kvi", 1},     {"theta_max", "tmax", 1},
    {"kx", "kx", 1},         {"v_max", "vmax", 2},
    {"theta_ref", "ref", 1}, {"u_max", "max", 0},   {"fall", "fall", 0},
    {"k_yaw", "yaw", 2},     {"kick_u", "kick", 0}, {"kick_ms", "kick ms", 0},
    {"v_win", "v win", 0},
};
constexpr int SETTING_COUNT = sizeof(SETTINGS) / sizeof(SETTINGS[0]);
constexpr int NOTHING = -1;                     // no setting is picked

// The screen, 240 x 135, from top to bottom:
//   the mode and the tilt
//   a badge with the controller's name, and right of it its gains or the picked setting
//   other values
//   how long the robot has been standing
//   messages
constexpr int16_t BADGE_X = 4;
constexpr int16_t BADGE_Y = 30;
constexpr int16_t BADGE_W = 58;
constexpr int16_t BADGE_H = 30;
constexpr int16_t BADGE_CAPITALS = 18;          // the height of a capital letter in font 4
constexpr int16_t GAINS_X = BADGE_X + BADGE_W + 5;
constexpr int16_t GAINS_W = 236 - GAINS_X;

//                              x, y, width, font, right-aligned
static TextField modeField   = {4, 2, 104, 4, false, 0, ""};
static TextField tiltField   = {236, 2, 124, 4, true, 0, ""};
static TextField pickField   = {GAINS_X, 32, GAINS_W, 4, false, 0, ""};
static TextField gainsField1 = {GAINS_X, 29, GAINS_W, 2, false, 0, ""};
static TextField gainsField2 = {GAINS_X, 45, GAINS_W, 2, false, 0, ""};
static TextField othersField = {4, 62, 232, 2, false, 0, ""};
static TextField timeField   = {4, 84, 232, 4, false, 0, ""};
static TextField noteField   = {4, 116, 176, 2, false, 0, ""};
static TextField motorsField = {236, 116, 52, 2, true, 0, ""};

struct Button {
    int pin;
    bool lastDown;
    bool stableDown;
    uint32_t changedAt;

    bool down() const {
        return digitalRead(pin) == LOW;
    }
    // True once per press, when the level has been stable for DEBOUNCE_MS.
    bool pressed(uint32_t now) {
        const bool isDown = down();
        if (isDown != lastDown) {
            lastDown = isDown;
            changedAt = now;
        }
        if (isDown != stableDown && now - changedAt >= DEBOUNCE_MS) {
            stableDown = isDown;
            return isDown;
        }
        return false;
    }
};
static Button startButton = {PIN_BUTTON_START, false, false, 0};
static Button selectButton = {PIN_BUTTON_SELECT, false, false, 0};

// Something that happens a while after a button has been let go.
struct DelayedAction {
    bool waiting;
    uint32_t downAt;        // when the button was last seen pressed

    void begin(uint32_t now) {
        waiting = true;
        downAt = now;
    }
    // True once, when the time has come.
    bool due(uint32_t now, const Button &button, uint32_t delayMs) {
        if (!waiting) {
            return false;
        }
        if (button.down()) {
            downAt = now;
            return false;
        }
        if (now - downAt < delayMs) {
            return false;
        }
        waiting = false;
        return true;
    }
    float secondsLeft(uint32_t now, uint32_t delayMs) const {
        return (delayMs - (now - downAt)) / 1000.0f;
    }
};
static DelayedAction start = {false, 0};
static DelayedAction push = {false, 0};

// Fresh copies, taken at every pass of the main loop.
static ControlState robot = {};
static Params params = {};
static bool unsaved = false;

static int picked = NOTHING;
static uint32_t pickedAt = 0;
static int32_t wheelCount = 0;      // both encoders together, at the last look
static int32_t wheelRest = 0;       // counts that do not make a full click yet

static bool standing = false;
static uint32_t standingSince = 0;
static uint32_t standMs = 0;        // how long it has been standing, or did the last time
static uint32_t bestMs = 0;

static char note[40] = "";
static uint32_t noteAt = 0;

static void say(uint32_t now, const char *format, ...) {
    va_list args;
    va_start(args, format);
    vsnprintf(note, sizeof(note), format, args);
    va_end(args);
    noteAt = now;
    Serial.printf("[balancer] %s\n", note);
}

static const ParamInfo &infoOf(const Setting &setting) {
    for (size_t i = 0; i < PARAM_COUNT; i++) {
        if (strcmp(PARAM_INFO[i].key, setting.key) == 0) {
            return PARAM_INFO[i];
        }
    }
    return PARAM_INFO[0];           // does not happen: every key above is in the table
}

// --- Buttons ---

static void updateStartButton(uint32_t now) {
    if (startButton.pressed(now)) {
        picked = NOTHING;
        if (start.waiting) {
            start.waiting = false;
        } else if (robot.mode != Mode::Idle) {
            controlStop();
        } else {
            start.begin(now);
        }
    }
    if (start.due(now, startButton, START_DELAY_MS)) {
        controlArm();
    }
}

static void pickSetting(uint32_t now, bool pressed) {
    const bool lapsed = picked != NOTHING && now - pickedAt >= PICK_LAPSE_MS;
    if (robot.mode != Mode::Idle || lapsed) {
        picked = NOTHING;
    } else if (pressed) {
        picked = picked + 1 == SETTING_COUNT ? NOTHING : picked + 1;
        pickedAt = now;
    }
}

static void askForPush(uint32_t now, bool pressed) {
    if (robot.mode != Mode::Balancing) {
        push.waiting = false;
        return;
    }
    if (pressed) {
        if (params.kickU > 0 && params.kickMs > 0) {
            push.begin(now);
        } else {
            say(now, "no push: kick is 0");
        }
    }
    if (push.due(now, selectButton, PUSH_DELAY_MS)) {
        controlKick();
    }
}

static void updateSelectButton(uint32_t now) {
    const bool pressed = selectButton.pressed(now);
    pickSetting(now, pressed);
    askForPush(now, pressed);
}

// A wheel turned by hand changes the picked setting.
static void updateTuningWheel(uint32_t now) {
    const int32_t count = encoderCount(Wheel::Left) + encoderCount(Wheel::Right);
    const int32_t moved = count - wheelCount;
    wheelCount = count;
    if (picked == NOTHING) {
        wheelRest = 0;
        return;
    }
    wheelRest += moved;
    const int32_t clicks = wheelRest / COUNTS_PER_CLICK;
    if (clicks == 0) {
        return;
    }
    wheelRest -= clicks * COUNTS_PER_CLICK;
    pickedAt = now;

    // Count in whole steps, so that rounding errors do not add up click by click.
    const ParamInfo &info = infoOf(SETTINGS[picked]);
    const int32_t steps = lroundf(params.*(info.field) / info.step) + clicks;
    paramsSet(info.key, steps * info.step);
    paramsGet(params);
}

// --- Sounds and messages about what has changed ---

// True if the counter has moved since the last call with the same `seen`.
static bool changed(uint32_t counter, uint32_t &seen) {
    if (counter == seen) {
        return false;
    }
    seen = counter;
    return true;
}

static void reportModeChange() {
    static Mode seen = Mode::Idle;
    if (robot.mode == seen) {
        return;
    }
    seen = robot.mode;
    if (robot.mode == Mode::Armed) {
        controlBeep(BEEP_START);
    }
    Serial.printf("[balancer] %s\n", modeName(robot.mode));
}

static void reportEvents(uint32_t now) {
    static uint32_t refusals = 0;
    static uint32_t cuts = 0;
    static uint32_t lqrFallbacks = 0;
    static uint32_t networkFallbacks = 0;
    static uint32_t deadmanTrips = 0;

    if (changed(robot.refusals, refusals)) {
        say(now, "no start: %s", refusalName(robot.lastRefusal));
    }
    if (changed(robot.cuts, cuts)) {
        Serial.printf("[balancer] motors off: %s%s\n", cutName(robot.lastCut),
                      robot.cutByWatchdog ? " (watchdog)" : "");
    }
    if (changed(robot.lqrFallbacks, lqrFallbacks)) {
        say(now, "LQR -> PID");
    }
    if (changed(robot.networkFallbacks, networkFallbacks)) {
        say(now, "NN -> PID: %s", networkFallbackName(robot.networkFallbackReason));
    }
    if (changed(robot.deadmanTrips, deadmanTrips)) {
        say(now, "drive link lost");
    }
}

static void measureStandingTime(uint32_t now) {
    const bool balancing = robot.mode == Mode::Balancing;
    if (balancing && !standing) {
        standingSince = now;
    }
    if (balancing) {
        standMs = now - standingSince;
    } else if (standing) {
        bestMs = max(bestMs, standMs);
    }
    standing = balancing;
}

// --- Drawing ---

// While balancing, the controller that leads. Otherwise the one that will lead from the start.
static Controller controllerToShow() {
    if (robot.mode == Mode::Balancing) {
        return robot.leader;
    }
    if (robot.selected == Controller::Lqr && robot.lqrReady) {
        return Controller::Lqr;
    }
    if (robot.selected == Controller::Network && robot.networkReady) {
        return Controller::Network;
    }
    return Controller::Pid;
}

static uint16_t colorOf(Controller controller) {
    switch (controller) {
    case Controller::Lqr:     return TFT_MAGENTA;
    case Controller::Network: return TFT_GREEN;
    default:                  return TFT_ORANGE;
    }
}

// Filled while the controller drives the motors, a frame while it waits for the start.
static void drawBadge(Controller who, bool filled) {
    static bool drawn = false;
    static Controller drawnWho = Controller::Pid;
    static bool drawnFilled = false;
    if (drawn && who == drawnWho && filled == drawnFilled) {
        return;
    }
    drawn = true;
    drawnWho = who;
    drawnFilled = filled;

    const uint16_t color = colorOf(who);
    tft.fillRect(BADGE_X, BADGE_Y, BADGE_W, BADGE_H, filled ? color : TFT_BLACK);
    if (!filled) {
        tft.drawRect(BADGE_X, BADGE_Y, BADGE_W, BADGE_H, color);
        tft.drawRect(BADGE_X + 1, BADGE_Y + 1, BADGE_W - 2, BADGE_H - 2, color);
    }
    const char *name = controllerName(who);
    const int16_t x = BADGE_X + (BADGE_W - tft.textWidth(name, 4)) / 2;
    const int16_t y = BADGE_Y + (BADGE_H - BADGE_CAPITALS) / 2 - 1;
    tft.setTextDatum(TL_DATUM);
    tft.setTextColor(filled ? TFT_BLACK : color);
    tft.drawString(name, x, y, 4);
}

// The picked setting and the gains use the same place, so it is wiped when one follows the other.
static void wipeIfSwapped(bool showPick) {
    static bool shownPick = false;
    if (showPick == shownPick) {
        return;
    }
    shownPick = showPick;
    tft.fillRect(GAINS_X, BADGE_Y - 1, tft.width() - GAINS_X, BADGE_H + 2, TFT_BLACK);
    pickField.text[0] = '\0';
    gainsField1.text[0] = '\0';
    gainsField2.text[0] = '\0';
}

static void drawPickedSetting() {
    const Setting &setting = SETTINGS[picked];
    drawField(pickField, TFT_YELLOW, "> %s  %.*f", setting.label, setting.decimals, params.*(infoOf(setting).field));
    drawField(othersField, TFT_DARKGREY, "%s", "wheel: + -   SELECT: next");
}

static void drawGains(Controller who) {
    switch (who) {
    case Controller::Network:
        drawField(gainsField1, TFT_WHITE, "net %08lx", (unsigned long)nnWeightsId());
        drawField(gainsField2, TFT_LIGHTGREY, "fb %.0f  du %.1f/%.0f", params.nnFb, params.nnDu, params.nnDuMs);
        break;
    case Controller::Lqr:
        drawField(gainsField1, TFT_WHITE, "kth %.1f  kom %.2f", params.lqrKth, params.lqrKom);
        drawField(gainsField2, TFT_LIGHTGREY, "kx %.0f  kv %.0f  ki %.0f", params.lqrKx, params.lqrKv, params.lqrKi);
        break;
    default:
        drawField(gainsField1, TFT_WHITE, "kp %.1f  ki %.1f  kd %.2f", params.kp, params.ki, params.kd);
        drawField(gainsField2, TFT_LIGHTGREY, "kv %.1f  kvi %.1f  kx %.1f", params.kv, params.kvi, params.kx);
    }
}

static void drawMotion() {
    drawField(othersField, TFT_LIGHTGREY, "v %+.0f cm/s  x %+.2f m  lean %+.2f", robot.v * 100.0f, robot.x,
              robot.thetaTarget);
}

// In idle: the remaining settings, the encoders, the network's self-test and how to reach the web page, in turn.
static void drawIdleLine(uint32_t now) {
    WifiInfo wifi;
    wifiGetInfo(wifi);
    const uint16_t wifiColor = wifi.started ? TFT_CYAN : TFT_YELLOW;
    const bool pageOpen = webClients() > 0;

    switch ((now / PAGE_MS) % 7) {
    case 0:
        drawField(othersField, TFT_LIGHTGREY, "ref %.1f  max %.0f  fall %.0f  yaw %.2f", params.thetaRef, params.uMax,
                  params.fall, params.kYaw);
        break;
    case 1:
        drawField(othersField, TFT_LIGHTGREY, "kv %.1f  kvi %.1f  tmax %.1f  win %.0f", params.kv, params.kvi,
                  params.thetaMax, params.vWin);
        break;
    case 2:
        // Both must grow when the robot is rolled forward by hand.
        drawField(othersField, TFT_LIGHTGREY, "wheels L %ld  R %ld", (long)robot.encoderLeft, (long)robot.encoderRight);
        break;
    case 3:
        drawField(othersField, TFT_LIGHTGREY, "NN test %.4f %%  %s", nnSelfTestError(),
                  robot.networkReady ? "ready" : "off");
        break;
    case 4:
        drawField(othersField, wifiColor, "WiFi %s", wifi.network);
        break;
    case 5:
        if (wifi.accessPoint) {
            drawField(othersField, TFT_CYAN, "pass %s", wifi.password);
        } else {
            drawField(othersField, wifiColor, "%s", wifi.started ? "joined" : "joining...");
        }
        break;
    default:
        drawField(othersField, pageOpen ? TFT_GREEN : TFT_CYAN, "http://%s%s", wifi.address, pageOpen ? "  on" : "");
    }
}

static void drawMode() {
    switch (robot.mode) {
    case Mode::Idle:
        drawField(modeField, TFT_CYAN, "%s", "IDLE");
        break;
    case Mode::Armed:
        drawField(modeField, TFT_YELLOW, "%s", "ARMED");
        break;
    case Mode::Balancing:
        drawField(modeField, TFT_ORANGE, "%s", "RUN");
        break;
    }
}

static void drawController(uint32_t now) {
    const Controller who = controllerToShow();
    drawBadge(who, robot.mode == Mode::Balancing);
    wipeIfSwapped(picked != NOTHING);
    if (picked != NOTHING) {
        drawPickedSetting();
        return;
    }
    drawGains(who);
    if (robot.mode == Mode::Idle) {
        drawIdleLine(now);
    } else {
        drawMotion();
    }
}

static void drawStandingTime() {
    const float seconds = standMs / 1000.0f;
    if (robot.mode == Mode::Idle) {
        drawField(timeField, TFT_WHITE, "%.1f s  x %+.3f m", seconds, robot.x);
        return;
    }
    const float best = (standing ? max(bestMs, standMs) : bestMs) / 1000.0f;
    drawField(timeField, standing ? TFT_GREEN : TFT_WHITE, "%.1f s  best %.1f s", seconds, best);
}

// The most important message goes first.
static void drawNote(uint32_t now) {
    if (start.waiting && startButton.down()) {
        drawField(noteField, TFT_YELLOW, "%s", "let go to start");
    } else if (start.waiting) {
        drawField(noteField, TFT_YELLOW, "start in %.1f s", start.secondsLeft(now, START_DELAY_MS));
    } else if (push.waiting) {
        drawField(noteField, TFT_YELLOW, "push in %.1f s", push.secondsLeft(now, PUSH_DELAY_MS));
    } else if (note[0] != '\0' && now - noteAt < NOTE_MS) {
        drawField(noteField, TFT_RED, "%s", note);
    } else if (robot.sensorFault != SensorFault::None) {
        drawField(noteField, TFT_RED, "%s", sensorFaultName(robot.sensorFault));
    } else if (robot.lastCut != Cut::None) {
        drawField(noteField, TFT_RED, "%s", cutName(robot.lastCut));
    } else if (robot.mode == Mode::Balancing && robot.driving) {
        drawField(noteField, TFT_GREEN, "DRIVE %+.2f %+.0f h %+.0f", robot.vRef, robot.wRef, robot.heading);
    } else if (robot.mode == Mode::Balancing && robot.turning) {
        drawField(noteField, TFT_GREEN, "TURN %+.0f h %+.0f", robot.wRef, robot.heading);
    } else if (!robot.gyroBiasTaken) {
        drawField(noteField, TFT_YELLOW, "%s", "keep still: gyro bias");
    } else {
        drawField(noteField, unsaved ? TFT_YELLOW : TFT_DARKGREY, "%.1f V%s", robot.vBat, unsaved ? "  saving" : "");
    }
}

static void drawTimerFault() {
    static bool shown = false;
    if (!shown) {
        shown = true;
        showError("TIMER FAULT", "the control loop did not start");
    }
}

// --- Called by the main loop ---

void uiBegin() {
    paramsGet(params);
    wheelCount = encoderCount(Wheel::Left) + encoderCount(Wheel::Right);
}

void uiUpdate(uint32_t now) {
    controlGetState(robot);
    paramsGet(params);
    unsaved = paramsUnsaved();

    updateStartButton(now);
    updateSelectButton(now);
    updateTuningWheel(now);
    reportModeChange();
    reportEvents(now);
    measureStandingTime(now);
}

void uiDraw(uint32_t now) {
    if (robot.timerFailed) {
        drawTimerFault();
        return;
    }
    drawMode();
    drawField(tiltField, TFT_WHITE, "%+.2f deg", robot.theta);
    drawController(now);
    drawStandingTime();
    drawNote(now);
    drawField(motorsField, robot.motorsOn ? TFT_RED : TFT_DARKGREY, "%s", robot.motorsOn ? "ON" : "off");
}
