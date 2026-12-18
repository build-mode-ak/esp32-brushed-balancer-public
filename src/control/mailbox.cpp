#include "control/mailbox.h"

#include <freertos/FreeRTOS.h>

// One short lock for all of it. Nothing slow may happen while it is held: it blocks the interrupts of the core.
static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;

// To the control task.
static Request request = Request::None;
static bool kick = false;
static const uint16_t *beep = nullptr;
static Controller selected = Controller::Pid;
static DriveInput drive = {};

// From the control task.
static ControlState shared = {};
static Cut lastCut = Cut::None;
static uint32_t cuts = 0;
static bool cutByWatchdog = false;
static Refusal lastRefusal = Refusal::None;
static uint32_t refusals = 0;

// --- Called by other tasks, see control.h ---

void controlArm() {
    portENTER_CRITICAL(&lock);
    if (request != Request::Stop) {         // a STOP that is still waiting wins
        request = Request::Arm;
        lastCut = Cut::None;                // a new start clears the old cut from the screen
        shared.lastCut = Cut::None;
    }
    portEXIT_CRITICAL(&lock);
}

void controlStop() {
    portENTER_CRITICAL(&lock);
    request = Request::Stop;
    portEXIT_CRITICAL(&lock);
}

void controlSelect(Controller controller) {
    mailboxSelect(controller);
}

void controlKick() {
    portENTER_CRITICAL(&lock);
    kick = true;
    portEXIT_CRITICAL(&lock);
}

void controlDrive(float v, float w) {
    const uint32_t now = micros();
    portENTER_CRITICAL(&lock);
    drive.v = v;
    drive.w = w;
    drive.atUs = now;
    drive.seen = true;
    portEXIT_CRITICAL(&lock);
}

void controlTurn(float deg) {
    portENTER_CRITICAL(&lock);
    drive.turnDeg = deg;
    drive.newTurn = true;
    portEXIT_CRITICAL(&lock);
}

void controlBeep(const uint16_t *pattern) {
    mailboxPostBeep(pattern);
}

void controlGetState(ControlState &state) {
    portENTER_CRITICAL(&lock);
    state = shared;
    portEXIT_CRITICAL(&lock);
}

// --- Called by the control task ---

Request mailboxTakeRequest() {
    portENTER_CRITICAL(&lock);
    const Request taken = request;
    request = Request::None;
    portEXIT_CRITICAL(&lock);
    return taken;
}

bool mailboxTakeKick() {
    portENTER_CRITICAL(&lock);
    const bool taken = kick;
    kick = false;
    portEXIT_CRITICAL(&lock);
    return taken;
}

const uint16_t *mailboxTakeBeep() {
    portENTER_CRITICAL(&lock);
    const uint16_t *taken = beep;
    beep = nullptr;
    portEXIT_CRITICAL(&lock);
    return taken;
}

DriveInput mailboxTakeDrive() {
    portENTER_CRITICAL(&lock);
    const DriveInput taken = drive;
    drive.newTurn = false;
    portEXIT_CRITICAL(&lock);
    return taken;
}

Controller mailboxSelected() {
    portENTER_CRITICAL(&lock);
    const Controller c = selected;
    portEXIT_CRITICAL(&lock);
    return c;
}

void mailboxSelect(Controller controller) {
    portENTER_CRITICAL(&lock);
    selected = controller;
    portEXIT_CRITICAL(&lock);
}

void mailboxPostBeep(const uint16_t *pattern) {
    portENTER_CRITICAL(&lock);
    beep = pattern;
    portEXIT_CRITICAL(&lock);
}

void mailboxReportCut(Cut why, bool byWatchdog) {
    portENTER_CRITICAL(&lock);
    lastCut = why;
    cutByWatchdog = byWatchdog;
    cuts++;
    portEXIT_CRITICAL(&lock);
}

void mailboxReportRefusal(Refusal why) {
    portENTER_CRITICAL(&lock);
    lastRefusal = why;
    refusals++;
    portEXIT_CRITICAL(&lock);
}

void mailboxReportTimerFailure() {
    portENTER_CRITICAL(&lock);
    shared.timerFailed = true;
    portEXIT_CRITICAL(&lock);
}

void mailboxPublish(ControlState &state) {
    portENTER_CRITICAL(&lock);
    state.lastCut = lastCut;
    state.cuts = cuts;
    state.cutByWatchdog = cutByWatchdog;
    state.lastRefusal = lastRefusal;
    state.refusals = refusals;
    shared = state;
    portEXIT_CRITICAL(&lock);
}
