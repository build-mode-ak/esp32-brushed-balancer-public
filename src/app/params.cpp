#include "app/params.h"

#include <Preferences.h>
#include <math.h>

#include "config.h"

constexpr char     NVS_NAMESPACE[]  = "bal_pub";
constexpr char     NVS_SCHEMA_KEY[] = "schema";
constexpr uint32_t SAVE_DELAY_MS    = 1000;     // clicks on the page come in bursts

// Add one whenever a parameter changes its meaning or unit. Values stored under another number are dropped at boot.
constexpr uint16_t PARAMS_SCHEMA = 1;

//   key            field                 min     max      default              step    group, label
const ParamInfo PARAM_INFO[] = {
    {"kp",          &Params::kp,          0,      50,      DEFAULT_KP,          0.1f,   "PID: angle loop", "P, % per deg"},
    {"ki",          &Params::ki,          0,      50,      DEFAULT_KI,          0.1f,   "PID: angle loop", "I, % per deg s"},
    {"kd",          &Params::kd,          0,      50,      DEFAULT_KD,          0.01f,  "PID: angle loop", "D, % per deg/s"},
    {"theta_ref",   &Params::thetaRef,    -10,    10,      DEFAULT_THETA_REF,   0.1f,   "PID: angle loop", "Balance angle, deg"},

    {"kv",          &Params::kv,          0,      50,      DEFAULT_KV,          0.5f,   "PID: speed loop", "P, deg per m/s"},
    {"kvi",         &Params::kvi,         0,      50,      DEFAULT_KVI,         0.5f,   "PID: speed loop", "I, deg per m"},
    {"theta_max",   &Params::thetaMax,    0,      10,      DEFAULT_THETA_MAX,   0.5f,   "PID: speed loop", "Lean limit, deg"},
    {"v_win",       &Params::vWin,        10,     200,     DEFAULT_V_WIN,       10,     "PID: speed loop", "Speed window, ms"},

    {"kx",          &Params::kx,          0,      5,       DEFAULT_KX,          0.1f,   "PID: position loop", "P, m/s per m"},
    {"v_max",       &Params::vMax,        0,      0.5f,    DEFAULT_V_MAX,       0.05f,  "PID: position loop", "Speed limit, m/s"},

    {"u_max",       &Params::uMax,        0,      100,     DEFAULT_U_MAX,       5,      "Limits", "Command limit, %"},
    {"fall",        &Params::fall,        5,      30,      DEFAULT_FALL,        1,      "Limits", "Fall angle, deg"},

    {"kick_u",      &Params::kickU,       0,      100,     DEFAULT_KICK_U,      5,      "Test push", "Size, % (0: off)"},
    {"kick_ms",     &Params::kickMs,      0,      500,     DEFAULT_KICK_MS,     10,     "Test push", "Length, ms"},

    {"drive_v_max", &Params::driveVMax,   0,      0.5f,    DEFAULT_DRIVE_V_MAX, 0.05f,  "Driving", "Top speed, m/s (0: no driving)"},
    {"drive_acc",   &Params::driveAcc,    0.05f,  2,       DEFAULT_DRIVE_ACC,   0.05f,  "Driving", "Acceleration, m/s^2"},
    {"w_max",       &Params::wMax,        0,      180,     DEFAULT_W_MAX,       5,      "Driving", "Top turn rate, deg/s (0: no turning)"},
    {"w_acc",       &Params::wAcc,        10,     720,     DEFAULT_W_ACC,       10,     "Driving", "Turn acceleration, deg/s^2"},
    {"drive_hold",  &Params::driveHold,   100,    2000,    DEFAULT_DRIVE_HOLD,  50,     "Driving", "Deadman, ms without a command"},
    {"k_yaw",       &Params::kYaw,        0,      1,       DEFAULT_K_YAW,       0.01f,  "Driving", "Heading P, % per count"},
    {"k_wff",       &Params::kWff,        0,      2,       DEFAULT_K_WFF,       0.01f,  "Driving", "Turn feedforward, % per deg/s"},
    {"turn_limit",  &Params::turnLimit,   0,      50,      DEFAULT_TURN_LIMIT,  5,      "Driving", "Turn command limit, %"},
    {"b_eff",       &Params::bEff,        0,      0.5f,    DEFAULT_B_EFF,       0.001f, "Driving", "Track, m"},
    {"imu_roll",    &Params::imuRoll,     -15,    15,      DEFAULT_IMU_ROLL,    0.1f,   "Driving", "IMU roll, deg"},

    {"k_th",        &Params::lqrKth,      0,      100,     DEFAULT_K_TH,        0.5f,   "LQR", "Tilt, % per deg (0: LQR off)"},
    {"k_om",        &Params::lqrKom,      0,      10,      DEFAULT_K_OM,        0.05f,  "LQR", "Tilt rate under load, % per deg/s"},
    {"k_om_lo",     &Params::lqrKomLo,    0,      10,      DEFAULT_K_OM_LO,     0.05f,  "LQR", "Tilt rate, motors idle, % per deg/s"},
    {"k_x",         &Params::lqrKx,       0,      2000,    DEFAULT_K_X,         10,     "LQR", "Position, % per m"},
    {"k_v",         &Params::lqrKv,       0,      2000,    DEFAULT_K_V,         10,     "LQR", "Speed, % per m/s"},
    {"k_i",         &Params::lqrKi,       0,      1000,    DEFAULT_K_I,         5,      "LQR", "Position integral, % per m s"},
    {"x_lim",       &Params::xLim,        0,      0.5f,    DEFAULT_X_LIM,       0.01f,  "LQR", "Position error limit, m"},
    {"lqr_v_tc",    &Params::lqrVTc,      0,      2000,    DEFAULT_LQR_V_TC,    50,     "LQR", "Speed crossover, ms (0: encoders only)"},
    {"mom_a",       &Params::momA,        0,      100,     DEFAULT_MOM_A,       0.25f,  "LQR", "Momentum a, ms"},
    {"mom_b",       &Params::momB,        0,      30,      DEFAULT_MOM_B,       0.1f,   "LQR", "Momentum b, deg s per m/s"},
    {"lqr_load",    &Params::lqrLoad,     0,      100,     DEFAULT_LQR_LOAD,    1,      "LQR", "Drive for the full rate gain, % (0: always full)"},
    {"lqr_hold",    &Params::lqrHold,     0,      2000,    DEFAULT_LQR_HOLD,    50,     "LQR", "Rate gain hold, ms"},
    {"lqr_vff",     &Params::lqrVff,      0,      1.5f,    DEFAULT_LQR_VFF,     0.05f,  "LQR", "Speed feedforward, share"},
    {"lqr_fb",      &Params::lqrFb,       0,      20,      DEFAULT_LQR_FB,      0.5f,   "LQR", "Fallback angle, deg (0: never)"},

    {"nn_fb",       &Params::nnFb,        4,      20,      DEFAULT_NN_FB,       0.5f,   "Neural network", "Fallback angle, deg"},
    {"nn_du",       &Params::nnDu,        0.5f,   20,      DEFAULT_NN_DU,       0.5f,   "Neural network", "Allowed distance from the LQR, %"},
    {"nn_du_ms",    &Params::nnDuMs,      10,     500,     DEFAULT_NN_DU_MS,    10,     "Neural network", "...for longer than, ms"},
};
const size_t PARAM_COUNT = sizeof(PARAM_INFO) / sizeof(PARAM_INFO[0]);

static Params defaultParams() {
    Params p = {};
    for (const ParamInfo &info : PARAM_INFO) {
        p.*(info.field) = info.def;
    }
    return p;
}

// Shared by all tasks.
static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
static Params params = defaultParams();
static uint16_t version = 0;
static bool dirty = false;                      // there are changes that are not in flash
static uint32_t changedMs = 0;

// Used by the main loop only.
static Preferences flash;
static bool flashOpen = false;
static Params stored = defaultParams();         // what the flash holds; a missing key counts as its default

void paramsBegin() {
    flashOpen = flash.begin(NVS_NAMESPACE, false);
    if (!flashOpen) {
        return;                                 // the robot runs on the defaults and stores nothing
    }
    if (flash.getUShort(NVS_SCHEMA_KEY, 0) != PARAMS_SCHEMA) {
        flash.clear();
        flash.putUShort(NVS_SCHEMA_KEY, PARAMS_SCHEMA);
    }
    for (const ParamInfo &info : PARAM_INFO) {
        if (!flash.isKey(info.key)) {
            continue;
        }
        const float value = flash.getFloat(info.key, info.def);
        if (isfinite(value)) {
            stored.*(info.field) = constrain(value, info.min, info.max);
        }
    }
    portENTER_CRITICAL(&lock);
    params = stored;
    portEXIT_CRITICAL(&lock);
}

uint16_t paramsGet(Params &p) {
    portENTER_CRITICAL(&lock);
    p = params;
    const uint16_t v = version;
    portEXIT_CRITICAL(&lock);
    return v;
}

bool paramsSet(const char *key, float value) {
    if (!isfinite(value)) {
        return false;
    }
    for (const ParamInfo &info : PARAM_INFO) {
        if (strcmp(key, info.key) != 0) {
            continue;
        }
        value = constrain(value, info.min, info.max);
        const uint32_t now = millis();
        portENTER_CRITICAL(&lock);
        if (params.*(info.field) != value) {
            params.*(info.field) = value;
            version++;
            dirty = true;
            changedMs = now;
        }
        portEXIT_CRITICAL(&lock);
        return true;
    }
    return false;
}

void paramsRestoreDefaults() {
    for (const ParamInfo &info : PARAM_INFO) {
        paramsSet(info.key, info.def);
    }
}

bool paramsUnsaved() {
    portENTER_CRITICAL(&lock);
    const bool d = dirty;
    portEXIT_CRITICAL(&lock);
    return d;
}

void paramsSaveStep() {
    portENTER_CRITICAL(&lock);
    const bool d = dirty;
    const uint32_t changed = changedMs;
    const Params p = params;
    const uint16_t v = version;
    portEXIT_CRITICAL(&lock);
    if (!flashOpen || !d || millis() - changed < SAVE_DELAY_MS) {
        return;
    }
    for (const ParamInfo &info : PARAM_INFO) {
        const float value = p.*(info.field);
        if (stored.*(info.field) != value) {
            flash.putFloat(info.key, value);
            stored.*(info.field) = value;
            return;
        }
    }
    // All of this copy is in flash. If something changed since the copy was made, the flag stays.
    portENTER_CRITICAL(&lock);
    if (version == v) {
        dirty = false;
    }
    portEXIT_CRITICAL(&lock);
}
