#include "app/page_messages.h"

#include <stdarg.h>

#include "app/params.h"
#include "config.h"
#include "control/control.h"

// Writes one flat JSON object into a buffer, field by field.
class JsonObject {
public:
    JsonObject(char *buffer, size_t size) : out(buffer), room(size) {
        append("{");
    }
    void text(const char *key, const char *value) {
        append("%s\"%s\":\"%s\"", separator(), key, value);
    }
    void number(const char *key, float value, int decimals) {
        append("%s\"%s\":%.*f", separator(), key, decimals, value);
    }
    void integer(const char *key, uint32_t value) {
        append("%s\"%s\":%lu", separator(), key, (unsigned long)value);
    }
    void flag(const char *key, bool value) {
        integer(key, value ? 1 : 0);
    }
    // Returns the length of the text, or 0 if the buffer was too small.
    size_t finish() {
        append("}");
        return used < room ? used : 0;
    }

private:
    const char *separator() {
        const char *s = first ? "" : ",";
        first = false;
        return s;
    }
    void append(const char *format, ...) __attribute__((format(printf, 2, 3))) {
        if (used >= room) {
            return;
        }
        va_list args;
        va_start(args, format);
        used += vsnprintf(out + used, room - used, format, args);
        va_end(args);
    }

    char *out;
    size_t room;
    size_t used = 0;
    bool first = true;
};

// The keys are short because the message goes out so often.
size_t statusMessage(char *out, size_t size) {
    ControlState s;
    controlGetState(s);
    Params p;
    const uint16_t paramsVersion = paramsGet(p);

    JsonObject json(out, size);
    json.text("t", "s");                                        // the type of the message: a status

    json.text("mode", modeName(s.mode));                        // "idle", "armed" or "balancing"
    json.flag("on", s.motorsOn);
    json.text("cut", cutName(s.lastCut));                       // why the motors were last switched off
    json.integer("cuts", s.cuts);
    json.flag("wd", s.cutByWatchdog);
    json.text("ref", refusalName(s.lastRefusal));               // why the last START was refused
    json.integer("refs", s.refusals);
    json.text("fault", sensorFaultName(s.sensorFault));

    json.number("th", s.theta, 2);                              // deg
    json.number("om", s.omegaPitch, 1);                         // deg/s
    json.number("v", s.v, 3);                                   // m/s
    json.number("x", s.x, 3);                                   // m
    json.number("bat", s.vBat, 2);                              // V
    json.flag("bias", s.gyroBiasTaken);

    json.integer("sel", (uint32_t)s.selected);                  // 0: PID, 1: LQR, 2: neural network
    json.integer("lead", (uint32_t)s.leader);
    json.flag("lqr", s.lqrReady);
    json.flag("nn", s.networkReady);
    json.integer("lqrfb", s.lqrFallbacks);
    json.integer("nnfb", s.networkFallbacks);
    json.text("nnwhy", networkFallbackName(s.networkFallbackReason));

    json.flag("drv", s.driving);
    json.flag("turn", s.turning);
    json.flag("zero", s.waitingForZero);                        // commands are ignored until the controls are let go
    json.integer("dead", s.deadmanTrips);
    json.number("vref", s.vRef, 3);                             // m/s
    json.number("wref", s.wRef, 1);                             // deg/s
    json.number("head", s.heading, 1);                          // deg
    json.number("xhold", s.xHold, 3);                           // m
    json.number("u", s.u, 1);                                   // %
    json.number("uturn", s.uTurn, 1);                           // %

    json.integer("n", s.samples);
    json.integer("miss", s.missedSamples);
    json.integer("bus", s.busFaults);
    json.integer("gap", s.longestGapUs);                        // us
    json.integer("lat", s.longestLatencyUs);                    // us

    json.integer("pv", paramsVersion);                          // changes whenever a parameter does
    json.flag("unsaved", paramsUnsaved());
    json.integer("up", millis() / 1000);                        // seconds since the start
    json.integer("heap", ESP.getFreeHeap());                    // bytes
    json.number("vmax", p.driveVMax, 2);                        // the page scales its controls with these two
    json.number("wmax", p.wMax, 0);
    json.flag("arm", WEB_START_ALLOWED);
    return json.finish();
}

size_t paramsMessage(char *out, size_t size) {
    Params p;
    const uint16_t version = paramsGet(p);
    size_t n = snprintf(out, size, "{\"t\":\"p\",\"pv\":%u,\"list\":[", version);
    for (size_t i = 0; i < PARAM_COUNT && n < size; i++) {
        const ParamInfo &row = PARAM_INFO[i];
        n += snprintf(out + n, size - n,
                      "%s{\"k\":\"%s\",\"g\":\"%s\",\"l\":\"%s\",\"min\":%.6g,\"max\":%.6g,\"def\":%.6g,"
                      "\"step\":%.6g,\"val\":%.6g}",
                      i ? "," : "", row.key, row.group, row.label, row.min, row.max, row.def, row.step,
                      p.*(row.field));
    }
    if (n < size) {
        n += snprintf(out + n, size - n, "]}");
    }
    return n < size ? n : 0;
}
