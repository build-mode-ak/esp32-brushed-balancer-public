// The words for the screen, the web page and the serial log.

#include "control/control.h"

const char *modeName(Mode mode) {
    switch (mode) {
    case Mode::Armed:     return "armed";
    case Mode::Balancing: return "balancing";
    default:              return "idle";
    }
}

const char *cutName(Cut cut) {
    switch (cut) {
    case Cut::Fall:          return "fell over";
    case Cut::SampleLost:    return "IMU lost";
    case Cut::SamplesMissed: return "samples missed";
    case Cut::NoPower:       return "battery off";
    case Cut::SensorFault:   return "IMU fault";
    default:                 return "";
    }
}

const char *refusalName(Refusal refusal) {
    switch (refusal) {
    case Refusal::NoGyroBias:  return "keep still 1 s";
    case Refusal::NoPower:     return "battery off";
    case Refusal::NoSample:    return "IMU silent";
    case Refusal::SensorFault: return "IMU fault";
    default:                   return "";
    }
}

const char *sensorFaultName(SensorFault fault) {
    switch (fault) {
    case SensorFault::Config: return "IMU lost its setup";
    case SensorFault::Rate:   return "IMU too fast";
    default:                  return "";
    }
}

const char *controllerName(Controller controller) {
    switch (controller) {
    case Controller::Lqr:     return "LQR";
    case Controller::Network: return "NN";
    default:                  return "PID";
    }
}

const char *networkFallbackName(NetworkFallback reason) {
    switch (reason) {
    case NetworkFallback::NotFinite: return "not a number";
    case NetworkFallback::Angle:     return "angle";
    case NetworkFallback::Limit:     return "limit";
    case NetworkFallback::Apart:     return "apart from LQR";
    case NetworkFallback::Cycle:     return "rattle";
    default:                         return "";
    }
}
