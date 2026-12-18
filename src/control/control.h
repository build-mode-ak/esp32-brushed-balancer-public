// The control loop, as the rest of the firmware sees it: the commands it takes and the state it shows.
//
// Any task may call these functions. A command is carried out at the next step, at most 2 ms later.
//
// Inside, the work is split like this:
//   control_task.cpp   the task: waits for an IMU sample, runs one step, again and again
//   sample_clock.cpp   wakes the task just in time for the next sample
//   watchdog.cpp       switches the motors off if the task gets stuck
//   balancer.cpp       one step, from the sample to the motors
//   safety.cpp         idle, armed, balancing, and the rules that switch the motors off
//   teleop.cpp         the driver's commands, ramped
//   leader.cpp         which of the three controllers drives the motors
//   rattle.cpp         notices when the gears rattle
//   mailbox.cpp        hands commands in and the state out

#pragma once

#include <Arduino.h>

enum class Mode : uint8_t {
    Idle,           // motors off, waits for START
    Armed,          // motors off, waits to be held upright
    Balancing,      // motors on
};

// Why the motors were last switched off.
enum class Cut : uint8_t {
    None,
    Fall,           // the tilt went beyond the parameter `fall`
    SampleLost,     // the IMU stopped answering
    SamplesMissed,  // too many IMU samples were missed, or the watchdog fired
    NoPower,        // the battery is switched off
    SensorFault,    // see below
};

// Why a START was refused.
enum class Refusal : uint8_t {
    None,
    NoGyroBias,     // the gyroscope's bias is not known yet: keep the robot still for a second
    NoPower,        // the battery is switched off
    NoSample,       // the IMU does not answer
    SensorFault,
};

// The IMU no longer works as mpuInit() set it up, so its samples have the wrong scale or the wrong rate. The fault
// stays until a reboot, which sets the sensor up again: a loose wire should not go unnoticed.
enum class SensorFault : uint8_t {
    None,
    Config,         // its registers do not hold what was written
    Rate,           // samples come faster than they should
};

enum class Controller : uint8_t { Pid, Lqr, Network };

// Why the network last gave the robot back to the PID cascade.
enum class NetworkFallback : uint8_t {
    None,
    NotFinite,      // its output was not a number
    Angle,          // the tilt went beyond nn_fb
    Limit,          // its command stayed on the limit for 0.3 s
    Apart,          // its command stayed away from the LQR's for too long (nn_du, nn_du_ms)
    Cycle,          // the gears rattled
};

// What the control loop knew at the end of its latest step.
struct ControlState {
    Mode mode;
    bool motorsOn;

    Cut lastCut;                    // cleared by the next START
    uint32_t cuts;                  // counted since boot, like every other counter here
    bool cutByWatchdog;             // the last cut was made by the watchdog timer
    Refusal lastRefusal;
    uint32_t refusals;
    SensorFault sensorFault;

    // Measured
    float theta;                    // deg
    float omegaPitch;               // deg/s
    float omegaYaw;                 // deg/s
    bool gyroBiasTaken;
    float v;                        // m/s
    float x;                        // m, since the last change of mode
    int32_t encoderLeft;            // counts
    int32_t encoderRight;
    float vBat;                     // V
    bool packOff;

    // Asked for by the loops
    float vRef;                     // m/s: target of the speed loop
    float thetaTarget;              // deg: target of the angle loop
    float u;                        // %: command to both wheels
    float uTurn;                    // %: taken off the left wheel and added to the right one

    // The three controllers
    Controller selected;            // asked for
    Controller leader;              // drives the motors
    bool lqrReady;                  // its gains are set
    bool networkReady;              // it passed its self-test and matches the LQR's gains
    float uPid;                     // %: what each one asks for; NAN if it was not computed
    float uLqr;
    float uNetwork;
    uint32_t lqrFallbacks;          // how often the LQR gave the robot back to the PID cascade
    uint32_t networkFallbacks;
    NetworkFallback networkFallbackReason;

    // Driving
    bool driving;                   // the driver asks for a speed
    bool turning;                   // a turn by an angle is under way
    bool waitingForZero;            // commands are ignored until the controls have been let go once
    uint32_t deadmanTrips;          // how often the commands stopped while they asked for motion
    float wRef;                     // deg/s: turn rate asked for, after the ramp
    float heading;                  // deg since balancing began, left positive, from the encoders
    float xHold;                    // m: the point the robot holds

    // Health of the loop
    uint32_t samples;               // IMU samples processed
    uint32_t missedSamples;         // samples that came and went unread
    uint32_t busFaults;             // I2C faults and timeouts
    uint32_t longestGapUs;          // in the last second: the longest time between two samples...
    uint32_t longestLatencyUs;      // ...and from a sample to the motors
    bool timerFailed;               // the hardware timers could not be set up and the loop does not run
};

// Starts the control task. The IMU, motors, encoders and parameters must be set up before.
void controlBegin();

void controlGetState(ControlState &state);

// START: from idle to armed. Balancing begins once the robot has been held upright for a moment.
void controlArm();

// STOP: motors off. Stronger than a START asked for at the same time.
void controlStop();

// Which controller should lead. It takes over while the robot balances; one that is not ready does not.
void controlSelect(Controller controller);

// The test push: kick_u percent on top of the command for kick_ms. Only while balancing.
void controlKick();

// Speed in m/s, forward positive, and turn rate in deg/s, left positive. Repeat it at least every drive_hold
// milliseconds while the robot should move, or it stops by itself.
void controlDrive(float v, float w);

// Turn on the spot by this many degrees, left positive.
void controlTurn(float deg);

// Plays one of the patterns of drivers/buzzer.h. The control task owns the buzzer.
void controlBeep(const uint16_t *pattern);

// Names for the screen and the web page.
const char *modeName(Mode mode);
const char *cutName(Cut cut);
const char *refusalName(Refusal refusal);
const char *sensorFaultName(SensorFault fault);
const char *controllerName(Controller controller);
const char *networkFallbackName(NetworkFallback reason);
