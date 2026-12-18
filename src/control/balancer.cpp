// Start reading at balancerStep(), at the bottom: it is the list of what the robot does 500 times a second.
//
//     measure -> safety -> [ driver -> PID cascade -> LQR and network -> motors ] -> sounds
//
// The part in brackets runs only while the robot balances.

#include "control/balancer.h"

#include <math.h>

#include "app/params.h"
#include "config.h"
#include "control/leader.h"
#include "control/mailbox.h"
#include "control/safety.h"
#include "control/teleop.h"
#include "controllers/lqr.h"
#include "controllers/neural_net.h"
#include "controllers/pid_cascade.h"
#include "drivers/buzzer.h"
#include "drivers/encoders.h"
#include "drivers/motors.h"
#include "estimation/attitude.h"
#include "estimation/odometry.h"

// When the robot moves away from its point faster than this against the position loop's will, a hand is carrying it.
// Above the noise of the speed at rest, below any real push.
constexpr float CARRIED_AWAY_M_S = 0.01f;

static Params params;
static Controller selected = Controller::Pid;

// What was measured at this step.
static int32_t encoderLeft = 0;
static int32_t encoderRight = 0;
static float v = 0;                     // m/s
static float x = 0;                     // m, since the last change of mode
static float vBat = 0;                  // V
static bool packOff = false;

// The PID cascade. Its outer loops run less often than the angle loop, so their outputs are kept in between.
static float vRef = 0;                  // m/s: the position loop asks for this speed
static float lean = 0;                  // deg: the speed loop asks for this lean
static float thetaTarget = 0;           // deg: what the angle loop aims at
static int positionLoopPhase = 0;       // steps since the position loop last ran
static int speedLoopPhase = 0;          // steps since the speed loop last ran

static Teleop teleop;
static LeaderOutput controllers;
static int kickStepsLeft = 0;           // steps of the test push still to go
static float command = 0;               // %: to both wheels, as applied
static float uTurn = 0;                 // %: off the left wheel and onto the right one, as applied

// --- Wheels ---

// Left minus right: stays the same while the robot drives straight.
static int32_t wheelsDifference() {
    return encoderLeft - encoderRight;
}

static void driveWheels(float percent, float turn) {
    command = percent;
    uTurn = turn;
    motorDrive(Wheel::Left, percent - turn);
    motorDrive(Wheel::Right, percent + turn);
}

// Balance comes first, and the turn only gets what is left under the limit. If each wheel were clipped on its own, the
// turn could take away from the push that keeps the robot upright.
static float turnThatFits(float turn, float percent, float limit) {
    const float room = max(limit - fabsf(percent), 0.0f);
    return constrain(turn, -room, room);
}

// --- Measuring ---

static void readWheels() {
    encodersUpdate();
    encoderLeft = encoderCount(Wheel::Left);
    encoderRight = encoderCount(Wheel::Right);
}

static void measureTilt(const ImuSample &sample) {
    attitudeSetRoll(params.imuRoll);
    attitudeUpdate(sample, !motorsEnabled());       // the gyroscope's bias is learned only with the motors off
}

static void measureSpeed() {
    const Attitude &attitude = attitudeGet();
    const int32_t sum = encoderLeft + encoderRight;
    v = odometryUpdate(sum, attitude.omegaPitch, params.vWin, IMU_DT);
    x = odometryDistance(sum, attitude.theta);
}

// --- Safety ---

static void checkSafety(const SampleTiming &timing) {
    const Attitude &attitude = attitudeGet();
    SafetyInput in;
    in.theta = attitude.theta;
    in.fallAngle = params.fall;
    in.gyroBiasTaken = attitude.biasCount > 0;
    in.packOff = packOff;
    in.missedSamples = timing.missedSamples;
    in.lateSamplesInARow = timing.lateSamplesInARow;
    in.firstStep = timing.first;
    in.request = mailboxTakeRequest();
    safetyStep(in);
}

void balancerOnModeChange(Mode mode) {
    kickStepsLeft = 0;
    lean = 0;
    speedLoopPhase = 0;
    vRef = 0;
    positionLoopPhase = 0;
    uTurn = 0;
    odometryZero(encoderLeft + encoderRight, attitudeGet().theta);      // x is counted from here
    teleopReset(teleop, wheelsDifference());
    leaderReset();
    if (mode == Mode::Balancing) {
        pidReset();
        lqrReset();
    }
}

// --- The test push: kick_u on top of the command for kick_ms ---

// Asked for while not balancing, it is dropped.
static void startTestPush(Mode mode) {
    if (mailboxTakeKick() && mode == Mode::Balancing) {
        kickStepsLeft = lroundf(params.kickMs * 0.001f * IMU_RATE_HZ);
        mailboxPostBeep(BEEP_PUSH);
    }
}

static float addTestPush(float percent) {
    if (kickStepsLeft == 0) {
        return percent;
    }
    kickStepsLeft--;
    return constrain(percent + params.kickU, -params.uMax, params.uMax);
}

// --- The PID cascade ---

// Every 25th step, 20 times a second. While driving, the driver's speed takes the place of its output.
static void runPositionLoop() {
    if (teleop.driving) {
        vRef = teleop.speed;
    } else if (positionLoopPhase == 0) {
        vRef = pidPositionLoop(teleop.xHold, x, params);
    }
    positionLoopPhase = (positionLoopPhase + 1) % POSITION_LOOP_EVERY;
}

// The position loop already asks for its top speed back to the point, and still the robot moves away from it.
static bool carriedByHand() {
    const bool atLimit = !teleop.driving && params.kx > 0 && params.vMax > 0 && fabsf(vRef) >= params.vMax;
    const bool movingAway = vRef > 0 ? v < -CARRIED_AWAY_M_S : v > CARRIED_AWAY_M_S;
    return atLimit && movingAway;
}

// Every 5th step, 100 times a second.
static void runSpeedLoop() {
    if (speedLoopPhase == 0) {
        lean = pidSpeedLoop(vRef, v, params, SPEED_LOOP_EVERY * IMU_DT, carriedByHand());
    }
    speedLoopPhase = (speedLoopPhase + 1) % SPEED_LOOP_EVERY;
}

// The outermost loop goes first, so that each inner loop works with a fresh target. Returns the command, %.
static float runPidCascade() {
    runPositionLoop();
    runSpeedLoop();
    thetaTarget = params.thetaRef + lean;
    const Attitude &attitude = attitudeGet();
    return pidAngleLoop(attitude.theta, attitude.omegaPitch, thetaTarget, params, IMU_DT);
}

// --- One step of balancing ---

// Computes the other two controllers as well. Returns the command of the one that leads, %.
static float commandOfLeader(float uPid) {
    const Attitude &attitude = attitudeGet();
    LeaderInput in;
    in.theta = attitude.theta;
    in.omegaPitch = attitude.omegaPitch;
    in.x = x;
    in.v = v;
    in.driving = teleop.driving;
    in.driveSpeed = teleop.speed;
    in.xHold = teleop.xHold;
    in.uPid = uPid;
    in.lastCommand = command;
    in.vBat = vBat;
    in.selected = selected;
    controllers = leaderStep(in, params);
    if (controllers.fellBack) {
        mailboxSelect(Controller::Pid);         // and it stays so until somebody selects another one again
    }
    return controllers.u;
}

static float commandToTurn() {
    const int32_t turned = wheelsDifference() - teleop.headingZero;
    return pidHeadingLoop(turned, teleop.headingTarget, teleop.turnRate, params);
}

static void balance(uint32_t sampleUs) {
    teleopStep(teleop, mailboxTakeDrive(), params, sampleUs, x, speedLoopPhase == 0);

    const float uPid = runPidCascade();
    const float percent = addTestPush(commandOfLeader(uPid));
    const float turn = turnThatFits(commandToTurn(), percent, params.uMax);
    driveWheels(percent, turn);

    // EN goes up after the PWM is set, so the bridges come on with the right command already waiting.
    if (!motorsEnabled()) {
        motorsEnable(true);
    }
}

// EN goes down before the PWM is touched.
static void keepMotorsOff() {
    if (motorsEnabled()) {
        motorsEnable(false);
    }
    driveWheels(0, 0);
    mailboxTakeDrive();         // a turn asked for now is dropped, not kept for the next start
}

static void playSounds(Mode mode, uint32_t nowUs) {
    leaderAnnounce(mode, selected, params, nowUs);
    if (safetyEventThisStep()) {
        return;
    }
    const uint16_t *beep = mailboxTakeBeep();
    if (beep != nullptr) {
        buzzerPlay(beep, nowUs);
    }
}

void balancerStep(const ImuSample &sample, const SampleTiming &timing) {
    safetyClearEvent();
    paramsGet(params);
    selected = mailboxSelected();

    readWheels();
    measureTilt(sample);
    checkSafety(timing);                // the mode may change here
    const Mode mode = safetyMode();
    measureSpeed();

    thetaTarget = params.thetaRef;
    controllers = LeaderOutput();       // nothing computed yet
    startTestPush(mode);
    if (mode == Mode::Balancing) {
        balance(timing.sampleUs);
    } else {
        keepMotorsOff();
    }
    playSounds(mode, timing.sampleUs);
}

void balancerNoSample() {
    safetyClearEvent();
    if (safetyNoSample(mailboxTakeRequest())) {
        driveWheels(0, 0);
    }
}

void balancerSetBattery(float volts, bool off) {
    vBat = volts;
    packOff = off;
}

// --- The state for the screen and the web page ---

static void fillMeasured(ControlState &s) {
    const Attitude &attitude = attitudeGet();
    s.theta = attitude.theta;
    s.omegaPitch = attitude.omegaPitch;
    s.omegaYaw = attitude.omegaYaw;
    s.gyroBiasTaken = attitude.biasCount > 0;
    s.v = v;
    s.x = x;
    s.encoderLeft = encoderLeft;
    s.encoderRight = encoderRight;
    s.vBat = vBat;
    s.packOff = packOff;
}

static void fillControllers(ControlState &s) {
    s.thetaTarget = thetaTarget;
    s.vRef = vRef;
    s.u = command;
    s.uTurn = uTurn;
    s.uPid = controllers.uPid;
    s.uLqr = controllers.uLqr;
    s.uNetwork = controllers.uNetwork;

    s.selected = selected;
    s.leader = controllers.leader;
    s.lqrReady = lqrReady(params);
    s.networkReady = nnReady(params);
    s.lqrFallbacks = leaderLqrFallbacks();
    s.networkFallbacks = leaderNetworkFallbacks();
    s.networkFallbackReason = leaderNetworkFallbackReason();
}

static void fillDriving(ControlState &s) {
    s.driving = teleop.driving;
    s.turning = !isnan(teleop.turnGoal);
    s.waitingForZero = teleop.waitingForZero;
    s.deadmanTrips = teleop.deadmanTrips;
    s.wRef = teleop.turnRate;
    s.xHold = teleop.xHold;

    const float countsPerDegree = teleopCountsPerDegree(params);
    const int32_t turnedLeft = teleop.headingZero - wheelsDifference();
    s.heading = countsPerDegree > 0 ? turnedLeft / countsPerDegree : 0;
}

void balancerFillState(ControlState &s) {
    s.mode = safetyMode();
    s.motorsOn = motorsEnabled();
    s.sensorFault = safetySensorFault();
    fillMeasured(s);
    fillControllers(s);
    fillDriving(s);
}
