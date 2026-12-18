#include "control/leader.h"

#include <math.h>

#include "config.h"
#include "control/rattle.h"
#include "controllers/lqr.h"
#include "controllers/neural_net.h"
#include "controllers/pid_cascade.h"
#include "drivers/buzzer.h"
#include "estimation/odometry.h"

// A controller whose command has been on the limit for longer than this is losing the robot.
constexpr uint32_t SATURATED_STEPS_MAX = 150;       // 0.3 s

// The robot rests when it is this close to its point and this slow for so many steps in a row.
constexpr float    CALM_DISTANCE_M = 0.03f;
constexpr float    CALM_SPEED_M_S  = 0.08f;
constexpr uint32_t CALM_STEPS      = 250;           // 0.5 s

// What the LQR and the network ask for at this step.
struct Commands {
    bool lqrOn;             // the LQR's gains are set
    bool networkOn;         // the network can be used with these gains...
    bool networkOk;         // ...and its output at this step is a number
    LqrCommand lqr;
    LqrCommand network;
};

static Controller leader = Controller::Pid;
static Controller announced = Controller::Pid;      // the controller the buzzer last played
static float leaderCommand = 0;                     // %: at the last step
static uint32_t calmSteps = 0;                      // steps in a row at rest
static uint32_t saturatedSteps = 0;                 // steps in a row with the leader's command on the limit
static uint32_t apartSteps = 0;                     // steps in a row with the network away from the LQR
static uint32_t lqrFallbacks = 0;
static uint32_t networkFallbacks = 0;
static NetworkFallback networkFallbackReason = NetworkFallback::None;

// The counters that judge a leader start afresh with every new one.
static void resetJudgement() {
    saturatedSteps = 0;
    apartSteps = 0;
    rattleReset();
}

void leaderReset() {
    leader = Controller::Pid;
    leaderCommand = 0;
    calmSteps = 0;
    resetJudgement();
}

// How hard the motors pulled at the last step, % of command.
//
// A turning motor is also a generator. Its voltage (the back-EMF) works against the battery, and only what is left of
// the command makes torque.
static float motorPull(float lastCommand, float packV) {
    // The encoders sit on the motors, so the body's own rotation is left out here (omega = 0).
    const float wheelRadS = odometrySpeedOver(LQR_SPEED_WINDOW_MS, 0.0f, IMU_DT) / WHEEL_RADIUS_M;
    const float backEmf = 100.0f * MOTOR_KE_V_S_RAD * wheelRadS / packV;
    return lastCommand - backEmf;
}

// The command, %, that the motors need just to turn at this speed: their back-EMF there. Without it the LQR could hold
// a speed only by keeping a speed error, and the robot would drive faster than asked.
static float speedFeedforward(float speed, float share, float packV) {
    const float wheelRadS = speed / WHEEL_RADIUS_M;
    return share * 100.0f * MOTOR_KE_V_S_RAD * wheelRadS / packV;
}

static bool robotRests(bool driving, float positionError, float v) {
    const bool still = !driving && fabsf(positionError) < CALM_DISTANCE_M && fabsf(v) < CALM_SPEED_M_S;
    calmSteps = still ? min(calmSteps + 1, CALM_STEPS) : 0;
    return calmSteps >= CALM_STEPS;
}

// The LQR, and the network on the same inputs. Both are computed whoever leads.
static Commands computeLqrAndNetwork(const LeaderInput &in, const Params &p) {
    Commands c = {};
    c.lqrOn = lqrReady(p);
    c.networkOn = nnReady(p);
    if (!c.lqrOn) {
        return c;
    }

    // While driving there is no point to hold, only a speed.
    const float positionError = in.driving ? 0.0f : in.x - in.xHold;
    const float speedRef = in.driving ? in.driveSpeed : 0.0f;

    const float speed = odometrySpeedOver(LQR_SPEED_WINDOW_MS, in.omegaPitch, IMU_DT);
    const float packV = max(in.vBat, NO_POWER_V);
    const float pull = motorPull(in.lastCommand, packV);
    const float feedforward = speedFeedforward(speedRef, p.lqrVff, packV);

    const LqrFeatures features =
        lqrFeatures(in.theta, in.omegaPitch, positionError, speed, speedRef, pull, p, IMU_DT);
    const float lqrStatic = lqrStaticLaw(features, p);
    float networkStatic = NAN;
    if (c.networkOn) {
        networkStatic = nnForward(features);
        c.networkOk = isfinite(networkStatic);
    }

    // While the PID cascade leads, the LQR's integral follows its command.
    const float follow = leader == Controller::Pid ? in.uPid : NAN;
    const bool calm = robotRests(in.driving, positionError, in.v);
    lqrFinish(features, lqrStatic, networkStatic, feedforward, follow, calm, p, IMU_DT, &c.lqr,
              c.networkOk ? &c.network : nullptr);
    return c;
}

// The selected controller if it can lead, otherwise the PID cascade.
static Controller chooseLeader(Controller selected, const Commands &c) {
    if (selected == Controller::Lqr && c.lqrOn) {
        return Controller::Lqr;
    }
    if (selected == Controller::Network && c.networkOk) {
        return Controller::Network;
    }
    return Controller::Pid;
}

// The present leader's command at this step. If it could not be computed (its gains were just taken away), the last
// one.
static float commandOfLeader(float uPid, const Commands &c) {
    switch (leader) {
    case Controller::Lqr:
        return c.lqrOn ? c.lqr.u : leaderCommand;
    case Controller::Network:
        return c.networkOk ? c.network.u : leaderCommand;
    default:
        return uPid;
    }
}

// The LQR or the network takes the lead. It starts from uNow, the command the wheels have, and the difference fades.
// Returns the command it gives now.
static float giveLeadTo(Controller next, float uNow, Commands &c, const Params &p) {
    const bool toNetwork = next == Controller::Network;
    const float u = lqrTakeOver(uNow, p, toNetwork);

    // The take-over shifted both commands. The new leader's is exactly u.
    c.lqr = lqrCommand(false, p);
    if (c.networkOk) {
        c.network = lqrCommand(true, p);
    }
    LqrCommand &own = toNetwork ? c.network : c.lqr;
    own.u = u;
    own.unlimited = u;

    leader = next;
    resetJudgement();
    return u;
}

// Counts the steps in a row for which something holds.
static uint32_t countWhile(bool holds, uint32_t steps) {
    return holds ? steps + 1 : 0;
}

static bool lqrInTrouble(const LeaderInput &in, const Commands &c, const Params &p) {
    saturatedSteps = countWhile(fabsf(c.lqr.unlimited) >= p.uMax, saturatedSteps);
    const bool saturated = saturatedSteps > SATURATED_STEPS_MAX;
    const bool tooFar = fabsf(in.theta - p.thetaRef) > p.lqrFb;
    return p.lqrFb > 0 && (tooFar || saturated);        // lqr_fb at 0: the LQR never gives the lead back
}

static NetworkFallback networkTrouble(const LeaderInput &in, const Commands &c, const Params &p) {
    if (!c.networkOk) {
        return NetworkFallback::NotFinite;
    }
    saturatedSteps = countWhile(fabsf(c.network.unlimited) >= p.uMax, saturatedSteps);
    apartSteps = countWhile(fabsf(c.network.u - c.lqr.u) > p.nnDu, apartSteps);
    const uint32_t apartStepsMax = (uint32_t)lroundf(p.nnDuMs * 0.001f / IMU_DT);
    const bool rattles = rattleDetected(c.network.u, in.omegaPitch);

    if (fabsf(in.theta - p.thetaRef) > p.nnFb) {
        return NetworkFallback::Angle;
    }
    if (saturatedSteps > SATURATED_STEPS_MAX) {
        return NetworkFallback::Limit;
    }
    if (apartSteps > apartStepsMax) {
        return NetworkFallback::Apart;
    }
    return rattles ? NetworkFallback::Cycle : NetworkFallback::None;
}

// Whether the leader has to give the robot back to the PID cascade.
static bool mustFallBack(const LeaderInput &in, const Commands &c, const Params &p) {
    if (leader == Controller::Lqr && in.selected == Controller::Lqr && c.lqrOn) {
        const bool trouble = lqrInTrouble(in, c, p);
        lqrFallbacks += trouble ? 1 : 0;
        return trouble;
    }
    if (leader == Controller::Network && in.selected == Controller::Network && c.networkOn) {
        const NetworkFallback why = networkTrouble(in, c, p);
        if (why != NetworkFallback::None) {
            networkFallbackReason = why;
            networkFallbacks++;
            return true;
        }
    }
    return false;
}

LeaderOutput leaderStep(const LeaderInput &in, const Params &p) {
    Commands c = computeLqrAndNetwork(in, p);
    float uPid = in.uPid;

    Controller wanted = chooseLeader(in.selected, c);
    float u = commandOfLeader(uPid, c);

    if (wanted != leader && wanted != Controller::Pid) {
        u = giveLeadTo(wanted, u, c, p);
    }

    LeaderOutput out;
    out.fellBack = mustFallBack(in, c, p);
    if (out.fellBack) {
        wanted = Controller::Pid;
    }

    if (wanted == Controller::Pid && leader != Controller::Pid) {
        uPid = pidTakeOver(u, p);           // the cascade, too, starts from the command the wheels have
        u = uPid;
        leader = Controller::Pid;
    }

    leaderCommand = u;
    out.u = u;
    out.leader = leader;
    out.uPid = uPid;
    out.uLqr = c.lqrOn ? c.lqr.u : NAN;
    out.uNetwork = c.networkOk ? c.network.u : NAN;
    return out;
}

static const uint16_t *beepsOf(Controller controller) {
    switch (controller) {
    case Controller::Lqr:     return BEEP_LQR;
    case Controller::Network: return BEEP_NN;
    default:                  return BEEP_PID;
    }
}

void leaderAnnounce(Mode mode, Controller selected, const Params &p, uint32_t nowUs) {
    Controller who = Controller::Pid;
    if (mode == Mode::Balancing) {
        who = leader;
    } else if (selected == Controller::Lqr && lqrReady(p)) {
        who = Controller::Lqr;
    } else if (selected == Controller::Network && nnReady(p)) {
        who = Controller::Network;
    }
    if (who != announced) {
        announced = who;
        buzzerPlay(beepsOf(who), nowUs);
    }
}

uint32_t leaderLqrFallbacks() {
    return lqrFallbacks;
}

uint32_t leaderNetworkFallbacks() {
    return networkFallbacks;
}

NetworkFallback leaderNetworkFallbackReason() {
    return networkFallbackReason;
}
