#include "control/teleop.h"

#include <math.h>

#include "config.h"

// What the driver wants at this step.
struct Wish {
    float v;        // m/s
    float w;        // deg/s
};

void teleopReset(Teleop &t, int32_t wheelsDifference) {
    const uint32_t trips = t.deadmanTrips;      // counted since boot
    t = Teleop();
    t.deadmanTrips = trips;
    t.headingZero = wheelsDifference;
}

float teleopCountsPerDegree(const Params &p) {
    // One wheel has to travel angle * track farther than the other, with the angle in radians.
    return p.bEff * (PI / 180.0f) / METERS_PER_COUNT;
}

// One step of a ramp: moves the value toward the target, by maxStep at most.
static float ramp(float value, float target, float maxStep) {
    return value + constrain(target - value, -maxStep, maxStep);
}

// The driver's command, or no motion if the commands have stopped or the controls have not been let go yet.
static Wish listenToDriver(Teleop &t, const DriveInput &in, const Params &p, uint32_t sampleUs) {
    Wish wish = {in.v, in.w};

    // A command counts for drive_hold milliseconds. The signed difference stays right when micros() wraps around.
    const int32_t holdUs = (int32_t)lroundf(p.driveHold * 1000.0f);
    const bool fresh = in.seen && (int32_t)(sampleUs - in.atUs) < holdUs;
    if (!fresh) {
        // Commands that stop while asking for motion mean a lost link. Commands that stop at zero have simply ended.
        if (t.commandsFresh && t.commandsMoving) {
            t.waitingForZero = true;
            t.deadmanTrips++;
        }
        wish = {0, 0};
    } else if (t.waitingForZero) {
        t.waitingForZero = wish.v != 0 || wish.w != 0;
        wish = {0, 0};
    }

    t.commandsFresh = fresh;
    t.commandsMoving = wish.v != 0 || wish.w != 0;
    return wish;
}

// Moves the heading target: at the driver's turn rate, or to the end of a turn by an angle.
static void steer(Teleop &t, const DriveInput &in, float rateAsked, float countsPerDegree, const Params &p) {
    if (in.newTurn) {
        t.turnGoal = t.headingTarget - in.turnDeg * countsPerDegree;
    }
    if (rateAsked != 0) {
        t.turnGoal = NAN;           // the driver's own turn calls the turn by an angle off
    }

    float rateWanted = rateAsked;
    if (!isnan(t.turnGoal)) {
        const float countsLeft = t.headingTarget - t.turnGoal;      // positive: still to turn left
        if (fabsf(countsLeft) < 0.5f) {
            t.headingTarget = t.turnGoal;
            t.turnGoal = NAN;
            t.turnRate = 0;
            return;
        }
        // The fastest rate from which the turn can still stop in the angle that is left: w^2 = 2 * acceleration *
        // angle.
        const float stoppableRate = sqrtf(2.0f * p.wAcc * fabsf(countsLeft) / countsPerDegree);
        rateWanted = copysignf(min(p.wMax, stoppableRate), countsLeft);
    }

    t.turnRate = ramp(t.turnRate, rateWanted, p.wAcc * IMU_DT);
    t.headingTarget -= t.turnRate * IMU_DT * countsPerDegree;
}

void teleopStep(Teleop &t, const DriveInput &in, const Params &p, uint32_t sampleUs, float x, bool speedLoopStep) {
    Wish wish = listenToDriver(t, in, p, sampleUs);
    wish.v = constrain(wish.v, -p.driveVMax, p.driveVMax);
    wish.w = constrain(wish.w, -p.wMax, p.wMax);

    // Turning is off without a track width or a top turn rate.
    const float countsPerDegree = teleopCountsPerDegree(p);
    if (countsPerDegree > 0 && p.wMax > 0) {
        steer(t, in, wish.w, countsPerDegree, p);
    } else {
        t.turnGoal = NAN;
        t.turnRate = 0;
    }

    // The speed changes at the pace of the speed loop, so that loop sees its target move once per run of its own.
    if (speedLoopStep) {
        t.speed = ramp(t.speed, wish.v, p.driveAcc * SPEED_LOOP_EVERY * IMU_DT);
    }

    // The controls were let go and the speed has come down to zero: hold the place where the robot is right now. It may
    // still roll a little, but this way the position error starts from zero.
    const bool nowDriving = wish.v != 0 || t.speed != 0;
    if (!nowDriving && t.driving) {
        t.xHold = x;
    }
    t.driving = nowDriving;
}
