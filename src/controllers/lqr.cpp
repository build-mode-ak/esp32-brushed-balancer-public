#include "controllers/lqr.h"

constexpr float TAKE_OVER_FADE_S = 0.5f;    // slow against the balancing itself, so it does not feel like a push
constexpr float FOLLOW_TIME_S    = 1.0f;    // how fast the integral follows the PID cascade while that one leads
constexpr float PULL_FILTER_S    = 0.05f;   // smooths the pull of the motors over one period of a 20 Hz rattle

static float integral = 0;          // %
static float takeOverOffset = 0;    // %: left by lqrTakeOver(), fading
static float lastLqr = 0;           // %: the last step's sum, without the offset and before the limit
static float lastNetwork = 0;       // %: the same for the network

// Memory of speedForLaw(): three low-pass filters.
static float lowTilt = 0;           // deg
static float lowRate = 0;           // deg/s
static float lowSpeed = 0;          // m/s
static bool filtersStarted = false;

// Memory of rateGain().
static float pullSmoothed = 0;      // %
static float pullHeld = 0;          // %
static float rateGainShare = 1;     // 0: k_om_lo, 1: k_om

bool lqrReady(const Params &p) {
    return p.lqrKth > 0;
}

void lqrReset() {
    integral = 0;
    takeOverOffset = 0;
    lastLqr = 0;
    lastNetwork = 0;
    filtersStarted = false;
    pullSmoothed = 0;
    pullHeld = 0;
    rateGainShare = 1;
}

// The share of the way that a low-pass filter moves toward its input in one step.
static float lowPassShare(float dt, float timeConstant) {
    return 1.0f - expf(-dt / timeConstant);
}

// The speed for the k_v term: slow motion from the encoders, quick motion from the body.
//
// The encoders alone are not good enough. They sit on the motors, behind the free play of the gears, and their speed is
// a mean over 40 ms. Slow motion is fine, but at 20 Hz, where the gears rattle, they show a quarter of the true speed,
// and 20 ms late, which is almost half a period.
//
// In the law that matters a lot. When the body tips quickly the wheels run the other way under it, so k_v * v works
// against k_om * omega and takes 1.02 off k_om = 1.79. That leaves 0.77 % per deg/s, and the design counts on it. With
// the encoders' speed at 20 Hz nothing is taken off. Only their correction for the body's own rotation remains
// (r * omega, see estimation/odometry.h), and it adds 0.30. The gain on the tilt rate is then 2.1 instead of 0.77.
//
// So the quick part comes from mechanics. Take the line on the floor where the two wheels touch it. The motors cannot
// turn the robot about that line, because their torque is inside the robot. The floor cannot either, because its forces
// pass through the line. Only gravity can, and its torque grows with the tilt. So the robot's angular momentum about
// the line, a mix of its rotation and its travel, changes with the tilt alone. In our units:
//
//     mom_a * omega + mom_b * v = integral of (theta - theta_ref) dt
//     v = (integral of tilt - mom_a * omega) / mom_b
//
// tools/lqr_design.py computes mom_a and mom_b. This speed has no free play and no delay in it, but an integral drifts,
// so only its quick part is used:
//
//     v = lowpass(v_encoders) + highpass(v_momentum)
//
// The high-pass of an integral needs no integral: it is the time constant times the low-pass of what is integrated.
static float speedForLaw(float theta, float omega, float encoderSpeed, const Params &p, float dt) {
    if (p.lqrVTc <= 0 || p.momB <= 0) {
        filtersStarted = false;
        return encoderSpeed;            // switched off
    }
    if (!filtersStarted) {
        lowTilt = 0;
        lowRate = omega;
        lowSpeed = encoderSpeed;
        filtersStarted = true;
    }

    const float timeConstant = p.lqrVTc * 0.001f;       // ms to s
    const float share = lowPassShare(dt, timeConstant);
    lowTilt += share * (theta - p.thetaRef - lowTilt);
    lowRate += share * (omega - lowRate);
    lowSpeed += share * (encoderSpeed - lowSpeed);

    const float momA = p.momA * 0.001f;                 // ms to s
    const float quickRate = omega - lowRate;
    const float quickSpeed = (timeConstant * lowTilt - momA * quickRate) / p.momB;
    return lowSpeed + quickSpeed;
}

// The gain on the tilt rate at this step.
//
// This gain catches the robot after a push, and it also makes the gears rattle. But the gears rattle only while the
// motors pull nothing: then the teeth float inside their free play and every small command throws them across it. Under
// load they stay pressed to one side. So the gain follows the pull of the motors:
//
//     below half of lqr_load      k_om_lo
//     lqr_load and more           k_om
//     in between                  a straight line
//
// The PID cascade does not rattle these gears, and it has kd = 0.30 on the tilt rate. k_om_lo is chosen to leave the
// same 0.30 after the speed term has taken its part off (see speedForLaw()):
//
//     k_om_lo = k_v * mom_a / mom_b + 0.30 = 1.02 + 0.30 = 1.32          (mom_a in seconds)
static float rateGain(float motorPull, const Params &p, float dt) {
    if (p.lqrLoad <= 0 || p.lqrKomLo <= 0) {
        pullSmoothed = 0;
        pullHeld = 0;
        rateGainShare = 1;
        return p.lqrKom;                // switched off
    }

    pullSmoothed += lowPassShare(dt, PULL_FILTER_S) * (motorPull - pullSmoothed);
    const float pull = fabsf(pullSmoothed);

    // A rising pull counts at once and a falling one fades over lqr_hold. This keeps the gain up through the moment
    // when the command changes its sign right after a push.
    const float holdS = p.lqrHold * 0.001f;             // ms to s
    pullHeld = holdS > 0 ? max(pull, pullHeld * expf(-dt / holdS)) : pull;

    const float half = 0.5f * p.lqrLoad;
    rateGainShare = constrain((pullHeld - half) / half, 0.0f, 1.0f);
    return p.lqrKomLo + (p.lqrKom - p.lqrKomLo) * rateGainShare;
}

LqrFeatures lqrFeatures(float theta, float omegaPitch, float positionError, float speed, float speedRef,
                        float motorPull, const Params &p, float dt) {
    LqrFeatures f;
    f.tilt = theta - p.thetaRef;
    f.rate = omegaPitch;
    f.position = constrain(positionError, -p.xLim, p.xLim);
    // The speed asked for comes off after the filter, so that it does not lag inside it.
    f.speed = speedForLaw(theta, omegaPitch, speed, p, dt) - speedRef;
    f.rateGain = rateGain(motorPull, p, dt);
    f.rateGainShare = rateGainShare;
    return f;
}

float lqrStaticLaw(const LqrFeatures &f, const Params &p) {
    const float tiltTerm = p.lqrKth * f.tilt;
    const float rateTerm = f.rateGain * f.rate;
    const float positionTerm = p.lqrKx * f.position;
    const float speedTerm = p.lqrKv * f.speed;
    return tiltTerm + rateTerm + positionTerm + speedTerm;
}

// How fast the integral changes, % per second.
//
// While another controller leads, the LQR does nothing about the position error, and its integral would add it up
// without end. So the integral is drawn to the value that makes the LQR's command equal the leader's, and a later
// take-over starts from the same command. Only at rest, though: in motion the two commands differ for good reasons.
static float integralRate(float positionError, float ownSum, float follow, bool calm, const Params &p) {
    const float normalRate = p.lqrKi * positionError;
    if (isnan(follow)) {
        return normalRate;
    }
    if (!calm) {
        return 0.0f;
    }
    const float ownCommand = constrain(ownSum + integral, -p.uMax, p.uMax);
    return normalRate + (follow - ownCommand) / FOLLOW_TIME_S;
}

// The offset on top, then the limit.
static LqrCommand finished(float sum, const Params &p) {
    LqrCommand c;
    c.unlimited = sum + takeOverOffset;
    c.u = constrain(c.unlimited, -p.uMax, p.uMax);
    return c;
}

void lqrFinish(const LqrFeatures &f, float lqrStatic, float networkStatic, float feedforward, float follow, bool calm,
               const Params &p, float dt, LqrCommand *lqr, LqrCommand *network) {
    const float lqrSum = lqrStatic + feedforward;
    const float rate = integralRate(f.position, lqrSum, follow, calm, p);
    integral = constrain(integral + rate * dt, -p.uMax, p.uMax);
    takeOverOffset -= takeOverOffset * min(dt / TAKE_OVER_FADE_S, 1.0f);

    lastLqr = lqrSum + integral;
    *lqr = finished(lastLqr, p);
    if (network != nullptr) {
        lastNetwork = (networkStatic + feedforward) + integral;
        *network = finished(lastNetwork, p);
    }
}

LqrCommand lqrCommand(bool network, const Params &p) {
    return finished(network ? lastNetwork : lastLqr, p);
}

float lqrTakeOver(float u, const Params &p, bool network) {
    // Only the part inside the limit is matched, as in pidTakeOver().
    const float last = network ? lastNetwork : lastLqr;
    const float target = constrain(u, -p.uMax, p.uMax);
    takeOverOffset = target - constrain(last, -p.uMax, p.uMax);
    return constrain(last + takeOverOffset, -p.uMax, p.uMax);
}
