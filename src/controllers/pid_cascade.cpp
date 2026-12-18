#include "controllers/pid_cascade.h"

static float angleIntegral = 0;     // %
static float speedIntegral = 0;     // degrees
static float lastPd = 0;            // %: P + D of the angle loop at the last step

void pidReset() {
    angleIntegral = 0;
    speedIntegral = 0;
}

// v_ref = kx * (x_ref - x)
//
// P alone is enough here. The speed loop has an integral already, and a second one only makes the robot sway.
float pidPositionLoop(float xRef, float x, const Params &p) {
    const float speedWanted = p.kx * (xRef - x);
    return constrain(speedWanted, -p.vMax, p.vMax);
}

// lean = kv * (v_ref - v) + I,     I += kvi * (v_ref - v) * dt
//
// Rolling forward too fast gives a negative lean: the body tips back and the wheels brake. The integral also finds the
// true balance angle, so theta_ref does not have to be exact.
float pidSpeedLoop(float vRef, float v, const Params &p, float dt, bool holdIntegral) {
    const float error = vRef - v;

    const float summed = holdIntegral ? speedIntegral : speedIntegral + p.kvi * error * dt;
    speedIntegral = constrain(summed, -p.thetaMax, p.thetaMax);

    const float lean = p.kv * error + speedIntegral;
    return constrain(lean, -p.thetaMax, p.thetaMax);
}

// u = kp * (theta - target) + I + kd * omega,     I += ki * (theta - target) * dt
//
// When the body leans forward the wheels drive forward and roll back under its centre of mass. D takes the rate
// straight from the gyroscope, which is cleaner than the difference of two angles.
float pidAngleLoop(float theta, float omegaPitch, float thetaTarget, const Params &p, float dt) {
    const float error = theta - thetaTarget;

    const float summed = angleIntegral + p.ki * error * dt;
    angleIntegral = constrain(summed, -p.uMax, p.uMax);

    lastPd = p.kp * error + p.kd * omegaPitch;
    const float u = lastPd + angleIntegral;
    return constrain(u, -p.uMax, p.uMax);
}

float pidTakeOver(float u, const Params &p) {
    // P and D are whatever the tilt makes them, and the integral takes the difference to u. Only the part of P + D
    // inside the limit counts: an integral sized to the excess would stay behind after the angle has come back.
    const float target = constrain(u, -p.uMax, p.uMax);
    const float pdWithinLimit = constrain(lastPd, -p.uMax, p.uMax);
    angleIntegral = constrain(target - pdWithinLimit, -p.uMax, p.uMax);
    return constrain(lastPd + angleIntegral, -p.uMax, p.uMax);
}

// u_turn = k_yaw * (difference - target) + k_wff * turnRate
//
// P holds the heading. The second term is a feedforward: it gives the turn its command before an error builds up.
float pidHeadingLoop(int32_t wheelsDifference, float headingTarget, float turnRate, const Params &p) {
    const float u = p.kYaw * (wheelsDifference - headingTarget) + p.kWff * turnRate;
    return constrain(u, -p.turnLimit, p.turnLimit);
}
