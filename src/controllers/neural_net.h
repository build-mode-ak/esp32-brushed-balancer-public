// Controller 3: a small neural network that has learned to do what the LQR does.
//
// It is fully connected: 5 inputs, two hidden layers of 16 with tanh, one output, 385 weights in all. The inputs are
// the LQR's features and the output stands in for the LQR's weighted sum:
//
//     z  = (features - offset) / scale        brings every input to about -1..1
//     h1 = tanh(z  * W0 + b0)
//     h2 = tanh(h1 * W1 + b1)
//     u  = 100 * (h2 * W2 + b2)               % of command
//
// The filters before it, and the integral and the limit after it, are the LQR's own code.
//
// tools/nn_train.py trained it: the script asks the LQR's formula for its answer in many thousands of random states
// and fits the weights to the answers. So the weights belong to one set of LQR gains. If a gain is changed, the
// firmware notices and does not use the network until it is trained again.

#pragma once

#include <Arduino.h>

#include "app/params.h"
#include "controllers/lqr.h"

// Copies the weights into RAM and runs the self-test: the network computes a few test inputs, and the results must
// equal those computed on the PC. Call once, before the control task starts.
void nnBegin();

bool nnSelfTestPassed();
float nnSelfTestError();        // %: the largest difference from the PC's results
float nnSelfTestMicros();       // how long one pass takes
uint32_t nnWeightsId();         // tells one set of weights from another

// Whether the network can be used: the self-test passed and the LQR's gains are the ones it was trained on.
bool nnReady(const Params &p);

// One pass. Returns what lqrStaticLaw() would, %, before the limit.
float nnForward(const LqrFeatures &f);
