"""Trains, checks and exports the neural network of the robot (src/controllers/neural_net.h). Needs numpy.

    python tools/nn_train.py train                                    for the gains of src/config.h
    python tools/nn_train.py train --k 20.1,1.65,410,455,80 --k-om-lo 1.21 --mom-a 18.4 --mom-b 8.6
    python tools/nn_train.py check tools/weights/balancer_nn.json     tests a network, exit code 0 if it passes
    python tools/nn_train.py export tools/weights/balancer_nn.json src/controllers/nn_weights.h

Every command has -h.

The network learns the weighted sum inside the LQR:

    u = k_th * tilt + k_om(share) * rate + k_x * position + k_v * speed
    k_om(share) = k_om_lo + (k_om - k_om_lo) * share

It has five inputs: tilt, rate, position, speed and share. The filters, the integral and the limit around it stay
ordinary code that the LQR and the network have in common.

The LQR is the teacher. It can answer for any state, so no recordings of the robot are needed: every training step draws
random states, asks the teacher and moves the weights a little towards its answers. That ties the weights to one set of
gains. After a change of the gains train again, the firmware refuses a network that learned from others.

A small error of the output is not enough for a good network. The gears feel how steeply the command follows the tilt
rate, so the slopes of the network (Net.jacobian) are compared with the gains of the teacher. `train` does this for
three random starts and keeps the best. `check` does it on two million new states and then lets the network balance the
model of tools/robot_model.py next to the LQR.

Files: tools/weights/<name>.json has the weights in full precision, src/controllers/nn_weights.h the same for the
firmware.
"""

import argparse
import hashlib
import json
import math
import pathlib
import random
import statistics
import sys
import time
from dataclasses import replace

import numpy as np

import robot_model as rm

TOOLS = pathlib.Path(__file__).resolve().parent
WEIGHTS_DIR = TOOLS / "weights"
HEADER = TOOLS.parent / "src" / "controllers" / "nn_weights.h"

# The inputs, named like the fields of LqrFeatures in src/controllers/lqr.h. Below, the last one is just "share".
FEATURES = ("tilt", "rate", "position", "speed", "rateGainShare")
UNITS = ("deg", "deg/s", "m", "m/s", "0..1")
# The network gets (feature - OFFSET) / SCALE, which is about -1..+1 for all of them.
SCALE = np.array([10.0, 150.0, 0.1, 0.5, 0.5])
OFFSET = np.array([0.0, 0.0, 0.0, 0.0, 0.5])

# The gains that the network imitates, and the other settings of the LQR, which `check` needs to run it
TEACHER_GAINS = ("k_th", "k_om", "k_om_lo", "k_x", "k_v")
TEACHER_KEYS = TEACHER_GAINS + ("k_i", "x_lim", "lqr_v_tc", "mom_a", "mom_b", "lqr_load", "lqr_hold")


# --- The teacher and the network ---

class Teacher:
    """The weighted sum of the LQR, for many states at once."""

    def __init__(self, params):
        self.params = {key: float(params[key]) for key in TEACHER_KEYS}
        self.k_th = self.params["k_th"]
        self.k_om = self.params["k_om"]
        self.k_om_lo = self.params["k_om_lo"]
        self.k_x = self.params["k_x"]
        self.k_v = self.params["k_v"]
        # m/s per deg/s: in a quick motion the speed is -(mom_a / mom_b) * rate, see Model.momentum()
        self.speed_per_rate = self.params["mom_a"] / 1000 / self.params["mom_b"]

    def rate_gain(self, share):
        return self.k_om_lo + (self.k_om - self.k_om_lo) * share

    def rate_left(self, share):
        """What is left of the rate gain in a quick motion, where the speed term works against it, % per deg/s. See
        idle_rate_gain() in tools/lqr_design.py."""
        return self.rate_gain(share) - self.k_v * self.speed_per_rate

    def static_law(self, F):
        """% of command, for rows of the five features."""
        F = np.asarray(F, dtype=float)
        return (self.k_th * F[..., 0] + self.rate_gain(F[..., 4]) * F[..., 1] + self.k_x * F[..., 2]
                + self.k_v * F[..., 3])

    def describe(self):
        return ", ".join(f"{key} {self.params[key]:g}" for key in TEACHER_KEYS)


def normalise(F):
    return (np.asarray(F, dtype=float) - OFFSET) / SCALE


class Net:
    """5 inputs, two hidden layers with tanh, 1 output that times 100 is % of command.

    The weights are 64-bit floats here and 32-bit floats in the firmware. as_float32() gives the network that the
    firmware has, and that one is tested."""

    def __init__(self, weights, teacher=None, meta=None):
        self.W = [np.asarray(w, dtype=float) for w in weights[0::2]]
        self.b = [np.asarray(b, dtype=float) for b in weights[1::2]]
        self.teacher = dict(teacher) if teacher else None       # the settings of the teacher, TEACHER_KEYS
        self.meta = dict(meta or {})                            # how it was trained

    @property
    def sizes(self):
        return [self.W[0].shape[0]] + [w.shape[1] for w in self.W]

    def parameters(self):
        return sum(w.size + b.size for w, b in zip(self.W, self.b))

    def as_float32(self):
        out = []
        for w, b in zip(self.W, self.b):
            out += [w.astype(np.float32).astype(float), b.astype(np.float32).astype(float)]
        return Net(out, self.teacher, self.meta)

    def forward(self, F, dtype=float):
        """% of command for rows of features. With np.float32 it computes like the firmware."""
        h = normalise(F).astype(dtype)
        for i, (w, b) in enumerate(zip(self.W, self.b)):
            h = h @ w.astype(dtype) + b.astype(dtype)
            if i < len(self.W) - 1:
                h = np.tanh(h)
        return (h[..., 0] * dtype(100)).astype(float)

    def jacobian(self, F):
        """The output and its slopes along the five features: % per deg, per deg/s, per m, per m/s and per share.

        These are the gains of the network at each state. They come from the chain rule, with tanh' = 1 - tanh^2."""
        Z = normalise(np.atleast_2d(F))
        hs = [Z]
        h = Z
        for w, b in zip(self.W[:-1], self.b[:-1]):
            h = np.tanh(h @ w + b)
            hs.append(h)
        y = h @ self.W[-1] + self.b[-1]
        D = np.repeat(self.W[-1].T, len(Z), 0)
        for i in range(len(self.W) - 2, -1, -1):
            D = (D * (1 - hs[i + 1] ** 2)) @ self.W[i].T
        return 100 * y[:, 0], 100 * D / SCALE

    def digest(self):
        """SHA-256 of the 32-bit weights. Its first digits are the name of the network."""
        h = hashlib.sha256()
        for w, b in zip(self.W, self.b):
            h.update(w.astype("<f4").tobytes())
            h.update(b.astype("<f4").tobytes())
        return h.hexdigest()

    def save(self, path):
        data = {"features": list(FEATURES), "units": list(UNITS), "scale": SCALE.tolist(), "offset": OFFSET.tolist(),
                "sizes": self.sizes, "activation": "tanh, linear output; output x 100 = % of command",
                "teacher": self.teacher, "sha256_float32": self.digest(), "meta": self.meta,
                "weights": [a.tolist() for pair in zip(self.W, self.b) for a in pair]}
        pathlib.Path(path).write_bytes((json.dumps(data, indent=1) + "\n").encode("ascii"))

    @staticmethod
    def load(path):
        data = json.loads(pathlib.Path(path).read_text(encoding="utf-8"))
        if data["features"] != list(FEATURES) or data["scale"] != SCALE.tolist() or data["offset"] != OFFSET.tolist():
            raise SystemExit(f"{path}: its features or their scales are not the ones of this tool")
        if not data.get("teacher"):
            raise SystemExit(f"{path}: the teacher's gains are missing")
        return Net(data["weights"], data["teacher"], data.get("meta"))

    def c_header(self, tests):
        """The text of nn_weights.h. tests: rows of features for the self-test of the firmware at boot."""
        if len(self.W) != 3:
            raise SystemExit("the firmware's network has exactly two hidden layers")
        lines = self.header_constants() + self.header_weights() + self.header_tests(tests)
        return "\n".join(lines) + "\n"

    def header_constants(self):
        digest = self.digest()
        gains = [(key, self.teacher[key]) for key in TEACHER_GAINS]
        return ["// The weights of the neural network. Generated by tools/nn_train.py: do not edit by hand.",
                "//",
                f"// Shape {' -> '.join(str(s) for s in self.sizes)}, {self.parameters()} weights. tanh in the hidden "
                "layers, output x 100 = % of command.",
                f"// SHA-256 of the weights: {digest}",
                "// It learned from the LQR with " + ", ".join(f"{key} {value:g}" for key, value in gains) + ".",
                "#pragma once", "", "#include <stdint.h>", "",
                f"constexpr int NN_INPUTS = {self.sizes[0]};",
                f"constexpr int NN_HIDDEN1 = {self.sizes[1]};",
                f"constexpr int NN_HIDDEN2 = {self.sizes[2]};", "",
                "// The name of this network: the first 4 bytes of the SHA-256",
                f"constexpr uint32_t NN_ID = 0x{digest[:8]}u;", "",
                "// The gains that it imitates. With any others it is not used.",
                *[f"constexpr float NN_TEACHER_{key.upper()} = {c_float(value)};" for key, value in gains], "",
                "// Input i of the network is (feature[i] - NN_OFFSET[i]) / NN_SCALE[i]. The features are",
                "// " + ", ".join(f"{f} ({u})" for f, u in zip(FEATURES, UNITS)) + ".",
                f"static const float NN_SCALE[NN_INPUTS] = {c_row(SCALE)};",
                f"static const float NN_OFFSET[NN_INPUTS] = {c_row(OFFSET)};", ""]

    def header_weights(self):
        lines = ["// Layer i: output[c] = sum over r of input[r] * NN_Wi[r][c], plus NN_Bi[c]"]
        dims = [("NN_INPUTS", "NN_HIDDEN1"), ("NN_HIDDEN1", "NN_HIDDEN2"), ("NN_HIDDEN2", "1")]
        for i, ((rows, cols), w, b) in enumerate(zip(dims, self.W, self.b)):
            lines.append(f"static const float NN_W{i}[{rows}][{cols}] = {{")
            lines += [f"    {c_row(row)}," for row in w]
            lines += ["};", f"static const float NN_B{i}[{cols}] = {c_row(b)};"]
        return lines

    def header_tests(self, tests):
        F = np.asarray(tests, dtype=np.float32).astype(float)
        y = self.as_float32().forward(F, dtype=np.float32)
        lines = ["",
                 "// The self-test at boot: for these features the network must give these outputs, % of command.",
                 f"constexpr int NN_TESTS = {len(F)};",
                 "static const float NN_TEST_IN[NN_TESTS][NN_INPUTS] = {"]
        lines += [f"    {c_row(row)}," for row in F]
        lines += ["};", "static const float NN_TEST_OUT[NN_TESTS] = {"]
        lines += ["    " + ", ".join(c_float(x) for x in y[i:i + 6]) + "," for i in range(0, len(y), 6)]
        return lines + ["};"]


def c_float(x):
    """A number as a float in C. Nine digits are enough to tell any two 32-bit floats apart."""
    text = f"{float(np.float32(x)):.9g}"
    if not any(c in text for c in ".en"):
        text += ".0"                        # 10f is an error in C, 10.0f is not
    return text + "f"


def c_row(values):
    return "{" + ", ".join(c_float(x) for x in values) + "}"


def test_features(teacher, n=32, seed=7):
    """n rows of features for the self-test of the firmware. Three in four have an answer within +-160 %, the fourth
    goes up to +-250 %, where the tanh is flat."""
    rng = np.random.default_rng(seed)
    lo = np.array([-15.0, -200.0, -0.1, -1.0])
    rows = []
    while len(rows) < n:
        i = len(rows)
        g = (0.0, 0.5, 1.0)[i % 3] if i % 4 != 3 else rng.random()
        F = np.append(rng.uniform(lo, -lo), g)
        reach = 160.0 if i % 4 != 2 else 250.0
        F[0] += (rng.uniform(-reach, reach) - teacher.static_law(F)) / teacher.k_th
        if abs(F[0]) <= 15:
            rows.append(F)
    return np.array(rows)


def write_header(net, teacher, path):
    path = pathlib.Path(path)
    if not path.parent.is_dir():
        raise SystemExit(f"{path.parent}: there is no such folder to write the header to")
    path.write_bytes(net.c_header(test_features(teacher)).encode("ascii"))
    return path


# --- Training ---

SELECT_SEED = 777               # random states to choose the best network on
CHECK_SEED = 2026               # other states for the final test

# %: two ranges of the teacher's answer in which the slopes are compared. Up to 90 % the command is below its limit. Up
# to 160 % the output can still matter, because the integral and the feedforward may pull the sum back below 100 %.
REACHES = (90.0, 160.0)

# Training states come in three sizes: standing still, normal motion and a hard push. These are the standard deviations
# of tilt (deg), rate (deg/s), position (m), speed (m/s) and integral (%).
SD = np.array([[0.3, 8, 0.01, 0.03, 5], [3, 50, 0.05, 0.2, 10], [8, 120, 0.1, 0.5, 20]])
SD_SHARES = [0.35, 0.35, 0.30]
COLS = [0, 1, 2, 3, 5]          # the inputs of the network among the columns of a state: integral and feedforward go


def whole_law(P, teacher):
    """The whole command of the LQR, %, with the integral and the feedforward."""
    tilt, rate, position, speed, integral, share, feed = P.T
    return (teacher.k_th * tilt + teacher.rate_gain(share) * rate + teacher.k_x * position + teacher.k_v * speed
            + integral + feed)


def sample_box(rng, n, teacher):
    """n random states for training, as rows of the five features.

    More than half of them have idle motors (share 0), because that is where the gears rattle. Half of the larger
    states get another tilt, so that the whole command lands within +-140 %: there its exact value matters, far beyond
    the limit it does not."""
    c = rng.choice(3, size=n, p=SD_SHARES)
    X = rng.standard_normal((n, 5)) * SD[c]
    X[:, 2] = np.clip(X[:, 2], -0.1, 0.1)
    r = rng.random(n)
    share = np.where(r < 0.55, 0.0, np.where(r < 0.70, 1.0, rng.random(n)))
    feed = np.where(rng.random(n) < 0.6, 0.0, rng.uniform(-45, 45, n))
    P = np.column_stack([X, share, feed])
    pull = (rng.random(n) < 0.5) & (c > 0)
    target = rng.uniform(-140, 140, n)
    tilt_new = P[:, 0] + (target - whole_law(P, teacher)) / teacher.k_th
    ok = pull & (np.abs(tilt_new) <= 18)
    P[ok, 0] = tilt_new[ok]
    return P[:, COLS]


def select_box(rng, n, g, reach, teacher):
    """States for a test: evenly spread over tilt +-15 deg, rate +-200 deg/s, position +-0.1 m and speed +-1 m/s, then
    the tilt is moved so that the teacher answers within +-reach %. g is the share of all of them, None for a random
    one."""
    lo = np.array([-15.0, -200.0, -0.1, -1.0])
    F = np.column_stack([rng.uniform(lo, -lo, (n, 4)), np.full(n, g) if g is not None else rng.random(n)])
    target = rng.uniform(-reach, reach, n)
    F[:, 0] += (target - teacher.static_law(F)) / teacher.k_th
    return F[np.abs(F[:, 0]) <= 15]


def gain_errors(net, F, teacher):
    """The largest differences between the network and the teacher over the states F: what is left of the rate gain (%
    per deg/s), the gain on the rate and on the speed (as a fraction), and the output (%)."""
    y, D = net.jacobian(F)
    want = teacher.rate_gain(F[:, 4])
    left = D[:, 1] - teacher.speed_per_rate * D[:, 3]
    return (np.abs(left - teacher.rate_left(F[:, 4])).max(), np.abs(D[:, 1] / want - 1).max(),
            np.abs(D[:, 3] / teacher.k_v - 1).max(), np.abs(y - teacher.static_law(F)).max())


def init(rng, sizes):
    """Random weights, small enough for every layer to give out about as much as it gets."""
    p = {}
    for i, (a, b) in enumerate(zip(sizes[:-1], sizes[1:])):
        p[f"W{i}"] = rng.standard_normal((a, b)) * np.sqrt(1.0 / a)
        p[f"b{i}"] = np.zeros(b)
    return p


def forward(p, Z, L):
    """The output for the scaled inputs Z, and the output of every layer for backward()."""
    hs = [Z]
    h = Z
    for i in range(L - 1):
        h = np.tanh(h @ p[f"W{i}"] + p[f"b{i}"])
        hs.append(h)
    return (h @ p[f"W{L - 1}"] + p[f"b{L - 1}"])[:, 0], hs


def backward(p, hs, dy, L):
    """How the error changes with every weight, from dy, how it changes with the output. The chain rule, layer by layer
    from the end."""
    g = {}
    d = dy[:, None]
    g[f"W{L - 1}"] = hs[-1].T @ d
    g[f"b{L - 1}"] = d.sum(0)
    d = d @ p[f"W{L - 1}"].T
    for i in range(L - 2, -1, -1):
        d = d * (1 - hs[i + 1] ** 2)
        g[f"W{i}"] = hs[i].T @ d
        g[f"b{i}"] = d.sum(0)
        d = d @ p[f"W{i}"].T
    return g


def residual(y, T, window):
    """What the training makes small: the output y minus the teacher's answer T, both as a fraction of the full command.

    Beyond the window the command is at its limit anyway, so there the network only has to be on the right side."""
    s = np.sign(T)
    return np.where(np.abs(T) <= window, y - T, np.where(s * y < window, y - s * window, 0.0))


def train_seed(seed, teacher, sizes, steps, batch, step_size, window, progress):
    """Trains one network. Every step has new random states, so there is nothing to learn by heart.

    The weights move by the Adam rule: along the average slope of the last steps, divided by its usual size. The step
    size falls from step_size to 1e-4 along a cosine."""
    rng = np.random.default_rng(seed)
    L = len(sizes) - 1
    p = init(rng, sizes)
    m = {k: np.zeros_like(v) for k, v in p.items()}
    v2 = {k: np.zeros_like(v) for k, v in p.items()}
    window = window / 100
    for step in range(1, steps + 1):
        lr = 1e-4 + 0.5 * (step_size - 1e-4) * (1 + np.cos(np.pi * step / steps))
        F = sample_box(rng, batch, teacher)
        Z = normalise(F)
        T = teacher.static_law(F) / 100
        y, hs = forward(p, Z, L)
        res = residual(y, T, window)
        g = backward(p, hs, 2 * res / len(F), L)
        if progress and (step == 1 or step % progress == 0):
            print(f"  seed {seed}  step {step:5d} of {steps}  error {100 * np.sqrt(np.mean(res ** 2)):6.3f} % of "
                  f"command", flush=True)
        for k in p:
            m[k] = 0.9 * m[k] + 0.1 * g[k]
            v2[k] = 0.999 * v2[k] + 0.001 * g[k] ** 2
            p[k] -= lr * (m[k] / (1 - 0.9 ** step)) / (np.sqrt(v2[k] / (1 - 0.999 ** step)) + 1e-8)
    return Net([p[f"{a}{i}"] for i in range(L) for a in ("W", "b")])


def score(net, teacher):
    """The worst error of the slopes, as a fraction of what `check` allows: below 1 is good. Also all the errors."""
    rng = np.random.default_rng(SELECT_SEED)
    worst, rows = 0.0, []
    n32 = net.as_float32()
    for reach in REACHES:
        for g in (0.0, 0.5, 1.0, None):
            left, k_om, k_v, cmd = gain_errors(n32, select_box(rng, 100000, g, reach, teacher), teacher)
            rows.append((reach, g, left, k_om, k_v, cmd))
            worst = max(worst, left / LEFT_BAND, k_om / GAIN_BAND, k_v / GAIN_BAND)
    return worst, rows


# --- The test of a finished network ---

LEFT_BAND = 0.05                # % per deg/s: allowed error of what is left of the rate gain at share 0
GAIN_BAND = 0.05                # allowed error of the gains on the rate and on the speed, as a fraction
DEPTH_BAND = 0.15               # deg: allowed difference to the LQR in the dip after a test push
NOISE = (0.02, 0.3)             # deg, deg/s: noise on the tilt and the rate
KICK_AT_S = 3.0                 # s: the test push comes at this time
ON_LIMIT_S = 0.3                # s: after this long at the limit the firmware goes back to the PID cascade
FALL_DEG = 20                   # deg from the balance angle: the robot has fallen


class Report:
    """Prints the results and remembers which tests have failed."""

    def __init__(self):
        self.lines = []
        self.failed = []

    def say(self, text=""):
        print(text, flush=True)
        self.lines.append(text)

    def gate(self, name, ok, text):
        self.say(f"  [{'pass' if ok else 'FAIL'}] {name}: {text}")
        if not ok:
            self.failed.append(name)


class NetworkLqr(rm.Lqr):
    """The LQR with the network in place of its weighted sum, as in the firmware."""

    def __init__(self, params, robot, function):
        super().__init__(params, robot)
        self.function = function

    def static_law(self, features, rate_gain):
        return float(self.function(np.asarray(features, dtype=float)[None, :])[0])


class WitnessLqr(rm.Lqr):
    """The LQR of the model, which compares its weighted sum with the teacher at every step."""

    def __init__(self, params, robot, teacher):
        super().__init__(params, robot)
        self.teacher = teacher
        self.steps = 0
        self.worst = 0.0

    def static_law(self, features, rate_gain):
        own = super().static_law(features, rate_gain)
        told = float(self.teacher.static_law(np.asarray(features, dtype=float)[None, :])[0])
        self.steps += 1
        self.worst = max(self.worst, abs(told - own))
        return own


def teacher_gates(rep, teacher, params):
    """Part 1: the teacher must say the same as the LQR of the model."""
    rep.say("1. The teacher: its answers against the weighted sum of the model's own LQR, step by step")
    robot = replace(rm.Robot(), free_play_deg=2.5)
    model = rm.Model(robot)
    push = WitnessLqr(params, robot, teacher)
    rm.simulate(model, push, list(model.state(math.radians(2.0), 0, 0, -1.0)), 3000, 1500, 60, 50, 11.5)
    drive = WitnessLqr(params, robot, teacher)
    rm.simulate_drive(model, drive, list(model.state(0, 0, 0, -1.0)), ((1.0, 0.0), (2.0, 0.49), (2.0, 0.0)), 11.5)
    for name, witness in (("a test push", push), ("a drive at 0.49 m/s", drive)):
        rep.gate(f"the teacher is the model's law, {name}", witness.worst <= 1e-9,
                 f"{witness.steps} steps, largest difference {witness.worst:.1e} %")


def box_gates(rep, net, teacher):
    """Part 2: the slopes of the network at random states."""
    rng = np.random.default_rng(CHECK_SEED)
    n32 = net.as_float32()
    total = 0
    for reach in REACHES:
        rep.say(f"2. The box (seed {CHECK_SEED}), the float32 weights: tilt +-15 deg, rate +-200 deg/s, position "
                f"+-0.1 m, speed +-1 m/s, the teacher's answer within +-{reach:g} %")
        total += box_band(rep, n32, rng, reach, teacher)
    rep.say(f"  {total} states in all")


def box_band(rep, n32, rng, reach, teacher):
    total = 0
    for g in (0.0, 0.5, 1.0, None):
        F = select_box(rng, 400000, g, reach, teacher)
        total += len(F)
        y, D = n32.jacobian(F)
        left = D[:, 1] - teacher.speed_per_rate * D[:, 3]
        want = teacher.rate_left(F[:, 4])
        _, k_om, k_v, _ = gain_errors(n32, F, teacher)
        k_th = np.abs(D[:, 0] / teacher.k_th - 1).max()
        k_x = np.abs(D[:, 2] / teacher.k_x - 1).max()
        y32 = n32.forward(F, np.float32)
        err = y32 - teacher.static_law(F)
        label = "anywhere" if g is None else f"{g:g}"
        rep.say(f"  share {label}: {len(F)} states; left on the rate {left.min():.3f}..{left.max():.3f} "
                + (f"(teacher {want[0]:.3f})" if g is not None else
                   f"(off the teacher's by {np.abs(left - want).max():.3f} at most)")
                + f"; gain errors at most: k_th {100 * k_th:.1f} %, k_om {100 * k_om:.1f} %, k_x {100 * k_x:.1f} %, "
                f"k_v {100 * k_v:.1f} %; the output RMS {np.sqrt(np.mean(err ** 2)):.3f} %, at most "
                f"{np.abs(err).max():.2f} %; float32 against float64 {np.abs(y32 - n32.forward(F)).max():.1e} %")
        if g == 0.0:
            rep.gate(f"left on the rate at share 0, within {reach:g} %", np.abs(left - want).max() <= LEFT_BAND,
                     f"{left.min():.3f}..{left.max():.3f}, the bound {want[0]:.3f} +- {LEFT_BAND:g}")
        rep.gate(f"gains on the rate and on the speed, share {label}, within {reach:g} %",
                 max(k_om, k_v) <= GAIN_BAND,
                 f"k_om {100 * k_om:.1f} %, k_v {100 * k_v:.1f} %, the bound {100 * GAIN_BAND:g} %")
    return total


def longest_on_limit(rows, u_max, dt):
    """The longest time with the command at its limit, s."""
    run = best = 0
    for r in rows:
        run = run + 1 if abs(r.u) >= u_max - 0.5 else 0
        best = max(best, run)
    return best * dt


def push_case(make, case, params, kick_steps):
    """One test push in the model. make(robot) gives the controller. The case changes the free play, the strength of the
    motors and the delay of the sensor."""
    base = rm.Robot()
    robot = replace(base, torque_per_volt=base.torque_per_volt * case["torque"], free_play_deg=case["play"],
                    sensor_delay_steps=case["delay"])
    model = rm.Model(robot)
    kick_at = round(KICK_AT_S / robot.dt)
    state = list(model.state(math.radians(case["theta0"]), 0, 0, -1.0))
    rows = rm.simulate(model, make(robot), state, kick_at + round(6.0 / robot.dt), kick_at, params["kick_u"],
                       kick_steps, case["v_bat"], rm.SensorNoise(*NOISE, seed=case["seed"]))
    rest = statistics.mean(r.theta for r in rows[kick_at - round(2.0 / robot.dt):kick_at])
    push = rm.push_metrics(rows, kick_at, rest, robot.dt)
    fell = max(abs(r.theta - robot.balance_angle) for r in rows) >= FALL_DEG
    return {"depth": push.depth, "overshoot": push.overshoot, "return_s": push.return_s, "peak": push.peak_u,
            "fell": fell, "limit_s": longest_on_limit(rows, params["u_max"], robot.dt)}


def robot_with_play(play):
    return replace(rm.Robot(), free_play_deg=play)


def model_gates(rep, net, params, cases):
    """Part 3: the network balances the model, next to the LQR with the same noise."""
    rep.say("3. The closed loop in tools/robot_model.py: a coarse screen, not a clearance for the floor")
    n32 = net.as_float32()
    makers = (lambda robot: rm.Lqr(params, robot), lambda robot: NetworkLqr(params, robot, n32.forward))
    rattle_gate(rep, params)
    rest_gates(rep, makers)
    push_gates(rep, makers, params, cases)
    drive_gates(rep, makers)


def rattle_gate(rep, params):
    """The plain LQR rattles on the real robot, so it has to rattle here too. If it did not, the model could not warn
    about a network that rattles."""
    robot = robot_with_play(2.5)
    textbook = dict(params, lqr_v_tc=0.0, lqr_load=0.0)
    r = rm.rest_metrics(rm.Model(robot), rm.Lqr(textbook, robot), 12.1)
    rep.gate("the screen can see a rattle: the textbook LQR (the encoders' speed alone, one rate gain) at 2.5 deg of "
             "free play", 15 <= r.frequency <= 25 and r.u_sd >= 30,
             f"command SD {r.u_sd:.1f} %, rate SD {r.omega_sd:.1f} deg/s, {100 * r.on_limit:.0f} % on the limit, "
             f"{r.frequency:.1f} Hz")


def rest_gates(rep, makers):
    rep.say("  At rest: after a pulse of 20 % for 50 ms, the last 4 s of 8, at 11.5 V with the noise below. This "
            "does not see an error of what is left on the rate; only part 2 checks that.")
    for play in (2.5, 3.0, 3.5):
        robot = robot_with_play(play)
        a, b = [rm.rest_metrics(rm.Model(robot), make(robot), 11.5, noise=rm.SensorNoise(*NOISE, seed=7))
                for make in makers]
        rep.say(f"    free play {play:g} deg: LQR command SD {a.u_sd:.1f} %, rate SD {a.omega_sd:.1f}, "
                f"{a.frequency:.1f} Hz, limit {100 * a.on_limit:.1f} % | network command SD {b.u_sd:.1f} %, rate SD "
                f"{b.omega_sd:.1f}, {b.frequency:.1f} Hz, limit {100 * b.on_limit:.1f} %")
        rep.gate(f"the network's rest at {play:g} deg", b.on_limit == 0 and b.frequency <= 15,
                 f"{100 * b.on_limit:.1f} % on the limit, {b.frequency:.1f} Hz (no swing above 15 Hz)")


def push_gates(rep, makers, params, cases):
    """Test pushes on robots that differ a little: free play, motors, battery, tilt at the start, delay."""
    rng = random.Random(70)
    conditions = [{"play": rng.uniform(2.5, 3.5), "torque": rng.uniform(0.75, 1.25), "v_bat": rng.uniform(10.6, 12.2),
                   "theta0": rng.uniform(-3, 3), "delay": rng.choice((2, 3)), "seed": rng.randrange(1 << 30)}
                  for _ in range(cases)]
    for label, kick_ms in (("test push", params["kick_ms"]), ("test push of twice the length", 2 * params["kick_ms"])):
        rep.say(f"  A {label}: {params['kick_u']:g} % for {kick_ms:g} ms at {KICK_AT_S:g} s; noise on the tilt "
                f"{NOISE[0]:g} deg, on the rate {NOISE[1]:g} deg/s; dip / overshoot / back in / peak command, the "
                f"LQR | the network")
        passed = 0
        for i, c in enumerate(conditions):
            a, b = [push_case(make, c, params, rm.push_steps(kick_ms)) for make in makers]
            ok = (abs(b["depth"] - a["depth"]) <= DEPTH_BAND and not b["fell"] and b["limit_s"] < ON_LIMIT_S
                  and (a["return_s"] is None or b["return_s"] is not None))
            passed += ok
            rep.say(f"    {i + 1:2d} play {c['play']:.2f} deg, motors x{c['torque']:.2f}, {c['v_bat']:.1f} V, start "
                    f"{c['theta0']:+.1f} deg, delay {c['delay']}: {push_text(a)} | {push_text(b)}"
                    + ("" if ok else "  <- fails")
                    + (f"  (LQR on the limit {a['limit_s']:.2f} s)" if a["limit_s"] >= ON_LIMIT_S else ""))
        rep.gate(f"a {label}: dip within {DEPTH_BAND:g} deg of the LQR's, no fall, less than {ON_LIMIT_S:g} s on the "
                 f"limit, back wherever the LQR comes back", passed == cases, f"{passed} of {cases}")


def push_text(r):
    back = "never" if r["return_s"] is None else f"{r['return_s']:.2f} s"
    return f"{r['depth']:+.2f} / {r['overshoot']:+.2f} / {back} / {r['peak']:.0f} %"


def drive_gates(rep, makers):
    rep.say("  A drive (lqr_vff 1, 11.3 V, free play 2.5 deg): 2 s at rest, 6 s at the asked speed, 4 s let go; the "
            "speed over the last 2 s of the drive")
    robot = robot_with_play(2.5)
    model = rm.Model(robot)
    for v in (0.49, -0.49):
        plan = ((2.0, 0.0), (6.0, v), (4.0, 0.0))
        a, b = [rm.drive_metrics(rm.simulate_drive(model, make(robot), list(model.state(0, 0, 0, -1.0)), plan, 11.3,
                                                   rm.SensorNoise(*NOISE, seed=11)), 2.0, 8.0, v, robot.dt)
                for make in makers]
        rep.gate(f"a drive at {v:+g} m/s: the speed within 2 % of the LQR's",
                 abs(b["steady"] / a["steady"] - 1) <= 0.02,
                 f"LQR {100 * a['steady']:.1f} cm/s, command {a['u']:.1f} %, stops in {100 * (a['stop_m'] or 0):.0f} cm"
                 f" | network {100 * b['steady']:.1f} cm/s, command {b['u']:.1f} %, stops in "
                 f"{100 * (b['stop_m'] or 0):.0f} cm")


# --- The command line ---

def numbers(text, count, what):
    try:
        values = [float(a) for a in text.split(",")]
    except ValueError:
        values = []
    if len(values) != count:
        raise SystemExit(f"{what}: {count} numbers separated by commas are needed, got '{text}'")
    return values


def teacher_from(args):
    """The gains of src/config.h with the changes from the command line."""
    params = dict(rm.PARAMS)
    if args.k:
        params.update(zip(("k_th", "k_om", "k_x", "k_v", "k_i"), numbers(args.k, 5, "--k")))
    for key in ("k_om_lo", "mom_a", "mom_b", "lqr_v_tc", "lqr_load", "lqr_hold"):
        if getattr(args, key) is not None:
            params[key] = getattr(args, key)
    return Teacher(params)


def cmd_train(args):
    teacher = teacher_from(args)
    hidden = [int(a) for a in args.hidden.split(",")]
    if len(hidden) != 2:
        raise SystemExit("--hidden: the firmware's network has exactly two hidden layers, for example 16,16")
    sizes = [len(FEATURES)] + hidden + [1]
    print(f"Training {' -> '.join(str(s) for s in sizes)}: {args.steps} steps of {args.batch} states, step size "
          f"{args.lr:g} falling to 1e-4, window {args.window:g} %")
    print(f"The teacher: {teacher.describe()}", flush=True)
    best = None
    for seed in [int(a) for a in args.seeds.split(",")]:
        t0 = time.time()
        net = train_seed(seed, teacher, sizes, args.steps, args.batch, args.lr, args.window, args.progress)
        worst, rows = score(net, teacher)
        print(f"seed {seed} ({time.time() - t0:.0f} s): score {worst:.2f} of the bounds")
        for reach, g, left, k_om, k_v, cmd in rows:
            print(f"  within {reach:g} %, share {'anywhere' if g is None else g}: left on the rate off by {left:.4f} "
                  f"at most, k_om {100 * k_om:.2f} %, k_v {100 * k_v:.2f} %, the output {cmd:.2f} %")
        sys.stdout.flush()
        if best is None or worst < best[0]:
            best = (worst, seed, net)
    worst, seed, net = best
    net.teacher = dict(teacher.params)
    net.meta = {"seed": seed, "score": round(float(worst), 4), "window": args.window, "steps": args.steps,
                "batch": args.batch, "lr": args.lr}
    weights_dir = pathlib.Path(args.weights_dir)
    weights_dir.mkdir(parents=True, exist_ok=True)
    weights = weights_dir / f"{args.name}.json"
    net.save(weights)
    header = write_header(net, teacher, args.header)
    print(f"kept seed {seed}, id {net.digest()[:8]}: {weights} and {header}")
    print(f"Now test it:  python tools/nn_train.py check {weights}")


def cmd_check(args):
    path = pathlib.Path(args.weights)
    net = Net.load(path)
    params = dict(rm.PARAMS, **net.teacher)
    teacher = Teacher(params)
    rep = Report()
    rep.say(f"nn_train.py check: {path.name}, {' -> '.join(str(s) for s in net.sizes)}, {net.parameters()} parameters, "
            f"SHA-256 {net.digest()[:16]}..., trained with {net.meta}")
    rep.say(f"The teacher: {teacher.describe()}")
    teacher_gates(rep, teacher, params)
    box_gates(rep, net, teacher)
    if not args.skip_model:
        model_gates(rep, net, params, args.cases)
    rep.say("passed" if not rep.failed else f"FAILED: {', '.join(rep.failed)}")
    if args.report:
        pathlib.Path(args.report).write_bytes(("\n".join(rep.lines) + "\n").encode("ascii"))
        print(f"report: {args.report}")
    sys.exit(0 if not rep.failed else 1)


def cmd_export(args):
    net = Net.load(args.weights)
    out = write_header(net, Teacher(dict(rm.PARAMS, **net.teacher)), args.out)
    print(f"{out}: {net.parameters()} parameters, id {net.digest()[:8]}")


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0], allow_abbrev=False)
    sub = ap.add_subparsers(dest="command", required=True)

    t = sub.add_parser("train", allow_abbrev=False, help="train a network on the LQR's law and write its files")
    p = rm.PARAMS
    teacher = t.add_argument_group("the teacher (defaults: the gains of src/config.h)")
    teacher.add_argument("--k", metavar="K_TH,K_OM,K_X,K_V,K_I",
                         help="the LQR's five gains; give the others below with them, tools/lqr_design.py prints "
                              "them together (default "
                              + ",".join(f"{p[k]:g}" for k in ("k_th", "k_om", "k_x", "k_v", "k_i")) + ")")
    teacher.add_argument("--k-om-lo", dest="k_om_lo", type=float, metavar="X", help=f"default {p['k_om_lo']:g}")
    teacher.add_argument("--mom-a", dest="mom_a", type=float, metavar="MS", help=f"ms (default {p['mom_a']:g})")
    teacher.add_argument("--mom-b", dest="mom_b", type=float, metavar="X", help=f"default {p['mom_b']:g}")
    teacher.add_argument("--lqr-v-tc", dest="lqr_v_tc", type=float, metavar="MS",
                         help=f"ms (default {p['lqr_v_tc']:g})")
    teacher.add_argument("--lqr-load", dest="lqr_load", type=float, metavar="X", help=f"%% (default {p['lqr_load']:g})")
    teacher.add_argument("--lqr-hold", dest="lqr_hold", type=float, metavar="MS",
                         help=f"ms (default {p['lqr_hold']:g})")
    t.add_argument("--seeds", default="1,2,3", help="the random starts to train; the best one is kept (default 1,2,3)")
    t.add_argument("--hidden", default="16,16", help="the sizes of the two hidden layers (default 16,16)")
    t.add_argument("--steps", type=int, default=20000, help="training steps per seed (default 20000)")
    t.add_argument("--batch", type=int, default=2048, help="random states per step (default 2048)")
    t.add_argument("--lr", type=float, default=3e-3, help="the step size at the start (default 0.003)")
    t.add_argument("--window", type=float, default=200.0,
                   help="%%: the teacher's answer is matched exactly within it, only its side beyond (default 200)")
    t.add_argument("--progress", type=int, default=2000, metavar="N",
                   help="print the error of the batch every N steps, 0 for never (default 2000)")
    t.add_argument("--name", default="balancer_nn", help="the weights go to <name>.json (default balancer_nn)")
    t.add_argument("--weights-dir", default=str(WEIGHTS_DIR), metavar="DIR", help="where to (default tools/weights)")
    t.add_argument("--header", default=str(HEADER), metavar="FILE",
                   help="the header for the firmware (default src/controllers/nn_weights.h)")

    c = sub.add_parser("check", allow_abbrev=False, help="test a trained network")
    c.add_argument("weights", help="the .json that `train` wrote")
    c.add_argument("--cases", type=int, default=10, help="how many robots the test pushes are made on (default 10)")
    c.add_argument("--skip-model", action="store_true", help="parts 1 and 2 only, without the closed loop")
    c.add_argument("--report", metavar="FILE", help="also write the report to this file")

    e = sub.add_parser("export", allow_abbrev=False, help="write the firmware's header from a weights file")
    e.add_argument("weights", help="the .json that `train` wrote")
    e.add_argument("out", help="the header to write, for the firmware src/controllers/nn_weights.h")

    args = ap.parse_args()
    {"train": cmd_train, "check": cmd_check, "export": cmd_export}[args.command](args)


if __name__ == "__main__":
    main()
