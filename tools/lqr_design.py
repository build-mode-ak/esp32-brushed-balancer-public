"""Finds the gains of the LQR from the mass, the geometry and the motors of the robot.

    python tools/lqr_design.py                      gains for the robot in robot_model.py
    python tools/lqr_design.py gains --rho 0.5      softer gains
    python tools/lqr_design.py gains --mass 1.4 --com-height 0.09 --inertia 0.021      another robot
    python tools/lqr_design.py check                numbers of the model to compare with measurements
    python tools/lqr_design.py simulate             a test push in the model, PID against LQR
    python tools/lqr_design.py simulate --drive     the same and a drive at full speed
    python tools/lqr_design.py simulate --textbook  also the plain LQR, which rattles

Every command has -h. The options change the robot for one run. To change it for good, edit robot_model.py.

How it works:

1. robot_model.py gives the equations of motion near upright, x' = A x + B u, with x = [tilt, rate, position, speed] and
   u the command in %. discrete() turns them into steps of the control loop and adds a fifth state, the integral of the
   position.

2. The LQR is the law u = -K x that keeps this sum over all steps as small as possible:

       q1 * tilt^2 + q2 * rate^2 + q3 * position^2 + q4 * speed^2 + q5 * integral^2  +  rho * u^2

   The q terms are the price of being away from rest, rho is the price of effort. dlqr() computes K.

3. The q are not guessed. match_pid() picks them so that with rho = 1 the LQR comes close to the PID cascade, which is
   known to hold this robot.

4. Then rho sets the stiffness. A smaller rho makes all gains larger: the robot gives way less and the motors work more.
   I use 0.25.

5. to_firmware() converts K to degrees, and idle_rate_gain() finds the lower gain on the rate for idle motors.

The gains are made for one battery voltage (--v-bat). Needs the standard library only.
"""

import argparse
import cmath
import math
import statistics
import sys
from dataclasses import replace

import robot_model as rm
from robot_model import DEG, Lqr, Model, Pid, Robot, add, char_poly, expm, eye, inv, mat, mul, roots, scale, tr

# The five gains, always in this order
GAINS = ("k_th", "k_om", "k_x", "k_v", "k_i")


# --- The design ---

def discrete(model, v_bat):
    """Phi (5x5) and Gamma (5x1) of  x[k+1] = Phi x[k] + Gamma u[k], with the command held during a step.

    The state is [tilt (rad), rate (rad/s), position (m), speed (m/s), integral of the position (m s)].

    The first four rows come from  exp([[A, B], [0, 0]] * dt),  which integrates the state and the constant command
    together."""
    a, b = model.linear(v_bat)
    dt = model.robot.dt
    n = 4
    big = mat(n + 1, n + 1)
    for i in range(n):
        for j in range(n):
            big[i][j] = a[i][j] * dt
        big[i][n] = b[i][0] * dt
    e = expm(big)
    phi = mat(5, 5)
    for i in range(n):
        for j in range(n):
            phi[i][j] = e[i][j]
    phi[4][2] = dt                  # the integral grows by position * dt
    phi[4][4] = 1.0
    gam = [[row[n]] for row in e[:n]] + [[0.0]]
    return phi, gam


def dlqr(a, b, q, r):
    """K of the law u = -K x with the smallest sum of  x'Q x + r u^2  for  x[k+1] = a x[k] + b u[k].

    K = (r + b'P b)^-1 b'P a, and P solves the discrete Riccati equation. The structured doubling algorithm finds it:
    every pass looks twice as many steps ahead, so a few dozen passes are enough."""
    n = len(a)
    rinv = 1.0 / r
    ak = [row[:] for row in a]
    gk = scale(mul(b, tr(b)), rinv)
    hk = [row[:] for row in q]
    for _ in range(80):
        w = inv(add(eye(n), mul(gk, hk)))
        a_new = mul(mul(ak, w), ak)
        g_new = add(gk, mul(mul(mul(ak, w), gk), tr(ak)))
        h_new = add(hk, mul(mul(mul(tr(ak), hk), w), ak))
        delta = max(abs(x - y) for rn, ro in zip(h_new, hk) for x, y in zip(rn, ro))
        ak, gk, hk = a_new, g_new, h_new
        if delta < 1e-12 * max(abs(x) for row in hk for x in row):
            break
    p = hk
    btp = mul(tr(b), p)
    s = r + mul(btp, b)[0][0]
    return [x / s for x in mul(btp, a)[0]]


def to_firmware(k):
    """K as the five gains of the firmware: per degree instead of per radian, and positive."""
    return [-k[0] * DEG, -k[1] * DEG, -k[2], -k[3], -k[4]]


def from_firmware(gains):
    return [-gains[0] / DEG, -gains[1] / DEG, -gains[2], -gains[3], -gains[4]]


def pid_equivalent(p):
    """The PID cascade as one law with the five gains of the LQR.

    Put the three loops into each other, with the point to hold at zero:

        v_ref = -kx * x
        lean  = kv * (v_ref - v) + kvi * integral(v_ref - v)
              = -(kv * kx + kvi) * x - kv * v - kvi * kx * integral(x)          since integral(v) = x
        u     = kp * (tilt - lean) + kd * rate
              = kp * tilt + kd * rate + kp * (kv * kx + kvi) * x + kp * kv * v + kp * kvi * kx * integral(x)

    The limits and the ki of the angle loop are left out: the LQR has nothing like the integral of the tilt."""
    kp, kd, kv, kvi, kx = p["kp"], p["kd"], p["kv"], p["kvi"], p["kx"]
    return [kp, kd, kp * kv * kx + kp * kvi, kp * kv, kp * kvi * kx]


def diagonal(values):
    out = mat(len(values), len(values))
    for i, value in enumerate(values):
        out[i][i] = value
    return out


def match_pid(model, v_bat, target):
    """The five weights q with which the LQR, at rho = 1, comes closest to the gains `target`.

    Each gain counts by how many times it is off: the error is the sum of log(gain / target)^2. Returns the weights and
    this error. The weights on the rate and the speed come out small and hardly matter."""
    phi, gam = discrete(model, v_bat)
    wanted = from_firmware(target)

    def error(log_weights):
        try:
            k = dlqr(phi, gam, diagonal([math.exp(v) for v in log_weights]), 1.0)
        except (ZeroDivisionError, OverflowError, ValueError):
            return 1e9
        return sum(math.log(max(abs(a), 1e-9) / abs(b)) ** 2 for a, b in zip(k, wanted) if abs(b) > 0)

    start = [math.log(abs(b) ** 2 * 1e-3 + 1e-6) for b in wanted]
    best, smallest = minimise(error, start)
    return [math.exp(v) for v in best], smallest


def minimise(f, start):
    """The point where f is smallest, and f there. The Nelder-Mead method: n + 1 points crawl downhill, the worst of
    them jumps over the middle of the others."""
    n = len(start)
    points = [start] + [[x + (2.0 if j == i else 0) for j, x in enumerate(start)] for i in range(n)]
    values = [f(x) for x in points]
    for _ in range(600):
        order = sorted(range(len(points)), key=lambda i: values[i])
        points = [points[i] for i in order]
        values = [values[i] for i in order]
        worst = points[-1]
        middle = [statistics.mean(x[j] for x in points[:-1]) for j in range(n)]

        mirrored = [m + (m - w) for m, w in zip(middle, worst)]
        f_mirrored = f(mirrored)
        if f_mirrored < values[0]:
            # A new best point: try to go twice as far.
            farther = [m + 2 * (m - w) for m, w in zip(middle, worst)]
            f_farther = f(farther)
            points[-1], values[-1] = (farther, f_farther) if f_farther < f_mirrored else (mirrored, f_mirrored)
        elif f_mirrored < values[-2]:
            points[-1], values[-1] = mirrored, f_mirrored
        else:
            # Too far: try halfway to the middle. If that is no better, pull all points towards the best one.
            nearer = [m + 0.5 * (w - m) for m, w in zip(middle, worst)]
            f_nearer = f(nearer)
            if f_nearer < values[-1]:
                points[-1], values[-1] = nearer, f_nearer
            else:
                best = points[0]
                points = [best] + [[b + 0.5 * (x - b) for x, b in zip(p, best)] for p in points[1:]]
                values = [values[0]] + [f(p) for p in points[1:]]
        if max(values) - min(values) < 1e-10:
            break
    smallest = min(values)
    return points[values.index(smallest)], smallest


def lqr_gains(model, v_bat, weights, rho):
    """K for these weights and rho, and the step matrices Phi and Gamma."""
    phi, gam = discrete(model, v_bat)
    k = dlqr(phi, gam, diagonal(weights), rho)
    return k, phi, gam


def closed_loop(phi, gam, k):
    n = len(phi)
    return [[phi[i][j] - gam[i][0] * k[j] for j in range(n)] for i in range(n)]


def poles(phi, gam, k, dt):
    """The poles of the closed loop as (size in the z-plane, frequency in Hz, damping). A motion with a size below 1
    dies away, with a damping of 1 it does so without swinging."""
    out = []
    for z in roots(char_poly(closed_loop(phi, gam, k))):
        if abs(z) < 1e-12:
            continue
        s = cmath.log(z) / dt
        w = abs(s)
        out.append((abs(z), w / (2 * math.pi), -s.real / w if w > 0 else 1.0))
    return sorted(out, key=lambda x: x[1])


def stable(phi, gam, k):
    """True if every pole of the closed loop is inside the unit circle."""
    return max(abs(z) for z in roots(char_poly(closed_loop(phi, gam, k)))) < 1.0


def idle_rate_gain(k_v, mom_a, mom_b, rate_left):
    """k_om_lo, the gain on the rate while the motors idle (rateGain() in src/controllers/lqr.cpp).

    When the body moves quickly, the wheels run the other way under it: v = -(mom_a / mom_b) * omega, see
    Model.momentum(). So the speed term takes a part of the rate term away:

        k_om * omega + k_v * v  =  (k_om - k_v * mom_a / mom_b) * omega

    With the full k_om 0.77 is left, and the loose gears rattle. The PID cascade has only its kd of 0.30 there and stays
    quiet. So k_om_lo is chosen to leave the same 0.30, which is rate_left:

        k_om_lo = k_v * mom_a / mom_b + 0.30            mom_a in seconds"""
    return k_v * mom_a / mom_b + rate_left


def design(model, params, rho, weights=None, rate_left=None):
    """All the numbers for one robot. Returns a dictionary:

        target      the PID cascade as one law
        weights     the five q, and fit_error from match_pid() (None if the weights were given)
        k           K for u = -K x, with phi and gam
        gains       the five gains of the firmware, not rounded
        mom_a       s, and mom_b: from Model.momentum()
        k_om_lo     the gain on the rate while the motors idle
    """
    v_bat = model.robot.v_bat
    target = pid_equivalent(params)
    fit_error = None
    if weights is None:
        weights, fit_error = match_pid(model, v_bat, target)
    k, phi, gam = lqr_gains(model, v_bat, weights, rho)
    gains = to_firmware(k)
    mom_a, mom_b = model.momentum()
    if rate_left is None:
        rate_left = params["kd"]
    return {"target": target, "weights": weights, "fit_error": fit_error, "k": k, "phi": phi, "gam": gam,
            "gains": gains, "mom_a": mom_a, "mom_b": mom_b, "rate_left": rate_left,
            "k_om_lo": idle_rate_gain(gains[3], mom_a, mom_b, rate_left)}


def as_typed(result):
    """The numbers as they go into the firmware: its names, mom_a in milliseconds, three decimals."""
    typed = {name: round(value, 3) for name, value in zip(GAINS, result["gains"])}
    typed["k_om_lo"] = round(result["k_om_lo"], 3)
    typed["mom_a"] = round(result["mom_a"] * 1000, 3)
    typed["mom_b"] = round(result["mom_b"], 3)
    return typed


def torque_range(robot, k, v_bat):
    """How wrong torque_per_volt may be: the smallest and the largest factor, out of 0.3 to 3, with which the gains K
    still hold the linear model. (None, None) if none does."""
    low = high = None
    for factor in [x / 100 for x in range(30, 301, 5)]:
        other = Model(replace(robot, torque_per_volt=robot.torque_per_volt * factor))
        phi, gam = discrete(other, v_bat)
        if stable(phi, gam, k):
            low = factor if low is None else low
            high = factor
    return low, high


# --- The command line ---

# Options that change the robot: the option, the field of robot_model.Robot, the help text
ROBOT_OPTIONS = (
    ("--mass", "mass", "kg: the whole robot"),
    ("--com-height", "com_height", "m: the centre of mass above the wheel axle"),
    ("--inertia", "inertia", "kg m^2: the whole robot about the wheel axle"),
    ("--wheel-radius", "wheel_radius", "m"),
    ("--wheel-mass", "wheel_mass", "kg: one wheel with its tyre"),
    ("--torque-per-volt", "torque_per_volt", "N m/V: one motor's torque at the wheel per volt, standing still"),
    ("--back-emf", "back_emf", "V per rad/s of the wheel"),
    ("--free-play", "free_play_deg", "deg at the wheel: the free play of the gears"),
    ("--load-mass", "load_mass", "kg: an extra load fixed to the body"),
    ("--load-height", "load_height", "m: the load's height above the axle"),
    ("--v-bat", "v_bat", "V: the battery voltage the gains are designed for"),
)
PID_KEYS = ("kp", "ki", "kd", "kv", "kvi", "kx")


def numbers(text, count, what):
    try:
        values = [float(a) for a in text.split(",")]
    except ValueError:
        values = []
    if len(values) != count:
        raise SystemExit(f"{what}: {count} numbers separated by commas are needed, got '{text}'")
    return values


def robot_options():
    """The options of every command: the robot and the PID cascade."""
    reference = Robot()
    parent = argparse.ArgumentParser(add_help=False)
    group = parent.add_argument_group("the robot (defaults: the block at the top of robot_model.py)")
    for option, field, text in ROBOT_OPTIONS:
        group.add_argument(option, dest=field, type=float, metavar="X",
                           help=f"{text} (default {getattr(reference, field):g})")
    group.add_argument("--motor-tau", nargs=2, type=float, metavar=("LEFT", "RIGHT"),
                       help="s: the time constant of each free wheel after a step of voltage (default "
                            + " ".join(f"{t:g}" for t in reference.motor_time_constants) + ")")
    group.add_argument("--delay", dest="sensor_delay_steps", type=int, metavar="N",
                       help=f"control steps from the body's motion to the command that answers it (default "
                            f"{reference.sensor_delay_steps})")
    parent.add_argument("--pid", metavar="KP,KI,KD,KV,KVI,KX",
                        help="the PID cascade's gains, if yours differ from src/config.h (default "
                             + ",".join(f"{rm.PARAMS[k]:g}" for k in PID_KEYS) + ")")
    return parent


def design_options():
    """The options of the design."""
    parent = argparse.ArgumentParser(add_help=False)
    parent.add_argument("--rho", type=float, default=0.25,
                        help="the price of the command in the cost: smaller is stiffer (default 0.25)")
    parent.add_argument("--q", metavar="TH,OM,X,V,Z",
                        help="the cost's five weights (tilt, rate, position, speed, integral of the position; SI "
                             "units) instead of fitting them to the PID cascade")
    parent.add_argument("--rate-left", type=float, metavar="X",
                        help="%% per deg/s: what k_om_lo leaves on the tilt rate for quick motion (default: the PID "
                             "cascade's kd)")
    return parent


def robot_from(args):
    changes = {field: getattr(args, field) for _, field, _ in ROBOT_OPTIONS if getattr(args, field) is not None}
    if args.motor_tau is not None:
        changes["motor_time_constants"] = tuple(args.motor_tau)
    if args.sensor_delay_steps is not None:
        changes["sensor_delay_steps"] = args.sensor_delay_steps
    return replace(Robot(), **changes)


def params_from(args):
    params = dict(rm.PARAMS)
    if args.pid:
        params.update(zip(PID_KEYS, numbers(args.pid, 6, "--pid")))
    return params


def design_from(args, model, params):
    weights = numbers(args.q, 5, "--q") if args.q else None
    return design(model, params, args.rho, weights, args.rate_left)


def describe(robot):
    load = (f", a load of {robot.load_mass * 1000:g} g at {robot.load_height * 1000:g} mm"
            if robot.load_mass > 0 else "")
    return (f"{robot.mass:g} kg, centre of mass {robot.com_height * 1000:g} mm above the axle, inertia "
            f"{robot.inertia:g} kg m^2, wheel radius {robot.wheel_radius * 1000:g} mm{load}; battery {robot.v_bat:g} V")


def print_parameters(result):
    typed = as_typed(result)
    notes = {"k_th": "% per degree of tilt",
             "k_om": "% per degree/second of tilt rate, while the motors pull",
             "k_om_lo": f"the same while the motors pull nothing: leaves {result['rate_left']:g} on the rate",
             "k_x": "% per metre of position error",
             "k_v": "% per m/s of speed error",
             "k_i": "% per metre-second",
             "mom_a": "ms",
             "mom_b": "degree-seconds per m/s"}
    print("The LQR's parameters, as the web page lists them:")
    for name, note in notes.items():
        print(f"    {name:8} {typed[name]:9.3f}    {note}")
    print()
    print("The same for src/config.h:")
    for name in notes:
        print(f"constexpr float {'DEFAULT_' + name.upper():<17} = {typed[name]:.3f}f;")


def print_torque_range(robot, k):
    low, high = torque_range(robot, k, robot.v_bat)
    if low is None:
        print("In the linear model these gains are NOT stable for any motor torque constant between 0.3 and 3 times "
              "the assumed one.")
    else:
        print(f"In the linear model these gains stay stable for a motor torque constant from {low:g} to {high:g} "
              f"times the assumed {robot.torque_per_volt:g} N m/V.")


def cmd_gains(args):
    robot = robot_from(args)
    model = Model(robot)
    result = design_from(args, model, params_from(args))

    print(f"The robot: {describe(robot)}")
    print()
    print("The PID cascade as one law, which the cost is fitted to:")
    print("    " + ", ".join(f"{name} {value:g}" for name, value in zip(GAINS, result["target"])))
    weights = ", ".join(f"{q:.4g}" for q in result["weights"])
    if result["fit_error"] is None:
        print(f"The cost's weights, as given (tilt, rate, position, speed, integral; SI units): {weights}")
    else:
        print(f"The cost's weights, fitted (tilt, rate, position, speed, integral; SI units): {weights}")
        print(f"    what the fit left over: {result['fit_error']:.3f} (0 would be the cascade's own law)")
    print(f"rho {args.rho:g}")
    print()
    print_parameters(result)
    print()
    print_torque_range(robot, result["k"])
    if args.poles:
        print("The closed loop's poles in the linear model:")
        for size, hz, damping in poles(result["phi"], result["gam"], result["k"], robot.dt):
            print(f"    {hz:6.2f} Hz, damping {damping:+.2f}")
    print()
    print("The neural network is trained for one set of these gains. After changing k_th, k_om, k_om_lo, k_x or k_v,")
    print("train it again with tools/nn_train.py: the firmware does not use a network whose teacher has other gains.")


def cmd_check(args):
    robot = robot_from(args)
    model = Model(robot)
    params = params_from(args)
    v_bat = robot.v_bat
    h11, _, _ = model.inertia_matrix(1.0)

    print(f"The robot: {describe(robot)}")
    print()
    print("What the model makes of it")
    print(f"    body without the wheels   {model.body_mass:.3f} kg, its centre of mass {model.body_com * 1000:.1f} mm "
          f"above the axle, inertia about that centre {model.body_inertia:.5f} kg m^2")
    print(f"    wheels                    {robot.wheel_mass * 1000:g} g each (an estimate)")
    print(f"    rotors through the gears  {model.rotor_inertia * 1000:.3f} g m^2 for both; everything that rolls "
          f"along the floor is {model.rolling_inertia * 1000:.3f} g m^2")
    print(f"    back-EMF braking          {model.damping:.4f} N m per rad/s, both motors")
    print(f"    friction                  {model.friction_running * 1000:.1f} mN m while turning, "
          f"{model.friction_static * 1000:.1f} mN m to start, both motors")
    print()
    print("To compare with a measurement")
    # With the wheels locked the robot falls as one rigid body: H11 * theta'' = G * theta.
    print(f"    a fall with the wheels held to the body: time constant {math.sqrt(h11 / model.gravity) * 1000:.1f} ms")
    print("        The tilt grows 2.72 times in each such time. At a command of zero with the motors enabled the")
    print("        drivers brake the motors, which holds the wheels. The reference robot measured 150 ms.")
    print(f"    wheels in the air: {v_bat * 0.01 / robot.back_emf * robot.wheel_radius * 100:.2f} cm/s of rim speed "
          f"for each % of command at {v_bat:g} V")
    mom_a, mom_b = model.momentum()
    print(f"    the momentum relation: mom_a {mom_a * 1000:.3f} ms, mom_b {mom_b:.3f} degree-seconds per m/s")
    print()
    target = pid_equivalent(params)
    phi, gam = discrete(model, v_bat)
    k = from_firmware(target)
    print(f"The PID cascade in the linear model at {v_bat:g} V")
    print("    as one law: " + ", ".join(f"{name} {value:g}" for name, value in zip(GAINS, target))
          + (": stable" if stable(phi, gam, k) else ": UNSTABLE"))
    for size, hz, damping in poles(phi, gam, k, robot.dt):
        print(f"        pole at {hz:6.2f} Hz, damping {damping:+.2f}")
    print("    If the cascade holds the real robot but comes out unstable here, the model's numbers deserve a")
    print("    second look.")


def lqr_set(args, model, params):
    """The LQR's parameters for a simulation: from the design, or the gains given with --k."""
    mom_a, mom_b = model.momentum()
    if args.k:
        values = dict(zip(GAINS, numbers(args.k, 5, "--k")))
        rate_left = params["kd"] if args.rate_left is None else args.rate_left
        values["k_om_lo"] = round(idle_rate_gain(values["k_v"], mom_a, mom_b, rate_left), 3)
        values["mom_a"] = round(mom_a * 1000, 3)
        values["mom_b"] = round(mom_b, 3)
    else:
        values = as_typed(design_from(args, model, params))
    if args.k_om_lo is not None:
        values["k_om_lo"] = args.k_om_lo
    return values


def print_push(controllers, model, params, seconds):
    """A test push under every controller, then standing still. controllers: pairs (name, function that makes one)."""
    robot = model.robot
    print(f"A test push of {params['kick_u']:g} % for {params['kick_ms']:g} ms, and standing after a small one")
    print(f"{'':18} {'dip':>9} {'overshoot':>10} {'back in':>8} {'peak':>6} {'ends at':>8}  | "
          f"{'at rest: command':>16} {'rate':>11} {'swings at':>10}")
    steps = round(seconds / robot.dt)
    kick_at = 250
    kick_steps = rm.push_steps(params["kick_ms"])
    start = model.state(0.0, 0.0, 0.0, -1.0)
    for name, make in controllers:
        rows = rm.simulate(model, make(), list(start), steps, kick_at, params["kick_u"], kick_steps, robot.v_bat)
        push = rm.push_metrics(rows, kick_at, robot.balance_angle, robot.dt)
        rest = rm.rest_metrics(model, make(), robot.v_bat)
        back = "never" if push.return_s is None else f"{push.return_s:.2f} s"
        print(f"{name:18} {push.depth:+5.2f} deg {push.overshoot:+6.2f} deg {back:>8} {push.peak_u:4.0f} % "
              f"{push.x_end * 100:+5.1f} cm  | {rest.u_sd:14.1f} % {rest.omega_sd:5.1f} deg/s {rest.frequency:7.1f} Hz"
              + (f", {rest.on_limit * 100:.0f} % of the time on the limit" if rest.on_limit > 0 else ""))
    print("    dip, overshoot: how far the body tips back in the push and how far it swings forward after it")
    print("    back in: until the tilt stays within 0.7 deg of rest; peak: the largest command")
    print("    at rest: the spread of the command and of the tilt rate, and how often the command swings. Tens of")
    print("    percent at about 20 Hz are the gears rattling in their free play.")


def print_drive(controllers, model, params, speed):
    """A drive at `speed` (m/s) under every controller."""
    robot = model.robot
    begin, hold, after = 2.0, 7.0, 4.0                      # seconds: standing, driving, standing again
    plan = ((begin, 0.0), (hold, speed), (after, 0.0))
    print(f"A drive: {speed:g} m/s asked for {hold:g} s, the asked speed ramped at {params['drive_acc']:g} m/s^2, "
          f"then let go; lqr_vff {params['lqr_vff']:g}")
    print(f"{'':18} {'speed':>11} {'of asked':>8} {'command':>8} {'to 90 %':>8} {'lean':>8} {'peak':>6}  | "
          f"{'stops in':>9} {'over':>8} {'rolls back':>10}")
    start = model.state(0.0, 0.0, 0.0, -1.0)
    for name, make in controllers:
        rows = rm.simulate_drive(model, make(), list(start), plan, robot.v_bat)
        m = rm.drive_metrics(rows, begin, begin + hold, speed, robot.dt)
        reached = "never" if m["reached"] is None else f"{m['reached']:.2f} s"
        stop = ("does not stop" if m["stop_s"] is None else
                f"{m['stop_s']:7.2f} s {m['stop_m'] * 100:5.0f} cm {-m['back_m'] * 100:7.0f} cm")
        print(f"{name:18} {m['steady'] * 100:6.1f} cm/s {100 * m['steady'] / abs(speed):6.0f} % {m['u']:6.1f} % "
              f"{reached:>8} {m['lean']:4.1f} deg {m['peak']:4.0f} %  | {stop}")
    print("    speed, command: the mean of the last 2 s of the drive; to 90 %: from rest to 90 % of that speed")
    print("    lean, peak: the largest lean and the largest command in the first 2.5 s")
    print("    stops in, over: from letting go until the robot stays below 3 cm/s, and the way it rolls meanwhile")


def cmd_simulate(args):
    robot = robot_from(args)
    model = Model(robot)
    params = params_from(args)
    values = lqr_set(args, model, params)
    params.update(values)
    if args.vff is not None:
        params["lqr_vff"] = args.vff

    controllers = [("PID cascade", lambda: Pid(params)),
                   ("LQR", lambda: Lqr(params, robot))]
    if args.textbook:
        # The speed from the encoders alone and one gain on the rate.
        textbook = dict(params, lqr_v_tc=0.0, lqr_load=0.0)
        controllers.append(("LQR, textbook law", lambda: Lqr(textbook, robot)))

    print(f"The robot: {describe(robot)}; free play {robot.free_play_deg:g} deg, sensor delay "
          f"{robot.sensor_delay_steps} steps")
    print("The LQR: " + ", ".join(f"{name} {values[name]:g}" for name in (*GAINS[:2], "k_om_lo", *GAINS[2:]))
          + f"; mom_a {values['mom_a']:g} ms, mom_b {values['mom_b']:g}")
    print()
    print_push(controllers, model, params, args.seconds)
    if args.drive is not None:
        print()
        print_drive(controllers, model, params, params["drive_v_max"] if args.drive is True else args.drive)


COMMANDS = ("gains", "check", "simulate")


def main():
    argv = sys.argv[1:]
    if not argv or (argv[0] not in COMMANDS and argv[0] not in ("-h", "--help")):
        argv = ["gains"] + argv
    robot, tuning = robot_options(), design_options()
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0], allow_abbrev=False)
    sub = ap.add_subparsers(dest="command", required=True)
    g = sub.add_parser("gains", parents=[robot, tuning], allow_abbrev=False,
                       help="the LQR's gains, ready to type into the web page or src/config.h (the default)")
    g.add_argument("--poles", action="store_true", help="also the closed loop's poles in the linear model")
    sub.add_parser("check", parents=[robot], allow_abbrev=False,
                   help="what the model makes of the robot, to compare with measurements")
    s = sub.add_parser("simulate", parents=[robot, tuning], allow_abbrev=False,
                       help="a test push in the model under the PID cascade and under the LQR")
    s.add_argument("--k", metavar="K_TH,K_OM,K_X,K_V,K_I", help="simulate these LQR gains instead of designing them")
    s.add_argument("--k-om-lo", type=float, metavar="X", help="with this k_om_lo instead of the computed one")
    s.add_argument("--textbook", action="store_true",
                   help="also the LQR without its two additions: the encoders' speed alone and one rate gain")
    s.add_argument("--drive", nargs="?", const=True, type=float, metavar="V",
                   help="also a drive at V m/s (default: drive_v_max; negative drives backward)")
    s.add_argument("--vff", type=float, metavar="X", help=f"lqr_vff for the drive (default {rm.PARAMS['lqr_vff']:g})")
    s.add_argument("--seconds", type=float, default=6.0, help="how long the test push is simulated (default 6)")
    args = ap.parse_args(argv)
    {"gains": cmd_gains, "check": cmd_check, "simulate": cmd_simulate}[args.command](args)


if __name__ == "__main__":
    main()
