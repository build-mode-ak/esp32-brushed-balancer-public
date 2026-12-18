"""A model of the balancing robot, to design and try its controllers on a PC.

The robot is an inverted pendulum on wheels, described by two angles:

    theta   the tilt of the body, forward positive
    phi     the angle of the wheels against the body, which is what the encoders count

It has rolled x = r * (phi + theta) and its speed is v = r * (phi' + theta').

Real controllers also feel the back-EMF and the friction of the motors, the free play of the gears and the delay of the
sensor, so the model has them. The controllers at the end of the file repeat the firmware step by step.

tools/lqr_design.py finds the LQR's gains with this model, tools/nn_train.py tests a trained network in it.

Units are those of the firmware: degrees, metres, seconds and % of the battery voltage. theta > 0 leans forward and
u > 0 drives forward. Only the mechanics work in radians. Needs the standard library only.
"""

import math
import random
import statistics
from collections import namedtuple
from dataclasses import dataclass

GRAVITY = 9.81                  # m/s^2
DEG = math.pi / 180             # one degree, in radians


# --- The robot ---
#
# All the numbers of one robot are here. These are for mine: 1.03 kg, 67 mm wheels, two JGB37-520 gear motors with
# encoders and a 3S battery. For another robot measure them again, the comments say how. To try a change quickly, give
# it to tools/lqr_design.py as an option.

@dataclass(frozen=True)
class Robot:
    # The body. All of it can be measured without taking the robot apart.

    # kg. The whole robot on a kitchen scale.
    mass: float = 1.027

    # m. Height of the centre of mass above the wheel axle. Lay the robot on its back with the tyres on a support and
    # the top on a pencil that lies on a kitchen scale:
    #       com_height = F * L / mass
    # F is what the scale shows (kg), L the distance from the axle to the pencil (m).
    com_height: float = 0.0676

    # kg m^2. Moment of inertia of the whole robot about the wheel axle. Hang the robot from a thin rod across its top,
    # let it swing and time one full swing, T seconds. With d the distance from the rod to the centre of mass:
    #       about the rod               mass * g * d * T^2 / (4 * pi^2)
    #       about the centre of mass    that minus mass * d^2
    #       about the axle              that plus mass * com_height^2
    # `lqr_design.py check` gives another test of this number: how fast the robot falls.
    inertia: float = 0.0098

    # m. Wheel radius under the robot's weight: roll the robot a few turns along a tape measure.
    wheel_radius: float = 0.0335

    # kg. One wheel with its tyre. A guess is good enough: from 20 g to 80 g the gains change by about 1 %.
    wheel_mass: float = 0.030

    # deg. What the IMU shows while the robot stands in balance. The same angle as the setting theta_ref.
    balance_angle: float = 0.3

    # An extra load on the body: its mass (kg) and its height above the axle (m).
    load_mass: float = 0.0
    load_height: float = 0.0

    # The motors. Every number is for one motor, seen at the wheel.

    # N m per volt. Torque at the wheel per volt while the motor stands still. Tie a lever to the tyre, let it press on
    # a kitchen scale and multiply the force by the length of the lever, at several voltages. The friction of the
    # gearbox spoils this measurement, I got 0.034 to 0.055. `lqr_design.py gains` prints how far off it may be.
    torque_per_volt: float = 0.045

    # V per rad/s. Back-EMF: the voltage that a turning motor makes itself. With the wheels in the air, plot the voltage
    # against the steady speed of a wheel and take the slope. The same number as MOTOR_KE_V_S_RAD in src/config.h.
    back_emf: float = 0.334

    # s, left and right. Time that a free wheel needs for 63 % of a speed change after a step of the voltage. Step
    # between two speeds, not from standstill, to keep static friction out. It gives the inertia of the rotor behind
    # the gears:
    #       rotor inertia + wheel inertia = torque_per_volt * back_emf * time constant
    motor_time_constants: tuple = (0.0994, 0.0702)

    # V. Lost to friction while the wheel turns: where the line of voltage against speed crosses zero speed.
    friction_running_v: float = 0.28

    # V. Needed to start a wheel that stands still: about 7 % of command on an 11 V battery.
    friction_start_v: float = 0.8

    # The gearbox.

    # deg at the wheel. Free play: how far the wheel turns by hand before the motor follows. By hand I measured 2.0 to
    # 2.9, but with 1.0 the model repeats recorded test pushes best. More free play is harder for a controller, so
    # tools/nn_train.py also tests with 2.5 to 3.5.
    free_play_deg: float = 1.0

    # Teeth in contact act as a stiff spring with a damper. contact_hz is how fast the rotors would ring on that spring.
    # Both numbers are guesses.
    contact_hz: float = 80.0
    contact_damping: float = 0.3

    # The battery and the control loop.

    # V. The battery voltage that the gains are made for. The command is a share of it, so the same command pushes
    # harder on a full battery. A 3S pack goes from 12.6 V when full to about 10 V when empty.
    v_bat: float = 11.7

    # s. One step of the control loop. The clock of the IMU sets it, and mine runs at 2.002 ms instead of 2.
    dt: float = 0.002002

    # How many steps late the controller sees the body. The IMU's filter, the read-out and the motor driver together
    # take about 4 ms.
    sensor_delay_steps: int = 2

    # Encoder counts per turn of the wheel. COUNTS_PER_TURN in src/config.h.
    counts_per_turn: int = 1320

    @property
    def meters_per_count(self):
        """How far the robot rolls for one encoder count."""
        return 2 * math.pi * self.wheel_radius / self.counts_per_turn


# The settings of the firmware under the names that the web page shows. The values are the DEFAULT_ constants of
# src/config.h. The simulated controllers read them from here.
PARAMS = {
    # PID: angle loop
    "kp": 30.0,             # % of command per degree of tilt error
    "ki": 30.0,             # % per degree-second
    "kd": 0.3,              # % per degree/second of tilt rate
    "theta_ref": 0.3,       # deg: the tilt at which the robot is in balance
    # PID: speed loop
    "kv": 7.0,              # degrees of lean per m/s of speed error
    "kvi": 1.0,             # degrees of lean per metre
    "theta_max": 6.0,       # deg: the most that this loop may lean the body
    "v_win": 200.0,         # ms: the speed for this loop is an average over this window
    # PID: position loop
    "kx": 1.5,              # m/s per metre of position error
    "v_max": 0.1,           # m/s: the most that this loop may ask for
    # Limits, and the test push
    "u_max": 100.0,         # %: limit of the command
    "kick_u": 60.0,         # %: the test push, added to the command
    "kick_ms": 100.0,       # ms: how long the push lasts
    # Driving
    "drive_v_max": 0.49,    # m/s: the highest speed that the driver can ask for
    "drive_acc": 0.4,       # m/s^2: how fast that speed may change
    # LQR
    "k_th": 22.598,         # % per degree of tilt
    "k_om": 1.792,          # % per degree/second of tilt rate, while the motors pull
    "k_om_lo": 1.324,       # the same gain while the motors pull nothing
    "k_x": 464.825,         # % per metre of position error
    "k_v": 508.596,         # % per m/s of speed error
    "k_i": 89.715,          # % per metre-second
    "x_lim": 0.1,           # m: limit of the position error
    "lqr_v_tc": 150.0,      # ms: slow changes of the speed come from the encoders, quicker ones from the body
    "mom_a": 17.755,        # ms: see Model.momentum()
    "mom_b": 8.819,         # degree-seconds per m/s: the same
    "lqr_load": 16.0,       # %: how hard the motors must pull to get the full k_om
    "lqr_hold": 150.0,      # ms: how long k_om stays up after that
    "lqr_vff": 1.0,         # feedforward while driving: 1 covers the whole back-EMF at the asked speed
}

# Constants of the firmware that are not settings.
SPEED_LOOP_EVERY = 5            # the speed loop runs at every 5th step
POSITION_LOOP_EVERY = 25        # the position loop at every 25th
LQR_SPEED_WINDOW_MS = 40.0      # the LQR averages its speed over 40 ms
ODOMETRY_WINDOW_MAX_MS = 200.0  # the longest window for a speed
ODOMETRY_RING = 128             # how many past encoder counts are kept
CARRIED_AWAY_M_S = 0.01         # moving away from the point faster than this: somebody pushes the robot
PULL_FILTER_S = 0.05            # smoothing of the motors' pull
NOMINAL_STEP_S = 0.002          # the firmware counts the test push in steps of 2 ms

SUBSTEPS = 8                    # the gear teeth are stiff, so the mechanics take 8 small steps per control step
STILL_RAD_S = 0.05              # a rotor slower than this is standing still


def clamp(value, limit):
    return max(-limit, min(limit, value))


def push_steps(kick_ms):
    return round(kick_ms * 0.001 / NOMINAL_STEP_S)


# --- Small matrices, as lists of rows ---

def mat(n, m, value=0.0):
    return [[value] * m for _ in range(n)]


def eye(n):
    out = mat(n, n)
    for i in range(n):
        out[i][i] = 1.0
    return out


def mul(a, b):
    bt = list(zip(*b))
    return [[sum(x * y for x, y in zip(row, col)) for col in bt] for row in a]


def add(a, b, k=1.0):
    """a + k * b"""
    return [[x + k * y for x, y in zip(ra, rb)] for ra, rb in zip(a, b)]


def scale(a, k):
    return [[x * k for x in row] for row in a]


def tr(a):
    """The transpose."""
    return [list(col) for col in zip(*a)]


def inv(a):
    """The inverse (Gauss-Jordan elimination)."""
    n = len(a)
    m = [row[:] + e for row, e in zip(a, eye(n))]
    for c in range(n):
        p = max(range(c, n), key=lambda r: abs(m[r][c]))
        m[c], m[p] = m[p], m[c]
        piv = m[c][c]
        m[c] = [x / piv for x in m[c]]
        for r in range(n):
            if r != c and m[r][c] != 0:
                f = m[r][c]
                m[r] = [x - f * y for x, y in zip(m[r], m[c])]
    return [row[n:] for row in m]


def expm(a):
    """e^a. Halves the matrix until it is small, sums a Taylor series and squares the result back."""
    norm = max(sum(abs(x) for x in row) for row in a)
    k = max(0, int(math.ceil(math.log2(norm))) + 1) if norm > 0 else 0
    s = scale(a, 1 / 2 ** k)
    out = eye(len(a))
    term = eye(len(a))
    for i in range(1, 20):
        term = scale(mul(term, s), 1 / i)
        out = add(out, term)
    for _ in range(k):
        out = mul(out, out)
    return out


def char_poly(a):
    """The coefficients of det(z I - a), highest power first (Faddeev-LeVerrier)."""
    n = len(a)
    c = [1.0]
    m = mat(n, n)
    for k in range(1, n + 1):
        m = add(mul(a, m), eye(n), c[-1])
        am = mul(a, m)
        c.append(-sum(am[i][i] for i in range(n)) / k)
    return c


def roots(c):
    """All roots of a polynomial whose highest coefficient is 1 (Durand-Kerner)."""
    n = len(c) - 1
    z = [complex(0.4, 0.9) ** i for i in range(n)]

    def p(x):
        out = 0j
        for coef in c:
            out = out * x + coef
        return out

    for _ in range(500):
        new = []
        for i, zi in enumerate(z):
            den = 1 + 0j
            for j, zj in enumerate(z):
                if i != j:
                    den *= zi - zj
            new.append(zi - p(zi) / den)
        if max(abs(a - b) for a, b in zip(new, z)) < 1e-13:
            z = new
            break
        z = new
    return z


# --- The mechanics ---

class Model:
    """The mechanics: the body, the wheels, the rotors of the motors and the free play between them.

    The kinetic energy, with theta the tilt and phi the angle of the wheels against the body, is

        T = 1/2 * R * (phi' + theta')^2  +  C * cos(theta) * (phi' + theta') * theta'  +  1/2 * P * theta'^2

        R = mass * r^2 + inertia of the wheels      everything that rolls
        C = body mass * r * l                       links rolling and tilting
        P = body mass * l^2 + body inertia          the body as a pendulum

    where l is the height of the body's centre of mass above the axle. Gravity adds the torque G * sin(theta) with
    G = body mass * g * l. Lagrange's equations then give

        H11 * theta'' + H12 * phi'' = G * sin(theta) + C * sin(theta) * theta'^2            the tilt
        H12 * theta'' + H22 * phi'' = gear torque    + C * sin(theta) * theta'^2            the wheels

        H11 = R + 2 C cos(theta) + P,     H12 = R + C cos(theta),     H22 = R

    The motors are missing in the first line because they push the body and the wheels against each other. momentum()
    makes use of that.

    The rotors turn inside the motors on their own. They reach the wheels only through the gears: nothing happens while
    the free play is open, and the teeth push like a stiff spring once it is closed.
    """

    def __init__(self, robot=None):
        self.robot = robot = robot if robot is not None else Robot()
        radius = robot.wheel_radius
        wheel_mass = robot.wheel_mass

        # rad. The rotors may run this far ahead of the wheels, or behind, before the teeth meet.
        self.half_gap = robot.free_play_deg * DEG / 2
        self.torque_per_volt = robot.torque_per_volt        # one motor

        # An extra load moves the centre of mass and adds m * h^2 to the inertia.
        total_mass = robot.mass + robot.load_mass
        com_height = (robot.mass * robot.com_height + robot.load_mass * robot.load_height) / total_mass
        inertia = robot.inertia + robot.load_mass * robot.load_height ** 2

        # Split what was measured into the body and the two wheels. The wheels sit on the axle, so they add nothing to
        # mass * com_height, and the centre of mass of the body alone is a little higher.
        self.body_mass = total_mass - 2 * wheel_mass
        self.body_com = total_mass * com_height / self.body_mass
        self.wheel_inertia = 0.5 * wheel_mass * radius ** 2             # a disc
        self.body_inertia = inertia - self.body_mass * self.body_com ** 2 - 2 * self.wheel_inertia

        # Both rotors as the wheels feel them through the gears, from the measured time constants:
        #       time constant = (rotor + wheel inertia) / (torque_per_volt * back_emf)
        self.rotor_inertia = (sum(self.torque_per_volt * robot.back_emf * tau for tau in robot.motor_time_constants)
                              - 2 * self.wheel_inertia)

        # R, C and G of the equations above
        self.rolling_inertia = (self.body_mass + 2 * wheel_mass) * radius ** 2 + 2 * self.wheel_inertia
        self.coupling = self.body_mass * radius * self.body_com
        self.gravity = self.body_mass * GRAVITY * self.body_com

        # Both motors together: braking by the back-EMF (N m per rad/s) and friction (N m)
        self.damping = 2 * self.torque_per_volt * robot.back_emf
        self.friction_running = 2 * self.torque_per_volt * robot.friction_running_v
        self.friction_static = 2 * self.torque_per_volt * robot.friction_start_v

        # The teeth in contact, as a spring and a damper
        self.contact_stiffness = self.rotor_inertia * (2 * math.pi * robot.contact_hz) ** 2
        self.contact_damping = 2 * robot.contact_damping * math.sqrt(self.contact_stiffness * self.rotor_inertia)

    def inertia_matrix(self, cos_theta, rotors_geared=True):
        """H11, H12, H22 of the equations. With rotors_geared the rotors turn together with the wheels, as if there
        were no free play."""
        h11 = (self.rolling_inertia + 2 * self.coupling * cos_theta + self.body_mass * self.body_com ** 2
               + self.body_inertia)
        h12 = self.rolling_inertia + self.coupling * cos_theta
        return h11, h12, self.rolling_inertia + (self.rotor_inertia if rotors_geared else 0.0)

    def momentum(self):
        """a and b in  (integral of the tilt) = a * omega + b * v.

        The LQR gets a quick estimate of its speed from this relation, see speedForLaw() in src/controllers/lqr.cpp.

        Look at the line where the wheels touch the floor. The forces of the floor pass through it and the motors are
        inside the robot, so only gravity changes the angular momentum about it:

            d/dt (H11 * theta' + H12 * phi') = G * theta            for small angles

        Put in v = r * (phi' + theta') and integrate from rest:

            integral of theta dt = a * omega + b * v,       a = (H11 - H12) / G,    b = H12 / (G * r)

        So v = (integral of the tilt - a * omega) / b needs no encoder, and the free play does not disturb it.

        Returned for degrees: a in seconds (the setting mom_a is in ms), b in degree-seconds per m/s (mom_b)."""
        h11, h12, _ = self.inertia_matrix(1.0)
        return (h11 - h12) / self.gravity, h12 / (self.gravity * self.robot.wheel_radius * DEG)

    def state(self, theta, theta_rate, v, last_command):
        """[theta, theta', wheel angle, wheel rate, rotor angle, rotor rate] for a robot that tilts by theta (rad from
        balance) at theta_rate (rad/s) and rolls at v (m/s). Wheels and rotors are measured against the body. The teeth
        touch on the side to which last_command has pushed them."""
        wheel_rate = v / self.robot.wheel_radius - theta_rate
        side = self.half_gap if last_command >= 0 else -self.half_gap
        return [theta, theta_rate, 0.0, wheel_rate, side, wheel_rate]

    def gear_torque(self, ahead, rate_difference):
        """Torque through the gears, N m. ahead: how far the rotors are ahead of the wheels, rad."""
        if ahead > self.half_gap:
            return self.contact_stiffness * (ahead - self.half_gap) + self.contact_damping * rate_difference
        if ahead < -self.half_gap:
            return self.contact_stiffness * (ahead + self.half_gap) + self.contact_damping * rate_difference
        return 0.0

    def next_rotor_rate(self, rotor_rate, motor_torque, gear_torque, h):
        """The rotors' rate after h seconds, rad/s."""
        net = motor_torque - self.damping * rotor_rate - gear_torque
        if abs(rotor_rate) < STILL_RAD_S and abs(net) <= self.friction_static:
            return 0.0                              # too weak to start turning

        # Friction acts against the motion, or against the torque that starts it. It can stop the rotors but not
        # turn them back.
        friction = math.copysign(self.friction_running, rotor_rate if rotor_rate != 0 else net)
        new_rate = rotor_rate + (net - friction) / self.rotor_inertia * h
        return 0.0 if new_rate * rotor_rate < 0 else new_rate

    def accelerations(self, theta, theta_rate, gear_torque):
        """theta'' and phi'': the two equations of the class comment solved, rad/s^2."""
        cos_theta, sin_theta = math.cos(theta), math.sin(theta)
        h11, h12, h22 = self.inertia_matrix(cos_theta, rotors_geared=False)
        centrifugal = self.coupling * sin_theta * theta_rate * theta_rate
        tilt_side = sin_theta * self.gravity + centrifugal
        wheel_side = gear_torque + centrifugal
        det = h11 * h22 - h12 * h12
        return (tilt_side * h22 - h12 * wheel_side) / det, (h11 * wheel_side - h12 * tilt_side) / det

    def advance(self, state, u, v_bat, dt):
        """The state after one control step of dt seconds with the command u (%)."""
        theta, theta_rate, wheel, wheel_rate, rotor, rotor_rate = state
        h = dt / SUBSTEPS
        motor_torque = 2 * self.torque_per_volt * v_bat * u / 100       # both motors, standing still
        for _ in range(SUBSTEPS):
            gear_torque = self.gear_torque(rotor - wheel, rotor_rate - wheel_rate)
            rotor_rate = self.next_rotor_rate(rotor_rate, motor_torque, gear_torque, h)
            theta_acc, wheel_acc = self.accelerations(theta, theta_rate, gear_torque)
            rotor += rotor_rate * h
            theta_rate += theta_acc * h
            wheel_rate += wheel_acc * h
            theta += theta_rate * h
            wheel += wheel_rate * h
        return [theta, theta_rate, wheel, wheel_rate, rotor, rotor_rate]

    def linear(self, v_bat):
        """A and B of  x' = A x + B u  near upright, for x = [theta (rad), theta' (rad/s), x (m), v (m/s)] and u in %.

        Small angles, no free play and no friction. The braking by the back-EMF stays in."""
        radius = self.robot.wheel_radius
        h11, h12, h22 = self.inertia_matrix(1.0)
        hi = inv([[h11, h12], [h12, h22]])
        torque_per_percent = 2 * self.torque_per_volt * v_bat / 100
        # First for [theta, theta', phi, phi']: gravity acts on the tilt, the motors on the wheels.
        a = [[0, 1, 0, 0],
             [hi[0][0] * self.gravity, 0, 0, -hi[0][1] * self.damping],
             [0, 0, 0, 1],
             [hi[1][0] * self.gravity, 0, 0, -hi[1][1] * self.damping]]
        b = [[0], [hi[0][1] * torque_per_percent], [0], [hi[1][1] * torque_per_percent]]
        # Then from the angle of the wheels to the place on the floor: x = r * (phi + theta).
        t = [[1, 0, 0, 0], [0, 1, 0, 0], [radius, 0, radius, 0], [0, radius, 0, radius]]
        return mul(mul(t, a), inv(t)), mul(t, b)


# --- The firmware, step by step ---

class Encoders:
    """Speed and distance from the encoder counts, as in src/estimation/odometry.cpp.

    The encoders sit on the motors, so they count whole steps of the rotors' angle against the body. The rotation of the
    body itself is added: r * omega."""

    def __init__(self, robot, rotor_angle, rotor_rate, theta_deg):
        self.robot = robot
        counts = self.counts(rotor_angle)
        # Fill the past as if the wheels had always turned at this rate.
        step = 2 * rotor_rate * robot.dt / (2 * math.pi) * robot.counts_per_turn
        self.sums = [round(counts - step * k) for k in range(ODOMETRY_RING - 1, -1, -1)]
        self.zero_sum = counts
        self.zero_theta = theta_deg

    def counts(self, rotor_angle):
        """The counts of both encoders together. Both wheels turn alike here, so it is twice one count."""
        return 2 * math.floor(rotor_angle / (2 * math.pi) * self.robot.counts_per_turn)

    def update(self, rotor_angle, omega_deg, window_ms):
        """Stores the counts of this step. Returns the speed over the floor, m/s, averaged over window_ms."""
        robot = self.robot
        counts = self.counts(rotor_angle)
        n = max(round(min(window_ms, ODOMETRY_WINDOW_MAX_MS) / (robot.dt * 1000)), 1)
        n = min(n, ODOMETRY_RING - 1)
        v = (counts - self.sums[-n]) * 0.5 * robot.meters_per_count / (n * robot.dt)
        self.sums.append(counts)
        del self.sums[0]
        return v + robot.wheel_radius * omega_deg * DEG

    def speed_over(self, omega_deg, window_ms):
        """The speed averaged over another window, m/s. Call update() first."""
        robot = self.robot
        n = min(max(round(min(window_ms, ODOMETRY_WINDOW_MAX_MS) / (robot.dt * 1000)), 1), ODOMETRY_RING - 2)
        return ((self.sums[-1] - self.sums[-1 - n]) * 0.5 * robot.meters_per_count / (n * robot.dt)
                + robot.wheel_radius * omega_deg * DEG)

    def distance(self, rotor_angle, theta_deg):
        """How far the robot has rolled since the start, m."""
        robot = self.robot
        return ((self.counts(rotor_angle) - self.zero_sum) * 0.5 * robot.meters_per_count
                + robot.wheel_radius * (theta_deg - self.zero_theta) * DEG)


class Pid:
    """The PID cascade, as in src/controllers/pid_cascade.cpp.

        position loop, every 25th step      v_ref = kx * (x_hold - x)                   limited to v_max
        speed loop, every 5th step          lean  = kv * (v_ref - v) + integral         limited to theta_max
        angle loop, every step              u     = kp * error + integral + kd * omega  limited to u_max
    """

    def __init__(self, params):
        self.p = params
        self.angle_integral = 0.0       # %
        self.speed_integral = 0.0       # deg
        self.lean = 0.0                 # deg: output of the speed loop
        self.v_ref = 0.0                # m/s: output of the position loop
        self.x_hold = 0.0               # m: the point where the robot wants to stay
        self.speed_phase = 0            # steps since the speed loop last ran
        self.position_phase = 0         # steps since the position loop last ran

    def step(self, theta, omega, v, x, dt, drive_speed=None):
        """The command of one step, %. drive_speed: the speed that the driver asks for, m/s, or None."""
        self.position_loop(x, drive_speed)
        self.speed_loop(v, dt, drive_speed is not None)
        return self.angle_loop(theta, omega, dt)

    def position_loop(self, x, drive_speed):
        p = self.p
        if drive_speed is not None:
            self.v_ref = drive_speed                # the driver decides, not the position
        elif self.position_phase == 0:
            self.v_ref = clamp(p["kx"] * (self.x_hold - x), p["v_max"])
        self.position_phase = (self.position_phase + 1) % POSITION_LOOP_EVERY

    def speed_loop(self, v, dt, driving):
        p = self.p
        if self.speed_phase == 0:
            error = self.v_ref - v
            if not self.carried_away(v, driving):
                self.speed_integral = clamp(self.speed_integral + p["kvi"] * error * SPEED_LOOP_EVERY * dt,
                                            p["theta_max"])
            self.lean = clamp(p["kv"] * error + self.speed_integral, p["theta_max"])
        self.speed_phase = (self.speed_phase + 1) % SPEED_LOOP_EVERY

    def carried_away(self, v, driving):
        """Somebody pushes the robot away from its point. The integral waits meanwhile, or it would remember the whole
        way and roll past the point later."""
        p = self.p
        at_limit = not driving and p["kx"] > 0 and p["v_max"] > 0 and abs(self.v_ref) >= p["v_max"]
        moving_away = (v < -CARRIED_AWAY_M_S) if self.v_ref > 0 else (v > CARRIED_AWAY_M_S)
        return at_limit and moving_away

    def angle_loop(self, theta, omega, dt):
        p = self.p
        error = theta - (p["theta_ref"] + self.lean)
        self.angle_integral = clamp(self.angle_integral + p["ki"] * error * dt, p["u_max"])
        u = p["kp"] * error + self.angle_integral + p["kd"] * omega
        return clamp(u, p["u_max"])


class Lqr:
    """The LQR, as in src/controllers/lqr.cpp.

        u = k_th * tilt + k_om * rate + k_x * position + k_v * speed + integral + feedforward

    static_law() is the weighted sum alone. tools/nn_train.py replaces it with the network and leaves the rest.

    Set last_command and v_bat before every step, the gain on the rate depends on them."""

    def __init__(self, params, robot):
        self.p = params
        self.robot = robot
        self.integral = 0.0             # %
        self.x_hold = 0.0               # m: the point where the robot wants to stay
        self.low = None                 # slow parts of the tilt, the rate and the encoder speed
        self.last_command = 0.0         # %: what the motors got at the last step
        self.v_bat = robot.v_bat        # V
        self.pull_smoothed = 0.0        # %
        self.pull_held = 0.0            # %: its size, falls slowly after a push
        self.rate_gain_share = 1.0      # 0: k_om_lo, 1: the full k_om
        self.features = (0.0,) * 5      # tilt, rate, position, speed, rate_gain_share of the last step
        self.static = 0.0               # %: static_law() of the last step
        self.unlimited = 0.0            # %: the command of the last step before the limit

    def rate_gain(self, encoder_speed, dt):
        """k_om for this step. It is high while the motors pull and low while they idle.

        A high gain on the rate catches the robot after a push, but with idle motors it throws the loose gears from side
        to side and they rattle. The pull is the command minus the back-EMF, both in %:

            pull below lqr_load / 2     ->  k_om_lo
            pull above lqr_load         ->  k_om
            in between                  ->  a straight line

        encoder_speed: m/s, without the rotation of the body."""
        p = self.p
        if p["lqr_load"] <= 0 or p["k_om_lo"] <= 0:
            self.pull_smoothed = 0.0
            self.pull_held = 0.0
            self.rate_gain_share = 1.0
            return p["k_om"]
        robot = self.robot
        pull = self.last_command - 100 * robot.back_emf * (encoder_speed / robot.wheel_radius) / self.v_bat
        self.pull_smoothed += (1 - math.exp(-dt / PULL_FILTER_S)) * (pull - self.pull_smoothed)
        size = abs(self.pull_smoothed)
        hold = p["lqr_hold"] / 1000                     # seconds
        self.pull_held = max(size, self.pull_held * math.exp(-dt / hold)) if hold > 0 else size
        half = 0.5 * p["lqr_load"]
        self.rate_gain_share = max(0.0, min(1.0, (self.pull_held - half) / half))
        return p["k_om_lo"] + (p["k_om"] - p["k_om_lo"]) * self.rate_gain_share

    def speed_for_law(self, tilt, rate, encoder_speed, dt):
        """The speed for the k_v term, m/s.

        The encoders are late and sit behind the free play. So only the slow part comes from them, and the quick part
        comes from the motion of the body (Model.momentum()):

            v = slow(v_encoders) + (tc * slow(tilt) - mom_a * (rate - slow(rate))) / mom_b

        slow() is a low-pass filter with the time constant tc = lqr_v_tc."""
        p = self.p
        tc = p["lqr_v_tc"] / 1000                       # seconds
        if tc <= 0 or p["mom_b"] <= 0:
            self.low = None
            return encoder_speed
        if self.low is None:
            self.low = [0.0, rate, encoder_speed]
        gain = 1 - math.exp(-dt / tc)
        for i, value in enumerate((tilt, rate, encoder_speed)):
            self.low[i] += gain * (value - self.low[i])
        mom_a = p["mom_a"] / 1000                       # seconds
        return self.low[2] + (tc * self.low[0] - mom_a * (rate - self.low[1])) / p["mom_b"]

    def static_law(self, features, rate_gain):
        """The weighted sum of the features, %, before the limit."""
        p = self.p
        tilt, rate, position, speed, _ = features
        return p["k_th"] * tilt + rate_gain * rate + p["k_x"] * position + p["k_v"] * speed

    def step(self, theta, omega, v, x, dt, v_ref=0.0, feedforward=0.0):
        """The command of one step, %.

        v: the speed over 40 ms, m/s. While driving, v_ref is the asked speed (m/s) and feedforward (%) is added to the
        command."""
        p = self.p
        radius = self.robot.wheel_radius
        rate_gain = self.rate_gain(v - radius * omega * DEG, dt)
        tilt = theta - p["theta_ref"]
        speed = self.speed_for_law(tilt, omega, v, dt) - v_ref
        position = clamp(x - self.x_hold, p["x_lim"])
        self.features = (tilt, omega, position, speed, self.rate_gain_share)
        self.static = self.static_law(self.features, rate_gain)
        self.integral = clamp(self.integral + p["k_i"] * position * dt, p["u_max"])
        self.unlimited = self.static + self.integral + feedforward
        return clamp(self.unlimited, p["u_max"])


class SensorNoise:
    """White noise on the tilt (deg) and the rate (deg/s), given as standard deviations. The speed gets its share of it,
    because the firmware adds r * omega to the encoders' speed. The same seed gives the same noise."""

    def __init__(self, theta_sd, omega_sd, seed=0):
        self.theta_sd = theta_sd
        self.omega_sd = omega_sd
        self.rng = random.Random(seed)

    def add(self, theta, omega, v, wheel_radius):
        if self.theta_sd > 0 or self.omega_sd > 0:
            rate_noise = self.rng.gauss(0.0, self.omega_sd)
            theta += self.rng.gauss(0.0, self.theta_sd)
            omega += rate_noise
            v += wheel_radius * rate_noise * DEG
        return theta, omega, v


class Sensors:
    """What the controller sees: the tilt and the rate, a few steps late, and the speed and distance by the encoders."""

    def __init__(self, robot, state, window_ms, lqr):
        self.robot = robot
        self.window_ms = window_ms
        self.lqr = lqr                              # the LQR averages its speed over a shorter window
        imu = self.imu(state)
        self.encoders = Encoders(robot, state[4], state[5], imu[0])
        self.late = [imu] * robot.sensor_delay_steps

    def imu(self, state):
        return state[0] / DEG + self.robot.balance_angle, state[1] / DEG

    def read(self, state):
        """Tilt (deg), rate (deg/s), speed (m/s) and distance (m)."""
        self.late.append(self.imu(state))
        theta, omega = self.late.pop(0)
        v = self.encoders.update(state[4], omega, self.window_ms)
        x = self.encoders.distance(state[4], theta)
        if self.lqr:
            v = self.encoders.speed_over(omega, LQR_SPEED_WINDOW_MS)
        return theta, omega, v, x


# One step of simulate(): tilt (deg), rate (deg/s), command (%), the speed that the controller sees (m/s), distance (m)
Row = namedtuple("Row", "theta omega u v x")

# One step of simulate_drive(): time (s), tilt (deg), command (%), true speed (m/s), distance (m), asked speed (m/s)
DriveRow = namedtuple("DriveRow", "t theta u v x v_set")


def simulate(model, controller, state, steps, kick_at, kick_u, kick_steps, v_bat, noise=None):
    """The robot stands and gets a test push: kick_u (%) on top of the command for kick_steps steps from step kick_at.
    Returns a list of Row, without the noise."""
    robot = model.robot
    p = controller.p
    is_lqr = isinstance(controller, Lqr)
    sensors = Sensors(robot, state, p["v_win"], is_lqr)
    rows = []
    command = 0.0
    for k in range(steps):
        theta, omega, v, x = sensors.read(state)
        if is_lqr:
            controller.last_command, controller.v_bat = command, v_bat
        seen = (theta, omega, v) if noise is None else noise.add(theta, omega, v, robot.wheel_radius)
        command = controller.step(*seen, x, robot.dt)
        if kick_at <= k < kick_at + kick_steps:
            command = clamp(command + kick_u, p["u_max"])
        rows.append(Row(theta, omega, command, v, x))
        state = model.advance(state, command, v_bat, robot.dt)
    return rows


def simulate_drive(model, controller, state, plan, v_bat, noise=None):
    """A driver drives. plan: pairs (seconds, asked speed in m/s), one after another. Returns a list of DriveRow.

    As in src/control/teleop.cpp the asked speed changes with drive_acc. The PID cascade gets it in place of the
    position loop. For the LQR the point to hold moves along with the robot, and a feedforward covers the back-EMF. When
    the driver lets go, the robot holds the place where it is."""
    robot = model.robot
    dt = robot.dt
    p = controller.p
    is_lqr = isinstance(controller, Lqr)
    sensors = Sensors(robot, state, p["v_win"], is_lqr)
    ends, total = [], 0.0
    for seconds, asked in plan:
        total += seconds
        ends.append((total, asked))

    v_set, driving, phase, command, rows = 0.0, False, 0, 0.0, []
    for k in range(round(total / dt)):
        t = k * dt
        asked = next((a for end, a in ends if t < end), ends[-1][1])
        theta, omega, v, x = sensors.read(state)

        if phase == 0:
            v_set += clamp(asked - v_set, p["drive_acc"] * SPEED_LOOP_EVERY * dt)
        phase = (phase + 1) % SPEED_LOOP_EVERY
        now_driving = asked != 0 or v_set != 0
        if driving and not now_driving:
            controller.x_hold = x
        driving = now_driving

        seen = (theta, omega, v) if noise is None else noise.add(theta, omega, v, robot.wheel_radius)
        if is_lqr:
            controller.last_command, controller.v_bat = command, v_bat
            if driving:
                controller.x_hold = x
            # % of the battery that the motors need just to turn at the asked speed
            back_emf = 100 * robot.back_emf * (v_set / robot.wheel_radius) / v_bat
            command = controller.step(*seen, x, dt, v_set if driving else 0.0,
                                      p["lqr_vff"] * back_emf if driving else 0.0)
        else:
            command = controller.step(*seen, x, dt, v_set if driving else None)
        rows.append(DriveRow(t, theta, command, robot.wheel_radius * (state[3] + state[1]), x, v_set))
        state = model.advance(state, command, v_bat, dt)
    return rows


# --- Numbers from a simulated run ---

# A test push: how far the body dips (deg, negative), how far it swings to the other side (deg), the time until it stays
# within 0.7 deg (s, None: never), the largest command (%) and how far the robot has moved at the end (m)
PushResult = namedtuple("PushResult", "depth overshoot return_s peak_u x_end")

# Standing still: the spread (standard deviation) of the command (%) and of the rate (deg/s), the share of steps with
# the command at its limit, and how often the command swings about zero (Hz)
RestResult = namedtuple("RestResult", "u_sd omega_sd on_limit frequency")


def push_metrics(rows, kick_at, rest, dt):
    """kick_at: the step of the push. rest: the tilt before it, deg."""
    tilt = [r.theta for r in rows]
    after = tilt[kick_at:]
    first = after[:500]                             # one second
    deepest = first.index(min(first))
    depth = min(first) - rest
    overshoot = max(after[deepest:deepest + 500]) - rest
    # It is back when it stays within 0.7 deg for half a second (250 steps).
    return_s = None
    for i in range(len(after)):
        if all(abs(a - rest) <= 0.7 for a in after[i:i + 250]) and i + 250 <= len(after):
            return_s = i * dt
            break
    peak_u = max(abs(r.u) for r in rows[kick_at:])
    x_end = rows[-1].x - rows[kick_at].x
    return PushResult(depth, overshoot, return_s, peak_u, x_end)


def rest_metrics(model, controller, v_bat, seconds=8.0, noise=None):
    """Lets the robot stand for a while after a small push (20 % for 50 ms) and measures the second half.

    This shows what a test push does not: with too much gain on the rate the loose gears rattle without end, and the
    command swings by tens of percent about 20 times a second."""
    robot = model.robot
    u_max = controller.p["u_max"]
    state = model.state(0.0, 0.0, 0.0, -1.0)
    rows = simulate(model, controller, list(state), round(seconds / robot.dt), 100, 20, 25, v_bat, noise)
    tail = rows[len(rows) // 2:]
    u = [r.u for r in tail]
    flips = sum(1 for a, b in zip(u, u[1:]) if a * b < 0)
    on_limit = sum(1 for a in u if abs(a) >= u_max - 0.5) / len(u)
    return RestResult(statistics.pstdev(u), statistics.pstdev(r.omega for r in tail), on_limit,
                      flips / (len(u) * robot.dt) / 2)


def drive_metrics(rows, start, release, v_asked, dt):
    """A drive at v_asked (m/s) between the times start and release (s). Returns a dictionary:

        steady      mean speed over the last 2 s of the drive, m/s
        u           mean command over the same 2 s, %
        reached     time to 90 % of the asked speed, s (None: never)
        lean        the largest lean in the first 2.5 s, deg
        peak        the largest command in the first 2.5 s, %
        top         the highest speed in the first 2.5 s, m/s
        stop_s      time from the release until the robot is slower than 3 cm/s for 0.2 s, s (None: never)
        stop_m      how far it rolls in that time, m
        back_m      how far it rolls back after the stop, m (negative)"""
    sign = 1.0 if v_asked >= 0 else -1.0
    t = [r.t for r in rows]
    v = [sign * r.v for r in rows]
    x = [sign * r.x for r in rows]
    i0 = next(i for i, a in enumerate(t) if a >= start)
    i1 = next(i for i, a in enumerate(t) if a >= release)
    last = range(i1 - round(2.0 / dt), i1)
    first = range(i0, min(i1, i0 + round(2.5 / dt)))
    still = round(0.2 / dt)
    stop = next((i for i in range(i1, len(rows) - still) if all(abs(a) < 0.03 for a in v[i:i + still])), None)
    return {"steady": statistics.mean(v[i] for i in last),
            "u": statistics.mean(sign * rows[i].u for i in last),
            "reached": next((t[i] - start for i in range(i0, i1) if v[i] >= 0.9 * abs(v_asked)), None),
            "lean": max(sign * (rows[i].theta - rows[i0].theta) for i in first),
            "peak": max(abs(rows[i].u) for i in first),
            "top": max(v[i] for i in first),
            "stop_s": None if stop is None else t[stop] - release,
            "stop_m": None if stop is None else x[stop] - x[i1],
            "back_m": None if stop is None else min(x[i] - x[stop] for i in range(stop, len(rows)))}
