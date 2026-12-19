# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""Braking in a turn on a two-track car whose wheels toe under load (ISO 7975 style).

The single-track model in iso7401.py lumps each axle into one tyre and folds compliance steer into an effective
cornering stiffness. That cannot show what happens when the rear wheels toe out under braking, how the loaded outer
wheel and the unloaded inner wheel differ, or what compliance does near the grip limit. This model keeps all four:

    * each wheel has its own slip angle, its own vertical load (static, plus lateral and longitudinal load transfer
      from the moment's accelerations) and its own MF5.2 lateral force, built up over the relaxation length;
    * each wheel's toe changes with its own forces: toe-out per newton of outboard lateral force (c_y) and per newton
      of braking force (c_x), front and rear. The toe goes straight into the slip angle that enters the tyre model,
      so there is no effective cornering stiffness anywhere;
    * braking force is shared by the brake bias, half to each wheel of an axle, and limits the lateral force through
      a friction ellipse.

The manoeuvre: from straight running, the steer ramps to a fixed road-wheel angle; once the car has settled in the
turn, the brakes come on to a fixed deceleration force and the steer is held. The yaw rate after braking, against
the yaw rate before it, says whether the car tightens into the turn (rear stepping out) or runs wide.

Signs: x forward, y left, yaw positive to the left; a left turn has positive steer, yaw rate and lateral force.
Toe-out is positive: on a left wheel it steers left, on a right wheel it steers right. With c_x > 0 the wheels toe
out under braking; with c_y < 0 at the front or c_y > 0 at the rear, the outer wheel's toe adds understeer.

Scope: planar (no roll or pitch dynamics: load transfer is quasi-static), constant friction ellipse, no aligning
torque, no camber change, brake force set directly (no pressure, pad or lock-up model), linear compliance.
SI units inside (m, kg, s, N, rad); toe compliances are given in rad per N.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field, replace

G0 = 9.80665
#  Wheels in order: front left, front right, rear left, rear right.
WHEELS = ("FL", "FR", "RL", "RR")


@dataclass
class TwoTrack:
    """A two-track car. Lengths m, mass kg, inertia kg·m², speed m/s, compliances rad per N (toe-out positive)."""
    mass_kg: float = 300.0
    a_m: float = 0.8476                 # CG to front axle
    b_m: float = 0.7824                 # CG to rear axle
    track_f_m: float = 1.20
    track_r_m: float = 1.18
    cg_height_m: float = 0.28
    iz_kgm2: float = 198.948672
    front_roll_share: float = 0.5       # front axle's share of the lateral load transfer
    sigma_m: float = 0.47               # tyre relaxation length
    mu_x: float = 1.6                   # longitudinal friction coefficient for the friction ellipse
    brake_bias_front: float = 0.65      # front share of the braking force
    toe_f_rad: float = 0.0              # static toe-out per wheel
    toe_r_rad: float = 0.0
    cy_f: float = 0.0                   # toe-out per N of outboard lateral force, per wheel
    cy_r: float = 0.0
    cx_f: float = 0.0                   # toe-out per N of braking force, per wheel
    cx_r: float = 0.0
    tire: object = field(default=None, repr=False)

    def __post_init__(self) -> None:
        if not (self.mass_kg > 0 and self.a_m > 0 and self.b_m > 0 and self.iz_kgm2 > 0 and self.sigma_m > 0
                and self.track_f_m > 0 and self.track_r_m > 0 and self.mu_x > 0):
            raise ValueError("mass, lengths, tracks, inertia, relaxation length and mu_x must be positive")
        if not (0.0 <= self.front_roll_share <= 1.0 and 0.0 <= self.brake_bias_front <= 1.0):
            raise ValueError("front_roll_share and brake_bias_front are fractions between 0 and 1")
        if self.tire is None:
            from .tiremodel import default_tire
            self.tire = default_tire()

    @property
    def wheelbase_m(self) -> float:
        """Wheelbase (m)."""
        return self.a_m + self.b_m

    def positions(self) -> tuple:
        """(x, y) of each wheel from the CG, m, in WHEELS order."""
        hf, hr = self.track_f_m / 2.0, self.track_r_m / 2.0
        return ((self.a_m, hf), (self.a_m, -hf), (-self.b_m, hr), (-self.b_m, -hr))


def lateral_force(car: TwoTrack, alpha: float, fz: float) -> float:
    """Pure lateral force (N, positive along the wheel's +y) at slip angle alpha (rad) and load fz (N).

    The tyre model is SAE-signed, so the sign flips; its odd part only is used, so a left and a right wheel at mirror
    slip give mirror forces (the fitted offsets belong to one side of the car).
    """
    return -0.5 * (float(car.tire.fy(alpha, fz)) - float(car.tire.fy(-alpha, fz)))


def wheel_loads(car: TwoTrack, ax: float, ay: float) -> list:
    """Vertical load (N) on each wheel, WHEELS order, at body accelerations ax and ay (m/s², forward and left).

    Quasi-static transfer: braking moves m·|ax|·h/L to the front; cornering moves m·ay·h onto the outer wheels,
    split between the axles by front_roll_share. A wheel is never left below 1 N.
    """
    m, h, L = car.mass_kg, car.cg_height_m, car.wheelbase_m
    f_static, r_static = m * G0 * car.b_m / L / 2.0, m * G0 * car.a_m / L / 2.0
    dlong = -m * ax * h / L / 2.0
    dlat_f = m * ay * h * car.front_roll_share / car.track_f_m
    dlat_r = m * ay * h * (1.0 - car.front_roll_share) / car.track_r_m
    loads = (f_static + dlong - dlat_f, f_static + dlong + dlat_f, r_static - dlong - dlat_r, r_static - dlong + dlat_r)
    return [max(fz, 1.0) for fz in loads]


def _inputs(t: float, steer_rad: float, steer_ramp_s: float, brake_n: float, brake_at_s: float,
            brake_ramp_s: float) -> tuple:
    """Road-wheel steer (rad) and total braking force (N) at time t (s): two linear ramps."""
    steer = steer_rad * min(t / steer_ramp_s, 1.0)
    brake = brake_n * min(max(t - brake_at_s, 0.0) / brake_ramp_s, 1.0)
    return steer, brake


def _derivatives(car: TwoTrack, x: list, steer: float, brake: float) -> tuple:
    """State derivatives and the moment's outputs. x = [u, v, r, Fy_FL, Fy_FR, Fy_RL, Fy_RR] (m/s, m/s, rad/s, N)."""
    u, v, r = x[0], x[1], x[2]
    fy = x[3:]
    pos = car.positions()
    fb_f, fb_r = brake * car.brake_bias_front / 2.0, brake * (1.0 - car.brake_bias_front) / 2.0
    fx = (-fb_f, -fb_f, -fb_r, -fb_r)
    side = (1.0, -1.0, 1.0, -1.0)
    front = (True, True, False, False)
    deltas, X, Y, N = [], 0.0, 0.0, 0.0
    for i in range(4):
        toe0, cy, cx, d0 = ((car.toe_f_rad, car.cy_f, car.cx_f, steer) if front[i]
                            else (car.toe_r_rad, car.cy_r, car.cx_r, 0.0))
        toe = toe0 + cy * fy[i] * side[i] + cx * (-fx[i])  # pragma: no mutate (side is +-1: * and / agree)
        delta = d0 + side[i] * toe
        deltas.append(delta)
        c, s = math.cos(delta), math.sin(delta)
        bx, by = fx[i] * c - fy[i] * s, fx[i] * s + fy[i] * c
        X, Y = X + bx, Y + by
        N += pos[i][0] * by - pos[i][1] * bx
    ax, ay = X / car.mass_kg, Y / car.mass_kg
    loads = wheel_loads(car, ax, ay)
    dfy, alphas = [], []
    for i in range(4):
        vx, vy = u - r * pos[i][1], v + r * pos[i][0]
        alpha = deltas[i] - math.atan2(vy, vx)
        alphas.append(alpha)
        use = min(abs(fx[i]) / (car.mu_x * loads[i]), 1.0)
        target = lateral_force(car, alpha, loads[i]) * math.sqrt(1.0 - use * use)
        dfy.append((target - fy[i]) * max(vx, 1.0) / car.sigma_m)
    dx = [X / car.mass_kg + r * v, Y / car.mass_kg - r * u, N / car.iz_kgm2] + dfy
    return dx, {"ax": ax, "ay": ay, "loads": loads, "alphas": alphas, "deltas": deltas}


def simulate(car: TwoTrack, speed_ms: float = 15.0, steer_deg: float = 2.5, brake_g: float = 0.5,
             brake_at_s: float = 2.5, t_end_s: float = 4.0, steer_ramp_s: float = 0.4, brake_ramp_s: float = 0.15,
             dt_s: float = 0.002) -> dict:
    """Run the manoeuvre (fixed-step RK4) and return time histories, SI and degrees as named.

    speed_ms: entry speed (m/s). steer_deg: road-wheel steer held after the ramp (deg). brake_g: braking force as a
    fraction of the car's weight (0 for none). brake_at_s, t_end_s, steer_ramp_s, brake_ramp_s, dt_s: times (s).
    """
    if not (speed_ms > 0 and dt_s > 0 and t_end_s > 0 and steer_ramp_s > 0 and brake_ramp_s > 0 and brake_g >= 0):
        raise ValueError("speed, times and ramps must be positive and brake_g not negative")
    steer = math.radians(steer_deg)
    brake_n = brake_g * car.mass_kg * G0
    x = [speed_ms, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    n = int(round(t_end_s / dt_s))
    hist = {k: [] for k in ("t", "u", "v", "r", "ax", "ay", "beta_deg", "brake_n", "loads", "deltas_deg", "alphas_deg")}

    def _rate(t, state):  # state derivatives at time t (s), SI units
        return _derivatives(car, state, *_inputs(t, steer, steer_ramp_s, brake_n, brake_at_s, brake_ramp_s))[0]

    for k in range(n + 1):  # pragma: no mutate (the loop leaves through the break at k == n)
        t = k * dt_s
        st, br = _inputs(t, steer, steer_ramp_s, brake_n, brake_at_s, brake_ramp_s)
        _, out = _derivatives(car, x, st, br)
        hist["t"].append(t)
        hist["u"].append(x[0])
        hist["v"].append(x[1])
        hist["r"].append(x[2])
        hist["ax"].append(out["ax"])
        hist["ay"].append(out["ay"])
        hist["beta_deg"].append(math.degrees(math.atan2(x[1], x[0])))
        hist["brake_n"].append(br)
        hist["loads"].append(out["loads"])
        hist["deltas_deg"].append([math.degrees(d) for d in out["deltas"]])
        hist["alphas_deg"].append([math.degrees(a) for a in out["alphas"]])
        if k == n:
            break
        k1 = _rate(t, x)
        k2 = _rate(t + dt_s / 2.0, [xi + dt_s / 2.0 * ki for xi, ki in zip(x, k1)])
        k3 = _rate(t + dt_s / 2.0, [xi + dt_s / 2.0 * ki for xi, ki in zip(x, k2)])
        k4 = _rate(t + dt_s, [xi + dt_s * ki for xi, ki in zip(x, k3)])
        x = [xi + dt_s / 6.0 * (a + 2.0 * b + 2.0 * c + d) for xi, a, b, c, d in zip(x, k1, k2, k3, k4)]
        if not all(abs(q) < 1e6 for q in x):         # a lateral force past a meganewton, or not finite: diverged
            raise ValueError("the run did not stay finite: the time step is too long for this relaxation length "
                             "and speed (keep dt_s below sigma_m / speed_ms)")
    hist["brake_at_s"] = brake_at_s
    return hist


def _at(hist: dict, t_s: float) -> int:
    """Index of the first sample at or after t_s (s), or the last sample."""
    for i, t in enumerate(hist["t"]):
        if t >= t_s - 1e-9:  # pragma: no mutate (>= and > differ only at t exactly t_s - 1e-9)
            return i
    return len(hist["t"]) - 1


def metrics(hist: dict, window_s: float = 1.0) -> dict:
    """What braking did to the turn, from a simulate() run (yaw rates in deg/s, accelerations in g).

    At brake onset (t0) and window_s later (t1): yaw rate, lateral acceleration, speed. The yaw-rate ratio r1/r0
    and the path-curvature ratio (r/u)1/(r/u)0 above 1 mean the car tightened into the turn under braking. The
    peak tail-out slip (deg) is the largest body slip angle with the tail outside the turn between t0 and t1: the
    rear stepping out. (As the car slows, the body slip turns the other way on its own, towards b/R.)
    """
    i0 = _at(hist, hist["brake_at_s"])
    i1 = _at(hist, hist["brake_at_s"] + window_s)
    r0, r1, u0, u1 = hist["r"][i0], hist["r"][i1], hist["u"][i0], hist["u"][i1]
    turn = 1.0 if r0 >= 0 else -1.0
    tail_out = [-turn * b for b in hist["beta_deg"][i0:i1 + 1]]
    return {"yaw_rate_0_deg_s": math.degrees(r0), "yaw_rate_1_deg_s": math.degrees(r1),
            "yaw_rate_ratio": r1 / r0 if r0 else None,
            "curvature_ratio": (r1 / u1) / (r0 / u0) if r0 else None,
            "ay_0_g": hist["ay"][i0] / G0, "ay_1_g": hist["ay"][i1] / G0,
            "speed_0_ms": u0, "speed_1_ms": u1, "peak_tail_out_deg": max(max(tail_out), 0.0)}


def compare(car: TwoTrack, **run_kw) -> dict:
    """The same manoeuvre rigid (every compliance and static toe zero) and as given: {"rigid": metrics,
    "compliant": metrics}, yaw rates in deg/s and accelerations in g as metrics() gives them."""
    rigid = replace(car, toe_f_rad=0.0, toe_r_rad=0.0, cy_f=0.0, cy_r=0.0, cx_f=0.0, cx_r=0.0)
    return {"rigid": metrics(simulate(rigid, **run_kw)), "compliant": metrics(simulate(car, **run_kw))}


def deg_per_kn(rad_per_n: float) -> float:
    """rad per N to deg per kN."""
    return math.degrees(rad_per_n) * 1000.0


def rad_per_n(deg_per_kn_: float) -> float:
    """deg per kN to rad per N."""
    return math.radians(deg_per_kn_) / 1000.0


#  Display columns for the panel and the report: (label, metrics key, decimals).
_COLUMNS = (("Lateral acceleration before braking (g)", "ay_0_g", 3),
            ("Yaw rate before braking (deg/s)", "yaw_rate_0_deg_s", 2),
            ("Yaw rate 1 s after (deg/s)", "yaw_rate_1_deg_s", 2),
            ("Yaw rate ratio (after / before)", "yaw_rate_ratio", 3),
            ("Path curvature ratio (after / before)", "curvature_ratio", 3),
            ("Peak tail-out slip (deg)", "peak_tail_out_deg", 3),
            ("Speed 1 s after (m/s)", "speed_1_ms", 2))


def table(rows: dict) -> dict:
    """The metrics of each case as display rows: {"Metric": [labels], case name: [values]}, rounded, None kept.
    Units are in the labels: g, deg/s, deg and m/s."""
    out = {"Metric": [label for label, _, _ in _COLUMNS]}
    for name, m in rows.items():
        out[name[:1].upper() + name[1:]] = [None if m[key] is None else round(m[key], digits)
                                            for _, key, digits in _COLUMNS]
    return out


def inputs_table(car: TwoTrack, speed_ms: float, steer_deg: float, brake_g: float) -> dict:
    """Every input of a run, as {"Input": [...], "Value": [...]}: SI and degrees as labelled, compliances in deg/kN."""
    rows = (("Speed (m/s)", speed_ms), ("Steer (deg, road wheel)", steer_deg), ("Braking (g)", brake_g),
            ("Mass (kg)", car.mass_kg), ("CG to front axle (m)", car.a_m), ("CG to rear axle (m)", car.b_m),
            ("Front track (m)", car.track_f_m), ("Rear track (m)", car.track_r_m),
            ("CG height (m)", car.cg_height_m), ("Yaw inertia (kg·m²)", car.iz_kgm2),
            ("Front share of lateral load transfer", car.front_roll_share),
            ("Brake bias (front share)", car.brake_bias_front), ("Tyre relaxation length (m)", car.sigma_m),
            ("Friction ellipse mu_x", car.mu_x),
            ("Front toe-out per kN of braking (deg/kN)", deg_per_kn(car.cx_f)),
            ("Rear toe-out per kN of braking (deg/kN)", deg_per_kn(car.cx_r)),
            ("Front toe-out per kN of outboard side force (deg/kN)", deg_per_kn(car.cy_f)),
            ("Rear toe-out per kN of outboard side force (deg/kN)", deg_per_kn(car.cy_r)))
    return {"Input": [k for k, _ in rows], "Value": [round(float(v), 6) for _, v in rows]}
