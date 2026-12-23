"""ISO 7401 transient response of the single-track car, with the suspension's compliance steer.

ISO 7401 judges a car's lateral transient response with two inputs: a step steer (a fast ramp of road-wheel steer
held constant) and a sine sweep, read as the frequency response of yaw rate to steer. Response time and overshoot
trade against each other, so they are reported together, with the gain and phase of the sweep.

The car is steering_response.SingleTrack: lateral velocity v, yaw rate r and the two axle forces, each building
over the tyre relaxation length (time constant sigma / V). The front axle force steers the wheels back by
e_f rad per N (understeer positive):

    m (dv/dt + V r) = Fyf + Fyr
    Iz dr/dt        = a Fyf - b Fyr
    tau dFyf/dt     = Cf (delta - e_f Fyf - (v + a r) / V) - Fyf
    tau dFyr/dt     = Cr (-(v - b r) / V) - Fyr          tau = sigma / V

``compliance_steer`` reads e_f from a CompliantCorner (suspension/compliance.py): the toe the front corner's links
and joints allow per newton of lateral force at the contact patch. Steady state is the textbook one with the front
cornering stiffness reduced to Cf / (1 + Cf e_f): understeer gradient K = (m / L) (b / Cf_eff - a / Cr) and yaw gain
r / delta = V / (L + K V^2).

Metrics (ISO 7401 definitions, on yaw rate): t0 is when the steer reaches 50 % of its final value; the response
time is from t0 until yaw rate first reaches 90 % of its steady value; the peak response time is from t0 to the yaw
rate peak; the overshoot is the peak above the steady value, in percent of it. The sweep gives the gain (relative to
steady state) and phase lag at 1 Hz and the frequency and height of any resonant peak.

Scope: linear, small angles, constant speed, rigid steering column; front compliance steer only. It compares
designs and shows what compliance does to the response; a measured step steer is what confirms it.
Units: SI (m, s, N, rad) inside; angles reported in degrees, gradients in deg/g.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, replace

import numpy as np
from scipy.linalg import expm

from .steering_response import SingleTrack

G0 = 9.81


MIN_OVERSHOOT_PCT = 0.01       # an overshoot this small (percent) or smaller is reported as none


def _check(car: SingleTrack) -> None:
    if car.speed_ms <= 0 or car.sigma_m <= 0 or car.mass_kg <= 0:
        raise ValueError("speed, relaxation length and mass must be positive")
    if 1.0 + car.cf_n_per_rad * car.e_f_rad_per_n <= 0:
        raise ValueError("compliance steer this large reverses the front axle: Cf * e_f must be above -1")


def state_matrices(car: SingleTrack) -> tuple[np.ndarray, np.ndarray]:
    """(A, B) of x' = A x + B delta, states [v (m/s), r (rad/s), Fyf (N), Fyr (N)], delta in rad."""
    _check(car)
    m, a, b, iz, V = car.mass_kg, car.a_m, car.b_m, car.iz, car.speed_ms
    cf, cr, ef, tau = car.cf_n_per_rad, car.cr_n_per_rad, car.e_f_rad_per_n, car.sigma_m / car.speed_ms
    A = np.array([
        [0.0, -V, 1.0 / m, 1.0 / m],
        [0.0, 0.0, a / iz, -b / iz],
        [-cf / (V * tau), -cf * a / (V * tau), -(1.0 + cf * ef) / tau, 0.0],
        [-cr / (V * tau), cr * b / (V * tau), 0.0, -1.0 / tau],
    ])
    B = np.array([0.0, 0.0, cf / tau, 0.0])
    return A, B


def frequency_response(car: SingleTrack, f_hz) -> dict:
    """Complex yaw rate and lateral acceleration per radian of steer at each frequency (Hz): r/delta in 1/s,
    a_y/delta in (m/s^2)/rad."""
    A, B = state_matrices(car)
    f = np.atleast_1d(f_hz)
    out_r, out_ay = np.empty(len(f), complex), np.empty(len(f), complex)
    for i, fi in enumerate(f):
        x = np.linalg.solve(1j * 2.0 * math.pi * fi * np.eye(4) - A, B)
        out_r[i], out_ay[i] = x[1], (x[2] + x[3]) / car.mass_kg
    return {"f_hz": f, "yaw_rate": out_r, "lateral_accel": out_ay}


def steady_state(car: SingleTrack) -> dict:
    """Steady-state yaw gain (1/s per rad), understeer gradient (rad per m/s^2 and deg/g), effective front
    cornering stiffness (N/rad) and the speed's characteristic or critical speed (m/s, None if neutral)."""
    _check(car)
    m, a, b, V = car.mass_kg, car.a_m, car.b_m, car.speed_ms
    L = a + b
    cf_eff = car.cf_n_per_rad / (1.0 + car.cf_n_per_rad * car.e_f_rad_per_n)
    k = m / L * (b / cf_eff - a / car.cr_n_per_rad)
    gain = V / (L + k * V * V)
    char = math.sqrt(L / abs(k)) if k != 0 else None
    return {"yaw_gain_per_s": gain, "understeer_rad_per_ms2": k, "understeer_deg_per_g": math.degrees(k) * G0,
            "cf_eff_n_per_rad": cf_eff, "characteristic_speed_ms": char}


def iso_step_metrics(t, r, r_ss: float, t0: float) -> dict:
    """ISO 7401 step metrics from a yaw-rate time history (s, rad/s): response time and peak response time in s
    from t0 (50 % steer), overshoot in percent of the steady value r_ss (rad/s). Peak time is None with no overshoot."""
    t, r = np.asarray(t), np.asarray(r)
    if r_ss <= 0:
        raise ValueError("the steady yaw rate must be positive (steer to the left, positive)")
    target = 0.9 * r_ss
    above = np.nonzero(r >= target)[0]  # pragma: no mutate (> and >= interpolate to the same time)
    if len(above) == 0:
        raise ValueError("yaw rate never reached 90 % of its steady value: lengthen the run")
    i = int(above[0])
    t90 = t[i] if i == 0 else t[i - 1] + (target - r[i - 1]) * (t[i] - t[i - 1]) / (r[i] - r[i - 1])
    j = int(np.argmax(r))
    overshoot = 100.0 * (r[j] - r_ss) / r_ss
    peaked = overshoot > MIN_OVERSHOOT_PCT and j < len(r) - 1  # a maximum at the end is still rising, not a peak
    return {"response_time_s": float(t90 - t0), "peak_time_s": float(t[j] - t0) if peaked else None,
            "overshoot_pct": float(overshoot) if peaked else 0.0}


@dataclass
class StepSteer:
    """A step steer run: histories and ISO 7401 metrics."""
    t_s: np.ndarray
    delta_rad: np.ndarray
    yaw_rate_rad_s: np.ndarray
    lateral_accel_ms2: np.ndarray
    steady_yaw_rate_rad_s: float
    response_time_s: float
    peak_time_s: float | None
    overshoot_pct: float


def step_steer(car: SingleTrack, delta_deg: float = 1.0, ramp_s: float = 0.1, t_end_s: float = 3.0,
               dt_s: float = 0.001) -> StepSteer:
    """Road-wheel steer ramped linearly to delta_deg (deg) over ramp_s (s) and held; exact for the linear car
    (matrix exponential with the steer as a state). Times in s."""
    if delta_deg <= 0 or ramp_s <= 0 or dt_s <= 0 or t_end_s <= ramp_s:
        raise ValueError("steer and times must be positive, with the run longer than the ramp")
    A, B = state_matrices(car)
    d0 = math.radians(delta_deg)
    M = np.zeros((6, 6))                                   # z = [x (4), delta, u]; delta' = u
    M[:4, :4], M[:4, 4], M[4, 5] = A, B, 1.0
    step = expm(M * dt_s)
    n = int(round(t_end_s / dt_s)) + 1
    t = np.arange(n) * dt_s
    z = np.zeros(6)
    z[5] = d0 / ramp_s
    hist = np.empty((n, 5))
    hist[0] = z[:5]
    n_ramp = int(ramp_s / dt_s + 1e-9)  # pragma: no mutate (whole steps in the ramp; 1e-9 only absorbs rounding)
    rest = ramp_s - n_ramp * dt_s                          # the ramp's last part, inside the next step
    for k in range(1, n):
        if k == n_ramp + 1:
            z = expm(M * rest) @ z
            z[5] = 0.0
            z = expm(M * (dt_s - rest)) @ z
        else:
            z = step @ z
        if k > n_ramp:
            z[4] = d0                                      # held: no rounding drift
        hist[k] = z[:5]
    r = hist[:, 1]
    r_ss = steady_state(car)["yaw_gain_per_s"] * d0
    m = iso_step_metrics(t, r, r_ss, ramp_s / 2.0)
    return StepSteer(t_s=t, delta_rad=hist[:, 4], yaw_rate_rad_s=r,
                     lateral_accel_ms2=(hist[:, 2] + hist[:, 3]) / car.mass_kg,
                     steady_yaw_rate_rad_s=r_ss, response_time_s=m["response_time_s"],
                     peak_time_s=m["peak_time_s"], overshoot_pct=m["overshoot_pct"])


def sweep_metrics(car: SingleTrack, f_max_hz: float = 4.0, n: int = 400) -> dict:
    """Sine-sweep (frequency response) metrics of yaw rate: gain at 1 Hz relative to steady state (dimensionless),
    phase lag at 1 Hz (deg), and the resonant frequency (Hz) and peak gain ratio (dimensionless), None if the gain
    never rises above steady state."""
    if f_max_hz <= 1.0 or n < 10:
        raise ValueError("sweep to above 1 Hz with at least 10 points")
    f = np.linspace(f_max_hz / n, f_max_hz, n)
    h = frequency_response(car, np.concatenate([[1.0], f]))["yaw_rate"]
    g0 = steady_state(car)["yaw_gain_per_s"]
    ratio = np.abs(h[1:]) / g0
    j = int(np.argmax(ratio))
    peak = ratio[j] > 1.0 + 1e-6 and 0 < j < n - 1  # a peak at either end of the sweep is not a resonance
    return {"gain_ratio_1hz": float(abs(h[0]) / g0), "phase_lag_1hz_deg": float(-math.degrees(np.angle(h[0]))),
            "resonance_hz": float(f[j]) if peak else None, "peak_gain_ratio": float(ratio[j]) if peak else None}


def sweep_curves(car: SingleTrack, f_max_hz: float = 4.0, n: int = 400) -> dict:
    """Yaw-rate gain relative to steady state (dimensionless) and phase lag (deg) at n frequencies up to f_max_hz
    (Hz), for plotting the sweep. The lag stays below 180 deg: yaw rate is two orders behind the steer at most."""
    if f_max_hz <= 0 or n < 2:
        raise ValueError("sweep to a positive frequency with at least 2 points")
    f = np.linspace(f_max_hz / n, f_max_hz, n)
    h = frequency_response(car, f)["yaw_rate"]
    return {"f_hz": f, "gain_ratio": np.abs(h) / steady_state(car)["yaw_gain_per_s"],
            "phase_lag_deg": -np.degrees(np.angle(h))}


def deg_per_kn(e_f_rad_per_n: float) -> float:
    """Compliance steer from rad per N to degrees of road-wheel steer per kN of axle side force."""
    return math.degrees(e_f_rad_per_n) * 1000.0


def rad_per_n(e_f_deg_per_kn: float) -> float:
    """Compliance steer from degrees of road-wheel steer per kN of axle side force to rad per N."""
    return math.radians(e_f_deg_per_kn) / 1000.0


def static_front_corner_load(car: SingleTrack) -> float:
    """Static vertical load on one front wheel (N) from the car's mass (kg) and CG position (m)."""
    return car.mass_kg * 9.81 * car.b_m / (car.a_m + car.b_m) / 2.0


def compliance_steer(corner, fz_n: float, dfy_n: float = 250.0) -> float:
    """Front axle compliance steer e_f (rad per N of axle lateral force, understeer positive) from a CompliantCorner.

    The corner is the RIGHT front (y outboard, toe-out positive). In a left turn the tyre forces point left: inboard
    on the right wheel, outboard on the left. With linear compliance both wheels then steer the same way, by the right
    corner's toe-in per newton inboard, and each wheel carries half the axle force, so
    e_f = -(1/2) d(toe-out)/d(Fy outboard), by central difference about Fy = 0 at the vertical load fz_n (N).
    """
    from .loadpath import WheelLoad
    if fz_n <= 0 or dfy_n <= 0:
        raise ValueError("vertical load and force step must be positive, N")
    plus = corner.solve(WheelLoad(Fy=dfy_n, Fz=fz_n))
    minus = corner.solve(WheelLoad(Fy=-dfy_n, Fz=fz_n))
    if not (plus.converged and minus.converged):
        raise ValueError("the compliance solve did not converge at this load")
    dtoe = math.radians(plus.compliance_toe - minus.compliance_toe) / (2.0 * dfy_n)
    return -0.5 * dtoe


def compare(car: SingleTrack, e_f_rad_per_n: float, **step_kw) -> dict:
    """Step and sweep metrics without and with front compliance steer e_f (rad/N): one row each, same car."""
    rows = {}
    for name, ef in (("rigid", 0.0), ("compliant", e_f_rad_per_n)):
        c = replace(car, e_f_rad_per_n=ef)               # stiction is not in this linear model
        s = step_steer(c, **step_kw)
        rows[name] = {"e_f_rad_per_n": ef, "understeer_deg_per_g": steady_state(c)["understeer_deg_per_g"],
                      "yaw_gain_per_s": steady_state(c)["yaw_gain_per_s"], "response_time_s": s.response_time_s,
                      "peak_time_s": s.peak_time_s, "overshoot_pct": s.overshoot_pct, **sweep_metrics(c)}
    return rows


_COLUMNS = (("Understeer (deg/g)", "understeer_deg_per_g", 1.0, 3), ("Yaw gain (1/s)", "yaw_gain_per_s", 1.0, 2),
            ("Response time (ms)", "response_time_s", 1000.0, 0), ("Peak time (ms)", "peak_time_s", 1000.0, 0),
            ("Overshoot (%)", "overshoot_pct", 1.0, 1), ("1 Hz gain ratio", "gain_ratio_1hz", 1.0, 3),
            ("1 Hz phase lag (deg)", "phase_lag_1hz_deg", 1.0, 1), ("Resonance (Hz)", "resonance_hz", 1.0, 2))


def compare_signs(car: SingleTrack, e_f_rad_per_n: float, **step_kw) -> dict:
    """Rigid, compliance understeer (+|e_f|) and compliance oversteer (-|e_f|) rows for the same car, e_f in rad/N:
    the published three-way comparison."""
    e = abs(e_f_rad_per_n)
    plus, minus = compare(car, e, **step_kw), compare(car, -e, **step_kw)
    return {"rigid": plus["rigid"], "compliance understeer": plus["compliant"],
            "compliance oversteer": minus["compliant"]}


def table(rows: dict) -> dict:
    """Each row as display columns, in order (times in ms, gradient deg/g, phase deg, frequency Hz), rounded as
    shown (whole milliseconds as integers); None where there is no peak or resonance."""
    out = {"Case": [n[:1].upper() + n[1:] for n in rows]}
    for label, key, scale, digits in _COLUMNS:
        out[label] = [None if r[key] is None else round(r[key] * scale, digits or None) for r in rows.values()]
    return out


def inputs_table(car: SingleTrack, e_f_deg_per_kn: float, delta_deg: float, ramp_s: float) -> dict:
    """The inputs a run was made with, as display rows (speed m/s, mass kg, lengths m, inertia kg m^2, stiffness
    N/rad, compliance steer deg/kN, steer deg, ramp s), so a report can be reproduced from what it prints."""
    rows = (("Speed (m/s)", car.speed_ms), ("Mass (kg)", car.mass_kg), ("CG to front axle (m)", car.a_m),
            ("CG to rear axle (m)", car.b_m), ("Yaw inertia (kg·m²)", car.iz),
            ("Front axle cornering stiffness (N/rad)", car.cf_n_per_rad),
            ("Rear axle cornering stiffness (N/rad)", car.cr_n_per_rad), ("Tyre relaxation length (m)", car.sigma_m),
            ("Front compliance steer (deg/kN, + understeer)", e_f_deg_per_kn), ("Step steer (deg, road wheel)", delta_deg),
            ("Steer ramp time (s)", ramp_s))
    return {"Input": [r[0] for r in rows], "Value": [float(r[1]) for r in rows]}


def summary(rows: dict) -> str:
    """The rigid and compliant cases side by side, in one line each (times s, gradient deg/g, phase deg)."""
    lines = []
    for name in ("rigid", "compliant"):
        r = rows[name]
        peak = "no overshoot" if r["peak_time_s"] is None else f"peak at {r['peak_time_s']:.3f} s"
        lines.append(f"{name}: understeer {r['understeer_deg_per_g']:.3f} deg/g, yaw gain {r['yaw_gain_per_s']:.3f}/s, "
                     f"response time {r['response_time_s']:.3f} s, {peak}, overshoot {r['overshoot_pct']:.1f} %, "
                     f"1 Hz gain {r['gain_ratio_1hz']:.3f} and phase lag {r['phase_lag_1hz_deg']:.1f} deg")
    return "\n".join(lines)
