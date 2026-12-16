"""Rotor temperature over a logged session, as an IR sensor would read it.

A team logs time, speed and front brake pressure on a session; this turns that log into the heat entering each
rotor, integrates each rotor's temperature, and converts the result into what a fixed-emissivity IR sensor reports.
It is written for blind comparisons: everything except the logged trace is fixed beforehand, so the temperatures the
team held back can be scored against it.

Heat in. While the front pressure is above the brake-on level, the brakes carry the deceleration the speed trace
shows, less aerodynamic drag, rolling resistance and an assumed engine-braking share:

    F_brake = m·(−dv/dt) − ½·ρ·CdA·v² − Crr·m·g − m·g·engine_brake_g      (never below zero)

The front axle takes ``front_bias`` of it and the rear the rest, split equally between the two rotors on an axle;
``heat_to_rotor`` of the friction heat goes into the rotor, the rest into the pads. Brake-on is when the front
pressure is above its idle level (5th percentile) plus ``pressure_on_fraction`` of the way to its high level (99th
percentile), so the threshold comes from the pressure trace itself and is fixed by rule, not by hand.

Rotor. One lumped mass per rotor (thin steel rotors: through-thickness conduction evens the surface and the core out
in a fraction of a second, Biot number well under 0.1), cooled by convection, ``brake_thermal.h_rotating_disc`` on
the car (the line measured on an FSAE car, blended to still air when parked), and by radiation.

Sensor. An IR sensor calibrated for one emissivity (0.99 for a black-body calibration) reads a cooler surface
temperature than the true one when the rotor emits less. ``sensor_reading_c`` finds the temperature at which a body
of the calibration emissivity gives the same signal in the 8 to 14 µm band as the rotor at its true temperature and
emissivity, plus the reflected surroundings.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .brake_thermal import h_rotating_disc

G = 9.80665
_SIGMA = 5.670374419e-8
_H, _C, _K = 6.62607015e-34, 2.99792458e8, 1.380649e-23


@dataclass(frozen=True)
class Rotor:
    """One rotor: outside diameter in mm, mass in kg, the whole air-wetted area in m², specific heat at 20 °C in
    J/(kg·K) and its rise per kelvin in J/(kg·K²), and the emissivity of its surface for radiation. The defaults are
    a low-alloy steel such as 4130: about 465 J/(kg·K) at 20 °C, rising to about 590 at 400 °C (handbook values)."""
    diameter_mm: float
    mass_kg: float
    wetted_area_m2: float
    cp_j_kgK: float = 465.0
    cp_rise_j_kgK2: float = 0.31
    emissivity: float = 0.6


@dataclass(frozen=True)
class Setup:
    """The car and the assumptions: mass in kg, front brake share (0 to 1), share of friction heat into the rotor,
    engine braking as a deceleration in g, CdA in m², rolling-resistance coefficient, air density in kg/m³, the tyre's
    loaded radius in mm, ambient in °C, and the brake-on level as a fraction of the pressure range."""
    mass_kg: float
    front_bias: float
    t_amb_c: float
    heat_to_rotor: float = 0.95
    engine_brake_g: float = 0.10
    cda_m2: float = 1.2
    crr: float = 0.015
    air_density_kg_m3: float = 1.2
    wheel_radius_mm: float = 200.0
    pressure_on_fraction: float = 0.10


def _check_trace(t_s, v_ms):
    t = np.asarray(t_s, dtype=float)
    v = np.asarray(v_ms, dtype=float)
    if t.ndim != 1 or t.size < 3 or t.shape != v.shape:
        raise ValueError("time and speed must be equal-length series of at least 3 samples")
    if not np.all(np.diff(t) > 0):
        raise ValueError("time must increase at every sample")
    if np.any(v < 0) or not np.all(np.isfinite(v)):
        raise ValueError("speed must be finite and not negative")
    return t, v


def _brake_on(p: np.ndarray, frac: float) -> np.ndarray:
    lo, hi = np.percentile(p, 5), np.percentile(p, 99)
    if hi <= lo:
        return np.zeros(p.shape, dtype=bool)
    return p > lo + frac * (hi - lo)


def brake_power_per_rotor(t_s, v_ms, p_front, setup: Setup) -> tuple[np.ndarray, np.ndarray]:
    """Heat into one front rotor and one rear rotor at each sample, in W, from time (s), speed (m/s) and front
    brake pressure (any unit)."""
    t, v = _check_trace(t_s, v_ms)
    p = np.asarray(p_front, dtype=float)
    if p.shape != t.shape:
        raise ValueError("front pressure must have one sample per time sample")
    if not (0.0 <= setup.front_bias <= 1.0 and 0.0 < setup.heat_to_rotor <= 1.0 and setup.mass_kg > 0):
        raise ValueError("front bias must be 0 to 1, heat to rotor above 0 up to 1, and the mass positive")
    decel = -np.gradient(v, t)
    resist = (0.5 * setup.air_density_kg_m3 * setup.cda_m2 * v * v + setup.crr * setup.mass_kg * G
              + setup.engine_brake_g * setup.mass_kg * G)
    f_brake = np.where(_brake_on(p, setup.pressure_on_fraction), np.maximum(setup.mass_kg * decel - resist, 0.0), 0.0)
    heat = f_brake * v * setup.heat_to_rotor
    return heat * setup.front_bias / 2.0, heat * (1.0 - setup.front_bias) / 2.0


def rotor_temperature_c(t_s, v_ms, power_w, rotor: Rotor, setup: Setup, *, max_step_s: float = 0.05) -> np.ndarray:
    """True rotor temperature at each sample, in °C, starting at ambient: heat in (W) less convection and
    radiation, integrated with steps no longer than ``max_step_s`` seconds."""
    t, v = _check_trace(t_s, v_ms)
    q = np.asarray(power_w, dtype=float)
    if q.shape != t.shape:
        raise ValueError("power must have one sample per time sample")
    if min(rotor.diameter_mm, rotor.mass_kg, rotor.wetted_area_m2, rotor.cp_j_kgK) <= 0:
        raise ValueError("rotor diameter, mass, area and specific heat must all be positive")
    tamb = setup.t_amb_c
    tamb_k4 = (tamb + 273.15) ** 4
    temp = np.empty_like(t)
    temp[0] = tr = tamb
    for i in range(1, t.size):
        dt_all = t[i] - t[i - 1]
        n = int(np.ceil(dt_all / max_step_s))
        dt = dt_all / n
        for _ in range(n):
            h = h_rotating_disc(rotor.diameter_mm, v[i - 1], wheel_radius_mm=setup.wheel_radius_mm,
                                t_disc_c=tr, t_amb_c=tamb)
            loss = h * rotor.wetted_area_m2 * (tr - tamb) + rotor.emissivity * _SIGMA * rotor.wetted_area_m2 * (
                (tr + 273.15) ** 4 - tamb_k4)
            cap = rotor.mass_kg * (rotor.cp_j_kgK + rotor.cp_rise_j_kgK2 * (tr - 20.0))
            tr = tr + (q[i - 1] - loss) * dt / cap
        temp[i] = tr
    return temp


_LAM = np.linspace(8e-6, 14e-6, 241)


def _band(t_c) -> np.ndarray:
    tk = np.atleast_1d(np.asarray(t_c, dtype=float)) + 273.15
    spec = 1.0 / (_LAM ** 5 * np.expm1(_H * _C / (_LAM[None, :] * _K * tk[:, None])))
    return np.trapezoid(spec, _LAM, axis=1)


_GRID = np.arange(-40.0, 1200.5, 0.5)
_GRID_BAND = _band(_GRID)


def sensor_reading_c(true_c, emissivity: float, t_amb_c: float, *, calibration_emissivity: float = 0.99) -> np.ndarray:
    """What an 8–14 µm IR sensor calibrated for ``calibration_emissivity`` reads, in °C, for a surface at
    ``true_c`` (°C) with ``emissivity``, the surroundings at ``t_amb_c`` (°C) reflecting off it."""
    if not (0.0 < emissivity <= 1.0 and 0.0 < calibration_emissivity <= 1.0):
        raise ValueError("emissivities must be above 0 and at most 1")
    amb = _band(t_amb_c)[0]
    signal = emissivity * _band(true_c) + (1.0 - emissivity) * amb
    black = (signal - (1.0 - calibration_emissivity) * amb) / calibration_emissivity
    return np.interp(black, _GRID_BAND, _GRID)


def predict(t_s, v_ms, p_front, front: Rotor, rear: Rotor, setup: Setup, *, sensor_emissivity: float = 0.6,
            calibration_emissivity: float = 0.99) -> dict:
    """True and sensor-read temperature of one front and one rear rotor over the session (°C), with the heat into
    each (W), from time (s), speed (m/s) and front pressure."""
    qf, qr = brake_power_per_rotor(t_s, v_ms, p_front, setup)
    out = {"t_s": np.asarray(t_s, dtype=float)}
    for name, rotor, q in (("front", front, qf), ("rear", rear, qr)):
        true = rotor_temperature_c(t_s, v_ms, q, rotor, setup)
        out[name] = {"power_w": q, "true_c": true,
                     "reading_c": sensor_reading_c(true, sensor_emissivity, setup.t_amb_c,
                                                   calibration_emissivity=calibration_emissivity)}
    return out


def cooldown_time_constant_s(t_s, temp_c, t_amb_c: float) -> float | None:
    """Time constant, in s, of an exponential fitted to (temperature − ambient) over a cool-down; None if the trace
    never sits at least 10 K above ambient."""
    t = np.asarray(t_s, dtype=float)
    rise = np.asarray(temp_c, dtype=float) - t_amb_c
    keep = rise > 10.0
    if keep.sum() < 3:
        return None
    slope = np.polyfit(t[keep] - t[keep][0], np.log(rise[keep]), 1)[0]
    return None if slope >= 0 else float(-1.0 / slope)


#: Scoring, fixed before any data: each limit is "within the larger of a share of the measured rise above ambient and
#: a fixed number of kelvin". The fixed numbers sit above the sensor's ±24 °C stated accuracy.
LIMITS = {
    "peak": {"hit": (0.15, 30.0), "partial": (0.30, 60.0)},
    "rms": {"hit": (0.15, 30.0), "partial": (0.30, 60.0)},
    "cooldown": {"hit": 0.25, "partial": 0.50},
}


def _grade(err: float, rise: float, lim: dict) -> str:
    for name in ("hit", "partial"):
        share, kelvin = lim[name]
        if abs(err) <= max(share * rise, kelvin):
            return name
    return "miss"


def score(predicted_c, measured_c, t_amb_c: float, *, t_s=None, cooldown_from_s: float | None = None) -> dict:
    """Grade one rotor: peak and RMS of predicted against measured reading (°C), and, given the time (s) and the
    cool-down's start (s), the cool-down time constant. Each is "hit", "partial" or "miss" by ``LIMITS``."""
    p = np.asarray(predicted_c, dtype=float)
    m = np.asarray(measured_c, dtype=float)
    if p.shape != m.shape or p.size == 0:
        raise ValueError("predicted and measured must be the same non-empty length")
    rise = float(m.max() - t_amb_c)
    out = {"peak_error_c": float(p.max() - m.max()), "rms_c": float(np.sqrt(np.mean((p - m) ** 2)))}
    out["peak"] = _grade(out["peak_error_c"], rise, LIMITS["peak"])
    out["rms"] = _grade(out["rms_c"], rise, LIMITS["rms"])
    if t_s is not None and cooldown_from_s is not None:
        t = np.asarray(t_s, dtype=float)
        sel = t >= cooldown_from_s
        tau_p = cooldown_time_constant_s(t[sel], p[sel], t_amb_c)
        tau_m = cooldown_time_constant_s(t[sel], m[sel], t_amb_c)
        if tau_p is None or tau_m is None:
            out["cooldown"] = "not scored"
        else:
            err = abs(tau_p - tau_m) / tau_m
            out["cooldown_tau_s"] = (tau_p, tau_m)
            out["cooldown"] = ("hit" if err <= LIMITS["cooldown"]["hit"] else
                               "partial" if err <= LIMITS["cooldown"]["partial"] else "miss")
    return out
