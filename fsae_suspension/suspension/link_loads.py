# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  Module: link_loads — the force in each suspension link, per kN and per g
# ============================================================================
"""
Link loads for strain-gauge predictions.

Before a team gauges its suspension links it wants two tables:

  * Table 1, per kN: the axial force (N, + tension) in every link for 1 kN of vertical, lateral and longitudinal
    load at the tyre. Pure statics at ride height, so the team can multiply it by its own wheel loads.
  * Table 2, per g: the force in every link at steady cornering and braking g, from the car's mass, CG, weight
    split, roll stiffness and brake bias, for the outer and the inner wheel and as the change from static (for
    gauges zeroed with the car on its wheels).

Everything here is statics through `loadpath.solve_member_forces` and the load transfer in `dynamics`; this module
only assembles the wheel loads. Steps it adds, which a report should state:

  * the inner wheel's lateral force points OUTBOARD (toward the turn centre), the outer wheel's inboard;
  * braking adds the fore-aft transfer m.a.h/L to the vertical loads and splits the brake force by the brake bias;
    brakes on the upright put it at the contact patch, inboard brakes (or drive) at the wheel centre;
  * lateral force on each tyre = lateral g x its vertical load (equal utilisation);
  * with a tire trail, each cornering tyre's lateral force also acts that far behind the contact patch centre (the
    aligning moment), which mostly loads the tie rod. Off (0) unless a trail is given;
  * static camber and toe, when asked for, are built in by turning the wheel about the ball joints.

Axes: SAE corner axes of the right-hand corner (x rearward, y outboard, z up), mm, N.
"""

from __future__ import annotations

import hashlib
import json
from dataclasses import dataclass, replace

import numpy as np

from . import loadpath as lp
from .dynamics import VehicleDynamics, VehicleParams

G = 9.81
LINKS = ("UF", "UR", "LF", "LR", "TR", "PR")
LINK_NAMES = {"UF": "Upper front leg", "UR": "Upper rear leg", "LF": "Lower front leg", "LR": "Lower rear leg",
              "TR": "Toe / tie rod", "PR": "Pushrod or damper"}
#: unit-load cases of Table 1: name -> (label, WheelLoad for 1 kN)
UNIT_CASES = {
    "Fz_up": ("Vertical (up)", lp.WheelLoad(Fz=1000.0)),
    "Fy_inboard": ("Lateral (toward centreline)", lp.WheelLoad(Fy=-1000.0)),
    "Fx_rear_cp": ("Braking, brakes on upright", lp.WheelLoad(Fx=1000.0)),
    "Fx_rear_wc": ("Braking, inboard brakes / drive", lp.WheelLoad(Fx_wc=1000.0)),
}

#: Wheel load (N) at which a tire trail is quoted, the published trail there (mm) and how trail grows with load.
#: Two points for one FSAE tire size (16 x 7.5-10): 54.46 N·m at 2258 N side force and 1046 N load (24.1 mm), and
#: 3.303 N·m at 245.3 N and 106.5 N (13.5 mm). J. Phys.: Conf. Ser. 1478 (2020) 012032, tables 4 and 5; the paper
#: does not state the slip angle or pressure.
TRAIL_REF_LOAD_N = 1046.0
PUBLISHED_TRAIL_MM = 24.1
TRAIL_LOAD_EXPONENT = 0.255


def tire_trail_mm(Fz_N: float, trail_ref_mm: float = PUBLISHED_TRAIL_MM) -> float:
    """Distance (mm) the lateral force acts behind the contact patch centre at a wheel load of Fz_N (N).

    ``trail_ref_mm`` is the trail at TRAIL_REF_LOAD_N; it grows with load through the two published points. It does
    not fall off near the grip limit, as a real tire's does, so past that point it overstates the moment.
    """
    return trail_ref_mm * (max(Fz_N, 0.0) / TRAIL_REF_LOAD_N) ** TRAIL_LOAD_EXPONENT


def _rot(v, axis, ang_deg, about):
    """Point v (mm) turned by ang_deg (deg) about the line through `about` (mm) along `axis` (Rodrigues)."""
    k = np.asarray(axis, float) / np.linalg.norm(axis)
    p = np.asarray(v, float) - np.asarray(about, float)
    a = np.radians(ang_deg)
    return np.asarray(about, float) + p * np.cos(a) + np.cross(k, p) * np.sin(a) + k * np.dot(k, p) * (1 - np.cos(a))


def align_hardpoints(hp, camber_deg: float = 0.0, toe_in_deg: float = 0.0):
    """The hardpoints with static camber (deg, negative = top inboard) and toe-in (deg per wheel, + = front of the
    wheel inboard) built into the wheel's position, in mm.

    Camber turns the wheel centre and contact patch about the x-axis through the lower ball joint; toe turns the
    wheel centre, contact patch and tie-rod outer about the kingpin (lower to upper ball joint). The ball joints and
    every chassis pickup stay put. The design-angle fields are zeroed, since the orientation is now in the points.
    Use it when the hardpoints are drawn at zero camber and toe but the car runs with some.
    """
    lo = np.asarray(hp.lower_outer, float)
    uo = np.asarray(hp.upper_outer, float)
    moved = {}
    wc, cp, tro = (np.asarray(getattr(hp, k), float) for k in ("wheel_center", "contact_patch", "tie_rod_outer"))
    if camber_deg:
        wc, cp = (_rot(p, [1.0, 0.0, 0.0], -camber_deg, lo) for p in (wc, cp))
    if toe_in_deg:
        wc, cp, tro = (_rot(p, uo - lo, toe_in_deg, lo) for p in (wc, cp, tro))
    moved.update(wheel_center=wc, contact_patch=cp, tie_rod_outer=tro)
    return replace(hp, static_camber=0.0, static_toe=0.0, **moved)


def unit_table(kin) -> dict:
    """Table 1: axial force (N, + tension) in each link per 1 kN at the tyre, statics at ride height.

    Returns {case: {link: N}} for the cases in UNIT_CASES, plus "_model" (the solver's load-path model: "two-force",
    or "wishbone-pushrod" when the pushrod sits on a wishbone and that wishbone's legs share an indeterminate split),
    "_Mz_N_per_Nm" ({link: N per N·m of aligning moment about +z}) and "_residual_N" (the worst equilibrium
    residual, N).
    """
    s = kin.solve_at_travel(0.0)
    out, worst, model = {}, 0.0, "two-force"
    for name, (_label, wl) in UNIT_CASES.items():
        mf = lp.solve_member_forces(kin, s, wl)
        out[name] = {m: float(mf.forces[m]) for m in LINKS if m in mf.forces}
        worst = max(worst, float(mf.residual))
        model = mf.model
    mf = lp.solve_member_forces(kin, s, lp.WheelLoad(Mz=1000.0))
    out["_Mz_N_per_Nm"] = {m: float(mf.forces[m]) for m in LINKS if m in mf.forces}
    out["_model"] = model
    out["_residual_N"] = worst
    return out


def link_forces_N(table: dict, Fz_N: float, Fy_inboard_N: float = 0.0, Fx_cp_N: float = 0.0,
                  Fx_wc_N: float = 0.0, Mz_Nm: float = 0.0) -> dict:
    """Axial force (N, + tension) in each link for a wheel load built from Table 1 by superposition.

    Fz_N up, Fy_inboard_N toward the centreline, Fx_cp_N rearward at the contact patch (brakes on the upright),
    Fx_wc_N rearward at the wheel centre (inboard brakes; negative for drive), Mz_Nm the aligning moment about +z
    (negative on an outer wheel). Statics at a fixed position are linear, so this equals solving the combined load
    directly.
    """
    links = table["Fz_up"].keys()
    return {m: (table["Fz_up"][m] * Fz_N + table["Fy_inboard"][m] * Fy_inboard_N + table["Fx_rear_cp"][m] * Fx_cp_N
                + table["Fx_rear_wc"][m] * Fx_wc_N) / 1000.0 + table["_Mz_N_per_Nm"][m] * Mz_Nm for m in links}


def aero_N_per_kg(table: dict) -> dict:
    """Axial force (N, + tension) in each link per kg of downforce on its axle, shared equally by the two wheels."""
    return {m: v * (G / 2.0) / 1000.0 for m, v in table["Fz_up"].items()}


def air_spring_rate_N_mm(static_wheel_load_N: float, motion_ratio: float, k_over_F_per_mm: float) -> float:
    """Air-spring rate at its sag point (N/mm at the damper) from the curve's shape.

    An air spring's rate scales with its force, so k = (k/F) x F_static, where F_static = static wheel load (N) /
    motion ratio (damper travel per wheel travel, by virtual work) and k/F (1/mm) is the slope over the force read off
    the spring's force-travel curve at the sag point.
    """
    if motion_ratio <= 0:
        raise ValueError("motion ratio must be positive")
    return k_over_F_per_mm * static_wheel_load_N / motion_ratio


@dataclass
class CarInputs:
    """Whole-car inputs for Table 2. Masses in kg, lengths in mm, rates in N/mm and N·m/deg.

    roll_mode: "springs" (spring_rate_* at the damper through each corner's motion ratio, plus arb_*), or "split"
    (roll_split_front = front share of the roll stiffness, 0-1). Only the front/rear ratio sets the steady transfer.
    tire_trail_mm is the trail at TRAIL_REF_LOAD_N (mm); 0 leaves the aligning moment out.
    """
    mass_kg: float
    cg_height_mm: float
    wheelbase_mm: float
    track_front_mm: float
    track_rear_mm: float
    weight_dist_front: float
    brake_bias_front: float = 0.6
    front_brakes_inboard: bool = False
    rear_brakes_inboard: bool = False
    roll_mode: str = "springs"
    spring_rate_front: float = 35.0
    spring_rate_rear: float = 35.0
    arb_front: float = 0.0
    arb_rear: float = 0.0
    roll_split_front: float = 0.5
    tire_trail_mm: float = 0.0


def static_wheel_load_N(car: CarInputs, axle: str) -> float:
    """Static vertical load on one tyre of the axle (N)."""
    share = car.weight_dist_front if axle == "front" else 1.0 - car.weight_dist_front
    return car.mass_kg * G * share / 2.0


def vehicle(car: CarInputs, front_kin, rear_kin) -> VehicleDynamics:
    """KinematiK's vehicle model for these inputs (mass kg, lengths mm), with roll centres from the corners."""
    common = dict(mass=car.mass_kg, cg_height=car.cg_height_mm, wheelbase=car.wheelbase_mm,
                  track_front=car.track_front_mm, track_rear=car.track_rear_mm,
                  weight_dist_front=car.weight_dist_front)
    if car.roll_mode == "split":
        if not 0.0 < car.roll_split_front < 1.0:
            raise ValueError("front share of roll stiffness must be between 0 and 1")
        vp = VehicleParams(**common, roll_stiffness_front=1000.0 * car.roll_split_front,
                           roll_stiffness_rear=1000.0 * (1.0 - car.roll_split_front), use_spring_rates=False)
    elif car.roll_mode == "springs":
        vp = VehicleParams(**common, spring_rate_front=car.spring_rate_front, spring_rate_rear=car.spring_rate_rear,
                           arb_rate_front=car.arb_front, arb_rate_rear=car.arb_rear, use_spring_rates=True)
    else:
        raise ValueError(f"unknown roll_mode {car.roll_mode!r} (use 'springs' or 'split')")
    return VehicleDynamics(vp, front_kin=front_kin, rear_kin=rear_kin)


def roll_share_front(veh: VehicleDynamics) -> float:
    """Front share of the axle roll stiffness (0-1, dimensionless) the vehicle model uses."""
    kf, kr = veh._axle_roll_stiffness("front"), veh._axle_roll_stiffness("rear")
    return kf / (kf + kr)


def per_g_table(tables: dict, car: CarInputs, front_kin, rear_kin, g_levels=(0.5, 1.0, 1.5)) -> dict:
    """Table 2: link forces (N, + tension) at steady lateral and braking g for the right-hand corner of each axle.

    tables: {"front": unit_table(front), "rear": unit_table(rear)}. Returns {axle: [row, ...]}, each row
    {"case", "g", "Fz_N", "Fy_inboard_N", "Fx_N", "Mz_Nm", "links": {link: N}, "delta": {link: N change from static}}.
    The aligning moment Mz = -Fy_inboard x trail turns each wheel back out of its slip; 0 without a tire trail.
    Lateral rows: the outer wheel in a left turn (force inboard) and the inner wheel in a right turn (force outboard).
    Braking rows: fore-aft transfer added, brake force split by bias, at the contact patch or (inboard) wheel centre.
    """
    veh = vehicle(car, front_kin, rear_kin)
    out = {}
    for axle in ("front", "rear"):
        tab = tables[axle]
        fz0 = static_wheel_load_N(car, axle)
        base = link_forces_N(tab, fz0)
        rows = [{"case": "static", "g": 0.0, "Fz_N": fz0, "Fy_inboard_N": 0.0, "Fx_N": 0.0, "Mz_Nm": 0.0,
                 "links": base}]
        inboard = car.front_brakes_inboard if axle == "front" else car.rear_brakes_inboard
        share = car.brake_bias_front if axle == "front" else 1.0 - car.brake_bias_front
        for g in g_levels:
            loads, _ = veh.lateral_load_transfer(g)
            fz_out = loads.fr if axle == "front" else loads.rr
            fz_in = loads.fl if axle == "front" else loads.rl
            for name, fz, fy in (("lateral, outer (left turn)", fz_out, g * fz_out),
                                 ("lateral, inner (right turn)", fz_in, -g * fz_in)):
                mz = -fy * tire_trail_mm(fz, car.tire_trail_mm) / 1000.0
                rows.append({"case": name, "g": g, "Fz_N": fz, "Fy_inboard_N": fy, "Fx_N": 0.0, "Mz_Nm": mz,
                             "links": link_forces_N(tab, fz, fy, Mz_Nm=mz)})
            dW, _ = veh.longitudinal_load_transfer(g)
            fz_b = fz0 + (dW / 2.0 if axle == "front" else -dW / 2.0)
            fx = share * car.mass_kg * g * G / 2.0
            links = (link_forces_N(tab, fz_b, Fx_wc_N=fx) if inboard else link_forces_N(tab, fz_b, Fx_cp_N=fx))
            rows.append({"case": "braking" + (" (inboard brakes)" if inboard else ""), "g": g, "Fz_N": fz_b,
                         "Fy_inboard_N": 0.0, "Fx_N": fx, "Mz_Nm": 0.0, "links": links})
        for r in rows:
            r["delta"] = {m: r["links"][m] - base[m] for m in base}
        out[axle] = rows
    return out


def transfer_check_N_m(car: CarInputs, front_kin, rear_kin, g: float) -> float:
    """Lateral transfer bookkeeping error (N·m): dWf·tf + dWr·tr − m·a·h, which should be ~0 below wheel lift."""
    veh = vehicle(car, front_kin, rear_kin)
    loads, _ = veh.lateral_load_transfer(g)
    dwf = (loads.fr - loads.fl) / 2.0
    dwr = (loads.rr - loads.rl) / 2.0
    lhs = dwf * car.track_front_mm / 1000.0 + dwr * car.track_rear_mm / 1000.0
    return lhs - car.mass_kg * g * G * car.cg_height_mm / 1000.0


def equilibrium_imbalance(kin, wl) -> float:
    """Worst net force (N) or moment (N·m) on the corner after adding every chassis reaction to the applied load.

    An independent check on the solver: the reactions it reports at the pickups must balance the tyre load. ~0.
    """
    s = kin.solve_at_travel(0.0)
    mf = lp.solve_member_forces(kin, s, wl)
    hp = kin.hp
    pickups = {"UF": "upper_front_inner", "UR": "upper_rear_inner", "LF": "lower_front_inner",
               "LR": "lower_rear_inner", "TR": "tie_rod_inner"}
    F, M = np.zeros(3), np.zeros(3)
    for m, key in pickups.items():
        f = (-np.asarray(mf.pickup_forces[key]) if mf.pickup_forces and key in mf.pickup_forces
             else mf.forces[m] * np.asarray(mf.axes[m]))
        F += f
        M += np.cross(np.asarray(getattr(hp, key), float), f)
    if "PR" in mf.forces:
        f = mf.forces["PR"] * np.asarray(mf.axes["PR"])
        p = np.asarray(mf.outboard["PR"], float)
        F += f
        M += np.cross(p, f)
    cp, wc = np.asarray(s.contact_patch, float), np.asarray(s.wheel_center, float)
    fa, fw = np.array([wl.Fx, wl.Fy, wl.Fz]), np.array([wl.Fx_wc, 0.0, 0.0])
    F += fa + fw
    M += np.cross(cp, fa) + np.cross(wc, fw) + np.array([0.0, 0.0, wl.Mz])
    return float(max(np.abs(F).max(), np.abs(M).max() / 1000.0))


def lock_record(payload: dict) -> tuple:
    """(JSON text, sha256) of a prediction record, unitless bookkeeping: publish the sha256 before any test so the
    predictions can later be shown to predate the data. Keys are sorted so the same content always gives the same hash."""
    text = json.dumps(payload, indent=1, sort_keys=True, default=float)
    return text, hashlib.sha256(text.encode()).hexdigest()
