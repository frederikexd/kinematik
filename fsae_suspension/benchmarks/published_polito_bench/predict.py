"""Blind prediction for the PoliTO suspension test bench (Petrolo, Politecnico di Torino MSc thesis, 2021).

Inputs are the thesis's bench coordinates only (Tables 4.1.1 to 4.1.5: the CAD points, which the author checked by
hand on the bench), its axes and sign conventions (Figs. 2.1.2 and 2.1.3, ISO 8855: x forward, y left, z up) and its
test plan (section 3.1). The measured results in chapter 3 were not read before this file and its output were pushed.

The bench is a left front double wishbone. Points (Fig. 4.1.1): A lower arm outer, B and C lower arm inner (B rear,
C front), D upper arm outer, E and F upper arm inner (E front, F rear), G and H the steering link (G on the upright,
H on the bench), WC the wheel centre. Mounting positions C, A, G and I move D, E and F as the thesis's tables give.
KinematiK solves it as a right corner in its own axes (x rearward, y outboard, z up), so x = -X; a left wheel
mirrored this way keeps its camber, caster and toe.

For each mounting position and each vertical wheel-centre travel of -100, -50, +50 and +100 mm (+ up), this writes
the change from the reference position (travel 0) in: wheel-centre position along x (forward) and y (left, outboard),
camber (+ top outward), caster (+ steering axis top rearward) and steer (ISO: + front of the wheel turned left, which
on a left wheel is toe-out). Static camber and steer are not given (the wheel is a wooden disc with one centre
point), so only changes are predicted.
"""
import hashlib
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from suspension.kinematics import Hardpoints, SuspensionKinematics

BENCH = {  # Table 4.1.1, mounting position E, mm, bench axes
    "A": (516.0, 457.4, 267.83), "B": (227.0, 0.0, 325.4), "C": (573.0, 0.0, 325.4),
    "D": (408.0, 349.0, 785.0), "E": (530.0, 0.0, 785.0), "F": (285.5, 0.0, 785.0),
    "G": (369.27, 425.303, 286.53), "H": (302.0, 0.0, 390.8), "STRUT": (460.0, 320.0, 270.0),
    "WC": (481.75, 526.25, 325.4)}
UPPER = {  # Tables 4.1.2 to 4.1.5: D, E, F per mounting position
    "E": None,
    "C": {"D": (448.0, 349.0, 825.0), "E": (570.0, 0.0, 825.0), "F": (325.5, 0.0, 825.0)},
    "A": {"D": (368.0, 349.0, 825.0), "E": (490.0, 0.0, 825.0), "F": (245.5, 0.0, 825.0)},
    "G": {"D": (368.0, 349.0, 745.0), "E": (490.0, 0.0, 745.0), "F": (245.5, 0.0, 745.0)},
    "I": {"D": (448.0, 349.0, 745.0), "E": (570.0, 0.0, 745.0), "F": (325.5, 0.0, 745.0)}}
TRAVELS_MM = (-100.0, -50.0, 50.0, 100.0)


def k(p) -> np.ndarray:
    """Bench point (X forward, Y left, Z up; mm) to KinematiK corner axes (x rearward, y outboard, z up; mm)."""
    return np.array([-p[0], p[1], p[2]], float)


def corner(position: str) -> SuspensionKinematics:
    """The bench at one mounting position. The spring is removed on the bench; a nominal one keeps the solver whole
    and does not affect wheel position, camber, caster or steer. The tyre radius (300 mm) is assumed and likewise
    does not affect them."""
    p = dict(BENCH)
    p.update(UPPER[position] or {})
    wc = k(p["WC"])
    hp = Hardpoints(
        upper_front_inner=k(p["E"]), upper_rear_inner=k(p["F"]), lower_front_inner=k(p["C"]),
        lower_rear_inner=k(p["B"]), upper_outer=k(p["D"]), lower_outer=k(p["A"]),
        tie_rod_inner=k(p["H"]), tie_rod_outer=k(p["G"]), wheel_center=wc, contact_patch=wc - np.array([0, 0, 300.0]),
        pushrod_outer=k(p["STRUT"]), spring_inner=k(p["STRUT"]) + np.array([0.0, -100.0, 400.0]),
        actuation="direct", pushrod_attach="lower", static_camber=0.0, static_toe=0.0)
    return SuspensionKinematics(hp)


def state_at_wc_rise(sk: SuspensionKinematics, rise_mm: float):
    """The solved state whose wheel centre sits `rise_mm` (mm, + up) above the reference, by bisection on travel."""
    z0 = sk.solve_at_travel(0.0).wheel_center[2]
    lo, hi = sorted((0.0, 2.0 * rise_mm))
    for _ in range(80):
        mid = 0.5 * (lo + hi)
        if sk.solve_at_travel(mid).wheel_center[2] - z0 < rise_mm:
            lo = mid
        else:
            hi = mid
    s = sk.solve_at_travel(0.5 * (lo + hi))
    assert s.converged and abs(s.wheel_center[2] - z0 - rise_mm) < 1e-6
    return s


def predict() -> list[dict]:
    rows = []
    for pos in UPPER:
        sk = corner(pos)
        s0 = sk.solve_at_travel(0.0)
        for rise in TRAVELS_MM:
            s = state_at_wc_rise(sk, rise)
            rows.append({
                "mounting_position": pos, "wc_rise_mm": rise,
                "d_wc_x_forward_mm": round(float(-(s.wheel_center[0] - s0.wheel_center[0])), 3),
                "d_wc_y_left_mm": round(float(s.wheel_center[1] - s0.wheel_center[1]), 3),
                "d_camber_deg": round(float(s.camber - s0.camber), 4),
                "d_caster_deg": round(float(s.caster - s0.caster), 4),
                "d_steer_deg": round(float(s.toe - s0.toe), 4)})
    return rows


def main() -> None:
    out = {"source": "Petrolo, 'Experimental analysis and modelling of a suspension test bench', Politecnico di "
                     "Torino MSc thesis 2021: Tables 4.1.1-4.1.5, Figs. 2.1.2-2.1.3, section 3.1 (inputs only)",
           "convention": "changes from travel 0; x forward, y left (outboard), mm; camber + top outward, caster + "
                         "axis top rearward, steer + front of wheel turned left (toe-out on this left wheel), deg",
           "predictions": predict()}
    path = Path(__file__).with_name("predictions.json")
    path.write_text(json.dumps(out, indent=1) + "\n")
    print("sha256", hashlib.sha256(path.read_bytes()).hexdigest())


if __name__ == "__main__":
    main()
