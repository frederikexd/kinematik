"""The PoliTO bench predictions against an independent rigid-body solve written without KinematiK code.

The solve works in the bench's own axes (X forward, Y left, Z up), so it also checks KinematiK's mirroring of a left
wheel into its right-corner axes and the signs of steer and camber. It found KinematiK right for the published
geometry; the steer disagreement with the bench (RESULTS.md) lies elsewhere.
"""
import json
from pathlib import Path

import numpy as np
import pytest
from scipy.optimize import fsolve

HERE = Path(__file__).resolve().parents[1] / "benchmarks" / "published_polito_bench"
P = {k: np.array(v, float) for k, v in {
    "A": (516, 457.4, 267.83), "B": (227, 0, 325.4), "C": (573, 0, 325.4), "D": (408, 349, 785),
    "E": (530, 0, 785), "F": (285.5, 0, 785), "G": (369.27, 425.303, 286.53), "H": (302, 0, 390.8),
    "WC": (481.75, 526.25, 325.4)}.items()}


def _rot(v, axis, ang):
    a = axis / np.linalg.norm(axis)
    return v * np.cos(ang) + np.cross(a, v) * np.sin(ang) + a * np.dot(a, v) * (1.0 - np.cos(ang))


def _about(p, c, axis, ang):
    return c + _rot(p - c, axis, ang)


def _solve(theta):
    """Lower arm turned by theta (rad) about B-C: wheel centre (mm), steer (deg, + turned left), spin axis."""
    l_ad, l_gh = np.linalg.norm(P["A"] - P["D"]), np.linalg.norm(P["G"] - P["H"])
    a = _about(P["A"], P["B"], P["C"] - P["B"], theta)
    phi = fsolve(lambda x: [np.linalg.norm(_about(P["D"], P["F"], P["E"] - P["F"], x[0]) - a) - l_ad], [0.0],
                 xtol=1e-13)[0]
    d = _about(P["D"], P["F"], P["E"] - P["F"], phi)
    e_old, e_new = (P["D"] - P["A"]) / l_ad, (d - a) / l_ad
    ax = np.cross(e_old, e_new)
    tilt = np.arcsin(min(np.linalg.norm(ax), 1.0))

    def place(v, psi):
        moved = _rot(v, ax, tilt) if np.linalg.norm(ax) > 1e-12 else v
        return _rot(moved, e_new, psi)
    psi = fsolve(lambda x: [np.linalg.norm(a + place(P["G"] - P["A"], x[0]) - P["H"]) - l_gh], [0.0], xtol=1e-13)[0]
    spin = place(np.array([0.0, 1.0, 0.0]), psi)
    fwd = np.cross(spin, [0.0, 0.0, 1.0])
    return a + place(P["WC"] - P["A"], psi), np.degrees(np.arctan2(fwd[1], fwd[0])), spin


@pytest.mark.filterwarnings("ignore:The iteration is not making good progress:RuntimeWarning")  # fsolve at an exact root
def test_kinematik_matches_an_independent_solve_at_position_e():
    wc0, steer0, spin0 = _solve(0.0)
    preds = {p["wc_rise_mm"]: p for p in json.loads((HERE / "predictions.json").read_text())["predictions"]
             if p["mounting_position"] == "E"}
    for rise, p in preds.items():
        theta = fsolve(lambda t: [_solve(t[0])[0][2] - wc0[2] - rise], [rise / 460.0], xtol=1e-12)[0]
        wc, steer, spin = _solve(theta)
        camber = -np.degrees(np.arcsin(spin[2])) + np.degrees(np.arcsin(spin0[2]))   # spin axis rising outboard: top in
        assert wc[0] - wc0[0] == pytest.approx(p["d_wc_x_forward_mm"], abs=0.01)
        assert wc[1] - wc0[1] == pytest.approx(p["d_wc_y_left_mm"], abs=0.01)
        assert steer - steer0 == pytest.approx(p["d_steer_deg"], abs=0.01)
        assert camber == pytest.approx(p["d_camber_deg"], abs=0.02)
