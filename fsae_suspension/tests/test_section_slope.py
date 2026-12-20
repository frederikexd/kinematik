"""Section lift-curve slope carried to a finite wing (suspension/aero/section_slope.py) and its use in the lattice."""
import math

import numpy as np
import pytest

from suspension.aero import section_slope as ss
from suspension.aero import vortex_lattice as vl
from suspension.aero.cfd import Attitude, CaseSpec


def test_constants():
    assert ss.THIN_AIRFOIL_PER_DEG == pytest.approx(0.10966227112321508, rel=1e-15)
    assert ss.TEXTBOOK_SECTION_SLOPE_PER_DEG == 0.100


def test_kappa_and_its_limits():
    assert ss.kappa(0.1) == pytest.approx(0.9118906527810401, rel=1e-14)
    assert ss.kappa(ss.THIN_AIRFOIL_PER_DEG) == pytest.approx(1.0, rel=1e-15)
    assert ss.kappa(0.2) == pytest.approx(0.2 / ss.THIN_AIRFOIL_PER_DEG, rel=1e-15)
    for bad in (0.0, -0.05, 0.2000001):
        with pytest.raises(ValueError, match=r"^section lift-curve slope .* per degree is outside \(0, 0\.2\]$"):
            ss.kappa(bad)


def test_helmbold_values():
    assert ss.helmbold_slope_per_rad(6, 0.0, 0.9) == pytest.approx(4.207394208392947, rel=1e-13)
    assert ss.helmbold_slope_per_rad(6, 0.0) == pytest.approx(4.528663741470871, rel=1e-13)
    assert ss.helmbold_ratio(6, 0.0, 0.9) == pytest.approx(0.9290586470053133, rel=1e-13)
    t = math.tan(math.radians(40))
    assert ss.helmbold_ratio(3, t, 0.85) == pytest.approx(0.9109563182116784, rel=1e-13)
    assert ss.helmbold_ratio(3, -t, 0.85) == pytest.approx(0.9109563182116784, rel=1e-13)
    with pytest.raises(ValueError, match=r"^aspect ratio 0\.0 must be positive$"):
        ss.helmbold_slope_per_rad(0.0, 0.0)


def test_the_ratio_runs_from_one_to_kappa():
    assert ss.helmbold_ratio(5, 0.3, 1.0) == pytest.approx(1.0, rel=1e-15)
    assert ss.helmbold_ratio(1e-4, 0.0, 0.8) == pytest.approx(1.0, abs=1e-6)
    assert ss.helmbold_ratio(1e5, 0.0, 0.8) == pytest.approx(0.8, abs=1e-4)
    assert ss.helmbold_ratio(3, 0.0, 0.8) > ss.helmbold_ratio(3, 1.7, 0.8)


def _grid(b=1.2, c_root=0.4, c_tip=0.2, sweep_c2=0.5, ns=9, nc=4):
    out = []
    for y in np.linspace(-b / 2, b / 2, ns):
        c = c_root + (c_tip - c_root) * abs(y) / (b / 2)
        xm = sweep_c2 * abs(y) + 0.3
        out.append([np.array([xm - c / 2 + c * j / nc, y, 0.01 * j]) for j in range(nc + 1)])
    return out


def test_planform_of_a_tapered_swept_grid():
    ar, tc2 = ss.planform(_grid())
    assert ar == pytest.approx(1.2 ** 2 / (1.2 * 0.3), rel=1e-12)
    assert tc2 == pytest.approx(0.5, rel=1e-12)
    ar2, tc2b = ss.planform(list(reversed(_grid(sweep_c2=-0.25))))
    assert ar2 == pytest.approx(4.0, rel=1e-12)
    assert tc2b == pytest.approx(-0.25, rel=1e-12)
    off = [[p + np.array([0.0, 0.7, 0.0]) for p in row] for row in _grid()]
    ar3, tc2c = ss.planform(off)
    assert (ar3, tc2c) == (pytest.approx(4.0, rel=1e-12), pytest.approx(0.5, rel=1e-12))
    flat = [[np.array([0.0, y, 0.0]), np.array([0.0, y, 0.0])] for y in (-0.5, 0.5)]
    with pytest.raises(ValueError, match=r"^planform has no area$"):
        ss.planform(flat)
    point = [[np.array([0.0, 0.0, 0.0]), np.array([1.0, 0.0, 0.0])]] * 2
    with pytest.raises(ValueError, match=r"^planform has no area$"):
        ss.planform(point)


def _run(monkeypatch, extra, h_mm=None, pitch=4.0):
    g = _grid()
    monkeypatch.setattr(vl, "camber_surface_from_stl", lambda p, ns, nc: ([list(r) for r in g], 1.2, 0.3, 0.36))
    spec = CaseSpec(attitude=Attitude(pitch_deg=pitch, ride_height_mm=h_mm), geometry_path="wing.stl",
                    reference_area_m2=0.36, extra=extra)
    return vl.VortexLatticeModel(n_span=8, n_chord=4).solve(spec)


def test_the_lattice_scales_lift_by_the_helmbold_ratio(monkeypatch):
    bare = _run(monkeypatch, {})
    cut = _run(monkeypatch, {"section_lift_slope_per_deg": 0.1})
    r = ss.helmbold_ratio(4.0, 0.5, ss.kappa(0.1))
    assert cut.c_lift == pytest.approx(bare.c_lift * r, rel=1e-12)
    assert cut.c_drag == pytest.approx(bare.c_drag * r * r, rel=1e-12)
    assert ("Section lift-curve slope 0.1000/deg (kappa 0.912) carried to the wing by Helmbold's relation at "
            f"aspect ratio 4.00 and half-chord sweep 26.6 deg: lift x{r:.3f}.") in cut.notes
    assert "understates" not in cut.notes
    assert "Section lift-curve slope" not in bare.notes


def test_ground_effect_and_endplates_are_flagged(monkeypatch):
    note = ("With endplates or in ground effect this uses the geometric aspect ratio and understates the "
            "correction.")
    assert note in _run(monkeypatch, {"section_lift_slope_per_deg": 0.1}, h_mm=200.0).notes
    ep = {"length_m": 0.3, "height_m": 0.1}
    assert note in _run(monkeypatch, {"section_lift_slope_per_deg": 0.1, "endplates": ep}).notes


def test_refusals(monkeypatch):
    sec = [(1.0, 0.0), (0.5, -0.05), (0.0, 0.0), (0.5, 0.05), (1.0, 0.0)]
    with pytest.raises(vl.VortexLatticeUnavailable,
                       match=r"^give section_profile or section_lift_slope_per_deg, not both: a measured section "
                             r"slope already contains the thickness$"):
        _run(monkeypatch, {"section_lift_slope_per_deg": 0.1, "section_profile": sec})
    with pytest.raises(vl.VortexLatticeUnavailable,
                       match=r"^section_lift_slope_per_deg: section lift-curve slope 0\.5 per degree is outside"):
        _run(monkeypatch, {"section_lift_slope_per_deg": 0.5})
