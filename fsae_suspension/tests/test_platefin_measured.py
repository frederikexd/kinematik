"""The air film against a published measured plate-fin surface: an open check (benchmarks/platefin_measured)."""
import csv
from pathlib import Path

import pytest

from suspension import radiator_geometry as rg

DATA = Path(__file__).resolve().parents[1] / "benchmarks" / "platefin_measured" / "surface_46_45T.csv"
W, H = 25.4e-3 / 46.45 - 5.08e-5, 2.54e-3 - 5.08e-5                 # m, the passage between two fins
DH, PR = 2 * W * H / (W + H), 0.713


def _errors(nu):
    with DATA.open(newline="") as f:
        rows = [(float(r["re"]), float(r["j_measured"])) for r in csv.DictReader(f)]
    return [nu(re, PR, DH, 0.0668, W / H) / (re * PR ** (1 / 3)) / j - 1 for re, j in rows]


def test_every_measured_point_is_within_20_percent_and_the_laminar_film_alone_is_not():
    assert 1000 * DH == pytest.approx(0.805, rel=0.03)                # the surface's stated hydraulic diameter, mm
    assert max(abs(e) for e in _errors(rg.nu_air)) < 0.20
    assert sum(abs(e) < 0.20 for e in _errors(rg.nu_developing)) == 3


def test_the_blend_starts_at_re_1000_without_a_step():
    assert rg.nu_air(1000.0, PR, DH, 0.0668, 0.2) == rg.nu_developing(1000.0, PR, DH, 0.0668, 0.2)
    assert rg.nu_air(1001.0, PR, DH, 0.0668, 0.2) == pytest.approx(rg.nu_air(1000.0, PR, DH, 0.0668, 0.2), rel=1e-3)
    assert rg.nu_air(5000.0, PR, DH, 0.0668, 0.2) > rg.nu_gnielinski(5000.0, PR)
