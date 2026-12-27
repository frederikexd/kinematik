"""The airflow a fan moves through a battery pack: the pressure drop against Zukauskas' charts (ht), the operating
point against an independent root finder, and what must happen when a pack gets longer or tighter.
Limits: docs/ACCUMULATOR_HARNESS_BENCHMARK_PLAN.md, addendum 5."""
import json
import math
from pathlib import Path

import numpy as np
import pytest
from scipy.optimize import brentq

from suspension import pack_fan as pf
from suspension.pack_thermal import AirflowParams, CellParams, PackLayout

REF = Path(__file__).resolve().parents[1] / "benchmarks" / "electrical" / "accu_harness"
E1 = json.loads((REF / "e1_ht_pressure_drop.json").read_text(encoding="utf-8"))
FAN = pf.PackFan(free_cfm=100.0, stall_pa=150.0)


def _pack(rows=4, cols=6, pitch=27.0):
    return PackLayout(rows=rows, cols=cols, cell=CellParams(pitch_mm=pitch))


def _case(p):
    return _pack(E1["inputs"]["cells_across"], p["rows"], p["pitch_m"] * 1000), AirflowParams(staggered=p["staggered"])


def test_round_1_missed_the_registered_limit_and_is_kept():
    r1 = json.loads((REF / "e1_round1_kinematik.json").read_text(encoding="utf-8"))["dp_pa"]
    dev = [abs(k / p["dp_pa"] - 1.0) for k, p in zip(r1, E1["points"], strict=True)]
    assert sum(d > 0.30 for d in dev) == 14 and 0.7 < max(dev) < 0.75       # Jakob's factor: 14 of 60 outside 30 %


def test_pressure_drop_matches_the_charts():
    assert len(E1["points"]) == 60
    for p in E1["points"]:
        layout, air = _case(p)
        assert pf.bank_pressure_pa(p["cfm"], layout, air) == pytest.approx(p["dp_pa"], rel=0.02)     # registered 2 %


def test_between_the_stored_points_the_table_follows_the_charts():
    pts = json.loads((REF / "e2_ht_between_points.json").read_text(encoding="utf-8"))["points"]
    dev = {wide: max(abs(pf.bank_friction(p["re"], p["pitch_over_d"], p["staggered"]) / p["f"] - 1.0)
                     for p in pts if (p["pitch_over_d"] > 2.0) == wide) for wide in (False, True)}
    assert len(pts) == 84 and dev[False] < 0.05 and dev[True] < 0.08       # not registered: how coarse the table is


def test_the_operating_point_matches_an_independent_root_finder():
    seen = set()
    for p in E1["points"]:
        layout, air = _case(p)
        r = pf.pack_airflow(layout, FAN, air)
        root = brentq(lambda q, a=layout, b=air: 150.0 * (1 - q / 100.0) - pf.pack_pressure_pa(q, a, b), 1e-9, 100.0,
                      xtol=1e-12)
        assert r.cfm == pytest.approx(root, rel=1e-9)
        assert abs(FAN.pressure_pa(r.cfm) - pf.pack_pressure_pa(r.cfm, layout, air)) < 1e-3 * 150.0   # registered 0.1 %
        assert r.pressure_pa == pytest.approx(150.0 * (1 - root / 100.0), rel=1e-6)
        assert r.share == pytest.approx(r.cfm / 100.0)
        seen.add(round(r.cfm, 3))
    assert len(seen) == 12                                                  # one airflow per bank, whatever cfm was asked


@pytest.mark.parametrize("staggered", [False, True])
def test_longer_or_tighter_packs_never_get_more_air(staggered):
    air = AirflowParams(staggered=staggered)
    longer = [pf.pack_airflow(_pack(cols=n), FAN, air).cfm for n in (1, 2, 4, 8, 16, 32)]
    tighter = [pf.pack_airflow(_pack(pitch=p), FAN, air).cfm for p in (42, 32, 27, 26.25, 26, 24, 22, 21.2)]
    assert all(b < a for a, b in zip(longer, longer[1:]))
    assert all(b < a for a, b in zip(tighter, tighter[1:]))
    assert 0.0 < tighter[-1] < 5.0 < longer[-1] < longer[0] < 100.0


def test_gap_speed_is_the_one_the_cooling_uses():
    # 4 cells across at 27 mm, 70 mm long: 40 cfm over 108 x 70 mm, then squeezed from 27 to 6 mm
    v = 40.0 * 0.000471947443 / (0.108 * 0.070) * 27.0 / 6.0
    layout = _pack()
    assert pf._gap_speed(40.0, layout, AirflowParams()) == pytest.approx(v)
    assert pf._gap_speed(40.0, layout, AirflowParams(staggered=True)) == pytest.approx(v)            # diagonal is wider


def test_bank_pressure_by_hand():
    layout, air = _pack(), AirflowParams()
    v = pf._gap_speed(40.0, layout, air)
    f = pf.bank_friction(v * 0.021 / 1.6046e-5, 27.0 / 21.0)
    assert pf.bank_pressure_pa(40.0, layout) == pytest.approx(6 * f * 0.5 * 1.1644 * v * v, rel=1e-12)
    assert pf.bank_pressure_pa(0.0, layout) == pf.bank_pressure_pa(-5.0, layout) == 0.0
    assert 0.0 < pf.bank_pressure_pa(0.5, layout) < pf.bank_pressure_pa(1.0, layout)
    assert pf.bank_pressure_pa(1.0, _pack(pitch=21.0)) == math.inf == pf.bank_pressure_pa(0.0, _pack(pitch=20.0))


def test_the_case_adds_its_inlet_and_outlet():
    layout = _pack()
    face = 40.0 * 0.000471947443 / (0.108 * 0.070)
    extra = pf.pack_pressure_pa(40.0, layout) - pf.bank_pressure_pa(40.0, layout)
    assert extra == pytest.approx(1.5 * 0.5 * 1.1644 * face ** 2)
    assert pf.pack_pressure_pa(40.0, layout, duct_loss_k=0.0) == pf.bank_pressure_pa(40.0, layout)
    assert pf.pack_pressure_pa(-3.0, layout) == 0.0
    stag = AirflowParams(staggered=True)
    assert pf.pack_pressure_pa(40.0, layout, stag, 0.0) == pf.bank_pressure_pa(40.0, layout, stag)
    clean, filtered = (pf.pack_airflow(layout, FAN, duct_loss_k=k).cfm for k in (1.5, 60.0))
    assert filtered < clean == pf.pack_airflow(layout, FAN).cfm
    r = pf.pack_airflow(layout, FAN, duct_loss_k=60.0)
    assert r.pressure_pa == pytest.approx(FAN.pressure_pa(r.cfm))


def test_friction_table_holds_its_ends_and_rises_below_the_charts():
    assert pf.bank_friction(300.0, 1.25) == pytest.approx(0.719) == pf.bank_friction(50.0, 1.25)
    assert pf.bank_friction(40000.0, 2.5, True) == pf.bank_friction(9e5, 4.0, True)
    assert pf.bank_friction(1000.0, 1.25) == pytest.approx(0.438)
    assert pf.bank_friction(1000.0, 1.25, True) == pytest.approx(0.844)
    assert pf.bank_friction(1000.0, 1.0) == pytest.approx(0.438 * 1.25 ** 2)
    mid = pf.bank_friction(math.sqrt(1000.0 * 1500.0), 1.25)                   # straight on log scales
    assert mid == pytest.approx(math.sqrt(0.438 * pf.bank_friction(1500.0, 1.25)))


def test_fan_curves():
    q, p = FAN.curve()
    assert q.tolist() == [0.0, 100.0] and p.tolist() == [150.0, 0.0]
    assert FAN.pressure_pa(25.0) == 112.5 and FAN.pressure_pa(120.0) == 0.0
    assert (FAN.points, FAN.count, FAN.name) == ((), 1, "fan")
    two = pf.PackFan(100.0, 150.0, count=2)
    assert two.pressure_pa(100.0) == 75.0 and pf.pack_airflow(_pack(), two).share == pytest.approx(
        pf.pack_airflow(_pack(), two).cfm / 200.0)
    dipped = pf.PackFan(1.0, 1.0, points=((100.0, 0.0), (0.0, 150.0), (50.0, 40.0)))        # any order, dips below the line
    assert pf.pack_airflow(_pack(), dipped).share == pytest.approx(pf.pack_airflow(_pack(), dipped).cfm / 100.0)
    assert dipped.pressure_pa(50.0) == 40.0 and dipped.pressure_pa(130.0) == 0.0
    assert pf.pack_airflow(_pack(), dipped).cfm < pf.pack_airflow(_pack(), FAN).cfm
    # a curve that stops before zero pressure: past its end the fan gives nothing, so the airflow stops there
    short = pf.PackFan(1.0, 1.0, points=((0.0, 150.0), (10.0, 140.0)))
    assert short.pressure_pa(10.0) == 140.0 and short.pressure_pa(10.001) == 0.0
    assert pf.pack_airflow(_pack(cols=1, pitch=42.0), short).cfm == pytest.approx(10.0)


def test_warnings_and_edge_cases():
    ok = pf.pack_airflow(_pack(), FAN)
    assert ok.warnings == [] and ok.re == pytest.approx(ok.gap_speed_ms * 0.021 / 1.6046e-5)
    assert ok.gap_speed_ms == pf._gap_speed(ok.cfm, _pack(), AirflowParams())
    touching = pf.pack_airflow(_pack(pitch=21.0), FAN)
    assert (touching.cfm, touching.share, touching.pressure_pa, touching.gap_speed_ms, touching.re) == (0, 0, 150.0, 0, 0)
    assert touching.warnings == ["The cells touch, so no air passes between them: treated as still air."]
    tight = pf.pack_airflow(_pack(pitch=26.0), FAN).warnings
    assert tight == ["Cell pitch 26 mm is under 1.25 x the 21 mm can: the pressure-drop charts stop there, so the "
                     "airflow here is an extrapolation. Measure it."]
    assert pf.pack_airflow(_pack(pitch=26.25), FAN).warnings == []
    slow = pf.pack_airflow(_pack(), pf.PackFan(0.5, 1.0))
    assert slow.warnings == [f"Reynolds number {slow.re:.0f} between the cells is outside the 300 to 40000 of the "
                             "pressure-drop charts: the airflow here is an extrapolation."]
    assert slow.share == pytest.approx(slow.cfm / 0.5) and slow.share > 0.0
    assert len(pf.pack_airflow(_pack(), pf.PackFan(5000.0, 90000.0)).warnings) == 1
    dead = pf.pack_airflow(_pack(), pf.PackFan(0.0, 0.0))
    assert dead.cfm == 0.0 and dead.share == 0.0


def test_the_thermal_model_gets_the_real_airflow_and_runs_warmer():
    layout = _pack(20, 21)
    air = pf.airflow_from_fan(layout, FAN, AirflowParams(mode="proxy", h_floor=6.0))
    assert (air.mode, air.h_floor) == ("duct", 6.0) and air.duct_cfm == pf.pack_airflow(layout, FAN).cfm
    assert pf.airflow_from_fan(layout, FAN, duct_loss_k=60.0).duct_cfm < air.duct_cfm
    stag = AirflowParams(staggered=True)
    assert pf.airflow_from_fan(layout, FAN, stag).duct_cfm == pf.pack_airflow(layout, FAN, stag).cfm
    assert 0.5 < pf.pack_airflow(layout, FAN).share < 0.65                    # the app's default pack: about 58 %
    pos = layout.positions_mm()
    rated = AirflowParams(duct_cfm=100.0).duct_h_field(pos)
    assert np.all(air.duct_h_field(pos) < 0.8 * rated)                        # the rating reads far too cool
