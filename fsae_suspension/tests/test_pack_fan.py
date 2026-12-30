"""The airflow a fan moves through a battery pack: the pressure drop against Zukauskas' charts (ht), the operating
point against an independent root finder, and what must happen when a pack gets longer or tighter.
Open channels and full fan curves too. Limits: docs/ACCUMULATOR_HARNESS_BENCHMARK_PLAN.md, addenda 5 and 6."""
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


F1 = json.loads((REF / "f1_open_channels.json").read_text(encoding="utf-8"))
HUMP = ((0.0, 100.0), (15.0, 20.0), (25.0, 120.0), (100.0, 0.0))                # stalls at 15 cfm and recovers


def test_open_channels_split_the_air_as_an_independent_solution_does():
    assert len(F1["points"]) == 48
    for p in F1["points"]:
        layout, air = _pack(4, p["rows"], p["pitch_m"] * 1000), AirflowParams(staggered=p["staggered"])
        gap = pf.Bypass(p["channel_mm"], 2)
        r = pf.pack_airflow(layout, FAN, air, bypass=gap)
        assert r.cfm == pytest.approx(p["cells_cfm"], rel=0.03)                    # registered
        assert r.bypass_cfm == pytest.approx(p["channels_cfm"], rel=0.05)          # registered
        assert r.cfm == pytest.approx(p["cells_cfm"], rel=0.006)                   # what it reached
        assert r.bypass_cfm == pytest.approx(p["channels_cfm"], rel=0.015)
        total = r.cfm + r.bypass_cfm
        assert FAN.pressure_pa(total) == pytest.approx(pf.pack_pressure_pa(r.cfm, layout, air), rel=1e-6)
        assert pf.cells_share_cfm(total, layout, gap, air) == pytest.approx(r.cfm, rel=1e-6)
        assert r.share == pytest.approx(r.cfm / 100.0)


def test_no_channel_changes_nothing_and_wider_ones_never_help_the_cells():
    layout = _pack(cols=20)
    plain = pf.pack_airflow(layout, FAN)
    assert plain.bypass_cfm == 0.0 and pf.Bypass(5.0).count == 1
    for none in (pf.Bypass(0.0, 2), pf.Bypass(5.0, 0)):
        assert pf.pack_airflow(layout, FAN, bypass=none) == plain
    flows = [pf.pack_airflow(layout, FAN, bypass=pf.Bypass(w, 2)) for w in (0.5, 1, 2, 5, 10, 20, 50, 100)]
    assert all(b.cfm < a.cfm and b.bypass_cfm > a.bypass_cfm for a, b in zip(flows, flows[1:]))
    assert flows[0].cfm < plain.cfm
    assert pf.bypass_cfm(50.0, layout, pf.Bypass(5.0, 3)) == pytest.approx(3 * pf.bypass_cfm(50.0, layout, pf.Bypass(5.0)))
    assert pf.bypass_cfm(0.0, layout, pf.Bypass(5.0)) == pf.bypass_cfm(-1.0, layout, pf.Bypass(5.0)) == 0.0
    assert pf.bypass_cfm(50.0, layout, None) == 0.0


@pytest.mark.parametrize("pa, width", [(0.5, 2.0), (400.0, 90.0)])
def test_channel_flow_by_hand(pa, width):
    layout, w = _pack(cols=20), width / 1000.0
    v = pf.bypass_cfm(pa, layout, pf.Bypass(width)) * 0.000471947443 / (w * 0.070)
    dh = 2 * w * 0.070 / (w + 0.070)
    re_ = v * dh / 1.6046e-5
    f = pf.channel_friction(re_, min(w, 0.070) / max(w, 0.070))
    assert (re_ < 2300.0) == (width == 2.0)
    assert (1.5 + f * 20 * 0.027 / dh) * 0.5 * 1.1644 * v * v == pytest.approx(pa, rel=1e-6)
    assert pf.bypass_cfm(pa, layout, pf.Bypass(width), duct_loss_k=9.0) < pf.bypass_cfm(pa, layout, pf.Bypass(width))
    short = AirflowParams(cell_length_mm=35.0)
    assert pf.bypass_cfm(pa, layout, pf.Bypass(width), short) < pf.bypass_cfm(pa, layout, pf.Bypass(width))


def test_channel_friction_against_known_values():
    # f Re (Darcy) from Shah and London's tables: parallel plates 96, 1:2 rectangle 62.19, square 56.91
    for aspect, fre in ((0.0, 96.0), (0.5, 62.19), (1.0, 56.91)):
        assert pf.channel_friction(1000.0, aspect) * 1000.0 == pytest.approx(fre, rel=0.001)
    assert pf.channel_friction(10000.0, 0.5) == pytest.approx(0.0316)
    assert pf.channel_friction(2200.0, 1.0) == pytest.approx(56.91 / 2200.0, rel=0.001)


def test_measured_airflow_is_shared_with_the_channels():
    layout, gap = _pack(cols=20), pf.Bypass(5.0, 2)
    assert pf.cells_share_cfm(40.0, layout, None) == pytest.approx(40.0)
    part = pf.cells_share_cfm(40.0, layout, gap)
    assert part + pf.bypass_cfm(pf.pack_pressure_pa(part, layout), layout, gap) == pytest.approx(40.0)
    assert 0.0 < part < 40.0 and pf.cells_share_cfm(-1.0, layout, gap) == pf.cells_share_cfm(0.0, layout, gap) == 0.0
    assert pf.cells_share_cfm(40.0, _pack(pitch=21.0), gap) == 0.0
    assert pf.cells_share_cfm(40.0, layout, gap, duct_loss_k=60.0) != pytest.approx(part, rel=0.01)
    stag = AirflowParams(staggered=True)
    assert pf.cells_share_cfm(40.0, layout, gap, stag) < part


@pytest.mark.parametrize("points", [((0.0, 150.0), (20.0, 70.0), (40.0, 50.0), (60.0, 40.0), (80.0, 25.0), (100.0, 0.0)),
                                    ((0.0, 300.0), (30.0, 250.0), (60.0, 120.0), (90.0, 0.0))])
def test_full_curves_match_an_independent_root_finder(points):
    q, p = np.array(points).T
    for cols in (2, 6, 20):
        for gap in (None, pf.Bypass(5.0, 2)):
            layout = _pack(cols=cols)
            r = pf.pack_airflow(layout, pf.PackFan(1.0, 1.0, points=points), bypass=gap)

            def spare(x, a=layout, g=gap):
                dp = pf.pack_pressure_pa(x, a)
                return np.interp(x + pf.bypass_cfm(dp, a, g), q, p) - dp

            assert r.cfm == pytest.approx(brentq(spare, 1e-9, q[-1], xtol=1e-12), rel=1e-3)        # registered 0.1 %
            assert r.warnings == []


def test_a_curve_met_more_than_once_gives_the_lowest_airflow_and_says_so():
    layout = _pack(cols=6)
    r = pf.pack_airflow(layout, pf.PackFan(1.0, 1.0, points=HUMP))
    roots = []
    q, p = np.array(HUMP).T
    grid = np.linspace(0.01, 100.0, 5000)
    gap = np.interp(grid, q, p) - [pf.pack_pressure_pa(x, layout) for x in grid]
    for a, b, ga, gb in zip(grid, grid[1:], gap, gap[1:]):
        if ga > 0 >= gb:
            roots.append(0.5 * (a + b))
    assert len(roots) > 1                                                   # or the case tests nothing
    assert r.cfm == pytest.approx(roots[0], abs=0.02)
    assert r.warnings == [f"The fan's curve meets this pack at {len(roots)} airflows, so the fan can surge between them. "
                          "This is the lowest. Pick a fan that meets the pack only once."]
    once = pf.pack_airflow(_pack(cols=2, pitch=42.0), pf.PackFan(1.0, 1.0, points=HUMP))      # an easy pack: past the hump
    assert once.warnings == [] and once.cfm > 40.0


def test_a_curve_that_stops_early_says_so():
    short = pf.pack_airflow(_pack(cols=1, pitch=42.0), pf.PackFan(1.0, 1.0, points=((0.0, 150.0), (10.0, 140.0))))
    assert short.warnings == ["The fan's curve stops before the pack does: the airflow is held at its last point. Add "
                              "the points up to zero pressure."]


def test_curves_are_read_from_text_in_datasheet_units():
    want = ((0.0, 150.0), (50.0, 40.0), (100.0, 0.0))
    for text in ("0 150\n50 40\n100 0", "100,0\n0,150\n\n50,40\n", "0;150\n50;\t40\n100 ; 0", "0, 150\n50, 40\n100, 0"):
        assert pf.parse_curve(text) == want
    (q0, p0), (q1, p1) = pf.parse_curve("1,5 0,8\n3 0", "m³/min", "inH₂O")
    assert (q0, q1) == (pytest.approx(52.972, rel=1e-4), pytest.approx(105.944, rel=1e-4))
    assert (p0, p1) == (pytest.approx(199.27, rel=1e-4), 0.0)
    assert pf.parse_curve("60 10\n120 0", "m³/h", "mmH₂O")[0] == (pytest.approx(35.3147, rel=1e-5), pytest.approx(98.0665))


@pytest.mark.parametrize("text, message", [
    ("0 150\n\nabc", "Line 3 needs two numbers, airflow then pressure: 'abc'"),
    ("0 150\n1 2 3", "Line 2 needs two numbers, airflow then pressure: '1 2 3'"),
    ("0 150\n5", "Line 2 needs two numbers, airflow then pressure: '5'"),
    ("0 150\n-5 20", "Line 2 has a negative or infinite number: '-5 20'"),
    ("0 150\n5 -20", "Line 2 has a negative or infinite number: '5 -20'"),
    ("inf 150\n5 20", "Line 1 has a negative or infinite number: 'inf 150'"),
    ("0 inf\n5 20", "Line 1 has a negative or infinite number: '0 inf'"),
    ("5 150\n5 20", "Two points have the same airflow."),
    ("0 150", "A curve needs at least two points."), ("", "A curve needs at least two points.")])
def test_a_wrong_curve_says_which_line(text, message):
    with pytest.raises(ValueError) as e:
        pf.parse_curve(text)
    assert str(e.value) == message


def test_channels_reach_the_thermal_model():
    layout, gap = _pack(20, 21), pf.Bypass(10.0, 2)
    air = pf.airflow_from_fan(layout, FAN, bypass=gap)
    assert air.duct_cfm == pf.pack_airflow(layout, FAN, bypass=gap).cfm < pf.airflow_from_fan(layout, FAN).duct_cfm
    filtered = pf.pack_airflow(layout, FAN, duct_loss_k=60.0, bypass=gap)
    assert filtered.bypass_cfm == pf.bypass_cfm(filtered.pressure_pa, layout, gap, duct_loss_k=60.0)
    assert FAN.pressure_pa(filtered.cfm + filtered.bypass_cfm) == pytest.approx(filtered.pressure_pa)
    assert pf.airflow_from_fan(layout, FAN, None, 60.0, gap).duct_cfm == filtered.cfm


def test_warm_air_takes_pressure_from_the_fan():
    warm = pf.PackFan(100.0, 150.0, air_c=35.0)
    assert FAN.air_c == 20.0
    assert warm.pressure_pa(0.0) == pytest.approx(150.0 * 293.15 / 308.15) and warm.curve()[0].tolist() == [0.0, 100.0]
    assert 0.97 < pf.pack_airflow(_pack(), warm).cfm / pf.pack_airflow(_pack(), FAN).cfm < 0.99


def test_short_cells_make_the_channels_shorter_too():
    layout, gap, short = _pack(cols=20), pf.Bypass(10.0, 2), AirflowParams(cell_length_mm=35.0)
    r = pf.pack_airflow(layout, FAN, short, bypass=gap)
    assert r.bypass_cfm == pf.bypass_cfm(r.pressure_pa, layout, gap, short)
    assert FAN.pressure_pa(r.cfm + r.bypass_cfm) == pytest.approx(r.pressure_pa, rel=1e-6)


@pytest.mark.parametrize("area", [5.0, 20.0, 60.0])
@pytest.mark.parametrize("fan", [FAN, pf.PackFan(1.0, 1.0, points=((0, 400), (30, 300), (60, 90), (70, 0)), count=2, air_c=35.0)])
def test_an_opening_against_an_independent_root_finder(fan, area):
    lay = _pack(rows=12, cols=9)
    def spare(q):
        v = q * 0.000471947443 / (0.6 * area / 1e4)
        return fan.pressure_pa(q) - 0.5 * 1.1644 * v * v - pf.pack_pressure_pa(q, lay)
    want = brentq(spare, 1e-6, float(fan.curve()[0][-1]))
    r = pf.pack_airflow(lay, fan.through_opening(area))
    assert r.cfm == pytest.approx(want, rel=1e-3)
    assert r.cfm < pf.pack_airflow(lay, fan).cfm and not r.warnings


def test_openings_at_the_edges():
    behind = FAN.through_opening(20.0)
    assert FAN.through_opening(0.0) is FAN and behind.count == 1
    assert behind.stall_pa == pytest.approx(150.0) and behind.free_cfm == behind.curve()[0][-1] < 100.0
    assert behind.pressure_pa(behind.free_cfm) == 0.0
    assert pf.pack_airflow(_pack(), FAN.through_opening(1e6)).cfm == pytest.approx(pf.pack_airflow(_pack(), FAN).cfm, rel=1e-4)
    dead = pf.PackFan(50.0, 0.0)
    assert dead.through_opening(20.0) is dead
    early = pf.PackFan(1.0, 1.0, points=((0, 400), (30, 380)))                 # the curve ends before the opening stops it
    cut = early.through_opening(200.0)
    assert cut.free_cfm == 30.0 and 370.0 < cut.pressure_pa(30.0) < 380.0
    assert any("stops before the pack does" in w for w in pf.pack_airflow(_pack(), cut).warnings)


def test_openings_and_fans_too_small_to_matter_still_count():
    assert pf.opening_pressure_pa(0.0, 0.0) == 0.0 and pf.opening_pressure_pa(3.0, 0.5) == pytest.approx(
        0.5 * 1.1644 * (3.0 * 0.000471947443 / (0.6 * 0.5e-4)) ** 2)
    assert FAN.through_opening(0.5).free_cfm < 5.0
    weak = pf.PackFan(50.0, 0.8, air_c=35.0)
    assert weak.through_opening(20.0).free_cfm < 40.0
    warm = pf.PackFan(1.0, 1.0, points=((0, 400), (60, 0)), air_c=35.0).through_opening(20.0)
    assert warm.stall_pa == pytest.approx(400.0)
    # a curve that ends with half a pascal to spare is not cut short
    end = 0.5 + pf.opening_pressure_pa(30.0, 200.0)
    assert pf.PackFan(1.0, 1.0, points=((0, 400), (30, end))).through_opening(200.0).free_cfm == 30.0
