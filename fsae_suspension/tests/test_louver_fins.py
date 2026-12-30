"""Louvered fins: the published formula against a published measured radiator (an open check), and its inputs."""
import csv
from dataclasses import replace
from pathlib import Path

import pytest

from suspension import radiator_check as rc
from suspension import radiator_geometry as rg

DATA = Path(__file__).resolve().parents[1] / "benchmarks" / "louver_measured" / "michigan_louvered.csv"
CORE = rg.FlatTubeCore(0.305, 0.305, 0.070, 24, 0.0027, 0.0694, round(0.305 * 394), gap_m=0.0094,
                       fin_thickness_m=7.62e-5, louver=rg.Louver(0.00173, 0.00634, 30.0))
DP = rc.RadiatorDesignPoint(300.0, 250.0, 32.0, 2, 1.6, 30.0, 65.0, 1500.0, 30.0, 8.0, fin_gaps_mm=[8.0],
                            louver_pitch_mm=1.2, louver_length_mm=6.0, louver_angle_deg=27.0)


def _j(core, re):
    mu, _, pr = rg.air_props(20.0)
    w = core.core_width_m / core.fins_per_row - core.fin_thickness_m
    dh, free = 2 * w * core.gap() / (w + core.gap()), (core.n_channels - 1) * core.fins_per_row * w * core.gap()
    g = re * mu / dh
    return rg.ua_from_geometry(core, g * free, 1.0, 20.0, 88.0)["h_air"] / (g * rg.AIR_CP_J_KGK) * pr ** (2 / 3)


def test_every_measured_point_is_within_12_percent_from_dimensions_alone():
    with DATA.open(newline="") as f:
        rows = [(float(r["re"]), float(r["j_measured"])) for r in csv.DictReader(f)]
    assert len(rows) == 7
    assert max(abs(_j(CORE, re) / j - 1) for re, j in rows) < 0.125
    assert min(abs(_j(replace(CORE, louver=None), re) / j - 1) for re, j in rows) > 0.35     # as plain fins: far off


def test_every_published_point_is_inside_the_stated_error_range():
    with DATA.with_name("two_papers.csv").open(newline="") as f:
        rows = [{k: v if k == "paper" else float(v) for k, v in r.items()} for r in csv.DictReader(f)]
    assert len(rows) == 211 and {r["paper"] for r in rows} == {"Kim", "Dong"}
    errors = []
    for r in rows:
        j = rg.j_louver(r["re_louver"], rg.Louver(r["louver_pitch_mm"] / 1e3, r["louver_length_mm"] / 1e3,
                                                  r["louver_angle_deg"]),
                        fin_pitch_m=r["fin_pitch_mm"] / 1e3, gap_m=r["fin_height_mm"] / 1e3, depth_m=r["depth_mm"] / 1e3,
                        tube_pitch_m=r["tube_pitch_mm"] / 1e3, fin_thickness_m=r["fin_thickness_mm"] / 1e3)
        lo, hi = rg.louver_error_range(r["re_louver"], r["fin_pitch_mm"] / 1e3, r["louver_pitch_mm"] / 1e3)
        assert lo <= r["j_measured"] / j <= hi
        errors.append(j / r["j_measured"] - 1)
    assert min(errors) == pytest.approx(-0.24, abs=0.01) and max(errors) == pytest.approx(0.94, abs=0.01)
    with DATA.open(newline="") as f:
        for r in csv.DictReader(f):
            re = float(r["re"])
            lo, hi = rg.louver_error_range(re * 1.73 / 3.9, 2.54e-3, 1.73e-3)
            assert lo <= float(r["j_measured"]) / _j(CORE, re) <= hi


def test_the_formula_by_hand():
    lv = rg.Louver(0.001, 0.001, 90.0)
    ones = dict(fin_pitch_m=0.001, gap_m=0.001, depth_m=0.001, tube_pitch_m=0.001, fin_thickness_m=0.001)
    assert rg.j_louver(100.0, lv, **ones) == pytest.approx(100.0 ** -0.49)
    assert rg.j_louver(100.0, replace(lv, length_m=0.002), **ones) == pytest.approx(100.0 ** -0.49 * 2 ** 0.68)


def test_louvers_raise_the_rating_and_drop_the_plain_fin_factor():
    r = rc.check(DP)
    plain = rc.check(replace(DP, louver_pitch_mm=None, louver_length_mm=None, louver_angle_deg=None))
    assert r["louvered"] and not plain["louvered"] and r["model_factor"] == 1.0
    assert r["rows"][0]["q_kw"] == r["rows"][0]["q_factored_kw"] > plain["rows"][0]["q_kw"]
    assert rc.summary(r).endswith(rc.LOUVERED) and "Plain fins" not in rc.summary(r)


def test_an_air_speed_outside_the_formulas_range_is_said():
    assert "outside the range" not in rc.summary(rc.check(DP))
    assert "outside the range" in rc.summary(rc.check(replace(DP, air_m3_h=100.0)))


@pytest.mark.parametrize("bad", [dict(louver_angle_deg=None), dict(louver_length_mm=8.5), dict(louver_pitch_mm=0.0)])
def test_incomplete_or_impossible_louvers_are_refused(bad):
    with pytest.raises(ValueError, match="louver"):
        rc.check(replace(DP, **bad))


def test_the_app_panel_takes_louvers_and_its_saved_file_loads_again():
    from streamlit.testing.v1 import AppTest

    from ui import radiator_check as ui
    at = AppTest.from_string("from ui import radiator_check\nradiator_check.render()\n", default_timeout=60).run()
    at.radio(key="rc_fins").set_value("Louvered").run()
    assert not at.exception and "Louvered fins:" in at.text[0].value and "heat (kW)" in at.dataframe[0].value
    saved = {f: getattr(DP, f) for f in DP.__dataclass_fields__}
    vals = ui.session_values_from_json(saved)
    assert vals["rc_fins"] == "Louvered" and vals["rc_la"] == 27.0
    plain = ui.session_values_from_json({**saved, **dict.fromkeys(ui._LOUVERS)})
    assert plain["rc_fins"] == "Plain" and "rc_la" not in plain
