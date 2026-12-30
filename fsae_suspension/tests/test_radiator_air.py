"""A radiator core's pressure drop: the measured cores, the CFD numbers and the most air a car's speed can push through."""
import csv
import json
import math
from pathlib import Path

import pytest

from suspension import radiator_air as ra

BENCH = Path(__file__).resolve().parents[1] / "benchmarks" / "radiator_air_drop"
PLAIN = dict(height_mm=280.0, width_mm=280.0, depth_mm=36.0, fin_pitch_mm=1.3, fin_height_mm=8.0, tube_mm=2.0)
LOUVER = dict(louver_pitch_mm=1.3, louver_length_mm=6.5, louver_angle_deg=26.0)
CORES = {"plain": ra.core_from_dict(PLAIN), "louvered": ra.core_from_dict({**PLAIN, **LOUVER})}


def _measured():
    """Measured over calculated drop (dimensionless) for each published point, by paper."""
    out = {}
    with (BENCH / "louvered.csv").open(newline="") as f:
        for r in csv.DictReader(f):
            d = {k: float(v) for k, v in r.items() if k != "paper"}
            core = {k: d[k] for k in ("depth_mm", "fin_pitch_mm", "fin_height_mm", "fin_thickness_mm", *LOUVER)}
            core = ra.core_from_dict(dict(core, height_mm=300.0, width_mm=1000 * d["fin_pitch_mm"],
                                          tube_mm=d["tube_pitch_mm"] - d["fin_height_mm"]))
            out.setdefault(r["paper"], []).append(d["drop_pa"] / ra.pressure_drop_pa(core, d["air_m_s"])["drop_pa"])
    return out


def test_every_measured_louvered_point_is_inside_the_range():
    m = _measured()
    assert {k: len(v) for k, v in m.items()} == {"Dong": 175, "Kim": 15}
    lo, hi = ra.LOUVER_RANGE
    assert all(lo <= x <= hi for v in m.values() for x in v)
    assert sorted(m["Dong"])[87] == pytest.approx(1.11, abs=0.01) and sorted(m["Kim"])[7] == pytest.approx(0.96, abs=0.01)


@pytest.mark.parametrize("re, measured", [(450, 0.060), (1000, 0.036), (2000, 0.026)])
def test_plain_fins_follow_the_measured_michigan_core(re, measured):
    """Fanning f read from Figure 5 of Yang and Clark (1975), core sizes as in scripts/michigan_radiator_predict.py."""
    w, gap, depth = 0.01 / 3.94 - 7.62e-5, 0.0127 - 0.0033, 0.070
    dh = 2 * w * gap / (w + gap)
    f = ra.channel_friction(re, w / gap) / 4 + ra.DEVELOPING_K * dh / (4 * depth)
    assert f == pytest.approx(measured, rel=0.06)


@pytest.mark.parametrize("name", CORES)
def test_the_cfd_numbers_give_the_same_drop(name):
    core, c = CORES[name], ra.cfd_coefficients(CORES[name])
    rho, mu = ra.air_density_kg_m3(25.0), ra.air_props(25.0)[0]
    assert c["fit_error"] < 0.08
    for v in (3.0, 7.0, 12.0):
        fit = c["a_pa_s_m"] * v + c["b_pa_s2_m2"] * v * v
        zone = core.core_depth_m * (mu * c["viscous_1_m2"] * v + 0.5 * rho * c["inertial_1_m"] * v * v)
        assert zone == pytest.approx(fit, rel=1e-9)
        assert fit == pytest.approx(ra.pressure_drop_pa(core, v)["drop_pa"], rel=0.08)


@pytest.mark.parametrize("name", CORES)
def test_the_most_air_uses_all_the_push(name):
    core, m = CORES[name], ra.most_air(CORES[name], 20.0)
    assert m["push_pa"] == pytest.approx(0.5 * ra.air_density_kg_m3(25.0) * 400.0)
    assert ra.pressure_drop_pa(core, m["face_m_s"])["drop_pa"] == pytest.approx(m["push_pa"], rel=1e-6)
    assert ra.pressure_drop_pa(core, m["low_m_s"])["high_pa"] == pytest.approx(m["push_pa"], rel=1e-6)
    assert m["low_kg_s"] < m["kg_s"] < m["high_kg_s"]
    assert m["kg_s"] == pytest.approx(ra.air_density_kg_m3(25.0) * core.face_area_m2 * m["face_m_s"])


def test_louvers_deeper_cores_and_more_fins_are_harder_to_get_through():
    def drop(**kw):
        return ra.pressure_drop_pa(ra.core_from_dict({**PLAIN, **LOUVER, **kw}), 5.0)["drop_pa"]
    assert ra.pressure_drop_pa(CORES["plain"], 5.0)["drop_pa"] < 0.5 * drop()
    assert drop() < drop(depth_mm=50.0) < 2 * drop() and drop() < drop(fin_pitch_mm=1.0)
    assert ra.pressure_drop_pa(CORES["plain"], 0.0) == dict(drop_pa=0.0, low_pa=0.0, high_pa=0.0)


def test_a_nearly_open_core_lets_air_through_at_no_more_than_the_cars_speed():
    core = ra.core_from_dict(dict(PLAIN, depth_mm=5.0, fin_pitch_mm=10.0, fin_height_mm=30.0))
    assert ra.most_air(core, 10.0)["high_m_s"] <= 10.0


@pytest.mark.parametrize("change", [dict(depth_mm=0.0), dict(unknown=1.0), dict(louver_pitch_mm=1.3), dict(fin_thickness_mm=2.0),
                                    dict(LOUVER, louver_length_mm=9.0)])
def test_impossible_cores_are_refused(change):
    with pytest.raises(ValueError):
        ra.pressure_drop_pa(ra.core_from_dict({**PLAIN, **change}), 5.0)


def test_other_impossible_inputs_are_refused():
    with pytest.raises(ValueError):
        ra.core_from_dict({k: v for k, v in PLAIN.items() if k != "tube_mm"})
    with pytest.raises(ValueError):
        ra.pressure_drop_pa(CORES["plain"], -1.0)
    with pytest.raises(ValueError):
        ra.most_air(CORES["plain"], 0.0)


def test_command_line_and_report(tmp_path, capsys):
    f = tmp_path / "core.json"
    f.write_text(json.dumps({"core": {**PLAIN, **LOUVER}, "speeds_m_s": [5], "car_m_s": 20}), encoding="utf-8")
    assert ra.main(["--config", str(f)]) == 0
    out = capsys.readouterr().out
    assert out.strip() == ra.report(CORES["louvered"], speeds_m_s=(5,), car_m_s=20)
    assert "At 72 km/h" in out and "louvered fins" in out and "not blind" in out
    assert "km/h" not in ra.report(CORES["plain"]) and not math.isnan(ra.cfd_coefficients(CORES["plain"])["a_pa_s_m"])


def test_app_panel():
    from streamlit.testing.v1 import AppTest
    at = AppTest.from_string("from ui import radiator_air\nradiator_air.render()\n", default_timeout=60).run()
    assert not at.exception and "louvered fins" in at.text[0].value and "porous zone" in at.text[0].value
    at.radio(key="ra_fins").set_value("Plain").run()
    assert not at.exception and "plain fins" in at.text[0].value
    at.number_input(key="ra_fin_thickness_mm").set_value(0.5).run()
    at.number_input(key="ra_fin_pitch_mm").set_value(0.5).run()
    assert "Could not calculate it" in at.error[0].value
