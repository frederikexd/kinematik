"""A radiator measured once: made-up points for the logic, and the published louvered core for the method."""
import csv
import json
import math
from dataclasses import replace
from pathlib import Path

import pytest

from suspension import cooling
from suspension import radiator_check as rc
from suspension import radiator_from_point as rp

P = rp.MeasuredPoint(air_m3_h=1000.0, coolant_lpm=20.0, coolant_in_c=80.0, air_in_c=25.0, heat_kw=6.0)


def test_the_measured_point_is_reproduced_and_heat_follows_the_flow_scaled_ua():
    r = rp.predict(P, [500.0, 1000.0, 2000.0])
    assert r["rows"][1]["heat_kw"] == pytest.approx(6.0, rel=1e-9)
    w = cooling.coolant("water")
    m, c = 1000 / 3600 * rc.air_density_kg_m3(25.0), 20 / 60000 * w.rho_kg_m3
    q = cooling.radiator_heat_w(ua_w_per_k=cooling.ua_at_flow(r["ua_w_per_k"], m, 2 * m), air_mass_flow_kg_s=2 * m,
                                coolant_mass_flow_kg_s=c, coolant_cp_j_kgk=w.cp_j_kgk, coolant_in_c=80.0,
                                air_in_c=25.0)["q_w"]
    assert r["rows"][2]["heat_kw"] == pytest.approx(q / 1000, rel=1e-9)
    assert r["rows"][0]["heat_kw"] < 6.0 < r["rows"][2]["heat_kw"]


def test_heat_and_temperature_drop_are_the_same_measurement():
    w = cooling.coolant("water")
    drop = 6000.0 / (20 / 60000 * w.rho_kg_m3 * w.cp_j_kgk)
    d = rp.MeasuredPoint(1000.0, 20.0, 80.0, 25.0, coolant_drop_c=drop)
    assert rp.rated_ua_w_per_k(d) == pytest.approx(rp.rated_ua_w_per_k(P), rel=1e-9)


def test_untested_range_changed_coolant_flow_and_poor_sensors_are_said():
    s = rp.summary(rp.predict(P, [499.0, 500.0, 2000.0, 2001.0]))
    assert s.count("untested: outside") == 2 and "A second one" in s and "coolant flow differs" not in s and "sensor error" not in s
    poor = rp.MeasuredPoint(1000.0, 20.0, 80.0, 25.0, heat_kw=6.0, sensor_error_c=1.0)
    s = rp.summary(rp.predict(poor, [1500.0], coolant_lpm=30.0))
    assert "coolant flow differs" in s and "The sensor error is 2" in s


def test_heat_scales_with_the_temperature_difference():
    half = rp.predict(P, [1000.0], coolant_in_c=52.5)["rows"][0]["heat_kw"]
    assert half == pytest.approx(3.0, rel=0.01)


@pytest.mark.parametrize("kw", [dict(heat_kw=None), dict(coolant_drop_c=3.0), dict(heat_kw=500.0), dict(heat_kw=-1.0),
                                dict(air_m3_h=0.0), dict(coolant_in_c=20.0), dict(sensor_error_c=-0.1)])
def test_impossible_measurements_are_refused(kw):
    base = dict(air_m3_h=1000.0, coolant_lpm=20.0, coolant_in_c=80.0, air_in_c=25.0, heat_kw=6.0)
    with pytest.raises(ValueError):
        rp.predict(rp.MeasuredPoint(**{**base, **kw}), [1000.0])
    with pytest.raises(ValueError):
        rp.predict(P, [])


def _second(n):
    """A made-up second point, at twice the air flow, of a radiator whose UA follows the air flow to the power n."""
    w = cooling.coolant("water")
    ua = rp.rated_ua_w_per_k(P) * 2 ** n
    q = cooling.radiator_heat_w(ua_w_per_k=ua, air_mass_flow_kg_s=2000 / 3600 * rc.air_density_kg_m3(25.0),
                                coolant_mass_flow_kg_s=20 / 60000 * w.rho_kg_m3, coolant_cp_j_kgk=w.cp_j_kgk,
                                coolant_in_c=80.0, air_in_c=25.0)["q_w"]
    return rp.MeasuredPoint(2000.0, 20.0, 80.0, 25.0, heat_kw=q / 1000)


def test_a_second_point_gives_the_exponent_and_a_smaller_range():
    b = _second(0.7)
    assert rp.air_exponent(P, b) == pytest.approx(0.7, rel=1e-6)
    one, two = rp.predict(P, [1500.0, 2000.0]), rp.predict(P, [1500.0, 2000.0, 3000.0, 3001.0, 600.0], second=b)
    assert two["rows"][1]["heat_kw"] == pytest.approx(b.heat_kw, rel=1e-6)
    for a, c in zip(one["rows"], two["rows"]):
        assert c["high_kw"] - c["low_kw"] < a["high_kw"] - a["low_kw"]
        assert a["low_kw"] < a["heat_kw"] < a["high_kw"]
    assert [r["tested_range"] for r in two["rows"]] == [True, True, True, False, False]


def test_two_points_that_cannot_show_the_exponent_are_refused():
    for bad, msg in ((replace(_second(0.7), air_m3_h=1200.0), "1.5 times apart"),
                     (replace(_second(0.7), coolant_lpm=30.0), "same coolant flow"),
                     (_second(0.05), "don't fit one radiator")):
        with pytest.raises(ValueError, match=msg):
            rp.predict(P, [1500.0], second=bad)


def test_the_verdict_uses_the_range_not_the_middle():
    row = rp.predict(P, [1500.0])["rows"][0]
    assert rp.verdict(row, 0.99 * row["low_kw"]).startswith("Enough")
    assert rp.verdict(row, row["heat_kw"]).startswith("Too close")
    assert rp.verdict(row, 1.01 * row["high_kw"]).startswith("Not enough")
    assert rp.verdict(rp.predict(P, [5000.0])["rows"][0], 1.0).startswith("Untested")


def test_the_ranges_hold_on_20_measured_heat_exchangers():
    """The measured air films (j x Re) of 20 published exchangers, with 0, 10 and 25 % of the resistance on the water
    side at the reference: each range must hold at least 99 % of what was measured."""
    root = Path(__file__).resolve().parents[1] / "benchmarks"
    films = {"plain": [(500, 0.01775), (1000, 0.01172), (1500, 0.00936), (2000, 0.00806)]}
    for path, key in (("louver_measured/two_papers.csv", "re_louver"), ("louver_measured/michigan_louvered.csv", "re"),
                      ("platefin_measured/surface_46_45T.csv", "re")):
        with (root / path).open(newline="") as f:
            for r in csv.DictReader(f):
                name = (path, *(r.get(k) for k in ("fin_pitch_mm", "fin_height_mm", "depth_mm", "louver_angle_deg")))
                films.setdefault(name, []).append((float(r[key]), float(r["j_measured"])))
    assert len(films) == 20
    one, two, mid = [], [], []
    for points in films.values():
        h = sorted((re, j * re) for re, j in points)
        for share in (0.0, 0.10, 0.25):
            for i, (r0, h0) in enumerate(h):
                ua = [(r, 1 / ((1 - share) * h0 / x + share)) for r, x in h]
                for r, u in ua:
                    k = r / r0
                    if k != 1 and rp.TESTED_LOW <= k <= rp.TESTED_HIGH:
                        ends = [k ** e for e in rp.EXPONENT_RANGE]
                        one.append(min(ends) * (1 - rp.ONE_POINT_MARGIN) <= u <= max(ends) * (1 + rp.ONE_POINT_MARGIN))
                        mid.append(abs(cooling.ua_at_flow(1.0, 1.0, k) / u - 1))
                for r1, u1 in ua[i + 1:]:
                    if r1 / r0 < rp.MIN_POINT_RATIO:
                        continue
                    n = math.log(u1) / math.log(r1 / r0)
                    two += [abs((r / r0) ** n / u - 1) <= rp.TWO_POINT_MARGIN for r, u in ua if r not in (r0, r1)
                            and r0 / rp.TWO_POINT_REACH <= r <= r1 * rp.TWO_POINT_REACH]
    assert sum(one) / len(one) > 0.99 and sum(two) / len(two) > 0.99
    assert sum(m <= 0.20 for m in mid) / len(mid) == pytest.approx(0.89, abs=0.01)
    assert sum(m <= 0.10 for m in mid) / len(mid) == pytest.approx(0.55, abs=0.01) and max(mid) < 0.40


def test_command_line(tmp_path, capsys):
    f = tmp_path / "point.json"
    f.write_text(json.dumps({"point": dict(air_m3_h=1000, coolant_lpm=20, coolant_in_c=80, air_in_c=25, heat_kw=6),
                             "air_flows_m3_h": [1500], "coolant_in_c": 90}), encoding="utf-8")
    assert rp.main(["--config", str(f)]) == 0
    assert capsys.readouterr().out.strip() == rp.summary(rp.predict(P, [1500.0], coolant_in_c=90.0))


def test_app_panel_predicts_and_warns():
    from streamlit.testing.v1 import AppTest
    at = AppTest.from_string("from ui import radiator_from_point\nradiator_from_point.render()\n",
                             default_timeout=60).run()
    assert not at.exception and len(at.dataframe[0].value) == 6 and not at.warning
    assert "against 8 kW" in at.info[0].value
    at.checkbox(key="rp_two").set_value(True).run()
    assert not at.exception and not at.error
    at.number_input(key="rp_err").set_value(1.0).run()
    assert "Match the two sensors" in at.warning[0].value
    at.number_input(key="rp_tc").set_value(20.0).run()
    assert "Could not predict" in at.error[0].value


def test_a_point_it_was_not_given_is_checked_and_can_be_shared_without_its_values():
    second, truth = _second(0.6), rp.predict(P, [1500.0], second=_second(0.6))["rows"][0]["heat_kw"]
    other = replace(P, air_m3_h=1500.0, heat_kw=truth / 1.04)
    c = rp.check(P, other, second)
    assert c["error_percent"] == pytest.approx(4.0) and c["inside"] and not c["notes"]
    text = rp.check_share(c)
    assert "4.0 % too high, inside the range" in text and "two measured points" in text and "Not a registered blind test" in text
    assert not any(v in text for v in ("1500", "1000", f"{truth:.2f}", f"{other.heat_kw:.2f}", "80", "kW"))
    far = rp.check(P, replace(P, air_m3_h=1050.0, heat_kw=12.0))
    assert not far["inside"] and "easy check" in far["notes"][0] and "outside the range" in rp.check_lines(far)
    assert any("sensor" in n for n in rp.check(P, replace(other, sensor_error_c=1.0), second)["notes"])
    with pytest.raises(ValueError, match="same coolant"):
        rp.check(P, replace(other, coolant_key="glycol50"))


def test_the_panel_checks_a_measured_point():
    from streamlit.testing.v1 import AppTest
    at = AppTest.from_string("from ui import radiator_from_point\nradiator_from_point.render()\n", default_timeout=60).run()
    at.checkbox(key="rp_check").set_value(True).run()
    assert not at.exception and not at.error and "You measured" in at.text[0].value and "Checked by" in at.code[0].value


def test_the_rough_check_says_so():
    dp = rc.RadiatorDesignPoint(300.0, 250.0, 32.0, 2, 1.6, 30.0, 65.0, 1500.0, 30.0, 8.0)
    assert rc.summary(rc.check(dp)).endswith(rc.ROUGH)
