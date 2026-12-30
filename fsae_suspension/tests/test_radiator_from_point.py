"""A radiator measured once: made-up points for the logic, and the published louvered core for the method."""
import json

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
    assert s.count("untested: outside") == 2 and "coolant flow differs" not in s and "sensor error" not in s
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
    at.number_input(key="rp_err").set_value(1.0).run()
    assert "Match the two sensors" in at.warning[0].value
    at.number_input(key="rp_tc").set_value(20.0).run()
    assert "Could not predict" in at.error[0].value


def test_the_rough_check_says_so():
    dp = rc.RadiatorDesignPoint(300.0, 250.0, 32.0, 2, 1.6, 30.0, 65.0, 1500.0, 30.0, 8.0)
    assert rc.summary(rc.check(dp)).endswith(rc.ROUGH)
