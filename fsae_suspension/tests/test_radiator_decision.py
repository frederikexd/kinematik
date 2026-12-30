"""The radiator verdict on made-up radiators: its range, its four answers and what it says to find out next."""
from dataclasses import replace

import pytest

from suspension import radiator_check as rc
from suspension import radiator_decision as rd
from suspension.radiator_geometry import louver_error_range

LOUVERED = rc.RadiatorDesignPoint(300.0, 250.0, 32.0, 2, 1.6, 30.0, 65.0, 1500.0, 30.0, 8.0, fin_gaps_mm=[8.0],
                                  louver_pitch_mm=1.2, louver_length_mm=6.0, louver_angle_deg=27.0)
PLAIN = replace(LOUVERED, louver_pitch_mm=None, louver_length_mm=None, louver_angle_deg=None)


def test_with_nothing_uncertain_but_the_rating_the_range_is_the_ratings_own():
    r = rd.decide(LOUVERED, air_error=0.0, air_path="sealed")
    row = rc.check(LOUVERED)["rows"][0]
    ua, high = row["ua_w_per_k"], louver_error_range(row["re_louver"], 1.6e-3, 1.2e-3)[1]
    assert r["high_kw"] == pytest.approx(rc.heat_from_ua_w(LOUVERED, high * ua) / 1000)
    assert rc.heat_from_ua_w(LOUVERED, ua) / 1000 == pytest.approx(rc.check(LOUVERED)["rows"][0]["q_kw"])
    assert r["low_kw"] < rc.check(LOUVERED)["rows"][0]["q_kw"] < r["high_kw"]


def test_the_four_answers():
    r = rd.decide(LOUVERED)
    for target, expected in ((0.9 * r["low_kw"], "enough"), (0.5 * (r["low_kw"] + r["high_kw"]), "measure"),
                             (1.1 * r["high_kw"], "short"), (1.1 * r["air_limit_kw"], "no_air")):
        got = rd.decide(replace(LOUVERED, target_kw=target))
        assert got["verdict"] == expected
        assert {"enough": "Probably enough", "measure": "measure first", "short": "too small",
                "no_air": "Not enough air"}[expected] in rd.message(got)


def test_what_is_less_known_widens_the_range():
    def width(dp, **kw):
        r = rd.decide(dp, **kw)
        return r["high_kw"] - r["low_kw"]
    assert width(LOUVERED, air_path="open") > width(LOUVERED, air_path="sealed")
    assert width(LOUVERED, air_error=0.4) > width(LOUVERED, air_error=0.1)
    assert width(PLAIN) > width(LOUVERED)


def test_it_names_the_biggest_unknown():
    assert rd.decide(LOUVERED, air_error=0.4)["biggest"] == "air"
    assert rd.decide(PLAIN, air_error=0.05, air_path="sealed")["biggest"] == "fins"
    assert "Measure one point" in rd.message(rd.decide(PLAIN, air_error=0.05, air_path="sealed"))


def test_air_speed_readings():
    assert rd.face_speed([5.0]) == (5.0, 0.30)
    assert rd.face_speed([4.0, 6.0]) == (5.0, pytest.approx(0.2))
    assert rd.face_speed([5.0, 5.0, 5.0]) == (5.0, 0.05)
    for bad in ([], [5.0, 0.0]):
        with pytest.raises(ValueError):
            rd.face_speed(bad)


@pytest.mark.parametrize("kw", [dict(air_error=1.0), dict(air_error=-0.1), dict(air_path="maybe")])
def test_bad_inputs_are_refused(kw):
    with pytest.raises(ValueError):
        rd.decide(LOUVERED, **kw)


def test_the_app_panel_gives_the_verdict_and_uses_the_readings():
    from streamlit.testing.v1 import AppTest
    at = AppTest.from_string("from ui import radiator_check\nradiator_check.render()\n", default_timeout=60).run()
    assert not at.exception and "measure first" in at.info[0].value
    at.radio(key="rc_air_mode").set_value("Air speed through the core (m/s)").run()
    at.text_input(key="rc_readings").set_value("4, 6").run()
    assert not at.exception and "Face velocity 5.00 m/s" in at.text[0].value
    at.text_input(key="rc_readings").set_value("four").run()
    assert "positive numbers" in at.error[0].value
