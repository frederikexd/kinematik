"""The cell temperature method recovers a known cell, keeps a real change in load inside its range, and warns outside its limits."""
import json

import numpy as np
import pytest

from scripts import afa_battery_predict as afa
from suspension import cell_temp_log as ctl


def _log(heat=3e-6, tau=1800.0, air=28.0, seconds=2400, second_half=1.3, start=0.0, dt=0.5):
    """A made-up run (s, A, °C) of a cell that follows the method's own equation."""
    t = np.arange(0.0, seconds, dt)
    i = 30.0 * (1 + np.sin(2 * np.pi * t / 9.0)) * np.where(t > seconds / 2, second_half, 1.0)
    _, i2 = ctl.per_second(t, i)
    c = air + heat * ctl._respond(i2, tau) + start * np.exp(-np.arange(i2.size) / tau)
    return t, i, np.interp(t, np.arange(i2.size), c)


@pytest.mark.parametrize("tau", [500.0, 1800.0, 20000.0])
@pytest.mark.parametrize("whole", [False, True])
def test_a_known_cell_stays_inside_the_range(tau, whole):
    t, i, c = _log(tau=tau, heat=8e-6 if tau < 1000 else 4e-6, start=2.0)
    r = ctl.run(t, i, np.round(c) if whole else c, 1200.0, air_c=28.0)
    assert r["highest_low"] <= c.max() <= r["highest_high"]
    assert r["highest"] == pytest.approx(c.max(), abs=2.5 if whole else 1.0)


def test_nothing_after_the_split_reaches_the_prediction():
    t, i, c = _log()
    other = np.where(t > 1200.0, 99.0, c)
    a, b = ctl.run(t, i, c, 1200.0), ctl.run(t, i, other, 1200.0)
    assert np.array_equal(a["temp_c"], b["temp_c"]) and np.array_equal(a["high_c"], b["high_c"])
    assert b["measured_highest"] == 99.0 and b["inside"] == 0.0


def test_only_the_shape_of_the_current_matters():
    t, i, c = _log()
    assert ctl.run(t, 3.0 * i, c, 1200.0)["highest"] == pytest.approx(ctl.run(t, i, c, 1200.0)["highest"], abs=1e-6)


def test_a_gap_in_the_log_counts_as_no_current():
    _, i2 = ctl.per_second([0, 1, 2, 102, 103, 104], [10.0] * 6)
    assert i2.sum() == pytest.approx(400.0) and i2[3:100].sum() == 0.0


def test_a_harder_second_part_is_hotter_and_outside_the_limits_it_warns():
    t, i, c = _log()
    r = ctl.run(t, i, c, 1200.0, air_c=28.0, harder=2.0)
    assert r["highest"] > ctl.run(t, i, c, 1200.0, air_c=28.0)["highest"] + 3.0
    assert "measured_highest" not in r and any("load" in w for w in r["warnings"])
    assert any("10 °C" in w for w in ctl.run(t, i, c - 30.0, 1200.0)["warnings"])


def test_a_long_stop_is_warned_about():
    t, i, c = _log()
    late = np.where(t > 1200.0, t + 200.0, t)
    assert any("gap of 3 min" in w for w in ctl.run(late, i, c, 1200.0)["warnings"])
    assert not any("gap" in w for w in ctl.run(t, i, c, 1200.0)["warnings"])


def test_the_result_can_be_shared_without_temperatures():
    t, i, c = _log()
    r = ctl.run(t, i, c, 1200.0, air_c=28.0)
    text = ctl.check_share(r, "motor")
    assert "a motor's highest temperature" in text and "first 20 min" in text and "°C" in text and "times the heating load" in text
    assert f"{c.max():.1f}" not in text and f"{r['highest']:.1f}" not in text
    assert ctl.check_share(ctl.run(t, i, c, 1200.0, harder=1.1), "motor") is None


def test_a_part_that_hardly_warms_up_is_refused():
    t, i, c = _log(heat=2e-7)
    with pytest.raises(ValueError, match="rose only"):
        ctl.run(t, i, c, 1200.0)


def test_logs_are_read_with_commas_or_semicolons_and_gaps_in_the_temperature():
    a = "time,current,temp\n" + "".join(f"{k * 0.5},{k},{25 + k if k % 2 else ''}\n" for k in range(40))
    b = "t;I;T\n" + "".join(f"{k * 0.5};{k};{25 + k if k % 2 else ''}\n".replace(".", ",") for k in range(40))
    for text in (a, b):
        t, i, c = ctl.read_log(text)
        assert t[1] == 0.5 and i[3] == 3.0 and np.isnan(c[0]) and c[1] == 26.0
    with pytest.raises(ValueError, match="cannot read"):
        ctl.read_log(a + "12,x,3\n")
    with pytest.raises(ValueError, match="at least every"):
        ctl.read_log("".join(f"{k * 10},1,25\n" for k in range(40)))


def test_the_registered_rule():
    reg = json.loads((afa.BENCH / "predictions.json").read_text(encoding="utf-8"))
    h = reg["highest"]
    assert h["low_c"] < h["temp_c"] < h["high_c"]
    assert afa.verdict(h["temp_c"] + 1.9, 0.95, reg) == "hit"
    assert afa.verdict(h["temp_c"] + 1.9, 0.80, reg) == "partial"
    assert afa.verdict(h["low_c"] + 0.1, 1.0, reg) == "partial"
    assert afa.verdict(h["low_c"] - 1.0, 0.5, reg) == "miss" == afa.verdict(h["high_c"] + 1.0, 0.95, reg)


def test_the_published_result_follows_from_the_registered_rule():
    reg, r = (json.loads((afa.BENCH / n).read_text(encoding="utf-8")) for n in ("predictions.json", "results.json"))
    assert afa.verdict(r["measured_highest_c"], r["share_inside"], reg) == r["verdict"] == "partial"
    assert r["predicted_highest_c"] == reg["highest"]["temp_c"] and r["measured_highest_c"] == 41.0


def test_the_panel_predicts_from_an_uploaded_log():
    pytest.importorskip("streamlit")
    from streamlit.testing.v1 import AppTest
    at = AppTest.from_string("from ui import cell_temp_log\ncell_temp_log.render()\n", default_timeout=60).run()
    assert not at.exception
