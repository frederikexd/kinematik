"""The Braking in a turn panel (ui/brake_in_turn.py): its defaults show the module's rigid and compliant runs, user
inputs reach the module, and a run that cannot stay finite is refused with the module's reason."""
from pathlib import Path

import pytest

ROOT = str(Path(__file__).resolve().parents[1])


def _panel():
    from streamlit.testing.v1 import AppTest
    src = f"import sys\nsys.path.insert(0, {ROOT!r})\nfrom ui import brake_in_turn\nbrake_in_turn.render()\n"
    at = AppTest.from_string(src, default_timeout=240)
    at.run()
    return at


def _results(at):
    df = at.dataframe[0].value
    assert list(df.columns) == ["Metric", "Rigid", "Compliant"]
    return {c: [None if v == "–" else float(v) for v in df[c]] for c in ("Rigid", "Compliant")}, list(df["Metric"])


def test_the_defaults_show_the_module_runs():
    from suspension import brake_in_turn as bt
    at = _panel()
    assert not at.exception and not at.error and not at.warning
    got, labels = _results(at)
    car = bt.TwoTrack(cx_r=bt.rad_per_n(0.5))
    want = bt.table(bt.compare(car))
    assert labels == want["Metric"]
    assert got["Rigid"] == pytest.approx(want["Rigid"]) and got["Compliant"] == pytest.approx(want["Compliant"])
    assert got["Compliant"][4] > got["Rigid"][4]                    # rear toe-out under braking tightens the turn
    inputs = at.dataframe[1].value.to_dict(orient="list")
    assert inputs == bt.inputs_table(car, 15.0, 2.5, 0.5)
    assert at.number_input(key="_bit_cxr").value == 0.5
    assert len(at.get("plotly_chart")) == 2


def test_inputs_reach_the_module():
    from suspension import brake_in_turn as bt
    at = _panel()
    at.number_input(key="_bit_cxr").set_value(-0.5)
    at.number_input(key="_bit_bias").set_value(0.6)
    at.number_input(key="_bit_steer").set_value(-2.0).run()
    assert not at.exception and not at.warning
    got, _ = _results(at)
    car = bt.TwoTrack(cx_r=bt.rad_per_n(-0.5), brake_bias_front=0.6)
    want = bt.table(bt.compare(car, steer_deg=-2.0))
    assert got["Rigid"] == pytest.approx(want["Rigid"]) and got["Compliant"] == pytest.approx(want["Compliant"])
    assert got["Compliant"][4] < got["Rigid"][4]                    # rear toe-in under braking opens it


def test_an_extreme_but_legal_car_runs_or_is_refused_with_the_reason():
    at = _panel()
    at.number_input(key="_bit_a").set_value(0.2)
    at.number_input(key="_bit_mux").set_value(0.1)
    at.number_input(key="_bit_brake").set_value(0.0).run()
    assert not at.exception and not at.warning
    got, _ = _results(at)
    assert got["Rigid"] == got["Compliant"]                          # no braking: no braking toe
    at.number_input(key="_bit_sigma").set_value(0.01).run()          # too short for the fixed step
    assert not at.exception and not at.dataframe
    assert at.warning[0].value.startswith("the run did not stay finite")
