"""The Step steer and sine sweep panel (ui/iso7401.py): its defaults reproduce the published figure's car, user inputs
reach the module, the front corner's compliance can be taken in, and bad inputs are refused with the module's reason."""
from pathlib import Path

import pytest

ROOT = str(Path(__file__).resolve().parents[1])


def _panel(hp="None"):
    from streamlit.testing.v1 import AppTest
    src = (f"import sys\nsys.path.insert(0, {ROOT!r})\n"
           "from suspension.kinematics import Hardpoints\n"
           "from ui import iso7401\n"
           f"iso7401.render({hp})\n")
    at = AppTest.from_string(src, default_timeout=180)
    at.run()
    return at


def _shown(at):
    """The results table back in the module's layout (it is shown one column per car, one row per metric)."""
    df = at.dataframe[0].value
    assert list(df.columns[:1]) == ["Metric"]
    back = df.set_index("Metric").T
    out = {"Case": list(back.index)}
    out.update({k: [None if v == "–" else float(v) for v in back[k]] for k in back.columns})
    return out


def test_the_defaults_reproduce_the_reference_car():
    from suspension import iso7401 as iso
    from suspension.steering_response import tire_derived_single_track
    at = _panel()
    assert not at.exception and not at.error and not at.warning
    assert not at.button                                         # no corner given, no corner button
    want = iso.table(iso.compare_signs(tire_derived_single_track(), iso.rad_per_n(0.1)))
    got = _shown(at)
    assert got.pop("Case") == want.pop("Case")
    for k, v in want.items():
        assert got[k] == pytest.approx([float("nan") if x is None else x for x in v], nan_ok=True), k
    assert got["Yaw gain (1/s)"] == [9.31, 8.99, 9.64] and got["Understeer (deg/g)"] == [-0.045, 0.096, -0.186]
    assert got["Peak time (ms)"] == [182.0, 184.0, 180.0]          # the published three-way figure, digit for digit
    assert at.number_input(key="iso_ef").value == 0.1                 # a round default anyone can type back in
    shown = at.dataframe[1].value.to_dict(orient="list")
    assert shown == iso.inputs_table(tire_derived_single_track(), 0.1, 1.0, 0.1)   # inputs printed beside results


def test_user_inputs_reach_the_module():
    from suspension import iso7401 as iso
    from suspension.steering_response import tire_derived_single_track
    at = _panel()
    at.checkbox(key="iso_both").uncheck()
    at.number_input(key="iso_v").set_value(8.0)
    at.number_input(key="iso_ef").set_value(-0.2)
    at.number_input(key="iso_delta").set_value(2.0)
    at.number_input(key="iso_ramp").set_value(0.2).run()
    assert not at.exception and not at.warning
    car = tire_derived_single_track(speed_ms=8.0)
    want = iso.table(iso.compare(car, iso.rad_per_n(-0.2), delta_deg=2.0, ramp_s=0.2))
    got = _shown(at)
    for k in ("Understeer (deg/g)", "Response time (ms)", "Peak time (ms)", "Resonance (Hz)"):
        assert got[k] == pytest.approx(want[k]), k
    at.number_input(key="iso_m").set_value(250.0)
    at.number_input(key="iso_iz").set_value(120.0)
    at.number_input(key="iso_cf").set_value(30000.0)
    at.number_input(key="iso_cr").set_value(50000.0)
    at.number_input(key="iso_a").set_value(0.8)
    at.number_input(key="iso_b").set_value(0.75)
    at.number_input(key="iso_sigma").set_value(0.3).run()
    from suspension.steering_response import SingleTrack
    car = SingleTrack(mass_kg=250.0, a_m=0.8, b_m=0.75, iz_kgm2=120.0, speed_ms=8.0, cf_n_per_rad=30000.0,
                      cr_n_per_rad=50000.0, sigma_m=0.3)
    want = iso.table(iso.compare(car, iso.rad_per_n(-0.2), delta_deg=2.0, ramp_s=0.2))
    assert _shown(at)["Yaw gain (1/s)"] == pytest.approx(want["Yaw gain (1/s)"])
    assert len(at.get("plotly_chart")) == 3


def _figures(at):
    import json
    return [json.loads(c.proto.spec) for c in at.get("plotly_chart")]


def test_the_compliant_line_is_dashed_and_the_step_shows_the_first_second():
    at = _panel()
    figs = _figures(at)
    for f in figs:
        dashes = {t["name"]: t["line"]["dash"] for t in f["data"]}
        assert dashes == {"Rigid": "solid", "Compliance understeer": "dash", "Compliance oversteer": "dot"}
        assert len(f["layout"]["yaxis"]["title"]["text"]) <= 20          # short enough not to run into the title
    legend = figs[0]["layout"]["legend"]
    assert (legend["x"], legend["xanchor"], legend["y"], legend["yanchor"]) == (0.98, "right", 0.04, "bottom")
    at.checkbox(key="iso_both").uncheck().run()
    for f in _figures(at):
        assert {t["name"]: t["line"]["dash"] for t in f["data"]} == {"Rigid": "solid", "Compliant": "dash"}
    at.checkbox(key="iso_both").check().run()
    assert figs[0]["layout"]["xaxis"]["range"] == [0.0, 1.0]
    assert "range" not in figs[1]["layout"].get("xaxis", {})
    at.number_input(key="iso_ramp").set_value(0.4).run()
    assert _figures(at)[0]["layout"]["xaxis"]["range"] == [0.0, 2.0]
    at.number_input(key="iso_ramp").set_value(0.9).run()
    assert _figures(at)[0]["layout"]["xaxis"]["range"] == [0.0, 3.0]


def test_the_front_corner_compliance_can_be_taken_in():
    from suspension import iso7401 as iso
    from suspension.compliance import CompliantCorner
    from suspension.kinematics import Hardpoints
    from suspension.steering_response import tire_derived_single_track
    at = _panel("Hardpoints.default()")
    at.button(key="iso_corner").click().run()
    assert not at.exception and not at.warning
    car = tire_derived_single_track()
    want = iso.deg_per_kn(iso.compliance_steer(CompliantCorner.uniform_tube(Hardpoints.default()),
                                               iso.static_front_corner_load(car)))
    assert at.number_input(key="iso_ef").value == pytest.approx(want)
    assert abs(want) < 0.05


def test_both_signs_use_the_size_of_the_input_whatever_its_sign():
    from suspension import iso7401 as iso
    from suspension.steering_response import tire_derived_single_track
    at = _panel()
    at.number_input(key="iso_ef").set_value(-0.1).run()
    want = iso.table(iso.compare_signs(tire_derived_single_track(), iso.rad_per_n(0.1)))
    assert _shown(at)["Understeer (deg/g)"] == want["Understeer (deg/g)"]
    assert _shown(at)["Case"] == ["Rigid", "Compliance understeer", "Compliance oversteer"]


def test_an_impossible_car_is_refused_with_the_modules_reason():
    at = _panel()
    at.number_input(key="iso_ef").set_value(-2000.0).run()
    assert any("reverses the front axle" in w.value for w in at.warning)
    assert not at.exception and not at.dataframe
