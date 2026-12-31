"""The optional brake heat panels in the Rotor thermal view (ui/brake_options.py): they show what
suspension/brake_thermal.py works out, stay off by default, and say when an option does not suit the rotor."""
from pathlib import Path

import pytest

from suspension import brake_thermal as bt

ROOT = str(Path(__file__).resolve().parents[1])


def _panel(call):
    from streamlit.testing.v1 import AppTest
    src = (f"import sys\nsys.path.insert(0, {ROOT!r})\nimport streamlit as st\nfrom ui import brake_options as bo\n"
           f"st.session_state['got'] = {call}\n")
    at = AppTest.from_string(src, default_timeout=120)
    at.run()
    assert not at.exception
    return at


def _metrics(at):
    return {m.label: float(m.value) for m in at.metric}


def test_the_heat_split_is_off_until_switched_on():
    at = _panel("bo.heat_split(220.0, 'grey_cast_iron')")
    assert at.session_state["got"] is None
    mat = bt.material("grey_cast_iron")
    e_r, e_p = bt.effusivity(mat.k_w_mK, mat.rho_kg_m3, mat.cp_j_kgK), bt.effusivity(5.0, 2800.0, 900.0)
    ring = bt.convective_area_m2(220.0, area_factor=2.0)
    want = bt.heat_partition_rotor(rotor_effusivity=e_r, rotor_area_m2=ring, pad_effusivity=e_p, pad_area_m2=0.0036)
    same = e_r / (e_r + e_p)                                   # equal areas cancel
    got = _metrics(at)
    assert got["Rotor share, full swept ring (%)"] == pytest.approx(100 * want, abs=0.06)
    assert got["Rotor share, pad contact area for both (%)"] == pytest.approx(100 * same, abs=0.06)
    at.checkbox(key="_bo_use").check().run()
    assert at.session_state["got"] == pytest.approx(same)       # recommended, so chosen first
    at.radio(key="_bo_basis").set_value("Full swept ring").run()
    assert at.session_state["got"] == pytest.approx(want)


def test_a_split_that_reads_cooler_than_the_default_says_so():
    def said(at):
        return any("reads cooler than with the default" in c.value for c in at.caption)
    at = _panel("bo.heat_split(220.0, 'grey_cast_iron')")
    share = _metrics(at)["Rotor share, pad contact area for both (%)"]
    assert said(at) == (share < 90.0)
    at.number_input(key="_bo_k").set_value(40.0).run()          # a sintered pad takes more of the heat
    assert _metrics(at)["Rotor share, pad contact area for both (%)"] < 90.0 and said(at)
    at.number_input(key="_bo_k").set_value(0.5).run()
    assert _metrics(at)["Rotor share, pad contact area for both (%)"] > 90.0 and not said(at)


def test_a_thin_rotor_does_not_need_a_surface_layer():
    at = _panel("bo.surface_layer(220.0, 4.0, 25.0, 30000.0, 'grey_cast_iron')")
    assert at.info and "use the whole rotor" in at.info[0].value and not at.warning
    m = bt.surface_layer_mass_kg(rho_kg_m3=7150.0, rubbed_area_m2=bt.convective_area_m2(220.0, area_factor=2.0),
                                 layer_mm=2.0)
    assert _metrics(at)["Rise, whole rotor (°C)"] == round(30000.0 / (m * 460.0))
    assert _metrics(at)["Rise, layer only (°C)"] == pytest.approx(2 * 30000.0 / (m * 460.0), abs=1)


def test_a_thick_rotor_runs_hotter_at_the_surface():
    at = _panel("bo.surface_layer(330.0, 32.0, 25.0, 300000.0, 'grey_cast_iron')")
    assert at.warning and "does not reach the middle" in at.warning[0].value and not at.info


def test_a_layer_thicker_than_the_rotor_is_cut_back():
    call = "bo.surface_layer(220.0, st.session_state.get('t', 10.0), 25.0, 30000.0, 'steel')"
    at = _panel(call)
    at.number_input(key="_bo_layer").set_value(4.0).run()
    at.session_state["t"] = 4.0
    at.run()
    assert not at.exception and at.number_input(key="_bo_layer").value == 2.0


def test_the_blower_cools_faster_and_bad_temperatures_are_refused():
    at = _panel("bo.parked_cooldown(220.0, 0.65, 2.4, 'grey_cast_iron')")
    got = _metrics(at)
    kw = dict(rotor_mass_kg=0.65, cp_j_kgK=460.0, area_m2=bt.convective_area_m2(220.0), diameter_mm=220.0,
              t_start_c=300.0, t_end_c=100.0, t_amb_c=25.0)
    assert got["Still air (min)"] == round(bt.parked_cooldown_s(**kw) / 60, 1)
    assert got["With the blower (min)"] == round(bt.parked_cooldown_s(air_speed_ms=10.0, **kw) / 60, 1)
    assert got["With the blower (min)"] < got["Still air (min)"]
    at.number_input(key="_bo_t1").set_value(400.0).run()
    assert not at.exception and at.warning and "Check the temperatures" in at.warning[0].value and not at.metric


def test_render_draws_both_panels():
    at = _panel("bo.render(220.0, 4.0, 25.0, 30000.0, 0.65, 2.4, 'grey_cast_iron')")
    assert {"Heat depth in this stop (mm)", "Still air (min)", "With the blower (min)"} <= set(_metrics(at))
