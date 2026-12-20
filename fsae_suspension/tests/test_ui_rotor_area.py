"""The rotor wetted-area helper in the Brakes panel (ui/rotor_area.py): it shows the areas suspension/rotor_area.py
works out, the factor that reproduces them, and warns when the panel's factor credits too little surface."""
from pathlib import Path

import pytest

ROOT = str(Path(__file__).resolve().parents[1])


def _panel(diameter=288.0, factor=2.4):
    from streamlit.testing.v1 import AppTest
    src = (f"import sys\nsys.path.insert(0, {ROOT!r})\nfrom ui import rotor_area\n"
           f"rotor_area.render({diameter!r}, {factor!r})\n")
    at = AppTest.from_string(src, default_timeout=120)
    at.run()
    return at


def _metrics(at):
    return {m.label: float(m.value) for m in at.metric}


def test_a_vented_disc_shows_its_areas_and_warns_at_the_default_factor():
    from suspension import rotor_area as ra
    at = _panel()
    at.radio(key="_ra_type").set_value("Vented").run()
    at.number_input(key="_ra_rid").set_value(182.0)
    at.number_input(key="_ra_t").set_value(26.0)
    at.number_input(key="_ra_plate").set_value(8.0)
    at.number_input(key="_ra_n").set_value(37).run()
    assert not at.exception
    want = ra.rotor_areas(outer_diameter_mm=288.0, ring_inner_diameter_mm=182.0, ring_thickness_mm=26.0,
                          plate_thickness_mm=8.0, vane_count=37, vane_width_mm=6.0)
    got = _metrics(at)
    assert got["Wetted area (m²)"] == pytest.approx(round(want.wetted, 4))
    assert got["Vane channels (m²)"] == pytest.approx(round(want.channels, 4))
    assert got["Cooling-area factor to use"] == pytest.approx(round(ra.equivalent_area_factor(want.wetted, 288.0), 2))
    assert at.warning and "Set it to" in at.warning[0].value


def test_a_solid_rotor_at_a_matching_factor_does_not_warn():
    from suspension import rotor_area as ra
    solid = ra.rotor_areas(outer_diameter_mm=220.0, ring_inner_diameter_mm=132.0, ring_thickness_mm=5.0)
    factor = ra.equivalent_area_factor(solid.wetted, 220.0)
    at = _panel(220.0, factor)
    assert not at.exception and not at.warning
    assert _metrics(at)["Vane channels (m²)"] == 0.0


def test_impossible_dimensions_are_refused_with_the_reason():
    at = _panel()
    at.radio(key="_ra_type").set_value("Vented").run()
    at.number_input(key="_ra_t").set_value(10.0)
    at.number_input(key="_ra_plate").set_value(6.0).run()
    assert not at.exception
    assert at.warning and "do not describe a rotor" in at.warning[0].value
