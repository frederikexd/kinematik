"""The datum check in the hardpoint importer (ui/datum_check.py): a corner imported without a contact patch is flagged,
the stated tire radius gives the shift, and ticking the box moves the points that the preview and Apply use."""
from pathlib import Path

ROOT = str(Path(__file__).resolve().parents[1])

#  The importer's result for a file with no contact patch: re-origined to its lowest point, the lower ball joint at
#  110 mm, so every z is 110 mm low.
SRC = f"""
import sys
sys.path.insert(0, {ROOT!r})
import streamlit as st
from suspension import hardpoint_import as hpi
from ui import datum_check
pts = {{"lower_outer": [-5.0, 575.0, 0.0], "lower_front_inner": [-110.0, 200.0, 7.5],
        "upper_outer": [12.0, 540.0, 190.0], "wheel_center": [0.0, 600.0, 118.0]}}
res = hpi.ImportResult(frame_key="iso8855")
res.mapped = {{k: list(v) for k, v in pts.items()}}
res.details = [hpi.MappedPoint(k, hpi.RawPoint(k, *v), tuple(v)) for k, v in pts.items()]
datum_check.render(res, hpi)
st.session_state["out"] = {{"mapped": res.mapped, "details": [d.xyz_mm for d in res.details],
                            "warnings": list(res.warnings)}}
"""


def _run():
    from streamlit.testing.v1 import AppTest
    at = AppTest.from_string(SRC, default_timeout=60)
    at.run()
    assert not at.exception
    return at


def test_no_patch_is_flagged_without_a_radius_and_nothing_moves():
    at = _run()
    assert len(at.warning) == 1 and at.warning[0].value.startswith("Datum check: Wheel centre is only 118.0 mm")
    assert not at.checkbox
    assert at.caption[0].value.startswith("Tire range and tolerance are assumptions")
    assert at.session_state["out"]["mapped"]["wheel_center"] == [0.0, 600.0, 118.0]


def test_the_radius_gives_the_shift_and_the_box_applies_it():
    at = _run()
    at.number_input(key="_hpi_radius").set_value(228.0).run()
    assert at.error[0].value == ("Datum check: Wheel centre is 118.0 mm above the ground plane, but the loaded tire "
                                 "radius is 228.0 mm: the wheel and the ground are on different height datums. Shift "
                                 "every point by +110.0 mm in z, then set the contact patch to z = 0.")
    assert at.session_state["out"]["mapped"]["wheel_center"] == [0.0, 600.0, 118.0]
    at.checkbox(key="_hpi_datum_fix").check().run()
    out = at.session_state["out"]
    assert out["mapped"]["wheel_center"] == [0.0, 600.0, 228.0]
    assert out["mapped"]["lower_outer"] == [-5.0, 575.0, 110.0]
    assert [list(p) for p in out["details"]] == list(out["mapped"].values())
    assert out["warnings"] == ["Datum shift applied: +110.0 mm in z."]
    assert at.caption[-1].value == "Datum shift applied: +110.0 mm in z."


def test_a_consistent_corner_is_a_quiet_pass():
    at = _run()
    at.number_input(key="_hpi_radius").set_value(118.0).run()
    assert not at.error and not at.warning
    assert at.success[0].value.startswith("Datum check: No datum mismatch. Checked: wheel centre height vs the loaded")
    at.number_input(key="_hpi_track").set_value(1300.0).run()
    assert at.warning[0].value.startswith("Datum check: Sits 600.0 mm from the centreline, but half the 1300.0 mm")


def test_each_importer_keeps_its_own_inputs():
    from streamlit.testing.v1 import AppTest
    at = AppTest.from_string(SRC.replace("datum_check.render(res, hpi)", "datum_check.render(res, hpi, key='_g')"),
                             default_timeout=60)
    at.run()
    at.number_input(key="_g_radius").set_value(228.0).run()
    at.checkbox(key="_g_datum_fix").check().run()
    assert at.session_state["out"]["mapped"]["wheel_center"] == [0.0, 600.0, 228.0]
    assert "_hpi_radius" not in at.session_state
