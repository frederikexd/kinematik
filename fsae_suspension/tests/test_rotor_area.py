# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""A rotor's wetted area from a ruler (suspension/rotor_area.py)."""
import math
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from suspension import rotor_area as ra  # noqa: E402
from suspension.brake_thermal import convective_area_m2  # noqa: E402

HOME = dict(outer_diameter_mm=285, ring_inner_diameter_mm=139, ring_thickness_mm=22.4, plate_thickness_mm=7,
            vane_count=54, vane_width_mm=7, vane_length_mm=58, hat_outer_diameter_mm=163, hat_height_mm=29,
            centre_bore_mm=59)


def _ann(a, b):
    return math.pi / 4 * (a * a - b * b) * 1e-6


def test_solid_disc_is_two_faces_and_two_rims():
    a = ra.rotor_areas(outer_diameter_mm=220, ring_inner_diameter_mm=150, ring_thickness_mm=4)
    faces = 2 * _ann(220, 150)
    rims = math.pi * 220 * 4e-6 + math.pi * 150 * 4e-6
    assert a.wetted == pytest.approx(faces + rims, rel=1e-12)
    assert a.outer == pytest.approx(a.wetted, rel=1e-12) and a.channels == 0.0
    assert set(a.parts) == {"outboard_face", "inboard_face", "outer_rim", "inner_rim"}
    # a solid FSAE rotor comes out near the panel's default factor of 2.4: two faces plus the rims
    assert ra.equivalent_area_factor(a.wetted, 220, 35) == pytest.approx(2 + (220 + 150) * 4 / ((220 ** 2 - 150 ** 2) / 4),
                                                                         rel=1e-12)


def test_vented_disc_parts_by_hand():
    a = ra.rotor_areas(**HOME)
    p = a.parts
    assert p["outboard_face"] == pytest.approx(_ann(285, 163), rel=1e-12)
    assert p["inboard_face"] == pytest.approx(_ann(285, 139), rel=1e-12)
    assert p["outer_rim"] == pytest.approx(math.pi * 285 * 14e-6, rel=1e-12)
    assert p["inner_rim"] == pytest.approx(math.pi * 139 * 14e-6, rel=1e-12)
    assert p["channel_plates"] == pytest.approx(2 * (_ann(285, 169) - 54 * 7 * 58e-6), rel=1e-12)
    assert p["vane_sides"] == pytest.approx(54 * 2 * 58 * 8.4e-6, rel=1e-12)
    assert p["hat"] == pytest.approx((2 * math.pi * 163 * 29 + 2 * math.pi / 4 * (163 ** 2 - 59 ** 2)) * 1e-6,
                                     rel=1e-12)
    assert a.wetted == pytest.approx(sum(p.values()), rel=1e-12)
    assert a.channels == pytest.approx(p["channel_plates"] + p["vane_sides"], rel=1e-12)
    outer = p["outboard_face"] + p["inboard_face"] + (math.pi * 285 + math.pi * 139) * 22.4e-6 + p["hat"]
    assert a.outer == pytest.approx(outer, rel=1e-12)


def test_vanes_default_to_the_full_ring_width():
    g = dict(HOME, vane_length_mm=None)
    a = ra.rotor_areas(**g)
    assert a.parts["vane_sides"] == pytest.approx(54 * 2 * 73 * 8.4e-6, rel=1e-12)
    assert a.parts["channel_plates"] == pytest.approx(2 * (_ann(285, 139) - 54 * 7 * 73e-6), rel=1e-12)


def test_no_hat_and_a_hat_wider_than_the_ring():
    g = {k: v for k, v in HOME.items() if not k.startswith(("hat", "centre"))}
    a = ra.rotor_areas(**g)
    assert "hat" not in a.parts and a.parts["outboard_face"] == pytest.approx(_ann(285, 139), rel=1e-12)
    narrow = dict(HOME, hat_outer_diameter_mm=120)          # inside the ring: the face runs to the ring's edge
    assert ra.rotor_areas(**narrow).parts["outboard_face"] == pytest.approx(_ann(285, 139), rel=1e-12)


def test_a_vented_disc_shows_the_default_area_shortfall():
    a = ra.rotor_areas(**HOME)
    factor = ra.equivalent_area_factor(a.wetted, 285)
    assert convective_area_m2(285, area_factor=factor) == pytest.approx(a.wetted, rel=1e-12)
    assert ra.default_area_shortfall(a, 285) == pytest.approx(factor / 2.4, rel=1e-12)
    assert ra.default_area_shortfall(a, 285, area_factor=factor) == pytest.approx(1.0, rel=1e-12)
    assert ra.default_area_shortfall(a, 285) > 3.0
    # the hat clearance sets the annulus the panel counts
    assert ra.equivalent_area_factor(a.wetted, 285, 60) < factor


def test_equivalent_factor_floors_the_inner_radius():
    # a tiny rotor whose clearance would leave a negative inner radius uses the 20 mm floor
    f = ra.equivalent_area_factor(0.01, 60, 40)
    assert f == pytest.approx(0.01 / (math.pi * (0.03 ** 2 - 0.02 ** 2)), rel=1e-12)


@pytest.mark.parametrize("bad", [
    dict(HOME, ring_inner_diameter_mm=300), dict(HOME, ring_inner_diameter_mm=0), dict(HOME, ring_thickness_mm=0),
    dict(HOME, outer_diameter_mm=0), dict(HOME, plate_thickness_mm=12), dict(HOME, plate_thickness_mm=0),
    dict(HOME, vane_length_mm=80), dict(HOME, vane_length_mm=0), dict(HOME, vane_width_mm=40),
    dict(HOME, hat_outer_diameter_mm=300), dict(HOME, hat_outer_diameter_mm=50),
])
def test_impossible_rotors_are_refused(bad):
    with pytest.raises(ValueError):
        ra.rotor_areas(**bad)


def test_bad_factor_inputs_are_refused():
    a = ra.rotor_areas(**HOME)
    with pytest.raises(ValueError):
        ra.default_area_shortfall(a, 285, area_factor=0)
    with pytest.raises(ValueError):
        ra.equivalent_area_factor(0.1, 30, 40)   # the floor reaches the outer radius: no annulus


def test_edge_values_are_accepted():
    ra.rotor_areas(**dict(HOME, hat_outer_diameter_mm=285))        # a hat as wide as the rotor
    ra.rotor_areas(**dict(HOME, vane_length_mm=73))                  # vanes across the whole ring
    solid = ra.rotor_areas(**dict(HOME, vane_count=0))               # vanes ignored without a count
    assert solid.channels == 0.0
    plateless = ra.rotor_areas(**dict(HOME, plate_thickness_mm=None))
    assert plateless.channels == 0.0


# ---- boundaries and messages (each pins a mutant the tests above let through) ----
import re as _re  # noqa: E402

import pytest as _pt  # noqa: E402

from suspension import rotor_area as _ra  # noqa: E402

_V = dict(outer_diameter_mm=285.0, ring_inner_diameter_mm=139.0, ring_thickness_mm=22.4, plate_thickness_mm=7.0,
          vane_count=54, vane_width_mm=7.0)


def _raises(msg, **kw):
    with _pt.raises(ValueError, match="^" + _re.escape(msg) + "$"):
        _ra.rotor_areas(**kw)


def test_every_refusal_says_why():
    ring = "need 0 < ring inner diameter < outer diameter, and a positive ring thickness (mm)"
    _raises(ring, outer_diameter_mm=200.0, ring_inner_diameter_mm=100.0, ring_thickness_mm=0.0)
    _raises(ring, outer_diameter_mm=200.0, ring_inner_diameter_mm=200.0, ring_thickness_mm=5.0)
    _raises("the hat's outer diameter must be above the centre bore and no larger than the rotor (mm)",
            outer_diameter_mm=200.0, ring_inner_diameter_mm=100.0, ring_thickness_mm=5.0,
            hat_outer_diameter_mm=60.0, centre_bore_mm=60.0)
    _raises("the two plates must be thinner than the ring (mm)", **{**_V, "ring_thickness_mm": 14.0})
    _raises("the vanes must fit between the ring's inner and outer edges (mm)", **{**_V, "vane_length_mm": 0.0})
    _raises("the vanes as given would fill the whole channel annulus", **{**_V, "vane_width_mm": 40.0})
    with _pt.raises(ValueError, match="^the hat clearance leaves no annulus$"):
        _ra.equivalent_area_factor(0.1, 40.0)
    with _pt.raises(ValueError, match="^the area factor must be positive$"):
        _ra.default_area_shortfall(_ra.rotor_areas(**_V), 285.0, 0.0)


def test_small_positive_dimensions_are_accepted():
    tiny = _ra.rotor_areas(outer_diameter_mm=0.9, ring_inner_diameter_mm=0.5, ring_thickness_mm=0.5)
    assert tiny.parts["outboard_face"] == _pt.approx(_ra._annulus_mm2(0.9, 0.5) * 1e-6)
    thin = _ra.rotor_areas(**{**_V, "plate_thickness_mm": 0.5, "ring_thickness_mm": 1.5, "vane_length_mm": 0.5})
    assert thin.parts["vane_sides"] == _pt.approx(54 * 2 * 0.5 * 0.5 * 1e-6)
    assert _ra.default_area_shortfall(thin, 285.0, 0.5) > 0


def test_defaults_mean_solid_no_vane_width_no_hat_height_no_bore():
    solid = _ra.rotor_areas(outer_diameter_mm=285.0, ring_inner_diameter_mm=139.0, ring_thickness_mm=22.4,
                            plate_thickness_mm=7.0)
    assert solid.channels == 0.0
    one = _ra.rotor_areas(**{**_V, "vane_count": 1, "vane_width_mm": 0.0})
    assert one.parts["vane_sides"] == _pt.approx(2 * 73.0 * 8.4 * 1e-6)
    bare = {k: v for k, v in _V.items() if k != "vane_width_mm"}
    assert _ra.rotor_areas(**bare).parts["channel_plates"] == _pt.approx(2 * _ra._annulus_mm2(285.0, 139.0) * 1e-6)
    hat = _ra.rotor_areas(**_V, hat_outer_diameter_mm=163.0)
    assert hat.parts["hat"] == _pt.approx(2 * _ra._annulus_mm2(163.0, 0.0) * 1e-6)


def test_the_hat_clearance_reaches_the_shortfall():
    a = _ra.rotor_areas(**_V)
    assert _ra.default_area_shortfall(a, 285.0, 2.0, hat_clearance_mm=60.0) == _pt.approx(
        _ra.equivalent_area_factor(a.wetted, 285.0, 60.0) / 2.0)
