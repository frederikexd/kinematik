"""Datum check (suspension/datum_check.py): mixed height and lateral datums in a corner's points.

Each case builds a corner whose datums are known to be right or known to be off by a set amount, and checks that the
check flags exactly the wrong ones and that the suggested shift puts the corner back where it was.
"""
import pytest

from suspension import datum_check as dc
from suspension.kinematics import Hardpoints

FIELDS = ("upper_front_inner", "upper_rear_inner", "lower_front_inner", "lower_rear_inner", "upper_outer",
          "lower_outer", "tie_rod_inner", "tie_rod_outer", "wheel_center", "contact_patch", "pushrod_outer",
          "rocker_pivot", "rocker_pushrod", "rocker_spring", "spring_inner")


def corner(dz=0.0, dy=0.0, drop=()):
    """The default corner (wheel centre 228 mm up, patch at y 605 mm) moved by dy, dz (mm), without the keys in drop."""
    hp = Hardpoints.default()
    return {k: [float(getattr(hp, k)[0]), float(getattr(hp, k)[1]) + dy, float(getattr(hp, k)[2]) + dz]
            for k in FIELDS if k not in drop and getattr(hp, k) is not None}


def levels(rep):
    return [(f[0], f[1]) for f in rep.findings]


def test_constants():
    assert dc.RADIUS_BAND_MM == (180.0, 290.0)
    assert dc.TOL_MM == 10.0
    assert dc.PROVENANCE == ("Tire range and tolerance are assumptions from the tire sizes Formula Student cars run, "
                             "not fitted to measured cars.")
    assert dc.INBOARD_KEYS == ("upper_front_inner", "upper_rear_inner", "lower_front_inner", "lower_rear_inner",
                               "tie_rod_inner", "rocker_pivot", "spring_inner")


def test_a_consistent_corner_passes():
    rep = dc.check(corner(), loaded_radius_mm=228.0, ride_height_mm=40.0, track_mm=1210.0)
    assert rep.findings == [("pass", "—", "No datum mismatch. Checked: wheel centre height vs the loaded tire "
                             "radius; chassis pickups vs the ground and the ride height; track.", "")]
    assert rep.z_shift_mm is None and rep.y_shift_mm is None
    unknown = [("pass", "—", "No datum mismatch. Checked: wheel centre height vs the Formula Student tire range; "
                "chassis pickups vs the ground.", "")]
    assert dc.check(corner()).findings == unknown
    assert dc.check(corner(), 0, 0, 0).findings == unknown


def test_the_pass_message_names_only_the_checks_that_ran():
    msg = lambda pts, **kw: dc.check(pts, **kw).findings[0][2]
    assert msg({"wheel_center": [0.0, 600.0, 228.0]}, track_mm=1200.0) == (
        "No datum mismatch. Checked: wheel centre height vs the Formula Student tire range; track.")
    assert msg({"tie_rod_inner": [0.0, 200.0, 150.0]}) == "No datum mismatch. Checked: chassis pickups vs the ground."
    assert msg({"upper_outer": [0.0, 600.0, 300.0]}, track_mm=1200.0) == (
        "Nothing to check: no wheel centre, chassis pickups or stated track.")
    assert msg({}) == "Nothing to check: no wheel centre, chassis pickups or stated track."


def test_ground_taken_at_the_lowest_hardpoint_is_caught_and_undone():
    # No contact patch in the file: the importer puts the lowest hardpoint (lower ball joint, 110 mm) at z = 0.
    pts = corner(dz=-110.0, drop=("contact_patch",))
    rep = dc.check(pts, loaded_radius_mm=228.0)
    assert levels(rep) == [("fail", "wheel_center")]
    assert rep.z_shift_mm == pytest.approx(110.0)
    assert rep.findings[0][2] == ("Wheel centre is 118.0 mm above the ground plane, but the loaded tire radius is "
                                  "228.0 mm: the wheel and the ground are on different height datums.")
    assert rep.findings[0][3] == "Shift every point by +110.0 mm in z, then set the contact patch to z = 0."
    fixed = dc.shift(pts, rep.z_shift_mm, rep.y_shift_mm)
    assert fixed == pytest.approx(corner(drop=("contact_patch",)))
    assert dc.check(fixed, loaded_radius_mm=228.0).findings[0][0] == "pass"


def test_radius_mismatch_is_measured_from_the_contact_patch():
    pts = corner(dz=50.0)                       # ground (patch) at 50 mm: the wheel is still 228 mm above it
    assert dc.check(pts, loaded_radius_mm=228.0).findings[0][0] == "pass"
    pts["contact_patch"][2] = 0.0               # patch on another datum than the rest
    rep = dc.check(pts, loaded_radius_mm=228.0)
    assert levels(rep) == [("fail", "wheel_center")]
    assert rep.z_shift_mm == pytest.approx(-50.0)
    fixed = dc.shift(pts, rep.z_shift_mm)
    assert fixed["wheel_center"][2] == pytest.approx(228.0)
    assert fixed["contact_patch"][2] == 0.0


@pytest.mark.parametrize("off, flagged", [(10.0, False), (-10.0, False), (10.01, True), (-10.01, True)])
def test_radius_tolerance_edge(off, flagged):
    rep = dc.check(corner(), loaded_radius_mm=228.0 + off)
    assert (rep.findings[0][0] == "fail") is flagged
    assert (rep.z_shift_mm is not None) is flagged
    rep = dc.check(corner(), loaded_radius_mm=228.0 + 2 * off, tol_mm=2 * abs(off) + 0.001)
    assert rep.findings[0][0] == "pass"


@pytest.mark.parametrize("h, level", [(179.9, "low"), (180.0, None), (290.0, None), (290.1, "high")])
def test_without_a_radius_the_band_decides(h, level):
    pts = corner()
    pts["wheel_center"][2] = h
    rep = dc.check(pts)
    assert rep.z_shift_mm is None
    if level is None:
        assert rep.findings[0][0] == "pass"
    elif level == "low":
        assert rep.findings == [(
            "warn", "wheel_center",
            f"Wheel centre is only {h:.1f} mm above the ground plane; a loaded Formula Student tire is 180-290 mm.",
            "If the file has no contact patch, the lowest hardpoint was taken as the ground. Enter the loaded tire "
            "radius to get the exact shift.")]
    else:
        assert rep.findings == [(
            "warn", "wheel_center",
            f"Wheel centre is {h:.1f} mm above the ground plane; a loaded Formula Student tire is 180-290 mm.",
            "The points were probably measured from a datum below the ground. Enter the loaded tire radius to get "
            "the exact shift.")]


def test_no_wheel_centre_skips_the_height_check():
    rep = dc.check(corner(drop=("wheel_center",)), loaded_radius_mm=300.0)
    assert rep.findings[0][0] == "pass" and rep.z_shift_mm is None


def test_chassis_below_ground_fails_on_the_lowest_pickup():
    pts = corner()
    pts["lower_rear_inner"][2] = -0.1
    pts["tie_rod_inner"][2] = -0.05
    rep = dc.check(pts)
    assert rep.findings == [("fail", "lower_rear_inner", "Chassis pickup is 0.1 mm below the ground plane.",
                             "The chassis points are on another height datum, or z is flipped. Check the file's axis "
                             "convention.")]
    pts["lower_rear_inner"][2] = 0.0
    pts["tie_rod_inner"][2] = 0.0
    assert dc.check(pts).findings[0][0] == "pass"


def test_outboard_points_are_not_chassis_pickups():
    pts = corner()
    pts["lower_outer"][2] = -5.0                # upright side: not checked against the floor
    assert dc.check(pts, ride_height_mm=200.0).findings[0][1] != "lower_outer"


@pytest.mark.parametrize("ride, flagged", [(127.5, False), (127.6, True)])
def test_chassis_below_the_ride_height(ride, flagged):
    # Lowest chassis pickup is lower_front_inner at 117.5 mm; a ride height more than 10 mm above it is a datum mix.
    rep = dc.check(corner(), ride_height_mm=ride)
    if not flagged:
        assert rep.findings[0][0] == "pass"
    else:
        assert rep.findings == [(
            "warn", "lower_front_inner",
            f"Lowest chassis pickup is 117.5 mm above the ground, below the {ride:.1f} mm ride height: it would sit "
            "under the chassis floor.",
            "The chassis points may be measured from another height datum than the wheel. Check where z = 0 is in "
            "the source.")]
    assert dc.check(corner(), ride_height_mm=ride + 5.0, tol_mm=15.1).findings[0][0] == "pass"


def test_ride_height_is_measured_from_the_contact_patch():
    assert dc.check(corner(dz=40.0), ride_height_mm=120.0).findings[0][0] == "pass"
    assert dc.check(corner(dz=40.0), ride_height_mm=128.0).findings[0][:2] == ("warn", "lower_front_inner")


def test_chassis_without_pickups_is_skipped():
    pts = {"wheel_center": [0.0, 600.0, 228.0], "contact_patch": [0.0, 605.0, 0.0]}
    assert dc.check(pts, ride_height_mm=500.0).findings[0][0] == "pass"


def test_track_from_the_wheel_is_caught_and_undone():
    pts = corner(dy=-605.0)                     # y measured from the contact patch, not the centreline
    rep = dc.check(pts, track_mm=1210.0)
    assert rep.findings == [(
        "warn", "contact_patch",
        "Sits 0.0 mm from the centreline, but half the 1210.0 mm track is 605.0 mm: y is probably not measured from "
        "the car's centreline.",
        "Shift every point by +605.0 mm in y.")]
    assert rep.y_shift_mm == pytest.approx(605.0)
    assert rep.z_shift_mm is None
    assert dc.shift(pts, rep.z_shift_mm, rep.y_shift_mm) == pytest.approx(corner())


@pytest.mark.parametrize("track, flagged", [(1190.0, False), (1230.0, False), (1189.9, True), (1230.1, True)])
def test_track_tolerance_edge(track, flagged):
    rep = dc.check(corner(), track_mm=track)
    assert (rep.y_shift_mm is not None) is flagged
    assert dc.check(corner(), track_mm=track, tol_mm=20.0).findings[0][0] == "pass"


def test_track_falls_back_to_the_wheel_centre():
    rep = dc.check(corner(drop=("contact_patch",)), track_mm=1230.0)
    assert levels(rep) == [("warn", "wheel_center")]
    assert rep.y_shift_mm == pytest.approx(15.0)
    assert dc.check({"upper_outer": [0.0, 0.0, 300.0]}, track_mm=1200.0).findings[0][0] == "pass"


def test_several_findings_come_in_order():
    pts = corner(dy=100.0)
    pts["wheel_center"][2] = 400.0
    pts["upper_front_inner"][2] = -3.0
    rep = dc.check(pts, loaded_radius_mm=228.0, track_mm=1210.0)
    assert levels(rep) == [("fail", "wheel_center"), ("fail", "upper_front_inner"), ("warn", "contact_patch")]
    assert rep.z_shift_mm == pytest.approx(-172.0) and rep.y_shift_mm == pytest.approx(-100.0)


def test_shift_leaves_the_input_and_unshifted_axes_alone():
    pts = corner()
    pts["contact_patch"][2] = 7.0
    before = {k: list(v) for k, v in pts.items()}
    out = dc.shift(pts, None, 5.0)
    assert pts == before
    assert out["contact_patch"] == [0.0, 610.0, 7.0]
    assert out["wheel_center"] == [0.0, 605.0, 228.0]
    out = dc.shift(pts, -2.0, None)
    assert out["contact_patch"] == [0.0, 605.0, 0.0]
    assert out["wheel_center"] == [0.0, 600.0, 226.0]
    assert dc.shift({"a": (1, 2, 3)}, 1.0) == {"a": [1.0, 2.0, 4.0]}
    assert dc.shift({"a": (1, 2, 3)}) == {"a": [1.0, 2.0, 3.0]}
    assert isinstance(dc.shift({"a": (1, 2, 3)})["a"][0], float)


def test_shift_note():
    assert dc.shift_note(110.0, 605.0) == "Datum shift applied: +110.0 mm in z, +605.0 mm in y."
    assert dc.shift_note(-2.04) == "Datum shift applied: -2.0 mm in z."
    assert dc.shift_note(None, 3.0) == "Datum shift applied: +3.0 mm in y."
    assert dc.shift_note() == "Datum shift applied: none."
