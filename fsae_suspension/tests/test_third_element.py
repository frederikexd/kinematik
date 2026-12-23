"""Third element between the rockers (suspension/third_element.py).

Every number is checked against something independent of the module's own vector code: the element length against
the closed-form rotation of a rocker about a fore-aft axis, the motion ratio against the length curve, the per-wheel
rate against the second derivative of the element's stored energy, and roll against the car's mirror symmetry.
"""
import math

import numpy as np
import pytest

from suspension.kinematics import Hardpoints, SuspensionKinematics
from suspension.third_element import ThirdElement, ThirdElementResult, summary

POINT = np.array([-5.0, 335.0, 360.0])        # on the default right rocker (its spring point)
OFFSET = np.array([20.0, 345.0, 352.0])       # a point off the spring point, and off the rocker's x station


@pytest.fixture(scope="module")
def kin():
    return SuspensionKinematics(Hardpoints.default())


@pytest.fixture(scope="module")
def element(kin):
    return ThirdElement(kin, POINT)


def _rotated(kin, p, theta):
    """The point turned by theta (rad) about the default rocker's fore-aft axis, written out by hand."""
    c = np.asarray(kin.hp.rocker_pivot, dtype=float)
    assert np.allclose(np.asarray(kin.hp.rocker_axis, float) / np.linalg.norm(kin.hp.rocker_axis), [1, 0, 0])
    v = np.asarray(p, float) - c
    return c + np.array([v[0], v[1] * math.cos(theta) - v[2] * math.sin(theta),
                         v[1] * math.sin(theta) + v[2] * math.cos(theta)])


@pytest.mark.parametrize("point", [POINT, OFFSET])
@pytest.mark.parametrize("right,left", [(0.0, 0.0), (20.0, 20.0), (-15.0, -15.0), (12.0, -12.0), (25.0, -7.0)])
def test_length_matches_the_hand_written_rotation(kin, point, right, left):
    te = ThirdElement(kin, point)
    r = _rotated(kin, point, te.rocker_angle(right))
    lp = _rotated(kin, point, te.rocker_angle(left))
    lp[1] = -lp[1]
    assert te.length_mm(right, left) == pytest.approx(float(np.linalg.norm(r - lp)), abs=1e-9)
    if right == left:   # in heave the two ends differ only across the car
        assert te.length_mm(right, left) == pytest.approx(2.0 * r[1], abs=1e-9)


def test_the_rocker_angle_is_the_corners_own(kin, element):
    static = kin.solve_at_travel(0.0).wheel_center[2]
    for joint in (-20.0, 0.0, 17.0):            # the solver takes ball-joint travel, the element wheel travel
        state = kin.solve_at_travel(joint)
        _l, theta, _ok = kin.spring_length_at(state)
        assert element.rocker_angle(state.wheel_center[2] - static) == pytest.approx(theta, abs=1e-9)
    assert element.rocker_angle(0.0) == pytest.approx(0.0, abs=1e-9)


def test_travel_is_the_wheel_centres_not_the_ball_joints(kin, element):
    static = kin.solve_at_travel(0.0).wheel_center[2]
    for travel in (-25.0, -3.0, 25.0):
        state = element._state_at_wheel_travel(travel)
        assert state.wheel_center[2] - static == pytest.approx(travel, abs=1e-8)
        assert abs(state.lower_outer[2] - kin.hp.lower_outer[2] - travel) > 0.01


def test_roll_is_symmetric_and_has_no_first_order_stroke(element):
    r = element.analyse(n=11)
    assert r.roll_length_mm == pytest.approx(r.roll_length_mm[::-1], abs=1e-9)
    assert element.length_mm(0.5, -0.5) - element.length_mm(-0.5, 0.5) == pytest.approx(0.0, abs=1e-9)
    assert r.roll_length_mm[5] == pytest.approx(r.static_length_mm, abs=1e-12)
    assert min(r.roll_length_mm) == pytest.approx(r.static_length_mm, abs=1e-9)   # second order: it only grows


def test_the_motion_ratio_follows_the_length_curve(element):
    mr = element.motion_ratio_heave(step_mm=0.5)
    fine = (element.length_mm(0.01, 0.01) - element.length_mm(-0.01, -0.01)) / 0.02
    assert mr == pytest.approx(fine, rel=1e-4)
    assert mr < 0           # compresses in bump on this layout
    assert element.motion_ratio_heave() == mr
    assert element.motion_ratio_heave(step_mm=2.0) == pytest.approx(mr, rel=2e-3)
    for step in (0.0, -1.0):
        with pytest.raises(ValueError, match="^the step must be positive, mm$"):
            element.motion_ratio_heave(step_mm=step)


def test_where_the_element_attaches_changes_its_ratio(kin):
    assert ThirdElement(kin, OFFSET).motion_ratio_heave() != pytest.approx(
        ThirdElement(kin, POINT).motion_ratio_heave(), rel=1e-3)


@pytest.mark.parametrize("k", [80.0, 250.0])
def test_wheel_rates_are_the_curvature_of_the_stored_energy(element, k):
    r = element.analyse(rate_n_per_mm=k)
    l0, h = r.static_length_mm, 0.25

    def energy(zr, zl):
        return 0.5 * k * (element.length_mm(zr, zl) - l0) ** 2

    # heave: both wheels move z; the energy is shared by two wheels
    d2_heave = (energy(h, h) - 2 * energy(0, 0) + energy(-h, -h)) / h ** 2
    assert r.heave_wheel_rate_n_per_mm == pytest.approx(0.5 * d2_heave, rel=2e-3)
    assert r.heave_wheel_rate_n_per_mm == pytest.approx(0.5 * k * r.mr_heave ** 2, rel=1e-12)
    # in roll the stroke is second order, so the energy grows as travel^4 and its curvature at static is zero: the
    # finite-difference value shrinks with the step squared
    def d2_roll(step):
        return (energy(step, -step) - 2 * energy(0, 0) + energy(-step, step)) / step ** 2
    assert d2_roll(0.01) < 1e-4 and d2_roll(0.4) / d2_roll(0.2) == pytest.approx(4.0, rel=0.02)
    assert r.rate_n_per_mm == k


def test_the_analysis_reports_its_range(element):
    r = element.analyse(-20.0, 30.0, n=6)
    assert isinstance(r, ThirdElementResult)
    assert r.travel_mm == [-20.0, -10.0, 0.0, 10.0, 20.0, 30.0]
    assert r.heave_length_mm[2] == pytest.approx(r.static_length_mm, abs=1e-12)
    assert r.heave_length_mm[0] == pytest.approx(element.length_mm(-20.0, -20.0), abs=1e-12)
    assert r.roll_length_mm[-1] == pytest.approx(element.length_mm(30.0, -30.0), abs=1e-12)
    assert r.stroke_heave_mm == pytest.approx(max(r.heave_length_mm) - min(r.heave_length_mm), abs=1e-12)
    assert r.stroke_roll_mm == pytest.approx(max(r.roll_length_mm) - min(r.roll_length_mm), abs=1e-12)
    assert r.stroke_heave_mm > r.stroke_roll_mm > 0
    assert r.rate_n_per_mm is None and r.heave_wheel_rate_n_per_mm is None
    assert len(element.analyse(n=3).travel_mm) == 3
    assert element.analyse().travel_mm == [-25.0, -20.0, -15.0, -10.0, -5.0, 0.0, 5.0, 10.0, 15.0, 20.0, 25.0]


@pytest.mark.parametrize("kwargs", [dict(travel_min_mm=0.0), dict(travel_max_mm=0.0), dict(travel_min_mm=5.0),
                                    dict(travel_max_mm=-5.0), dict(n=2)])
def test_bad_ranges_are_refused(element, kwargs):
    with pytest.raises(ValueError, match=r"^the travel range must span static \(min < 0 < max\), with at least three "
                                         r"points$"):
        element.analyse(**kwargs)


def test_a_negative_rate_is_refused(element):
    with pytest.raises(ValueError, match="^the element rate must not be negative, N/mm$"):
        element.analyse(rate_n_per_mm=-1.0)
    assert element.analyse(n=3, rate_n_per_mm=0.0).heave_wheel_rate_n_per_mm == 0.0


def test_the_layout_is_checked(kin):
    rocker = "^a third element between the rockers needs a pushrod and rocker on this corner$"
    with pytest.raises(ValueError, match=rocker):
        hp = Hardpoints.default()
        hp.actuation = "direct"
        ThirdElement(SuspensionKinematics(hp), POINT)
    with pytest.raises(ValueError, match=rocker):
        hp = Hardpoints.default()
        hp.rocker_spring = None
        ThirdElement(SuspensionKinematics(hp), POINT)
    for bad in ([1.0, 2.0], [0.0, np.nan, 0.0], [0.0, np.inf, 0.0]):
        with pytest.raises(ValueError, match="^the rocker point must be three finite coordinates, mm$"):
            ThirdElement(kin, bad)
    for left in ([-5.0, -335.0, 360.0], [-5.0, 0.0, 360.0]):
        with pytest.raises(ValueError, match=r"^give the point on the RIGHT rocker \(y > 0\); the left one is its "
                                             r"mirror$"):
            ThirdElement(kin, left)
    assert ThirdElement(kin, [-5.0, 0.5, 360.0]).point[1] == 0.5      # any point right of the centreline
    from_csv = ThirdElement(kin, ["-5", "335", "360"])                 # numbers read as text, as from a CSV
    assert from_csv.length_mm(10.0, 10.0) == pytest.approx(ThirdElement(kin, POINT).length_mm(10.0, 10.0))


def test_an_unsolvable_rocker_is_reported(kin, monkeypatch):
    te = ThirdElement(kin, POINT)
    monkeypatch.setattr(kin, "spring_length_at", lambda state: (0.0, 0.1, False))
    with pytest.raises(ValueError, match="could not be solved at 5.0 mm"):
        te.rocker_angle(5.0)


def test_summary_text():
    r = ThirdElementResult(travel_mm=[], heave_length_mm=[], roll_length_mm=[], static_length_mm=670.04,
                           mr_heave=-0.8064, stroke_heave_mm=43.21, stroke_roll_mm=5.83,
                           rate_n_per_mm=None, heave_wheel_rate_n_per_mm=None)
    base = ("Third element: 670.0 mm long at static, heave motion ratio -0.806 (element mm per wheel mm). Over the "
            "travel range it strokes 43.2 mm in heave and 5.8 mm in roll; it adds no roll rate at static.")
    assert summary(r) == base
    r.rate_n_per_mm, r.heave_wheel_rate_n_per_mm = 100.0, 32.51
    assert summary(r) == base + " A 100 N/mm element adds 32.5 N/mm per wheel in heave."
