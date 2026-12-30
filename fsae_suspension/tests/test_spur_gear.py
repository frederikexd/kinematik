"""Spur gear stage against worked examples in Shigley (14-4 gears, 11-1 bearing, 7-1 shaft) and exact geometry."""
import math

import numpy as np
import pytest

from suspension.power_draw import gear_radial_force_n, gear_tangential_force_n
from suspension.spur_gear import (GearStage, PlanetaryStage, bearing_life_hours, bending_factor_j, dynamic_factor, fillet_points,
                                  life_factors, load_distribution_factor, planetary_stresses, shaft_safety,
                                  tooth_stresses)

PSI = 145.038
LBF_IN = 0.1129848


def _example_14_4():
    g = GearStage(2.54, 17, 52, 38.1, qv=6, overload=1.0, size=1.043, enclosure="commercial")
    return g, tooth_stresses(g, 4 * 745.7 / (1800 * 2 * math.pi / 60), 1800.0)


def test_shigley_example_14_4_factors():
    _, r = _example_14_4()
    assert r["Ft_N"] / 4.44822 == pytest.approx(164.8, rel=1e-3)
    assert r["Kv"] == pytest.approx(1.377, abs=0.004)
    assert r["Km"] == pytest.approx(1.22, abs=0.002)
    assert r["I"] == pytest.approx(0.121, abs=0.0005)
    assert r["J_pinion"] == pytest.approx(0.30, rel=0.04)      # the book reads a chart to two figures
    assert r["J_gear"] == pytest.approx(0.40, rel=0.02)


def test_shigley_example_14_4_stresses():
    _, r = _example_14_4()
    assert r["bending_pinion_mpa"] * PSI == pytest.approx(6417, rel=0.05)
    assert r["contact_mpa"] * PSI == pytest.approx(70360, rel=0.005)


def test_shigley_bearing_and_shaft_examples():
    assert bearing_life_hours(400 * 4.44822, 3211 * 4.44822 / 1000, 1725) == pytest.approx(5000, rel=2e-3)
    n = shaft_safety(1260 * LBF_IN, 1100 * LBF_IN, 27.94, 29.3 * 6.89476, 105 * 6.89476, 1.58, 1.39)
    assert n == pytest.approx(1.62, abs=0.005)


def test_forces_agree_with_the_bearing_load_functions():
    g = GearStage(2.5, 19, 86, 28.0)
    r = tooth_stresses(g, 100.0, 5730.0)
    ft = gear_tangential_force_n(100.0, g.d_pinion_mm / 1000.0)
    assert r["Ft_N"] == pytest.approx(ft)
    assert r["Fr_N"] == pytest.approx(gear_radial_force_n(ft))


@pytest.mark.parametrize("z", [21, 52, 86])
def test_fillet_ends_on_the_involute(z):
    half, y = fillet_points(z)
    radius = math.hypot(half[-1], y[-1])
    assert y[0] ** 2 + half[0] ** 2 == pytest.approx((z / 2 - 1.40) ** 2)          # starts at the root circle
    phi = math.radians(20.0)
    a = math.acos(z / 2 * math.cos(phi) / radius)
    angle = (math.pi / 2 - 0.024) / z + (math.tan(phi) - phi) - (math.tan(a) - a)
    assert half[-1] == pytest.approx(radius * math.sin(angle), rel=1e-9)


def test_j_grows_with_teeth_and_with_a_rounder_cutter():
    j = [bending_factor_j(z, 86) for z in (17, 19, 25, 40, 86)]
    assert np.all(np.diff(j) > 0)
    assert bending_factor_j(19, 86, 1.25, 0.38) > bending_factor_j(19, 86, 1.25, 0.25)


def test_stress_scales_with_torque():
    g = GearStage(2.5, 19, 86, 28.0)
    one, two = tooth_stresses(g, 50.0, 3000.0), tooth_stresses(g, -100.0, 3000.0)
    assert two["bending_pinion_mpa"] == pytest.approx(2 * one["bending_pinion_mpa"])
    assert two["bending_gear_mpa"] == pytest.approx(2 * one["bending_gear_mpa"])
    assert two["contact_mpa"] == pytest.approx(math.sqrt(2) * one["contact_mpa"])


def test_geometry_and_limits():
    g = GearStage(2.5, 19, 86, 28.0)
    assert (g.d_pinion_mm, g.d_gear_mm, g.center_distance_mm) == (47.5, 215.0, 131.25)
    assert g.ratio == pytest.approx(86 / 19)
    assert dynamic_factor(0.0) == 1.0
    assert load_distribution_factor(20.0, 80.0) == pytest.approx(1 + 0.05 - 0.025 + 0.0675 + 0.0128 * 20 / 25.4
                                                                 - 0.926e-4 * (20 / 25.4) ** 2)
    assert life_factors(1e3) == life_factors(1e7) == (1.0, 1.0)
    assert life_factors(1e9) == pytest.approx((1.3558 * 1e9 ** -0.0178, 1.4488 * 1e9 ** -0.023))
    assert shaft_safety(0.0, 100.0, 30.0, 300.0, 1000.0, bore_mm=20.0) < shaft_safety(0.0, 100.0, 30.0, 300.0, 1000.0)
    with pytest.raises(ValueError, match="undercut"):
        GearStage(2.5, 16, 86, 28.0)
    with pytest.raises(ValueError, match="positive"):
        GearStage(2.5, 19, 86, 0.0)


def test_planetary_geometry_and_balance():
    p = PlanetaryStage(2.0, 19, 23, 24.0)
    r = planetary_stresses(p, 100.0, 5730.0)
    assert (p.z_ring, p.carrier_radius_mm) == (65, 42.0)
    assert p.ratio == pytest.approx(84 / 19)
    assert p.planet_gap_mm == pytest.approx(42 * math.sqrt(3) - 50)
    assert r["carrier_torque_Nm"] == pytest.approx(100.0 + r["ring_torque_Nm"])
    # with equal sharing, the three pins at the carrier radius give the carrier's torque
    assert 3 * r["pin_load_N"] / p.sharing * p.carrier_radius_mm / 1000 == pytest.approx(r["carrier_torque_Nm"])
    # Willis: planet speed from the ring side, which stands still
    assert r["planet_rpm"] == pytest.approx(r["carrier_rpm"] * 65 / 23)
    assert r["carrier_rpm"] == pytest.approx(5730 * 19 / 84)


def test_planetary_stresses_follow_from_one_mesh():
    p = PlanetaryStage(2.0, 19, 23, 24.0)
    r = planetary_stresses(p, 100.0, 5730.0)
    one = tooth_stresses(GearStage(2.0, 19, 23, 24.0), 40.0, 5730.0 * 65 / 84)
    assert r["bending_sun_mpa"] == pytest.approx(one["bending_pinion_mpa"])
    assert r["bending_planet_mpa"] == pytest.approx(one["bending_gear_mpa"])
    assert r["contact_sun_mpa"] == pytest.approx(one["contact_mpa"])
    # Hertz: stress goes with the square root of the relative curvature of the two flanks
    outside, inside = 1 / 19 + 1 / 23, 1 / 23 - 1 / 65
    assert r["contact_ring_mpa"] / r["contact_sun_mpa"] == pytest.approx(math.sqrt(inside / outside))


def test_planetary_limits_and_roller_life():
    with pytest.raises(ValueError, match="equal angles"):
        PlanetaryStage(2.0, 19, 24, 24.0)
    with pytest.raises(ValueError, match="touch"):
        PlanetaryStage(2.0, 19, 41, 24.0, planets=4)
    assert bearing_life_hours(1000.0, 10.0, 100.0, roller=True) == pytest.approx(10 ** (10 / 3) * 1e6 / 6000)
