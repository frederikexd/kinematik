"""Radiator UA from core geometry: the correlations against their textbook limits, and the rating in a run."""
import math

import pytest

from suspension import cooling_transient as ct
from suspension.radiator_geometry import (FlatTubeCore, air_props, nu_developing, nu_gnielinski,
                                          nu_rectangular_fd, ua_from_geometry, water_props)


def _core(**kw):
    base = dict(core_height_m=0.20, core_width_m=0.25, core_depth_m=0.03, n_channels=20,
                channel_inner_height_m=0.0015, channel_inner_depth_m=0.03, fins_per_row=80)
    base.update(kw)
    return FlatTubeCore(**base)


def test_fully_developed_limits_match_shah_and_london():
    assert nu_rectangular_fd(0.0) == pytest.approx(7.541, rel=1e-3)
    assert nu_rectangular_fd(1.0) == pytest.approx(2.976, rel=1e-3)
    assert nu_rectangular_fd(0.5) == pytest.approx(3.391, rel=0.01)


def test_developing_flow_tends_to_duct_when_long_and_plate_when_short():
    assert nu_developing(500, 0.7, 0.004, 100.0, 0.5) == pytest.approx(nu_rectangular_fd(0.5), rel=1e-3)
    re, pr, dh, length = 2000.0, 0.71, 0.004, 0.0002
    plate = 0.664 * math.sqrt(re * dh / length) * pr ** (1 / 3)   # flat plate, laminar, in Dh terms
    entry = nu_developing(re, pr, dh, length, 0.5) - nu_rectangular_fd(0.5)
    assert entry == pytest.approx(plate, rel=0.05)


def test_gnielinski_near_dittus_boelter():
    assert nu_gnielinski(1e4, 0.7) == pytest.approx(0.023 * 1e4 ** 0.8 * 0.7 ** 0.4, rel=0.25)


def test_fluid_properties():
    mu, k, pr = air_props(26.85)
    assert (mu, k, pr) == (pytest.approx(1.85e-5, rel=0.02), pytest.approx(0.0263, rel=0.03), pytest.approx(0.71, rel=0.03))
    mu, k, pr = water_props(20.0)
    assert (mu, k, pr) == (pytest.approx(1.0e-3, rel=0.03), pytest.approx(0.60, rel=0.02), pytest.approx(7.0, rel=0.05))


def test_ua_rises_with_air_flow_and_is_zero_without_it():
    c = _core()
    uas = [ua_from_geometry(c, m, 0.1, 20.0, 50.0)["ua_w_per_k"] for m in (0.1, 0.3, 0.6)]
    assert uas[0] < uas[1] < uas[2]
    assert ua_from_geometry(c, 0.0, 0.1, 20.0, 50.0)["ua_w_per_k"] == 0.0


def test_ua_below_each_film_alone():
    r = ua_from_geometry(_core(), 0.3, 0.1, 20.0, 50.0)
    assert r["ua_w_per_k"] < r["eta_o"] * r["h_air"] * r["a_air_m2"]
    assert r["ua_w_per_k"] < r["h_water"] * r["a_water_m2"]


def test_gap_from_height_or_given():
    c = _core(channel_wall_m=0.0005)
    assert c.gap() == pytest.approx((0.20 - 20 * 0.0025) / 19)
    assert _core(gap_m=0.006).gap() == 0.006
    with pytest.raises(ValueError):
        _core(n_channels=100, channel_inner_height_m=0.002).gap()


def test_rows_split_in_depth_restart_the_boundary_layer():
    one = ua_from_geometry(_core(fin_rows_per_gap=2, rows_stacked=False), 0.3, 0.1, 20.0, 50.0)
    assert one["h_air"] > ua_from_geometry(_core(), 0.3, 0.1, 20.0, 50.0)["h_air"]


def test_transient_rated_from_geometry_conserves_energy():
    loop = ct.TransientLoop(thermal_mass_j_k=5000.0, ua_ref_w_per_k=0.0, ua_ref_air_speed_m_s=1.0,
                            core_face_area_m2=0.0, flow_lpm=5.0, core=_core().__dict__)
    assert loop.core_face_area_m2 == pytest.approx(0.05)
    t = [i * 0.5 for i in range(2000)]
    res = ct.simulate(loop, t, [800.0] * 2000, [10.0] * 2000, 15.0, 15.0)
    stored = 5000.0 * (res["coolant_c"][-1] - 15.0)
    assert res["energy_in_j"] - res["energy_out_j"] == pytest.approx(stored, rel=1e-9)
    assert 15.0 < res["coolant_c"][-1] < 15.0 + 800.0 / 1.0


def test_geometry_rating_is_water_only():
    loop = ct.TransientLoop(thermal_mass_j_k=5000.0, ua_ref_w_per_k=0.0, ua_ref_air_speed_m_s=1.0,
                            core_face_area_m2=0.0, flow_lpm=5.0, coolant_key="eg50", core=_core())
    with pytest.raises(ValueError):
        ct.simulate(loop, [0.0, 1.0], [100.0, 100.0], [5.0, 5.0], 20.0, 20.0)
