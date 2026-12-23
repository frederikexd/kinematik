# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""suspension/brake_thermal.py against energy balances: the endurance equilibrium and its inverse (the duct gain)
agree, the equilibrium satisfies its own heat balance, pad fade, the fade-test and lap power series carry the kinetic
energy they claim, lap braking energy, pad wear, and the rotor optimiser's best and Pareto front by brute force.
SI units (W, J, kg, m/s) with temperatures in degrees C and rotor dimensions in mm."""
import sys
from pathlib import Path

import math

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from suspension import brake_thermal as bt                                    # noqa: E402

SIGMA = 5.670374419e-8


# --------------------------------------------------------------------------- #
#  Equilibrium and its inverse
# --------------------------------------------------------------------------- #
@pytest.mark.parametrize("calibrated", [False, True])
def test_the_duct_gain_brings_the_equilibrium_to_its_target(calibrated):
    """required_duct_gain inverts equilibrium: a duct of the returned gain makes the rotor settle at the target,
    and with no duct the unducted equilibrium needs a gain of exactly one."""
    p = bt.BrakeThermalParams(calibrated=calibrated)
    m = bt.BrakeThermalModel(p)
    eq = m.equilibrium(p_brake_avg_w=2000.0, v_work_ms=14.0, diameter_mm=220.0)
    r = bt.required_duct_gain(p_brake_avg_w=2000.0, v_work_ms=14.0, diameter_mm=220.0, T_target_c=eq.T_equilibrium_c,
                              params=p)
    assert r["required_duct_gain"] == pytest.approx(1.0, rel=1e-6) and r["achievable_unducted"]
    r2 = bt.required_duct_gain(p_brake_avg_w=2000.0, v_work_ms=14.0, diameter_mm=220.0, T_target_c=300.0, params=p)
    eq2 = m.equilibrium(p_brake_avg_w=2000.0, v_work_ms=14.0, diameter_mm=220.0,
                        duct_gain=r2["required_duct_gain"])
    assert eq2.T_equilibrium_c == pytest.approx(300.0, abs=1e-3) and not r2["achievable_unducted"]


def test_the_convection_is_the_rotating_disc_correlation_unless_calibrated():
    p = bt.BrakeThermalParams()
    assert bt.convection_h(p, 220.0, 14.0) == pytest.approx(bt.h_rotating_disc(220.0, 14.0))
    cal = bt.BrakeThermalParams(calibrated=True, h_air0=25.0, h_air1=3.0)
    assert bt.convection_h(cal, 220.0, 14.0, duct_gain=2.0) == pytest.approx(2.0 * (25.0 + 3.0 * 14.0))
    assert cal.h_air(-14.0) == cal.h_air(14.0)


def test_the_equilibrium_balances_convection_and_radiation():
    p = bt.BrakeThermalParams()
    eq = bt.BrakeThermalModel(p).equilibrium(p_brake_avg_w=2500.0, v_work_ms=12.0, diameter_mm=200.0)
    T, Ta = eq.T_equilibrium_c + 273.15, p.T_ambient_c + 273.15
    out = eq.h_air * eq.area_m2 * (T - Ta) + p.emissivity * SIGMA * eq.area_m2 * (T ** 4 - Ta ** 4)
    assert out == pytest.approx(2500.0, rel=1e-6)
    no_rad = bt.BrakeThermalModel(bt.BrakeThermalParams(enable_radiation=False)).equilibrium(
        p_brake_avg_w=2500.0, v_work_ms=12.0, diameter_mm=200.0)
    assert no_rad.T_equilibrium_c == pytest.approx(p.T_ambient_c + 2500.0 / (no_rad.h_air * no_rad.area_m2))
    assert no_rad.T_equilibrium_c > eq.T_equilibrium_c and eq.synthesized


@pytest.mark.parametrize("power", [1.0, 2.0e3, 1.0e6, 1.0e15])
def test_the_equilibrium_balances_at_any_power(power):
    """From a trickle to an absurd 1e15 W the solve lands on the balance; it used to stop short at high power."""
    p = bt.BrakeThermalParams()
    eq = bt.BrakeThermalModel(p).equilibrium(p_brake_avg_w=power, v_work_ms=12.0, diameter_mm=200.0)
    T, Ta = eq.T_equilibrium_c + 273.15, p.T_ambient_c + 273.15
    out = eq.h_air * eq.area_m2 * (T - Ta) + p.emissivity * SIGMA * eq.area_m2 * (T ** 4 - Ta ** 4)
    assert out == pytest.approx(power, rel=1e-9)


def test_pad_fade_is_off_by_default_then_linear_above_onset_down_to_a_floor():
    p = bt.BrakeThermalParams()
    assert p.mu_fade(900.0) == 1.0
    f = bt.BrakeThermalParams(enable_fade=True, T_fade_onset_c=450.0, fade_per_C=0.0012, fade_floor=0.45)
    assert f.mu_fade(400.0) == 1.0 and f.mu_fade(550.0) == pytest.approx(1 - 0.12) and f.mu_fade(2000.0) == 0.45
    hot = bt.BrakeThermalModel(f).equilibrium(p_brake_avg_w=6000.0, v_work_ms=8.0, diameter_mm=180.0)
    assert hot.faded and hot.mu_fade_mult == pytest.approx(f.mu_fade(hot.T_equilibrium_c))
    assert bt.default_brake_thermal_params().calibrated is False


def test_the_mass_temperature_sweep_is_the_single_stop_at_each_diameter():
    m = bt.BrakeThermalModel()
    rows = m.mass_temp_sweep(mass_kg=300.0, v0_ms=25.0, front_bias=0.65, thickness_mm=5.0, n=5)
    assert [r["diameter_mm"] for r in rows] == [180.0, 210.0, 240.0, 270.0, 300.0]
    for r in rows:
        s = m.single_stop(mass_kg=300.0, v0_ms=25.0, front_bias=0.65, diameter_mm=r["diameter_mm"], thickness_mm=5.0)
        assert r["T_peak_c"] == s.T_peak_c and r["rotor_mass_kg"] == s.rotor_mass_kg
    assert all(a["T_peak_c"] > b["T_peak_c"] for a, b in zip(rows, rows[1:]))       # more mass, cooler
    assert len(m.mass_temp_sweep(mass_kg=300.0, v0_ms=25.0, front_bias=0.65, thickness_mm=5.0, n=1)) == 2
    assert m.provenance()["calibrated"] is False and "triage" in m.provenance()["note"]


# --------------------------------------------------------------------------- #
#  Power series carry the energy they claim
# --------------------------------------------------------------------------- #
def test_a_fade_test_puts_each_stops_kinetic_energy_into_one_front_corner():
    """Per stop, the friction heat at one front corner, rotor and pads together, is 1/2 m v0^2 x bias / 2 (up to the last partial
    time step); the gaps carry no power at 60% of v0."""
    m, v0, bias, dt = 300.0, 25.0, 0.65, 0.01
    pw, vs, dt_out = bt.fade_test_power_series(mass_kg=m, v0_ms=v0, front_bias=bias, n_stops=3, dt=dt)
    e = 0.5 * m * v0 ** 2 * bias / 2
    assert dt_out == dt and np.sum(pw) * dt == pytest.approx(3 * e, rel=0.01)
    assert vs[0] == v0 and min(v for v, p in zip(vs, pw) if p == 0.0) == pytest.approx(0.6 * v0)


def test_a_lap_trace_is_resampled_without_losing_braking_energy():
    """One straight, one braking zone from 30 to 10 m/s over 80 m: the resampled power integrates to the energy the
    lap-energy routine counts for one front rotor, over the rotor's 90 % share."""
    d = np.linspace(0.0, 400.0, 401)
    v = np.where(d < 300.0, 30.0, np.maximum(30.0 - (d - 300.0) * 0.25, 10.0))
    g = np.where(np.diff(v, append=v[-1]) < 0, -1.0, 0.0)
    pw, vs, dt = bt.lap_power_series(d, v, mass_kg=300.0, front_bias=0.65, dt=0.005, long_g=g)
    le = bt.lap_brake_energy(d, v, mass_kg=300.0, front_bias=0.65, lap_time_s=20.0, long_g=g)
    assert le.q_lap_j == pytest.approx(0.5 * 300.0 * (30.0 ** 2 - 10.0 ** 2))
    assert np.sum(pw) * dt == pytest.approx(le.q_front_lap_j / 2.0 / 0.90, rel=0.02)
    assert le.p_front_avg_w == pytest.approx(le.q_front_lap_j / 2 / 20.0) and le.n_brake_samples == 80
    assert le.v_brake_mean_ms == pytest.approx(20.0, rel=0.01) and le.p_front_peak_w == pytest.approx(0.90 * max(pw), rel=1e-9)


def test_coasting_is_not_braking_when_the_longitudinal_g_says_so():
    d = np.linspace(0, 100, 101)
    v = np.linspace(30, 20, 101)
    coast = bt.lap_brake_energy(d, v, mass_kg=300.0, front_bias=0.6, lap_time_s=5.0, long_g=np.zeros(101))
    assert coast.q_lap_j == 0.0 and coast.v_brake_mean_ms == 0.0
    pw, _, _ = bt.lap_power_series(d, v, mass_kg=300.0, front_bias=0.6, long_g=np.zeros(101))
    assert max(pw) == 0.0
    assert bt.lap_brake_energy(d, v, mass_kg=300.0, front_bias=0.6, lap_time_s=5.0).q_lap_j > 0
    up = bt.lap_brake_energy(d, v[::-1], mass_kg=300.0, front_bias=0.6, lap_time_s=5.0)
    assert up.q_lap_j == 0.0
    still = bt.lap_brake_energy([0.0, 0.0], [10.0, 5.0], mass_kg=300.0, front_bias=0.6, lap_time_s=5.0)
    assert still.q_lap_j > 0 and still.p_front_peak_w == 0.0                   # no distance, no time: no peak power


def test_a_trace_too_short_to_brake_on_returns_nothing():
    assert bt.lap_power_series([0.0], [10.0], mass_kg=300.0, front_bias=0.6) == ([0.0], [0.0], 0.1)
    e = bt.lap_brake_energy([0.0], [10.0], mass_kg=300.0, front_bias=0.6, lap_time_s=5.0)
    assert e.q_lap_j == 0.0 and e.n_brake_samples == 0 and e.lap_time_s == 5.0


def test_pad_wear_index_is_its_stated_formula():
    w = bt.pad_wear_index(q_lap_j=2.0e6, T_pad_peak_c=500.0, front_bias=0.6)
    assert w["q_per_front_pad_kj"] == pytest.approx(600.0) and w["temp_acceleration"] == pytest.approx(2.0)
    assert w["wear_index"] == pytest.approx(6.0e5 / 5.0e5 * 2.0)
    assert bt.pad_wear_index(q_lap_j=2.0e6, T_pad_peak_c=200.0, front_bias=0.6)["temp_acceleration"] == 1.0


# --------------------------------------------------------------------------- #
#  The rotor optimiser
# --------------------------------------------------------------------------- #
def _small_search(**kw):
    base = dict(mass_kg=300.0, v0_ms=25.0, front_bias=0.65, T_constraint_c=500.0, dia_steps=3, th_steps=3,
                vent_steps=2, n_stops=3, gap_s=4.0)
    base.update(kw)
    return bt.optimise_rotor(**base)


def test_the_optimiser_returns_the_lightest_feasible_rotor_and_a_true_pareto_front():
    r = _small_search()
    assert r.n_evaluated == 3 * 3 * 2 and len(r.candidates) == r.n_evaluated
    assert all(c.feasible == (c.margin_c >= 0.0) for c in r.candidates)
    assert r.best is min(r.feasible, key=lambda c: c.rotor_mass_kg)
    for c in r.pareto:
        assert not any(o.rotor_mass_kg <= c.rotor_mass_kg and o.T_rotor_peak_c <= c.T_rotor_peak_c
                       and (o.rotor_mass_kg < c.rotor_mass_kg or o.T_rotor_peak_c < c.T_rotor_peak_c)
                       for o in r.feasible)
    assert [c.rotor_mass_kg for c in r.pareto] == sorted(c.rotor_mass_kg for c in r.pareto)
    assert r.synthesized and r.constraint_c == 500.0


def test_with_nothing_feasible_the_front_spans_every_candidate():
    r = _small_search(T_constraint_c=40.0, materials=["grey_cast_iron", "carbon_carbon"], vent_steps=1)
    assert r.best is None and not r.feasible and r.n_evaluated == 2 * 3 * 3
    assert all(c in r.candidates for c in r.pareto) and r.pareto
    assert {c.vented_fraction for c in r.candidates} == {0.0}


def test_a_high_crack_risk_rules_a_rotor_out_even_when_it_runs_cool_enough():
    r = _small_search(screen_cracks=True, T_constraint_c=2000.0, dia_steps=2, th_steps=2, vent_steps=1)
    for c in r.candidates:
        assert c.crack_risk in ("low", "elevated", "high")
        assert c.feasible == (c.margin_c >= 0.0 and c.crack_risk != "high")
        assert c.T_surface_peak_c >= c.T_rotor_peak_c - 1e-6


def test_the_convection_line_is_a_least_squares_fit():
    h0, h1 = bt.fit_convection_line([5, 10, 15], [30.0, 50.0, 70.0])
    assert (h0, h1) == pytest.approx((10.0, 4.0))
    vs, hs = [4.0, 9.0, 13.0, 21.0], [25.0, 41.0, 60.0, 88.0]
    assert bt.fit_convection_line(vs, hs) == pytest.approx(tuple(np.polyfit(vs, hs, 1)[::-1]))
    with pytest.raises(ValueError, match="at least two"):
        bt.fit_convection_line([5.0], [30.0])
    with pytest.raises(ValueError, match="at least two"):
        bt.fit_convection_line([5.0, 6.0], [30.0])
    with pytest.raises(ValueError, match="must not all be equal"):
        bt.fit_convection_line([8.0, 8.0], [30.0, 40.0])


def test_a_wetted_area_from_cad_replaces_the_annulus_estimate():
    assert bt.convective_area_m2(220.0, wetted_area_m2=0.085) == 0.085
    assert bt.convective_area_m2(220.0, wetted_area_m2=0.0) == 1e-6
    assert bt.convective_area_m2(220.0) != bt.convective_area_m2(220.0, wetted_area_m2=0.085)


def test_the_through_thickness_start_and_a_buried_thermocouple():
    od = bt.OneDRotor(bt.TwoNodeParams(), n_nodes=12)
    amb = bt.TwoNodeParams().T_ambient_c
    with pytest.raises(ValueError, match="at or above the ambient"):
        od.simulate([1000.0] * 5, 0.01, T_initial_c=amb - 1.0)
    power = [3000.0] * 40 + [0.0] * 20
    tr = od.simulate(power, 0.01, record_depth_mm=1.0)
    assert len(tr.T_depth_c) == len(tr.t_s) == 60
    # 1 mm down the reading sits between the surface and the core, linear between the two nodes around it
    assert all(c - 1e-9 <= d <= s + 1e-9 for s, d, c in zip(tr.T_surface_c, tr.T_depth_c, tr.T_core_c))
    surf = od.simulate(power, 0.01, record_depth_mm=0.0)
    assert surf.T_depth_c == pytest.approx(surf.T_surface_c)
    deep = od.simulate(power, 0.01, record_depth_mm=1e6)             # clamped to the mid-plane
    assert deep.T_depth_c == pytest.approx(deep.T_core_c)
    assert od.simulate(power, 0.01).T_depth_c is None


def test_a_parked_rotor_cools_by_still_air_and_blends_to_the_measured_line():
    # The air table is linear inside 300-400 K and flat outside it.
    assert bt._interp_air(250.0, bt._AIR_TAB_K) == 0.0263 and bt._interp_air(500.0, bt._AIR_TAB_K) == 0.0338
    assert bt._interp_air(325.0, bt._AIR_TAB_K) == pytest.approx((0.0263 + 0.0300) / 2)
    # Churchill-Chu by hand for a 286 mm disc at 95 °C in 20 °C air: Ra about 1.0e8, Nu about 62.
    tf = (95.0 + 20.0) / 2 + 273.15
    k = 0.0263 + (0.0300 - 0.0263) * (tf - 300) / 50
    nu = 15.89e-6 + (20.92e-6 - 15.89e-6) * (tf - 300) / 50
    pr = 0.707 + (0.700 - 0.707) * (tf - 300) / 50
    ra = 9.81 / tf * 75.0 * 0.286 ** 3 / (nu * nu / pr)
    nu_l = (0.825 + 0.387 * ra ** (1 / 6) / (1 + (0.492 / pr) ** (9 / 16)) ** (8 / 27)) ** 2
    assert bt.h_still_air_disc(286.0, 95.0, 20.0) == pytest.approx(0.531 * nu_l * k / 0.286, rel=1e-12)
    assert 3.0 < bt.h_still_air_disc(286.0, 95.0, 20.0) < 3.5          # the measured solid disc: 3.2 at 100-90 °C
    assert bt.h_still_air_disc(220.0, 700.0, 25.0) > bt.h_still_air_disc(220.0, 100.0, 25.0)   # hotter, more buoyancy
    # On the car: still air at rest, the Auburn line from 4.5 m/s, a straight blend between.
    still = bt.h_still_air_disc(220.0)
    line = 33.0 + 0.74 * 4.5
    assert bt.h_rotating_disc(220.0, 0.0) == pytest.approx(still)
    assert bt.h_rotating_disc(220.0, 2.25) == pytest.approx((still + line) / 2)
    assert bt.h_rotating_disc(220.0, 4.5) == pytest.approx(line) and bt.h_rotating_disc(220.0, 10.0) == pytest.approx(40.4)
    # A dyno with no air flow sheds still air, not the old 12 W/m²K floor.
    assert bt.h_rotating_disc(220.0, 0.0, crossflow_ms=0.0) == pytest.approx(still)


# --- the optional heat-split, parked-blower and surface-layer helpers, against their closed forms ---------------------

def test_effusivity_is_sqrt_k_rho_c():
    assert bt.effusivity(50.0, 7850.0, 460.0) == pytest.approx((50.0 * 7850.0 * 460.0) ** 0.5, rel=1e-12)
    for bad in ((0.0, 7850.0, 460.0), (50.0, -1.0, 460.0), (50.0, 7850.0, 0.0)):
        with pytest.raises(ValueError, match="must all be positive"):
            bt.effusivity(*bad)


def test_the_rotor_share_is_the_two_body_split():
    share = bt.heat_partition_rotor(rotor_effusivity=13000.0, rotor_area_m2=0.023,
                                    pad_effusivity=1000.0, pad_area_m2=0.004)
    assert share == pytest.approx(13000.0 * 0.023 / (13000.0 * 0.023 + 1000.0 * 0.004), rel=1e-12)
    assert bt.heat_partition_rotor(rotor_effusivity=1.0, rotor_area_m2=1.0, pad_effusivity=1.0,
                                   pad_area_m2=1.0) == pytest.approx(0.5)
    for key in ("rotor_effusivity", "rotor_area_m2", "pad_effusivity", "pad_area_m2"):
        kw = dict(rotor_effusivity=1.0, rotor_area_m2=1.0, pad_effusivity=1.0, pad_area_m2=1.0)
        kw[key] = 0.0
        with pytest.raises(ValueError, match="must all be positive"):
            bt.heat_partition_rotor(**kw)


def test_a_parked_blower_is_cross_flow_at_zero_wheel_speed():
    want = bt.h_rotating_disc(220.0, 0.0, crossflow_ms=6.0, t_disc_c=150.0, t_amb_c=25.0)
    assert bt.h_parked_blower(220.0, air_speed_ms=6.0, t_disc_c=150.0, t_amb_c=25.0) == pytest.approx(want)
    by_flow = bt.h_parked_blower(220.0, mass_flow_kg_s=1.2 * 0.01 * 6.0, flow_area_m2=0.01, air_density_kg_m3=1.2,
                                 t_disc_c=150.0, t_amb_c=25.0)
    assert by_flow == pytest.approx(want)
    with pytest.raises(ValueError, match="not both"):
        bt.h_parked_blower(220.0)
    with pytest.raises(ValueError, match="not both"):
        bt.h_parked_blower(220.0, air_speed_ms=6.0, mass_flow_kg_s=0.07)
    for area, rho in ((None, 1.2), (0.0, 1.2), (0.01, 0.0)):
        with pytest.raises(ValueError, match="positive flow area"):
            bt.h_parked_blower(220.0, mass_flow_kg_s=0.07, flow_area_m2=area, air_density_kg_m3=rho)
    with pytest.raises(ValueError, match="must not be negative"):
        bt.h_parked_blower(220.0, air_speed_ms=-1.0)


def test_the_surface_layer_mass_is_density_times_area_times_thickness():
    assert bt.surface_layer_mass_kg(rho_kg_m3=7850.0, rubbed_area_m2=0.023, layer_mm=0.5) == pytest.approx(
        7850.0 * 0.023 * 0.0005, rel=1e-12)
    for kw in (dict(rho_kg_m3=0.0, rubbed_area_m2=0.023, layer_mm=0.5),
               dict(rho_kg_m3=7850.0, rubbed_area_m2=0.0, layer_mm=0.5),
               dict(rho_kg_m3=7850.0, rubbed_area_m2=0.023, layer_mm=0.0)):
        with pytest.raises(ValueError, match="must all be positive"):
            bt.surface_layer_mass_kg(**kw)


# --------------------------------------------------------------------------- #
#  The pads' share is taken off once, not twice
# --------------------------------------------------------------------------- #
@pytest.mark.parametrize("model", [bt.TwoNodeRotorPad, bt.OneDRotor])
def test_the_rotor_gets_its_share_of_a_stop_once(model):
    """One stop with no cooling and no conduction to the pad: the rotor's heat is 90 % of the friction heat at that
    corner. It was 81 %, because the series and the model each took the pads' 10 % off."""
    pw, vs, dt = bt.fade_test_power_series(mass_kg=300.0, v0_ms=25.0, front_bias=0.6, n_stops=1, gap_s=0.1, dt=0.01)
    p = bt.TwoNodeParams(k_pad_rotor=0.0, area_factor=0.1, enable_radiation=False)
    m = model(p)
    tr = m.simulate(pw, dt, v_series=vs)
    if model is bt.TwoNodeRotorPad:
        mean = tr.T_rotor_final_c
    else:                                   # half cells at the face and the centre
        t = tr.T_field_c
        mean = (sum(t) - 0.5 * (t[0] + t[-1])) / (len(t) - 1)
    heat = m.m_rotor * m.mat.cp_j_kgK * (mean - p.T_ambient_c)
    friction = sum(pw) * dt
    assert friction == pytest.approx(0.5 * 300.0 * 25.0 ** 2 * 0.6 / 2, rel=0.01)
    assert heat == pytest.approx(0.90 * friction, rel=0.02)


def test_the_optimiser_passes_the_pads_share_on():
    kw = dict(mass_kg=300.0, v0_ms=22.0, front_bias=0.62, T_constraint_c=900.0, dia_steps=1, th_steps=1, vent_steps=1,
              n_stops=3)
    base, all_rotor = bt.optimise_rotor(**kw), bt.optimise_rotor(pad_heat_fraction=0.0, **kw)
    assert bt.optimise_rotor(pad_heat_fraction=0.10, **kw).best.T_rotor_peak_c == base.best.T_rotor_peak_c
    assert all_rotor.best.T_rotor_peak_c > base.best.T_rotor_peak_c


# --------------------------------------------------------------------------- #
#  How deep a stop's heat goes, and a parked rotor's cool-down
# --------------------------------------------------------------------------- #
def test_heat_depth_is_the_square_root_of_diffusivity_and_time():
    assert bt.heat_depth_mm(k_w_mK=50.0, rho_kg_m3=5000.0, cp_j_kgK=1000.0, time_s=4.0) == pytest.approx(
        1000.0 * math.sqrt(50.0 * 4.0 / 5e6))
    ok = dict(k_w_mK=50.0, rho_kg_m3=5000.0, cp_j_kgK=1000.0, time_s=4.0)
    assert bt.heat_depth_mm(**{**ok, "time_s": 1.0}) == pytest.approx(0.5 * bt.heat_depth_mm(**ok))
    for name in ok:
        with pytest.raises(ValueError, match="^conductivity, density, specific heat and time must all be positive$"):
            bt.heat_depth_mm(**{**ok, name: 0.0})


_PARKED = dict(rotor_mass_kg=0.65, cp_j_kgK=460.0, area_m2=0.054, diameter_mm=220.0, t_start_c=300.0, t_end_c=100.0,
               t_amb_c=20.0)


def test_a_blown_rotor_without_radiation_cools_exponentially():
    """With a constant coefficient and no radiation the time is m c / (h A) ln((T0 - Ta) / (T1 - Ta))."""
    h = bt.h_parked_blower(220.0, air_speed_ms=10.0)
    want = 0.65 * 460.0 / (h * 0.054) * math.log(280.0 / 80.0)
    assert bt.parked_cooldown_s(air_speed_ms=10.0, emissivity=0.0, **_PARKED) == pytest.approx(want, rel=1e-4)


def test_a_rotor_cooling_by_radiation_and_still_air_matches_a_time_integration():
    t, time, dt = 300.0, 0.0, 0.05
    while t > 100.0:
        q = 0.054 * (bt.h_still_air_disc(220.0, t, 20.0) * (t - 20.0)
                     + 0.55 * 5.670374419e-8 * ((t + 273.15) ** 4 - 293.15 ** 4))
        t -= q * dt / (0.65 * 460.0)
        time += dt
    still = bt.parked_cooldown_s(**_PARKED)
    assert still == pytest.approx(time, rel=1e-3)
    assert bt.parked_cooldown_s(air_speed_ms=5.0, **_PARKED) < still
    assert bt.parked_cooldown_s(**{**_PARKED, "t_amb_c": 25.0}) == bt.parked_cooldown_s(
        **{k: v for k, v in _PARKED.items() if k != "t_amb_c"})


def test_a_cooldown_refuses_inputs_that_cannot_cool():
    for bad in (dict(t_end_c=300.0), dict(t_end_c=20.0), dict(t_start_c=90.0)):
        with pytest.raises(ValueError, match="^temperatures must run start > end > ambient$"):
            bt.parked_cooldown_s(**{**_PARKED, **bad})
    for bad in (dict(rotor_mass_kg=0.0), dict(cp_j_kgK=0.0), dict(area_m2=0.0), dict(steps=0)):
        with pytest.raises(ValueError, match="^mass, specific heat, area and steps must all be positive$"):
            bt.parked_cooldown_s(**{**_PARKED, **bad})
    # one step: everything at the middle temperature
    q = 0.054 * (bt.h_still_air_disc(220.0, 200.0, 20.0) * 180.0 + 0.55 * 5.670374419e-8 * (473.15 ** 4 - 293.15 ** 4))
    assert bt.parked_cooldown_s(steps=1, **_PARKED) == pytest.approx(0.65 * 460.0 * 200.0 / q, rel=1e-12)
    assert bt.parked_cooldown_s(steps=400, **_PARKED) == bt.parked_cooldown_s(**_PARKED)
