"""ISO 7401 step steer and sine sweep with compliance steer (suspension/iso7401.py).

Each result is checked against something that does not share its code: the lateral-acceleration response against
steering_response.lateral_accel_frf, the step against an independent ODE integration, the steady state against the
textbook understeer gradient, and the metric extraction against the closed-form second-order step response.
"""
import math
from dataclasses import replace

import numpy as np
import pytest
from scipy.integrate import solve_ivp
from scipy.optimize import brentq

from suspension import iso7401 as iso
from suspension.steering_response import SingleTrack, lateral_accel_frf

CARS = [SingleTrack(), SingleTrack(speed_ms=8.0, e_f_rad_per_n=2e-6), SingleTrack(speed_ms=25.0, cr_n_per_rad=60000.0,
        e_f_rad_per_n=-1.5e-6, iz_kgm2=150.0, sigma_m=0.3)]


@pytest.mark.parametrize("car", CARS)
def test_lateral_acceleration_matches_the_steering_response_module(car):
    f = [0.05, 0.5, 1.0, 2.5, 4.0]
    got = iso.frequency_response(car, f)["lateral_accel"]
    assert np.allclose(got, lateral_accel_frf(replace(car, stiction=(1.0, 0.0)), f), rtol=1e-12, atol=0)
    assert list(iso.frequency_response(car, f)["f_hz"]) == f


@pytest.mark.parametrize("car", CARS)
def test_steady_state_is_the_textbook_understeer_gradient(car):
    s = iso.steady_state(car)
    L = car.a_m + car.b_m
    cf_eff = car.cf_n_per_rad / (1 + car.cf_n_per_rad * car.e_f_rad_per_n)
    k = car.mass_kg / L * (car.b_m / cf_eff - car.a_m / car.cr_n_per_rad)
    assert s["cf_eff_n_per_rad"] == pytest.approx(cf_eff, rel=1e-12)
    assert s["understeer_rad_per_ms2"] == pytest.approx(k, rel=1e-12)
    assert s["understeer_deg_per_g"] == pytest.approx(math.degrees(k) * 9.81, rel=1e-12)
    assert s["yaw_gain_per_s"] == pytest.approx(car.speed_ms / (L + k * car.speed_ms ** 2), rel=1e-12)
    assert s["characteristic_speed_ms"] == pytest.approx(math.sqrt(L / abs(k)), rel=1e-12)
    low = iso.frequency_response(car, [1e-4])
    assert abs(low["yaw_rate"][0]) == pytest.approx(s["yaw_gain_per_s"], rel=1e-5)
    assert abs(low["lateral_accel"][0]) == pytest.approx(s["yaw_gain_per_s"] * car.speed_ms, rel=1e-5)


def test_compliance_steer_acts_as_a_softer_front_axle_in_steady_state():
    car = SingleTrack(e_f_rad_per_n=3e-6)
    soft = replace(car, e_f_rad_per_n=0.0, cf_n_per_rad=car.cf_n_per_rad / (1 + car.cf_n_per_rad * 3e-6))
    for key in ("yaw_gain_per_s", "understeer_rad_per_ms2"):
        assert iso.steady_state(car)[key] == pytest.approx(iso.steady_state(soft)[key], rel=1e-12)
    assert iso.steady_state(car)["understeer_deg_per_g"] > iso.steady_state(replace(car, e_f_rad_per_n=0.0))["understeer_deg_per_g"]
    neutral = SingleTrack(a_m=0.8, b_m=0.8, cf_n_per_rad=40000.0, cr_n_per_rad=40000.0)
    assert iso.steady_state(neutral)["characteristic_speed_ms"] is None


@pytest.mark.parametrize("car", CARS)
def test_step_matches_an_independent_integration(car):
    run = iso.step_steer(car, delta_deg=1.5, ramp_s=0.12, t_end_s=2.0, dt_s=0.002)
    m, a, b, V = car.mass_kg, car.a_m, car.b_m, car.speed_ms
    cf, cr, ef, tau = car.cf_n_per_rad, car.cr_n_per_rad, car.e_f_rad_per_n, car.sigma_m / car.speed_ms
    d0 = math.radians(1.5)

    def rhs(t, x):
        v, r, ff, fr = x
        d = d0 * min(t / 0.12, 1.0)
        return [(ff + fr) / m - V * r, (a * ff - b * fr) / car.iz,
                (cf * (d - ef * ff - (v + a * r) / V) - ff) / tau, (cr * (-(v - b * r) / V) - fr) / tau]
    sol = solve_ivp(rhs, (0.0, 2.0), [0, 0, 0, 0], t_eval=run.t_s, rtol=1e-10, atol=1e-12, max_step=0.002)
    assert np.max(np.abs(sol.y[1] - run.yaw_rate_rad_s)) < 2e-6
    assert np.max(np.abs((sol.y[2] + sol.y[3]) / m - run.lateral_accel_ms2)) < 2e-5
    assert run.delta_rad[0] == 0.0 and run.delta_rad[-1] == pytest.approx(d0, abs=1e-15)
    assert run.delta_rad[30] == pytest.approx(d0 * 0.06 / 0.12, rel=1e-9)
    assert run.t_s[1] == pytest.approx(0.002) and len(run.t_s) == 1001


@pytest.mark.parametrize("car", CARS)
@pytest.mark.parametrize("ramp_s", [0.0333, 0.05, 0.1007, 0.12])
def test_the_ramp_ends_on_time_when_it_is_not_a_whole_number_of_steps(car, ramp_s):
    """The ramp used to run on to the end of a step, or one step more, depending on rounding."""
    run = iso.step_steer(car, delta_deg=1.0, ramp_s=ramp_s, t_end_s=1.0, dt_s=0.002)
    A, B = iso.state_matrices(car)
    d0, kw = math.radians(1.0), {"method": "DOP853", "rtol": 1e-11, "atol": 1e-13, "dense_output": True}
    up = solve_ivp(lambda t, x: A @ x + B * d0 * t / ramp_s, (0.0, ramp_s), np.zeros(4), **kw)
    held = solve_ivp(lambda t, x: A @ x + B * d0, (ramp_s, 1.001), up.y[:, -1], **kw)
    ref = np.where(run.t_s <= ramp_s, up.sol(np.minimum(run.t_s, ramp_s))[1], held.sol(np.maximum(run.t_s, ramp_s))[1])
    assert np.max(np.abs(ref - run.yaw_rate_rad_s)) < 1e-9
    assert np.max(np.abs(run.delta_rad - d0 * np.minimum(run.t_s / ramp_s, 1.0))) < 1e-12


def test_the_step_settles_on_the_steady_state():
    car = SingleTrack(e_f_rad_per_n=1e-6)
    run = iso.step_steer(car, delta_deg=2.0, t_end_s=6.0)
    assert run.steady_yaw_rate_rad_s == pytest.approx(iso.steady_state(car)["yaw_gain_per_s"] * math.radians(2.0))
    assert run.yaw_rate_rad_s[-1] == pytest.approx(run.steady_yaw_rate_rad_s, rel=1e-6)
    m = iso.iso_step_metrics(run.t_s, run.yaw_rate_rad_s, run.steady_yaw_rate_rad_s, 0.05)
    assert (run.response_time_s, run.peak_time_s, run.overshoot_pct) == (m["response_time_s"], m["peak_time_s"],
                                                                        m["overshoot_pct"])
    default = iso.step_steer(car)                       # defaults: 1 deg over 0.1 s, 3 s at 1 ms
    assert len(default.t_s) == 3001 and default.delta_rad[-1] == pytest.approx(math.radians(1.0), abs=1e-15)
    assert default.delta_rad[50] == pytest.approx(math.radians(0.5), rel=1e-9)


def _second_order(zeta, wn, t):
    wd = wn * math.sqrt(1 - zeta ** 2)
    return 1 - np.exp(-zeta * wn * t) * (np.cos(wd * t) + zeta / math.sqrt(1 - zeta ** 2) * np.sin(wd * t))


@pytest.mark.parametrize("zeta,wn", [(0.3, 10.0), (0.6, 20.0)])
def test_metrics_match_the_closed_form_second_order_step(zeta, wn):
    t = np.linspace(0.0, 3.0, 300001)
    r = 0.2 * _second_order(zeta, wn, t)
    m = iso.iso_step_metrics(t + 0.05, r, 0.2, 0.05)
    wd = wn * math.sqrt(1 - zeta ** 2)
    t90 = brentq(lambda x: _second_order(zeta, wn, np.array([x]))[0] - 0.9, 1e-6, math.pi / wd)
    assert m["overshoot_pct"] == pytest.approx(100 * math.exp(-zeta * math.pi / math.sqrt(1 - zeta ** 2)), rel=1e-6)
    assert m["peak_time_s"] == pytest.approx(math.pi / wd, abs=2e-5)
    assert m["response_time_s"] == pytest.approx(t90, abs=1e-7)


def test_metrics_without_overshoot_and_their_refusals():
    t = np.linspace(0.0, 5.0, 5001)
    m = iso.iso_step_metrics(t, 1 - np.exp(-t), 1.0, 0.0)
    assert m["peak_time_s"] is None and m["overshoot_pct"] == 0.0
    assert m["response_time_s"] == pytest.approx(math.log(10), abs=1e-6)
    assert iso.iso_step_metrics([0.0, 1.0], [0.95, 1.0], 1.0, 0.0)["response_time_s"] == 0.0
    tiny = iso.iso_step_metrics(t, np.minimum(1 - np.exp(-t), 1.00005), 1.0, 0.0)
    assert tiny["peak_time_s"] is None and tiny["overshoot_pct"] == 0.0             # 0.005 %: not an overshoot
    rising = iso.iso_step_metrics(t, 1.2 * (1 - np.exp(-t)), 1.0, 0.0)
    assert rising["peak_time_s"] is None                                              # still rising at the end
    with pytest.raises(ValueError, match="positive"):
        iso.iso_step_metrics(t, -t, -1.0, 0.0)
    with pytest.raises(ValueError, match="lengthen the run"):
        iso.iso_step_metrics(t, 0.5 * np.ones_like(t), 1.0, 0.0)


def test_sweep_metrics():
    car = SingleTrack(speed_ms=8.0)
    m = iso.sweep_metrics(car, f_max_hz=4.0, n=400)
    g0 = iso.steady_state(car)["yaw_gain_per_s"]
    h1 = iso.frequency_response(car, [1.0])["yaw_rate"][0]
    assert m["gain_ratio_1hz"] == pytest.approx(abs(h1) / g0, rel=1e-12)
    assert m["phase_lag_1hz_deg"] == pytest.approx(-math.degrees(np.angle(h1)), rel=1e-12)
    f = np.linspace(0.01, 4.0, 400)
    ratio = np.abs(iso.frequency_response(car, f)["yaw_rate"]) / g0
    assert m["peak_gain_ratio"] == pytest.approx(ratio.max(), rel=1e-12)
    assert m["resonance_hz"] == pytest.approx(f[int(np.argmax(ratio))], rel=1e-12)
    assert m["peak_gain_ratio"] > 1.3
    overdamped = iso.sweep_metrics(SingleTrack(speed_ms=25.0))
    assert overdamped["resonance_hz"] is None and overdamped["peak_gain_ratio"] is None
    assert overdamped["gain_ratio_1hz"] < 1
    assert iso.sweep_metrics(car) == m                          # defaults: to 4 Hz in 400 points
    for kw in (dict(f_max_hz=1.0), dict(n=9)):
        with pytest.raises(ValueError, match="above 1 Hz"):
            iso.sweep_metrics(car, **kw)


def _exact(msg):
    return "^" + __import__("re").escape(msg) + "$"


def test_refusal_messages_and_the_edges_that_still_run():
    with pytest.raises(ValueError, match=_exact("speed, relaxation length and mass must be positive")):
        iso.steady_state(SingleTrack(speed_ms=0.0))
    with pytest.raises(ValueError, match=_exact(
            "compliance steer this large reverses the front axle: Cf * e_f must be above -1")):
        iso.steady_state(SingleTrack(e_f_rad_per_n=-1e-3))
    with pytest.raises(ValueError, match=_exact("the steady yaw rate must be positive (steer to the left, positive)")):
        iso.iso_step_metrics([0.0, 1.0], [0.0, 0.0], 0.0, 0.0)
    with pytest.raises(ValueError, match=_exact("yaw rate never reached 90 % of its steady value: lengthen the run")):
        iso.iso_step_metrics([0.0, 1.0], [0.0, 0.5], 1.0, 0.0)
    with pytest.raises(ValueError, match=_exact("steer and times must be positive, with the run longer than the ramp")):
        iso.step_steer(SingleTrack(), delta_deg=0.0)
    with pytest.raises(ValueError, match=_exact("sweep to above 1 Hz with at least 10 points")):
        iso.sweep_metrics(SingleTrack(), f_max_hz=1.0)
    with pytest.raises(ValueError, match=_exact("vertical load and force step must be positive, N")):
        iso.compliance_steer(_Corner(1.0), fz_n=0.0)
    with pytest.raises(ValueError, match=_exact("the compliance solve did not converge at this load")):
        iso.compliance_steer(_Corner(1.0, converged=False), fz_n=1400.0)
    slow_light = SingleTrack(speed_ms=0.5, mass_kg=0.5, iz_kgm2=0.05)
    assert math.isfinite(iso.steady_state(slow_light)["yaw_gain_per_s"])
    assert iso.step_steer(SingleTrack(), delta_deg=0.5).steady_yaw_rate_rad_s > 0
    assert iso.sweep_metrics(SingleTrack(), f_max_hz=1.5, n=10)["gain_ratio_1hz"] > 0
    assert iso.compliance_steer(_Corner(1.0), fz_n=0.5, dfy_n=0.5) == pytest.approx(-0.5 * math.radians(1.0))
    with pytest.raises(ValueError, match="did not converge"):
        iso.compliance_steer(_HalfConverged(1.0), fz_n=1400.0)      # one side failing is enough to refuse
    assert iso.iso_step_metrics([0.0, 1.0], [0.0, 1.0], 1.0, 0.0)["response_time_s"] == pytest.approx(0.9)


def test_what_counts_as_an_overshoot(monkeypatch):
    t = [0.0, 1.0, 2.0, 3.0]
    late = iso.iso_step_metrics(t, [0.0, 0.95, 1.2, 1.0], 1.0, 0.5)
    assert late["peak_time_s"] == 1.5 and late["overshoot_pct"] == pytest.approx(20.0)
    small = iso.iso_step_metrics(t, [0.0, 0.95, 1.005, 1.0], 1.0, 0.0)
    assert small["peak_time_s"] == 2.0 and small["overshoot_pct"] == pytest.approx(0.5)
    assert iso.MIN_OVERSHOOT_PCT == 0.01
    monkeypatch.setattr(iso, "MIN_OVERSHOOT_PCT", 100.0 * (1.005 - 1.0))
    assert iso.iso_step_metrics(t, [0.0, 0.95, 1.005, 1.0], 1.0, 0.0)["peak_time_s"] is None   # at the limit: none


@pytest.mark.parametrize("ratio,peak_at", [
    ([0.5, 0.9, 1.3, 0.8, 0.6, 0.5, 0.4, 0.3, 0.2, 0.1], 2), ([0.5, 1.3, 0.9, 0.8, 0.6, 0.5, 0.4, 0.3, 0.2, 0.1], 1),
    ([0.5, 0.6, 0.7, 0.8, 0.9, 0.95, 0.97, 0.99, 1.3, 0.1], 8), ([1.3, 0.9, 0.8, 0.7, 0.6, 0.5, 0.4, 0.3, 0.2, 0.1], None),
    ([0.5, 0.6, 0.7, 0.8, 0.9, 0.95, 0.97, 0.99, 1.0, 1.3], None), ([0.5, 1.0 + 1e-6, 0.9, 0.8, 0.7, 0.6, 0.5, 0.4, 0.3, 0.2], None),
    ([0.5, 0.9999995, 0.9, 0.8, 0.7, 0.6, 0.5, 0.4, 0.3, 0.2], None)])
def test_what_counts_as_a_resonance(monkeypatch, ratio, peak_at):
    monkeypatch.setattr(iso, "steady_state", lambda car: {"yaw_gain_per_s": 1.0})
    monkeypatch.setattr(iso, "frequency_response",
                        lambda car, f: {"yaw_rate": np.concatenate([[1.0], np.asarray(ratio, complex)])})
    m = iso.sweep_metrics(SingleTrack(), f_max_hz=10.0, n=10)
    assert m["resonance_hz"] == (None if peak_at is None else float(peak_at + 1))
    assert m["peak_gain_ratio"] == (None if peak_at is None else 1.3)


class _Corner:
    """A stand-in compliance solve: toe-out grows linearly with outboard force."""

    def __init__(self, deg_per_n, converged=True):
        self.k, self.converged, self.calls = deg_per_n, converged, []

    def solve(self, load):
        self.calls.append((load.Fx, load.Fy, load.Fz))
        res = type("R", (), {})()
        res.compliance_toe, res.converged = 0.01 + self.k * load.Fy, self.converged
        return res


class _HalfConverged(_Corner):
    def solve(self, load):
        res = super().solve(load)
        res.converged = load.Fy > 0
        return res


def test_compliance_steer_from_the_corner():
    c = _Corner(2e-5)                                            # toe-out per N outboard
    ef = iso.compliance_steer(c, fz_n=1400.0, dfy_n=300.0)
    assert ef == pytest.approx(-0.5 * math.radians(2e-5), rel=1e-12)
    assert ef < 0                                                # toe-in on the loaded outer wheel steers into the turn
    assert c.calls == [(0.0, 300.0, 1400.0), (0.0, -300.0, 1400.0)]
    assert iso.compliance_steer(_Corner(2e-5), fz_n=1400.0) == pytest.approx(ef, rel=1e-12)
    d = _Corner(1.0)
    iso.compliance_steer(d, fz_n=900.0)
    assert d.calls[0][1] == 250.0
    with pytest.raises(ValueError, match="did not converge"):
        iso.compliance_steer(_Corner(2e-5, converged=False), fz_n=1400.0)
    for kw in (dict(fz_n=0.0), dict(fz_n=1400.0, dfy_n=0.0)):
        with pytest.raises(ValueError, match="positive"):
            iso.compliance_steer(_Corner(1.0), **kw)


def test_compliance_steer_from_a_real_corner_is_small_and_finite():
    from suspension.compliance import CompliantCorner
    from suspension.kinematics import Hardpoints
    ef = iso.compliance_steer(CompliantCorner.uniform_tube(Hardpoints.default()), fz_n=1400.0)
    assert math.isfinite(ef) and abs(ef) < 1e-6


def test_compare_runs_the_same_car_rigid_and_compliant():
    car = SingleTrack(stiction=(1.4, 20.0), e_f_rad_per_n=5e-6)
    rows = iso.compare(car, 2e-6)
    assert rows["rigid"]["e_f_rad_per_n"] == 0.0 and rows["compliant"]["e_f_rad_per_n"] == 2e-6
    c = replace(car, e_f_rad_per_n=2e-6, stiction=(1.0, 0.0))
    s = iso.step_steer(c)
    assert rows["compliant"]["response_time_s"] == s.response_time_s
    assert rows["compliant"]["overshoot_pct"] == s.overshoot_pct
    assert rows["compliant"]["understeer_deg_per_g"] == iso.steady_state(c)["understeer_deg_per_g"]
    assert rows["compliant"]["yaw_gain_per_s"] == iso.steady_state(c)["yaw_gain_per_s"]
    assert rows["compliant"]["phase_lag_1hz_deg"] == iso.sweep_metrics(c)["phase_lag_1hz_deg"]
    assert rows["compliant"]["peak_time_s"] == s.peak_time_s is not None
    assert rows["rigid"]["understeer_deg_per_g"] < rows["compliant"]["understeer_deg_per_g"]
    assert set(rows["rigid"]) == {"e_f_rad_per_n", "understeer_deg_per_g", "yaw_gain_per_s", "response_time_s",
                                  "peak_time_s", "overshoot_pct", "gain_ratio_1hz", "phase_lag_1hz_deg",
                                  "resonance_hz", "peak_gain_ratio"}
    slow = iso.compare(car, 2e-6, ramp_s=0.3)["compliant"]
    assert slow["response_time_s"] == iso.step_steer(c, ramp_s=0.3).response_time_s != s.response_time_s


@pytest.mark.parametrize("bad", [dict(speed_ms=0.0), dict(sigma_m=0.0), dict(mass_kg=0.0),
                                 dict(e_f_rad_per_n=-1.0 / 38000.0), dict(e_f_rad_per_n=-1e-3)])
def test_impossible_cars_are_refused(bad):
    with pytest.raises(ValueError):
        iso.state_matrices(SingleTrack(**bad))
    with pytest.raises(ValueError):
        iso.steady_state(SingleTrack(**bad))


@pytest.mark.parametrize("kw", [dict(delta_deg=0.0), dict(ramp_s=0.0), dict(dt_s=0.0), dict(t_end_s=0.1)])
def test_bad_step_inputs_are_refused(kw):
    with pytest.raises(ValueError, match="positive"):
        iso.step_steer(SingleTrack(), **kw)


def test_summary_text():
    row = {"understeer_deg_per_g": 0.1171, "yaw_gain_per_s": 8.9463, "response_time_s": 0.1107, "peak_time_s": 0.1841,
           "overshoot_pct": 5.23, "gain_ratio_1hz": 1.0071, "phase_lag_1hz_deg": 19.64}
    text = iso.summary({"rigid": dict(row, peak_time_s=None, overshoot_pct=0.0), "compliant": row})
    assert text == (
        "rigid: understeer 0.117 deg/g, yaw gain 8.946/s, response time 0.111 s, no overshoot, overshoot 0.0 %, "
        "1 Hz gain 1.007 and phase lag 19.6 deg\n"
        "compliant: understeer 0.117 deg/g, yaw gain 8.946/s, response time 0.111 s, peak at 0.184 s, overshoot 5.2 %, "
        "1 Hz gain 1.007 and phase lag 19.6 deg")


def test_sweep_curves_for_plotting():
    car = SingleTrack(speed_ms=8.0)
    c = iso.sweep_curves(car, f_max_hz=4.0, n=400)
    f = np.linspace(0.01, 4.0, 400)
    h = iso.frequency_response(car, f)["yaw_rate"]
    assert np.allclose(c["f_hz"], f, rtol=0, atol=1e-15)
    assert np.allclose(c["gain_ratio"], np.abs(h) / iso.steady_state(car)["yaw_gain_per_s"], rtol=1e-12)
    assert np.allclose(c["phase_lag_deg"], -np.degrees(np.angle(h)), rtol=1e-12)
    assert c["gain_ratio"].max() == pytest.approx(iso.sweep_metrics(car)["peak_gain_ratio"], rel=1e-12)
    slow = iso.sweep_curves(SingleTrack(sigma_m=5.0), f_max_hz=30.0, n=600)       # approaches 180 deg, never wraps
    assert 175.0 < slow["phase_lag_deg"][-1] < 180.0 and np.all(np.diff(slow["phase_lag_deg"]) > 0)
    d = iso.sweep_curves(car)
    assert len(d["f_hz"]) == 400 and d["f_hz"][-1] == 4.0
    assert len(iso.sweep_curves(car, f_max_hz=0.5, n=2)["f_hz"]) == 2
    for kw in (dict(f_max_hz=0.0), dict(n=1)):
        with pytest.raises(ValueError, match=_exact("sweep to a positive frequency with at least 2 points")):
            iso.sweep_curves(car, **kw)


def test_unit_conversions_and_the_static_corner_load():
    assert iso.deg_per_kn(2e-6) == pytest.approx(0.114591559, rel=1e-9)
    assert iso.rad_per_n(iso.deg_per_kn(3.7e-6)) == pytest.approx(3.7e-6, rel=1e-12)
    assert iso.rad_per_n(1.0) == pytest.approx(math.pi / 180 / 1000, rel=1e-12)
    car = SingleTrack(mass_kg=300.0, a_m=0.9, b_m=0.6)
    assert iso.static_front_corner_load(car) == pytest.approx(300 * 9.81 * 0.4 / 2, rel=1e-12)


def test_the_display_table():
    row = {"understeer_deg_per_g": 0.11671, "yaw_gain_per_s": 8.9463, "response_time_s": 0.11071, "peak_time_s": 0.18412,
           "overshoot_pct": 5.2213, "gain_ratio_1hz": 1.00734, "phase_lag_1hz_deg": 19.583, "resonance_hz": 1.5109}
    t = iso.table({"rigid": dict(row, peak_time_s=None, resonance_hz=None), "compliant": row})
    assert all(type(v) is int for v in t["Response time (ms)"]) and type(t["Peak time (ms)"][1]) is int
    assert type(t["Overshoot (%)"][0]) is float
    assert t == {"Case": ["Rigid", "Compliant"], "Understeer (deg/g)": [0.117, 0.117], "Yaw gain (1/s)": [8.95, 8.95],
                 "Response time (ms)": [111.0, 111.0], "Peak time (ms)": [None, 184.0], "Overshoot (%)": [5.2, 5.2],
                 "1 Hz gain ratio": [1.007, 1.007], "1 Hz phase lag (deg)": [19.6, 19.6], "Resonance (Hz)": [None, 1.51]}


def test_the_inputs_table_carries_every_input():
    car = SingleTrack(mass_kg=250.0, a_m=0.8, b_m=0.75, iz_kgm2=None, speed_ms=12.0, cf_n_per_rad=30000.0,
                      cr_n_per_rad=50000.0, sigma_m=0.3)
    t = iso.inputs_table(car, -0.1, 2.0, 0.15)
    assert t == {"Input": ["Speed (m/s)", "Mass (kg)", "CG to front axle (m)", "CG to rear axle (m)",
                           "Yaw inertia (kg·m²)", "Front axle cornering stiffness (N/rad)",
                           "Rear axle cornering stiffness (N/rad)", "Tyre relaxation length (m)",
                           "Front compliance steer (deg/kN, + understeer)", "Step steer (deg, road wheel)",
                           "Steer ramp time (s)"],
                 "Value": [12.0, 250.0, 0.8, 0.75, 250.0 * 0.8 * 0.75, 30000.0, 50000.0, 0.3, -0.1, 2.0, 0.15]}
    assert all(type(v) is float for v in iso.inputs_table(SingleTrack(), 1, 1, 1)["Value"])


def test_compare_signs_gives_the_three_way_comparison():
    car = SingleTrack(e_f_rad_per_n=5e-6)
    for e in (2e-6, -2e-6):
        rows = iso.compare_signs(car, e, ramp_s=0.2)
        assert list(rows) == ["rigid", "compliance understeer", "compliance oversteer"]
        assert rows["rigid"] == iso.compare(car, 2e-6, ramp_s=0.2)["rigid"]
        assert rows["compliance understeer"] == iso.compare(car, 2e-6, ramp_s=0.2)["compliant"]
        assert rows["compliance oversteer"] == iso.compare(car, -2e-6, ramp_s=0.2)["compliant"]
    t = iso.table(iso.compare_signs(car, 2e-6))
    assert t["Case"] == ["Rigid", "Compliance understeer", "Compliance oversteer"]
    assert t["Understeer (deg/g)"][1] > t["Understeer (deg/g)"][0] > t["Understeer (deg/g)"][2]
