"""Braking in a turn on a two-track car with per-wheel toe compliance (suspension/brake_in_turn.py).

The anchor is the linear single-track model: at a small steer, where the tyres are linear and load transfer is
negligible, the two-track car must give the single-track yaw gain, rigid and with front compliance steer (e_f equals
minus half the per-wheel toe-out compliance). Beyond that: symmetry, braking energy, load transfer, and the sign of
what rear toe-out under braking does to the turn.
"""
import math
from dataclasses import replace

import pytest

from suspension import brake_in_turn as bt
from suspension import iso7401 as iso
from suspension.steering_response import SingleTrack, axle_cornering_stiffness

CAR = bt.TwoTrack()
FAST = dict(dt_s=0.004)            # same manoeuvre, coarser step: the results below hold to their tolerances


def test_defaults_and_positions():
    assert (CAR.mass_kg, CAR.a_m, CAR.b_m, CAR.track_f_m, CAR.track_r_m, CAR.cg_height_m) == (
        300.0, 0.8476, 0.7824, 1.20, 1.18, 0.28)
    assert (CAR.iz_kgm2, CAR.front_roll_share, CAR.sigma_m, CAR.mu_x, CAR.brake_bias_front) == (
        198.948672, 0.5, 0.47, 1.6, 0.65)
    assert (CAR.toe_f_rad, CAR.toe_r_rad, CAR.cy_f, CAR.cy_r, CAR.cx_f, CAR.cx_r) == (0.0,) * 6
    assert CAR.wheelbase_m == pytest.approx(1.63)
    assert CAR.positions() == ((0.8476, 0.6), (0.8476, -0.6), (-0.7824, 0.59), (-0.7824, -0.59))
    assert bt.WHEELS == ("FL", "FR", "RL", "RR") and bt.G0 == 9.80665
    assert CAR.tire is not None and bt.TwoTrack(tire="given").tire == "given"


@pytest.mark.parametrize("bad", [dict(mass_kg=0), dict(a_m=0), dict(b_m=0), dict(iz_kgm2=0), dict(sigma_m=0),
                                 dict(track_f_m=0), dict(track_r_m=0), dict(mu_x=0)])
def test_positive_quantities_are_required(bad):
    msg = r"^mass, lengths, tracks, inertia, relaxation length and mu_x must be positive$"
    with pytest.raises(ValueError, match=msg):
        bt.TwoTrack(**bad)


@pytest.mark.parametrize("bad", [dict(front_roll_share=-0.01), dict(front_roll_share=1.01),
                                 dict(brake_bias_front=-0.01), dict(brake_bias_front=1.01)])
def test_shares_are_fractions(bad):
    with pytest.raises(ValueError, match=r"^front_roll_share and brake_bias_front are fractions between 0 and 1$"):
        bt.TwoTrack(**bad)
    bt.TwoTrack(front_roll_share=0.0, brake_bias_front=1.0)
    bt.TwoTrack(mass_kg=0.5, iz_kgm2=0.5, track_f_m=0.5, track_r_m=0.5, mu_x=0.5)         # small is fine
    bt.TwoTrack(front_roll_share=1.0, brake_bias_front=0.0)


def test_lateral_force_is_the_odd_part_with_iso_sign():
    a, fz = math.radians(2.0), 700.0
    expect = -0.5 * (CAR.tire.fy(a, fz) - CAR.tire.fy(-a, fz))
    assert bt.lateral_force(CAR, a, fz) == pytest.approx(expect)
    assert bt.lateral_force(CAR, a, fz) > 600.0
    assert bt.lateral_force(CAR, -a, fz) == pytest.approx(-bt.lateral_force(CAR, a, fz))
    assert bt.lateral_force(CAR, 0.0, fz) == 0.0


def test_wheel_loads():
    m, g, h, L = 300.0, bt.G0, 0.28, 1.63
    f0, r0 = m * g * 0.7824 / L / 2, m * g * 0.8476 / L / 2
    assert bt.wheel_loads(CAR, 0.0, 0.0) == pytest.approx([f0, f0, r0, r0])
    assert sum(bt.wheel_loads(CAR, -4.0, 5.0)) == pytest.approx(m * g)
    dl = m * 4.0 * h / L / 2
    df, dr = m * 5.0 * h * 0.5 / 1.20, m * 5.0 * h * 0.5 / 1.18
    assert bt.wheel_loads(CAR, -4.0, 5.0) == pytest.approx([f0 + dl - df, f0 + dl + df, r0 - dl - dr, r0 - dl + dr])
    car = replace(CAR, front_roll_share=0.7)
    loads = bt.wheel_loads(car, 0.0, 5.0)
    assert loads[1] - loads[0] == pytest.approx(2 * m * 5.0 * h * 0.7 / 1.20)
    assert loads[3] - loads[2] == pytest.approx(2 * m * 5.0 * h * 0.3 / 1.18)
    assert bt.wheel_loads(CAR, 0.0, 60.0)[0] == 1.0          # a lifted wheel keeps 1 N
    assert bt.wheel_loads(CAR, 0.0, 60.0)[1] > 1.0


def test_inputs_ramp_and_hold():
    f = bt._inputs
    assert f(0.0, 0.04, 0.4, 1000.0, 2.5, 0.1) == (0.0, 0.0)
    assert f(0.2, 0.04, 0.4, 1000.0, 2.5, 0.1) == pytest.approx((0.02, 0.0))
    assert f(1.0, 0.04, 0.4, 1000.0, 2.5, 0.1) == pytest.approx((0.04, 0.0))
    assert f(2.5, 0.04, 0.4, 1000.0, 2.5, 0.1)[1] == 0.0
    assert f(2.55, 0.04, 0.4, 1000.0, 2.5, 0.1)[1] == pytest.approx(500.0)
    assert f(3.0, 0.04, 0.4, 1000.0, 2.5, 0.1)[1] == pytest.approx(1000.0)


@pytest.mark.parametrize("ef_deg_kn", [0.0, 0.1, -0.1])
def test_small_steer_matches_the_single_track_model(ef_deg_kn):
    """At 0.1 deg of steer the tyres are linear and load transfer is negligible: the two-track yaw gain must be the
    single-track one, with e_f = -c_y / 2 (both front wheels toe by c_y per newton, each carrying half the axle)."""
    ef = bt.rad_per_n(ef_deg_kn)
    car = bt.TwoTrack(cy_f=-2.0 * ef)
    h = bt.simulate(car, steer_deg=0.1, brake_g=0.0, brake_at_s=9.0, t_end_s=3.0)
    L, g = car.wheelbase_m, bt.G0
    fzf, fzr = 300.0 * g * car.b_m / L / 2, 300.0 * g * car.a_m / L / 2
    st = SingleTrack(mass_kg=300.0, a_m=car.a_m, b_m=car.b_m, iz_kgm2=car.iz_kgm2, speed_ms=h["u"][-1],
                     cf_n_per_rad=axle_cornering_stiffness(car.tire, fzf, 0.01),
                     cr_n_per_rad=axle_cornering_stiffness(car.tire, fzr, 0.01), e_f_rad_per_n=ef)
    gain = h["r"][-1] / math.radians(0.1)
    assert gain == pytest.approx(iso.steady_state(st)["yaw_gain_per_s"], rel=1e-4)
    assert gain == pytest.approx({0.0: 9.3067, 0.1: 8.9913, -0.1: 9.6451}[ef_deg_kn], abs=2e-3)


def test_history_shape_and_start():
    h = bt.simulate(CAR, t_end_s=0.1, dt_s=0.01)
    assert h["t"] == pytest.approx([0.01 * k for k in range(11)])
    for k in ("u", "v", "r", "ax", "ay", "beta_deg", "brake_n", "loads", "deltas_deg", "alphas_deg"):
        assert len(h[k]) == 11
    assert (h["u"][0], h["v"][0], h["r"][0], h["brake_n"][0]) == (15.0, 0.0, 0.0, 0.0)
    assert h["deltas_deg"][-1] == pytest.approx([0.625, 0.625, 0.0, 0.0])
    assert h["brake_at_s"] == 2.5
    assert len(h["loads"][0]) == 4 and len(h["alphas_deg"][0]) == 4


@pytest.mark.parametrize("kw", [dict(speed_ms=0), dict(dt_s=0), dict(t_end_s=0), dict(steer_ramp_s=0),
                                dict(brake_ramp_s=0), dict(brake_g=-0.1)])
def test_simulate_rejects_bad_inputs(kw):
    with pytest.raises(ValueError, match=r"^speed, times and ramps must be positive and brake_g not negative$"):
        bt.simulate(CAR, **kw)


def test_straight_braking_stays_straight_and_slows_at_the_braking_force():
    car = bt.TwoTrack(cx_f=bt.rad_per_n(1.0), cx_r=bt.rad_per_n(1.0), toe_r_rad=math.radians(0.1))
    h = bt.simulate(car, steer_deg=0.0, brake_g=0.5, brake_at_s=0.5, t_end_s=1.5, **FAST)
    assert max(abs(x) for x in h["r"]) == 0.0 and max(abs(x) for x in h["v"]) == 0.0
    # 0.5 g for 0.85 s plus half the 0.15 s ramp: 0.925 s at 0.5 g, minus the toed-out wheels' cosine loss
    assert h["u"][-1] == pytest.approx(15.0 - 0.5 * bt.G0 * 0.925, abs=0.03)
    assert h["ax"][-1] == pytest.approx(-0.5 * bt.G0, rel=5e-3)              # toed-out wheels add a little drag
    assert h["ax"][-1] < -0.5 * bt.G0
    rigid = bt.simulate(CAR, steer_deg=0.0, brake_g=0.5, brake_at_s=0.5, t_end_s=1.5, **FAST)
    assert rigid["ax"][-1] == pytest.approx(-0.5 * bt.G0, rel=1e-9)
    assert rigid["u"][-1] == pytest.approx(15.0 - 0.5 * bt.G0 * 0.925, abs=1e-4)
    i = len(h["t"]) - 1
    assert h["deltas_deg"][i][2] == pytest.approx(-h["deltas_deg"][i][3])          # both rears toe out alike
    lr = 0.35 * 0.5 * 300.0 * bt.G0 / 2.0
    assert h["deltas_deg"][i][2] == pytest.approx(0.1 + 1.0 * lr / 1000.0)
    assert h["deltas_deg"][i][0] == pytest.approx(1.0 * 0.65 * 0.5 * 300.0 * bt.G0 / 2.0 / 1000.0)


def test_a_right_turn_mirrors_a_left_turn():
    car = bt.TwoTrack(cx_r=bt.rad_per_n(1.0), cy_f=bt.rad_per_n(-0.2), toe_f_rad=math.radians(0.05))
    left = bt.metrics(bt.simulate(car, steer_deg=2.5, **FAST))
    right = bt.metrics(bt.simulate(car, steer_deg=-2.5, **FAST))
    for k in ("yaw_rate_0_deg_s", "yaw_rate_1_deg_s", "ay_0_g", "ay_1_g"):
        assert right[k] == pytest.approx(-left[k], rel=1e-9)
    for k in ("yaw_rate_ratio", "curvature_ratio", "speed_0_ms", "speed_1_ms", "peak_tail_out_deg"):
        assert right[k] == pytest.approx(left[k], rel=1e-9)


def test_rigid_brake_in_turn_reference():
    h = bt.simulate(CAR)
    assert h["t"][-1] == pytest.approx(4.0) and len(h["t"]) == 2001
    m = bt.metrics(h)
    assert m["ay_0_g"] == pytest.approx(0.5998, abs=1e-3)
    assert m["yaw_rate_0_deg_s"] == pytest.approx(22.888, abs=1e-2)
    assert m["yaw_rate_1_deg_s"] == pytest.approx(16.358, abs=1e-2)
    assert m["yaw_rate_ratio"] == pytest.approx(0.7147, abs=1e-3)
    assert m["curvature_ratio"] == pytest.approx(1.0430, abs=1e-3)
    assert m["ay_1_g"] == pytest.approx(0.3014, abs=1e-3)
    assert m["speed_0_ms"] == pytest.approx(14.708, abs=1e-2)
    assert m["speed_1_ms"] == pytest.approx(10.078, abs=1e-2)
    assert m["peak_tail_out_deg"] == pytest.approx(0.1788, abs=2e-3)


def test_rear_toe_out_under_braking_tightens_the_turn_and_toe_in_opens_it():
    """The outer rear wheel carries more load; toeing out it steers out of the turn and loses side force, so the
    rear steps out. Toe-in under braking does the opposite."""
    out = bt.compare(bt.TwoTrack(cx_r=bt.rad_per_n(1.0)))
    tin = bt.compare(bt.TwoTrack(cx_r=bt.rad_per_n(-1.0)))
    assert out["rigid"] == tin["rigid"]
    rig, o, i = out["rigid"], out["compliant"], tin["compliant"]
    assert o["yaw_rate_0_deg_s"] == pytest.approx(rig["yaw_rate_0_deg_s"])        # no braking, no toe change
    assert i["curvature_ratio"] < rig["curvature_ratio"] < o["curvature_ratio"]
    assert i["peak_tail_out_deg"] < rig["peak_tail_out_deg"] < o["peak_tail_out_deg"]
    assert o["curvature_ratio"] == pytest.approx(1.0630, abs=1e-3)
    assert o["peak_tail_out_deg"] == pytest.approx(0.2724, abs=2e-3)
    assert i["curvature_ratio"] == pytest.approx(1.0272, abs=1e-3)


def test_front_lateral_compliance_understeer_lowers_the_steady_yaw_rate():
    c = bt.compare(bt.TwoTrack(cy_f=-2.0 * bt.rad_per_n(0.1)), brake_g=0.0)
    assert c["compliant"]["yaw_rate_0_deg_s"] == pytest.approx(22.132, abs=1e-2)
    assert c["compliant"]["ay_0_g"] == pytest.approx(0.5807, abs=1e-3)
    assert c["rigid"]["yaw_rate_0_deg_s"] == pytest.approx(22.888, abs=1e-2)


def test_rear_lateral_compliance_and_static_toe_take_effect():
    base = bt.metrics(bt.simulate(CAR, brake_g=0.0, **FAST))
    us = bt.metrics(bt.simulate(bt.TwoTrack(cy_r=bt.rad_per_n(0.2)), brake_g=0.0, **FAST))
    assert us["yaw_rate_0_deg_s"] < base["yaw_rate_0_deg_s"] - 0.3              # outer rear toes in: understeer
    toe = bt.metrics(bt.simulate(bt.TwoTrack(toe_r_rad=math.radians(-0.3)), brake_g=0.0, **FAST))
    assert toe["yaw_rate_0_deg_s"] != pytest.approx(base["yaw_rate_0_deg_s"], abs=1e-3)
    ftoe = bt.metrics(bt.simulate(bt.TwoTrack(toe_f_rad=math.radians(0.3)), brake_g=0.0, **FAST))
    assert ftoe["yaw_rate_0_deg_s"] != pytest.approx(base["yaw_rate_0_deg_s"], abs=1e-3)
    fx = bt.metrics(bt.simulate(bt.TwoTrack(cx_f=bt.rad_per_n(1.0)), **FAST))
    assert fx["curvature_ratio"] != pytest.approx(bt.metrics(bt.simulate(CAR, **FAST))["curvature_ratio"], abs=1e-4)


def test_brake_bias_and_hard_braking_change_the_turn():
    base = bt.metrics(bt.simulate(CAR, **FAST))
    rear = bt.metrics(bt.simulate(replace(CAR, brake_bias_front=0.4), **FAST))
    assert rear["curvature_ratio"] > base["curvature_ratio"]                       # rear-biased braking: tail out
    hard_run = bt.simulate(CAR, brake_g=1.2, **FAST)
    early = bt.metrics(bt.simulate(CAR, **FAST), window_s=0.2)
    assert bt.metrics(hard_run, window_s=0.2)["ay_1_g"] < early["ay_1_g"] - 0.1     # friction ellipse
    assert bt.metrics(hard_run)["peak_tail_out_deg"] > 10.0                         # the rear lets go: a spin
    roll = bt.metrics(bt.simulate(replace(CAR, front_roll_share=0.7), brake_g=0.0, **FAST))
    assert roll["yaw_rate_0_deg_s"] < base["yaw_rate_0_deg_s"]                     # more front transfer: understeer


def test_metrics_reads_the_window_and_handles_straight_running():
    h = bt.simulate(CAR, **FAST)
    m1, m2 = bt.metrics(h), bt.metrics(h, window_s=0.5)
    assert m1["yaw_rate_0_deg_s"] == m2["yaw_rate_0_deg_s"]
    assert m2["speed_1_ms"] > m1["speed_1_ms"]
    i0, i1 = bt._at(h, 2.5), bt._at(h, 3.5)
    assert h["t"][i0] == pytest.approx(2.5) and h["t"][i1] == pytest.approx(3.5)
    assert m1["yaw_rate_1_deg_s"] == pytest.approx(math.degrees(h["r"][i1]))
    assert bt._at(h, 99.0) == len(h["t"]) - 1
    assert bt._at(h, 0.0) == 0
    s = bt.metrics(bt.simulate(CAR, steer_deg=0.0, **FAST))
    assert s["yaw_rate_ratio"] is None and s["curvature_ratio"] is None and s["peak_tail_out_deg"] == 0.0


def test_unit_conversions():
    assert bt.deg_per_kn(math.radians(0.1) / 1000.0) == pytest.approx(0.1)
    assert bt.rad_per_n(1.0) == pytest.approx(math.radians(1.0) / 1000.0)


def test_derivatives_against_a_hand_sum():
    """One evaluation, by hand: forces rotated into the body, yaw moment about the CG, relaxation of each wheel."""
    car = bt.TwoTrack(cy_f=bt.rad_per_n(-0.3), cx_r=bt.rad_per_n(0.5), toe_r_rad=math.radians(0.2))
    x = [12.0, -0.3, 0.4, 900.0, 1100.0, 700.0, 950.0]
    steer, brake = math.radians(9.0), 2000.0
    dx, out = bt._derivatives(car, x, steer, brake)
    fx = [-2000.0 * 0.65 / 2] * 2 + [-2000.0 * 0.35 / 2] * 2
    side, pos = (1, -1, 1, -1), car.positions()
    X = Y = N = 0.0
    deltas = []
    for i in range(4):
        front = i < 2
        toe = ((0.0 if front else math.radians(0.2)) + (car.cy_f if front else 0.0) * x[3 + i] * side[i]
               + (0.0 if front else car.cx_r) * -fx[i])
        d = (steer if front else 0.0) + side[i] * toe
        deltas.append(d)
        bx = fx[i] * math.cos(d) - x[3 + i] * math.sin(d)
        by = fx[i] * math.sin(d) + x[3 + i] * math.cos(d)
        X, Y, N = X + bx, Y + by, N + pos[i][0] * by - pos[i][1] * bx
    assert out["deltas"] == pytest.approx(deltas, rel=1e-12)
    assert dx[0] == pytest.approx(X / 300.0 + 0.4 * -0.3, rel=1e-12)
    assert dx[1] == pytest.approx(Y / 300.0 - 0.4 * 12.0, rel=1e-12)
    assert dx[2] == pytest.approx(N / car.iz_kgm2, rel=1e-12)
    assert (out["ax"], out["ay"]) == pytest.approx((X / 300.0, Y / 300.0), rel=1e-12)
    loads = bt.wheel_loads(car, X / 300.0, Y / 300.0)
    assert out["loads"] == pytest.approx(loads, rel=1e-12)
    for i in range(4):
        vx, vy = 12.0 - 0.4 * pos[i][1], -0.3 + 0.4 * pos[i][0]
        a = deltas[i] - math.atan2(vy, vx)
        assert out["alphas"][i] == pytest.approx(a, rel=1e-12)
        use = min(abs(fx[i]) / (1.6 * loads[i]), 1.0)
        target = bt.lateral_force(car, a, loads[i]) * math.sqrt(1.0 - use * use)
        assert dx[3 + i] == pytest.approx((target - x[3 + i]) * vx / 0.47, rel=1e-12)


def test_relaxation_at_walking_pace_uses_one_metre_per_second():
    """Below 1 m/s the relaxation rate is held at 1 m/s over the relaxation length, so the force still settles."""
    dx, _ = bt._derivatives(CAR, [0.5, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], 0.05, 0.0)
    target = bt.lateral_force(CAR, 0.05, bt.wheel_loads(CAR, 0.0, 0.0)[0])
    assert dx[3] == pytest.approx(target * 1.0 / 0.47, rel=1e-12)
    dx, _ = bt._derivatives(CAR, [1.5, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], 0.05, 0.0)
    assert dx[3] == pytest.approx(target * 1.5 / 0.47, rel=1e-12)
    h = bt.simulate(CAR, speed_ms=0.5, steer_deg=5.0, brake_g=0.0, t_end_s=0.2, dt_s=0.01)
    assert h["u"][0] == 0.5


def test_a_locked_brake_leaves_no_side_force():
    dx, _ = bt._derivatives(CAR, [12.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], 0.05, 1e6)
    assert dx[3:] == [0.0, 0.0, 0.0, 0.0]


def test_rk4_converges_at_fourth_order():
    coarse = bt.simulate(CAR, t_end_s=1.0, dt_s=0.02)
    fine = bt.simulate(CAR, t_end_s=1.0, dt_s=0.002)
    assert coarse["r"][-1] == pytest.approx(fine["r"][-1], abs=1e-7)
    assert coarse["v"][-1] == pytest.approx(fine["v"][-1], abs=1e-7)
    assert fine["r"][-1] == pytest.approx(0.404987058, abs=1e-8)


def test_the_history_is_consistent():
    h = bt.simulate(CAR, t_end_s=1.0, dt_s=0.01)
    i = 70
    assert h["beta_deg"][i] == pytest.approx(math.degrees(math.atan2(h["v"][i], h["u"][i])))
    assert h["v"][i] != pytest.approx(h["r"][i])
    assert h["v"][-1] == pytest.approx(-0.0178426, abs=1e-6)


def _hist(r, beta, t=None):
    n = len(r)
    return {"t": t or [0.1 * k for k in range(n)], "r": r, "u": [10.0] * n, "ay": [1.0] * n,
            "beta_deg": beta, "brake_at_s": 0.1}


def test_metrics_on_a_made_up_history():
    h = _hist([0.0, 0.2, 0.25, 0.3, 0.1], [0.0, 0.0, -0.4, 0.1, -2.0])
    m = bt.metrics(h, window_s=0.2)
    assert m["yaw_rate_ratio"] == pytest.approx(1.5)
    assert m["peak_tail_out_deg"] == pytest.approx(0.4)                 # index 4 is outside the window
    h = _hist([0.0, -0.2, -0.25, -0.3, 0.1], [0.0, 0.0, 0.4, -0.1, 2.0])
    assert bt.metrics(h, window_s=0.2)["peak_tail_out_deg"] == pytest.approx(0.4)
    h = _hist([0.0, 0.2, 0.25, 0.3, 0.1], [0.0, 0.0, -0.1, -0.7, 0.0])
    assert bt.metrics(h, window_s=0.2)["peak_tail_out_deg"] == pytest.approx(0.7)   # the window's last sample counts
    h = _hist([0.0, 0.0, 0.0, 0.0], [0.0, -0.3, 0.2, 0.0])
    m = bt.metrics(h, window_s=0.2)
    assert m["yaw_rate_ratio"] is None and m["peak_tail_out_deg"] == pytest.approx(0.3)   # straight: left counts


def test_compare_zeroes_every_compliance_and_passes_the_run_settings():
    car = bt.TwoTrack(toe_f_rad=0.002, toe_r_rad=-0.003, cy_f=-2e-6, cy_r=3e-6, cx_f=4e-6, cx_r=5e-6)
    kw = dict(brake_g=0.3, t_end_s=3.0, dt_s=0.004)
    c = bt.compare(car, **kw)
    assert c["rigid"] == bt.metrics(bt.simulate(CAR, **kw))
    assert c["compliant"] == bt.metrics(bt.simulate(car, **kw))


def test_table_rounds_and_keeps_none():
    rows = {"rigid": {"ay_0_g": 0.59984, "yaw_rate_0_deg_s": 22.8881, "yaw_rate_1_deg_s": 16.3582,
                      "yaw_rate_ratio": 0.71468, "curvature_ratio": 1.04304, "peak_tail_out_deg": 0.17884,
                      "speed_1_ms": 10.0777},
            "rear toe-out": {"ay_0_g": 0.0, "yaw_rate_0_deg_s": 0.0, "yaw_rate_1_deg_s": 0.0, "yaw_rate_ratio": None,
                             "curvature_ratio": None, "peak_tail_out_deg": 0.0, "speed_1_ms": 9.0}}
    t = bt.table(rows)
    assert t["Metric"] == ["Lateral acceleration before braking (g)", "Yaw rate before braking (deg/s)",
                           "Yaw rate 1 s after (deg/s)", "Yaw rate ratio (after / before)",
                           "Path curvature ratio (after / before)", "Peak tail-out slip (deg)",
                           "Speed 1 s after (m/s)"]
    assert t["Rigid"] == [0.6, 22.89, 16.36, 0.715, 1.043, 0.179, 10.08]
    assert t["Rear toe-out"] == [0.0, 0.0, 0.0, None, None, 0.0, 9.0]
    assert list(t) == ["Metric", "Rigid", "Rear toe-out"]


def test_inputs_table_lists_every_input():
    car = bt.TwoTrack(cx_f=bt.rad_per_n(0.2), cx_r=bt.rad_per_n(0.5), cy_f=bt.rad_per_n(-0.3),
                      cy_r=bt.rad_per_n(0.1), cg_height_m=0.3, front_roll_share=0.55)
    t = bt.inputs_table(car, 15.0, 2.5, 0.5)
    assert dict(zip(t["Input"], t["Value"])) == {
        "Speed (m/s)": 15.0, "Steer (deg, road wheel)": 2.5, "Braking (g)": 0.5, "Mass (kg)": 300.0,
        "CG to front axle (m)": 0.8476, "CG to rear axle (m)": 0.7824, "Front track (m)": 1.2,
        "Rear track (m)": 1.18, "CG height (m)": 0.3, "Yaw inertia (kg·m²)": 198.948672,
        "Front share of lateral load transfer": 0.55, "Brake bias (front share)": 0.65,
        "Tyre relaxation length (m)": 0.47, "Friction ellipse mu_x": 1.6,
        "Front toe-out per kN of braking (deg/kN)": 0.2, "Rear toe-out per kN of braking (deg/kN)": 0.5,
        "Front toe-out per kN of outboard side force (deg/kN)": -0.3,
        "Rear toe-out per kN of outboard side force (deg/kN)": 0.1}
    assert len(t["Input"]) == 18
    assert bt.inputs_table(bt.TwoTrack(cx_r=1.234567891e-6), 1, 2, 3)["Value"][15] == round(
        bt.deg_per_kn(1.234567891e-6), 6)


def test_an_unstable_step_is_refused():
    car = replace(CAR, sigma_m=0.01)
    msg = (r"^the run did not stay finite: the time step is too long for this relaxation length and speed "
           r"\(keep dt_s below sigma_m / speed_ms\)$")
    with pytest.raises(ValueError, match=msg):
        bt.simulate(car, t_end_s=0.5)
    assert math.isfinite(bt.simulate(car, t_end_s=0.5, dt_s=0.0005)["r"][-1])
    with pytest.raises(ValueError, match="did not stay finite"):
        bt.simulate(CAR, speed_ms=float("inf"), steer_deg=0.0, t_end_s=0.01, dt_s=0.01)
    with pytest.raises(ValueError, match="did not stay finite"):
        bt.simulate(CAR, speed_ms=1e6, steer_deg=0.0, t_end_s=0.01, dt_s=0.01)          # the bound itself
    assert bt.simulate(CAR, speed_ms=999_999.0, steer_deg=0.0, t_end_s=0.01, dt_s=0.01)["u"][-1] == 999_999.0
    with pytest.raises(ValueError, match="did not stay finite"):
        bt.simulate(replace(CAR, sigma_m=0.01), steer_deg=-2.5, t_end_s=0.5)           # negative values count too
