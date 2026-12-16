"""Rotor temperature over a logged session, checked against closed forms and physical limits."""
import numpy as np
import pytest

from suspension import brake_session as bs
from suspension.brake_thermal import h_rotating_disc

SETUP = bs.Setup(mass_kg=300.0, front_bias=0.69, t_amb_c=25.0)
FRONT = bs.Rotor(175.26, 0.36182, 0.03271055)
REAR = bs.Rotor(175.26, 0.31855, 0.03182445)


def _stop(v0=20.0, decel_g=1.5, dt=0.01, park_s=0.0, idle_s=3.0):
    """Cruise at v0 off the brakes for idle_s, stop at decel_g on the brakes, then sit parked for park_s."""
    a = decel_g * bs.G
    n_idle = int(round(idle_s / dt))
    n = int(round(v0 / a / dt))
    t = list(np.arange(n_idle + n + 1) * dt)
    v = [v0] * n_idle + [max(v0 - a * k * dt, 0.0) for k in range(n + 1)]
    p = [0.0] * n_idle + [40.0] * (n + 1)
    for k in range(int(round(park_s / dt))):
        t.append(t[-1] + dt)
        v.append(0.0)
        p.append(0.0)
    return np.array(t), np.array(v), np.array(p)


def test_a_stop_puts_half_m_v_squared_less_the_resistances_into_the_brakes():
    t, v, p = _stop()
    setup = bs.Setup(mass_kg=300.0, front_bias=0.69, t_amb_c=25.0, cda_m2=0.0, crr=0.0, engine_brake_g=0.0,
                     heat_to_rotor=1.0)
    qf, qr = bs.brake_power_per_rotor(t, v, p, setup)
    energy = np.trapezoid(qf + qr, t) * 2.0       # two rotors per axle
    assert energy == pytest.approx(0.5 * 300.0 * 20.0 ** 2, rel=0.02)
    assert np.trapezoid(qf, t) / np.trapezoid(qr, t) == pytest.approx(0.69 / 0.31, rel=1e-9)


def test_resistances_and_the_rotor_share_come_off_the_brake_heat():
    t, v, p = _stop()
    bare = bs.Setup(mass_kg=300.0, front_bias=0.5, t_amb_c=25.0, cda_m2=0.0, crr=0.0, engine_brake_g=0.0,
                    heat_to_rotor=1.0)
    full = bs.Setup(mass_kg=300.0, front_bias=0.5, t_amb_c=25.0, heat_to_rotor=0.95)
    e_bare = np.trapezoid(sum(bs.brake_power_per_rotor(t, v, p, bare)), t)
    e_full = np.trapezoid(sum(bs.brake_power_per_rotor(t, v, p, full)), t)
    assert e_full < 0.95 * e_bare
    held = bs.Setup(mass_kg=300.0, front_bias=0.5, t_amb_c=25.0, engine_brake_g=2.0)
    assert np.all(sum(bs.brake_power_per_rotor(t, v, p, held)) == 0.0)   # engine braking alone stops it


def test_no_heat_without_brake_pressure():
    t, v, p = _stop()
    assert np.all(sum(bs.brake_power_per_rotor(t, v, np.zeros_like(p), SETUP)) == 0.0)   # flat pressure
    on = p > 0
    qf, _ = bs.brake_power_per_rotor(t, v, p, SETUP)
    assert np.all(qf[~on] == 0.0) and qf[on][5] > 0.0


def test_one_stop_heats_the_rotor_by_energy_over_heat_capacity():
    t, v, p = _stop()
    q = np.where(p > 0, 20_000.0, 0.0)            # 20 kW while braking, for the ~1.36 s stop
    rotor = bs.Rotor(175.26, 0.36182, 0.03271055, cp_rise_j_kgK2=0.0)
    temp = bs.rotor_temperature_c(t, v, q, rotor, SETUP)
    rise = 20_000.0 * (np.count_nonzero(q[:-1]) * 0.01) / (0.36182 * 465.0)
    assert temp[-1] - 25.0 == pytest.approx(rise, rel=0.02)      # losses over 1.4 s are small
    assert temp[-1] - 25.0 < rise


def test_specific_heat_rising_with_temperature_lowers_the_peak():
    t, v, p = _stop()
    q = np.full(t.size, 60_000.0)
    flat = bs.rotor_temperature_c(t, v, q, bs.Rotor(175.26, 0.36, 0.0327, cp_rise_j_kgK2=0.0), SETUP)
    rising = bs.rotor_temperature_c(t, v, q, bs.Rotor(175.26, 0.36, 0.0327), SETUP)
    assert rising[-1] < flat[-1]


def test_a_parked_rotor_cools_toward_ambient_at_the_still_air_rate():
    t = np.arange(0.0, 600.0, 1.0)
    v = np.zeros_like(t)
    q = np.zeros_like(t)
    q[:5] = 50_000.0
    rotor = bs.Rotor(175.26, 0.36182, 0.03271055, cp_rise_j_kgK2=0.0, emissivity=1e-9)
    temp = bs.rotor_temperature_c(t, v, q, rotor, SETUP)
    assert np.all(np.diff(temp[6:]) < 0) and temp[-1] > 25.0
    tau = bs.cooldown_time_constant_s(t[6:], temp[6:], 25.0)
    h = h_rotating_disc(175.26, 0.0, wheel_radius_mm=200.0, t_disc_c=float(temp[200]), t_amb_c=25.0)
    assert tau == pytest.approx(0.36182 * 465.0 / (h * 0.03271055), rel=0.25)   # h varies with temperature


def test_the_sensor_reads_true_at_its_calibration_and_low_below_it():
    assert float(bs.sensor_reading_c(300.0, 0.99, 25.0)[0]) == pytest.approx(300.0, abs=0.5)
    assert float(bs.sensor_reading_c(25.0, 0.4, 25.0)[0]) == pytest.approx(25.0, abs=0.5)   # nothing to see
    low = [float(bs.sensor_reading_c(350.0, e, 25.0)[0]) for e in (0.9, 0.7, 0.5, 0.3)]
    assert low == sorted(low, reverse=True)
    assert 350.0 - low[2] == pytest.approx(123.0, abs=3.0)       # 8–14 µm band, emissivity 0.5
    cal = float(bs.sensor_reading_c(350.0, 0.6, 25.0, calibration_emissivity=0.6)[0])
    assert cal == pytest.approx(350.0, abs=0.5)
    for bad in ((350.0, 0.0, 25.0), (350.0, 1.2, 25.0)):
        with pytest.raises(ValueError, match="emissivities"):
            bs.sensor_reading_c(*bad)
    with pytest.raises(ValueError, match="emissivities"):
        bs.sensor_reading_c(350.0, 0.6, 25.0, calibration_emissivity=0.0)


def test_predict_runs_both_rotors_and_the_front_runs_hotter():
    t, v, p = _stop(park_s=60.0)
    out = bs.predict(t, v, p, FRONT, REAR, SETUP)
    assert out["front"]["true_c"].max() > out["rear"]["true_c"].max() > 25.0
    assert np.all(out["front"]["reading_c"] <= out["front"]["true_c"] + 1e-6)
    assert out["t_s"].shape == t.shape


def test_bad_traces_and_inputs_are_refused():
    t, v, p = _stop()
    with pytest.raises(ValueError, match="equal-length"):
        bs.brake_power_per_rotor(t[:2], v[:2], p[:2], SETUP)
    with pytest.raises(ValueError, match="equal-length"):
        bs.brake_power_per_rotor(t, v[:-1], p, SETUP)
    with pytest.raises(ValueError, match="time must increase"):
        bs.brake_power_per_rotor(t[::-1], v, p, SETUP)
    with pytest.raises(ValueError, match="not negative"):
        bs.brake_power_per_rotor(t, -v, p, SETUP)
    with pytest.raises(ValueError, match="one sample per time"):
        bs.brake_power_per_rotor(t, v, p[:-1], SETUP)
    for bad in (dict(front_bias=1.2), dict(heat_to_rotor=0.0), dict(mass_kg=0.0)):
        kw = dict(mass_kg=300.0, front_bias=0.69, t_amb_c=25.0)
        kw.update(bad)
        with pytest.raises(ValueError, match="front bias"):
            bs.brake_power_per_rotor(t, v, p, bs.Setup(**kw))
    with pytest.raises(ValueError, match="one sample per time"):
        bs.rotor_temperature_c(t, v, np.zeros(3), FRONT, SETUP)
    with pytest.raises(ValueError, match="must all be positive"):
        bs.rotor_temperature_c(t, v, np.zeros_like(t), bs.Rotor(175.26, 0.0, 0.03), SETUP)


def test_scoring_follows_the_registered_limits():
    t = np.arange(0.0, 100.0, 1.0)
    meas = 25.0 + 300.0 * np.exp(-t / 40.0)       # rise 300 K: hit within 45 K, partial within 90 K
    s = bs.score(meas + 40.0, meas, 25.0)
    assert (s["peak"], s["rms"]) == ("hit", "hit")
    s = bs.score(meas + 80.0, meas, 25.0)
    assert (s["peak"], s["rms"]) == ("partial", "partial")
    s = bs.score(meas + 100.0, meas, 25.0)
    assert (s["peak"], s["rms"]) == ("miss", "miss")
    small = 25.0 + 50.0 * np.exp(-t / 40.0)       # rise 50 K: the 30 K and 60 K floors apply
    assert bs.score(small + 29.0, small, 25.0)["peak"] == "hit"
    assert bs.score(small + 59.0, small, 25.0)["peak"] == "partial"
    assert bs.score(small + 61.0, small, 25.0)["peak"] == "miss"
    assert "cooldown" not in bs.score(meas, meas, 25.0)
    with pytest.raises(ValueError, match="same non-empty"):
        bs.score(meas[:-1], meas, 25.0)


def test_cooldown_time_constant_is_graded_by_its_ratio():
    t = np.arange(0.0, 300.0, 1.0)
    meas = 25.0 + 300.0 * np.exp(-t / 100.0)
    assert bs.cooldown_time_constant_s(t, meas, 25.0) == pytest.approx(100.0, rel=1e-6)
    grade = lambda tau: bs.score(25.0 + 300.0 * np.exp(-t / tau), meas, 25.0, t_s=t, cooldown_from_s=0.0)  # noqa: E731
    assert grade(120.0)["cooldown"] == "hit"
    assert grade(140.0)["cooldown"] == "partial"
    assert grade(160.0)["cooldown"] == "miss"
    assert grade(120.0)["cooldown_tau_s"][1] == pytest.approx(100.0, rel=1e-6)
    flat = np.full_like(t, 30.0)                  # never 10 K above ambient
    assert bs.score(flat, flat, 25.0, t_s=t, cooldown_from_s=0.0)["cooldown"] == "not scored"
    rising = 25.0 + 0.5 * t                       # warming, not cooling
    assert bs.cooldown_time_constant_s(t, rising, 25.0) is None
