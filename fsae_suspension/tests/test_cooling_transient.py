# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""Lumped transient cooling loop against closed-form solutions of its own equation."""
import json
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from suspension import cooling_transient as ct  # noqa: E402
from suspension.cooling import coolant, radiator_heat_w  # noqa: E402

LOOP = ct.TransientLoop(thermal_mass_j_k=12000.0, ua_ref_w_per_k=300.0, ua_ref_air_speed_m_s=10.0,
                        core_face_area_m2=0.08, flow_lpm=15.0)


def _k(loop, speed, amb):
    """eps * C_min at a constant speed, from the radiator rating alone (W/K)."""
    rho = ct.air_density_kg_m3(amb)
    m_air = rho * loop.core_face_area_m2 * speed
    c = coolant(loop.coolant_key)
    m_cool = loop.flow_lpm / 60000.0 * c.rho_kg_m3
    r = radiator_heat_w(ua_w_per_k=loop.ua_ref_w_per_k if speed == loop.ua_ref_air_speed_m_s else
                        ct.ua_at_flow(loop.ua_ref_w_per_k, rho * loop.core_face_area_m2 * loop.ua_ref_air_speed_m_s,
                                      m_air, m_cool, m_cool),
                        air_mass_flow_kg_s=m_air, coolant_mass_flow_kg_s=m_cool, coolant_cp_j_kgk=c.cp_j_kgk,
                        coolant_in_c=60.0, air_in_c=amb)
    return r["effectiveness"] * min(m_air * 1007.0, m_cool * c.cp_j_kgk)


def _const(n, dt, q, v):
    return [i * dt for i in range(n)], [q] * n, [v] * n


def test_step_response_matches_the_closed_form():
    k, amb, q, t0 = _k(LOOP, 10.0, 25.0), 25.0, 4000.0, 25.0
    tau = LOOP.thermal_mass_j_k / k
    t, h, v = _const(601, tau / 100.0, q, 10.0)
    res = ct.simulate(LOOP, t, h, v, amb, t0)
    t_eq = amb + q / k
    for i in (100, 300, 600):
        expect = t_eq + (t0 - t_eq) * math.exp(-t[i] / tau)
        assert res["coolant_c"][i] == pytest.approx(expect, abs=1e-9)
    assert res["q_rad_w"][-1] == pytest.approx(q, rel=0.01)          # near steady state, heat out = heat in


def test_without_air_flow_the_loop_heats_linearly():
    t, h, v = _const(11, 10.0, 2000.0, 0.0)
    res = ct.simulate(LOOP, t, h, v, 30.0, 40.0)
    assert res["coolant_c"][-1] == pytest.approx(40.0 + 2000.0 * 100.0 / LOOP.thermal_mass_j_k)
    fan = ct.TransientLoop(**{**LOOP.__dict__, "min_air_speed_m_s": 3.0})
    assert ct.simulate(fan, t, h, v, 30.0, 40.0)["coolant_c"][-1] < res["coolant_c"][-1]


def test_result_does_not_depend_on_the_sample_rate():
    coarse = ct.simulate(LOOP, *_const(61, 10.0, 3000.0, 15.0), 20.0, 20.0)
    fine = ct.simulate(LOOP, *_const(601, 1.0, 3000.0, 15.0), 20.0, 20.0)
    assert coarse["coolant_c"][-1] == pytest.approx(fine["coolant_c"][-1], abs=1e-9)


def test_heat_out_matches_the_integrated_radiator_heat():
    t = [i * 0.5 for i in range(2401)]
    h = [5000.0 if (ti // 60) % 2 == 0 else 1000.0 for ti in t]
    v = [8.0 + 6.0 * math.sin(ti / 30.0) for ti in t]
    res = ct.simulate(LOOP, t, h, v, 28.0, 30.0)
    trapz = sum(0.5 * (a + b) * 0.5 for a, b in zip(res["q_rad_w"], res["q_rad_w"][1:]))
    assert res["energy_out_j"] == pytest.approx(trapz, rel=0.01)
    assert res["energy_in_j"] - res["energy_out_j"] == pytest.approx(
        LOOP.thermal_mass_j_k * (res["coolant_c"][-1] - 30.0), rel=1e-9)


def test_more_speed_means_a_cooler_steady_state():
    hot = ct.simulate(LOOP, *_const(2001, 5.0, 4000.0, 6.0), 25.0, 25.0)["coolant_c"][-1]
    cool = ct.simulate(LOOP, *_const(2001, 5.0, 4000.0, 20.0), 25.0, 25.0)["coolant_c"][-1]
    assert cool < hot


def test_thermal_mass_from_volume_and_metal():
    c = coolant("water")
    assert ct.thermal_mass_j_k(2.0, "water", {"aluminium": 1.0}) == pytest.approx(
        2.0 / 1000.0 * c.rho_kg_m3 * c.cp_j_kgk + 900.0)


def test_bad_inputs_are_refused():
    with pytest.raises(ValueError, match="same number"):
        ct.simulate(LOOP, [0, 1], [1.0], [1.0, 1.0], 20.0, 20.0)
    with pytest.raises(ValueError, match="one per sample"):
        ct.simulate(LOOP, [0, 1], [1.0, 1.0], [1.0, 1.0], [20.0], 20.0)
    with pytest.raises(ValueError, match="backwards"):
        ct.simulate(LOOP, [1, 0], [1.0, 1.0], [1.0, 1.0], 20.0, 20.0)
    with pytest.raises(ValueError, match="missing speed_m_s"):
        ct.read_trace_csv(b"time_s,heat_w\n0,1\n")


def test_command_line(tmp_path, capsys):
    trace, cfg = tmp_path / "trace.csv", tmp_path / "loop.json"
    trace.write_text("Time_s,heat_w,speed_m_s,ambient_c,extra\n0,3000,10,25,x\n10,3000,10,25,x\n\n")
    cfg.write_text(json.dumps({**{k: v for k, v in LOOP.__dict__.items() if k != "notes"}, "start_c": 30.0}))
    assert ct.main([str(trace), str(cfg)]) == 0
    out = capsys.readouterr().out.splitlines()
    assert out[0] == "time_s,coolant_c,radiator_out_c,q_rad_w" and len(out) == 3
    assert ct.main([]) == 2


# ---- optional thermal mass for the motor and inverter (added after the Nottingham blind miss) ---- #

_BASE = dict(thermal_mass_j_k=20000.0, ua_ref_w_per_k=300.0, ua_ref_air_speed_m_s=10.0, core_face_area_m2=0.1,
             flow_lpm=4.3)


def _run(**extra):
    t = [float(i) for i in range(601)]
    return ct.simulate(ct.TransientLoop(**_BASE, **extra), t, [3000.0] * 601, [12.0] * 601, 10.0, 10.0)


def test_parts_need_both_fields_and_positive_values():
    with pytest.raises(ValueError):
        ct.TransientLoop(**_BASE, parts_thermal_mass_j_k=15000.0)
    with pytest.raises(ValueError):
        ct.TransientLoop(**_BASE, parts_thermal_mass_j_k=15000.0, parts_to_coolant_w_per_k=0.0)
    assert "parts_c" not in _run()


def test_tight_parts_behave_as_one_mass():
    joined = ct.simulate(ct.TransientLoop(**{**_BASE, "thermal_mass_j_k": 35000.0}), [float(i) for i in range(601)],
                         [3000.0] * 601, [12.0] * 601, 10.0, 10.0)
    tight = _run(parts_thermal_mass_j_k=15000.0, parts_to_coolant_w_per_k=1e6)
    assert max(abs(a - b) for a, b in zip(tight["coolant_c"], joined["coolant_c"])) < 0.01


def test_loose_parts_keep_heat_from_the_coolant():
    peaks = [max(_run(parts_thermal_mass_j_k=15000.0, parts_to_coolant_w_per_k=g)["coolant_c"]) for g in (200, 50, 10)]
    assert peaks[0] > peaks[1] > peaks[2]
    loose = _run(parts_thermal_mass_j_k=15000.0, parts_to_coolant_w_per_k=10.0)
    assert max(loose["parts_c"]) > max(loose["coolant_c"])


def test_two_node_energy_balance():
    r = _run(parts_thermal_mass_j_k=15000.0, parts_to_coolant_w_per_k=50.0)
    stored_j = 20000.0 * (r["coolant_c"][-1] - 10.0) + 15000.0 * (r["parts_c"][-1] - 10.0)
    assert r["energy_in_j"] == pytest.approx(3000.0 * 600)
    assert r["energy_in_j"] - r["energy_out_j"] == pytest.approx(stored_j, rel=1e-9)
