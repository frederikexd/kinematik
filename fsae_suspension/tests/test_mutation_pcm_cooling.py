"""suspension/pcm_cooling.py: the apparent-heat-capacity law (cp + L / window inside the melt window), the melt
fraction, the latent buffer and wax volume, the energy balance of the hottest cell with its wax (one temperature, the
bare cell's heat plus what it lost to the air by being hotter), the inverse sizing, and
the findings text. Stand-in pack results give hand-countable temperature histories."""
import math
from types import SimpleNamespace as NS

import numpy as np
import pytest

from suspension import pcm_cooling as pc
from suspension.interfaces import Severity

M = pc.PCMMaterial(t_melt_c=45.0, melt_window_c=4.0, latent_heat_j_per_g=200.0, cp_solid_j_per_gk=2.0,
                   cp_liquid_j_per_gk=2.4, density_g_per_cc=0.8)


def _pack(T, t=None, hot=1, cells=3, ok=True, cal=False, mass=0.05, cp=900.0):
    T = np.asarray(T, float)
    hist = np.column_stack([T - 5.0, T, T - 3.0][:cells])
    res = NS(ok=ok, hottest_cell_index=hot, temp_history_c=hist, time_s=np.arange(len(T)) * 10.0 if t is None else t)
    return res, NS(cell=NS(mass_kg=mass, cp=cp, calibrated=cal), n_cells=420)


def test_the_material_law():
    d = pc.PCMMaterial()
    assert (d.t_melt_c, d.melt_window_c, d.latent_heat_j_per_g, d.cp_solid_j_per_gk, d.cp_liquid_j_per_gk,
            d.density_g_per_cc, d.calibrated, d.fitted_to) == (45.0, 4.0, 200.0, 2.0, 2.2, 0.90, False, "")
    assert pc.default_pcm() == d and M.latent_heat_j_per_kg() == 200000.0
    assert M.effective_cp_j_per_gk(42.0) == 2.0 and M.effective_cp_j_per_gk(47.5) == 2.4
    assert M.effective_cp_j_per_gk(43.0) == pytest.approx(2.2 + 50.0) == M.effective_cp_j_per_gk(47.0)
    assert M.effective_cp_j_per_gk(45.0) == pytest.approx(52.2)
    sharp = pc.PCMMaterial(melt_window_c=0.0)
    assert sharp.effective_cp_j_per_gk(45.0) == pytest.approx(2.1 + 200.0 / 1e-6)
    assert [M.melt_fraction_at(x) for x in (40.0, 43.0, 44.0, 45.0, 47.0, 50.0)] == pytest.approx(
        [0.0, 0.0, 0.25, 0.5, 1.0, 1.0])
    assert sharp.melt_fraction_at(45.0) == 0.0 and sharp.melt_fraction_at(45.1) == 1.0
    assert M.as_dict()["latent_heat_j_per_g"] == 200.0


def test_the_allocation():
    a = pc.PCMAllocation(M, mass_per_cell_g=12.0, set_by="cooling")
    assert a.latent_buffer_j_per_cell() == 2400.0 and a.volume_per_cell_cc() == pytest.approx(15.0)
    d = a.as_dict()
    assert d["material"] == M.as_dict() and d["latent_buffer_j_per_cell"] == 2400.0 and d["mass_per_cell_g"] == 12.0
    assert pc.PCMAllocation(M).mass_per_cell_g == 15.0 and pc.PCMAllocation(M).is_estimate is True
    assert pc.PCMAllocation(pc.PCMMaterial(density_g_per_cc=0.0), 1.0).volume_per_cell_cc() == pytest.approx(1e9)


def test_the_provenance_wording():
    assert pc._provenance(True, True) == "calibrated: cell + PCM parameters from rig/datasheet data"
    assert pc._provenance(False, False) == ("SYNTHESIZED — cell, PCM uncalibrated; use for ranking layouts and finding "
                                            "where the wax runs out, not absolute °C")
    assert pc._provenance(True, False).startswith("SYNTHESIZED — PCM uncalibrated")
    assert pc._provenance(False, True).startswith("SYNTHESIZED — cell uncalibrated")


T_RUN = [30.0, 38.0, 42.0, 44.0, 47.0, 50.0, 49.0, 53.0, 56.0]


def _melts(T, g, c=45.0, m=M, dt=10.0):
    """(first melt, last solid) in s for a history without cooling, by hand: the lump's heat is c x (T - T[0]); it needs
    (c + g cp_solid) x (43 - T[0]) to begin, and the window's own heat and g x L more to finish."""
    T = np.asarray(T, float)
    heat, t = c * (T - T[0]), np.arange(T.size) * dt
    need = (c + g * m.cp_solid_j_per_gk) * (43.0 - T[0])
    full = 4.0 * (c + g * (m.cp_solid_j_per_gk + m.cp_liquid_j_per_gk) / 2) + g * m.latent_heat_j_per_g

    def first(q):
        for k in range(1, T.size):
            if heat[k - 1] < q <= heat[k]:
                return t[k - 1] + dt * (q - heat[k - 1]) / (heat[k] - heat[k - 1])
        return math.inf
    return first(need), first(need + full)


def test_the_wax_holds_the_whole_run():
    res, lay = _pack(T_RUN)
    a = pc.PCMAllocation(M, mass_per_cell_g=4.0)
    r = pc.evaluate_pcm_buffer(res, lay, a)
    assert _melts(T_RUN, 4.0)[1] == math.inf
    assert r.ok and r.hold_time_s is None and r.fully_melted is False and r.warnings == []
    # at the end 45 x 26 J went in, 53 x 13 J of it before the melt; the window takes 4 x (45 + 4 x 2.2) + 800 J
    want = 43.0 + 4.0 * (45 * 26 - 53 * 13) / (4 * (45 + 4 * 2.2) + 800)
    assert (r.peak_cell_c_with_pcm, r.peak_cell_c_without_pcm, r.plateau_temp_c) == (pytest.approx(want), 56.0, 45.0)
    assert r.total_pcm_mass_kg == pytest.approx(4.0 * 420 / 1000) and r.total_pcm_volume_cc == pytest.approx(4.0 / 0.8 * 420)
    assert r.latent_buffer_j_per_cell == 800.0
    assert r.synthesized is True and r.provenance == pc._provenance(False, False)
    cool, lay2 = _pack([30.0, 35.0, 40.0, 41.0], cal=True)
    c = pc.evaluate_pcm_buffer(cool, lay2, pc.PCMAllocation(M, 5.0), material=pc.PCMMaterial(calibrated=True))
    assert c.peak_cell_c_with_pcm == pytest.approx(30.0 + 45 * 11 / (45 + 5 * 2.0))          # the wax warms up too
    assert c.synthesized is False and c.provenance.startswith("calibrated")


def test_the_wax_melts_out():
    res, lay = _pack(T_RUN)
    a, b = _melts(T_RUN, 1.0)
    r = pc.evaluate_pcm_buffer(res, lay, pc.PCMAllocation(M, mass_per_cell_g=1.0))
    assert r.hold_time_s == pytest.approx(b - a) and r.fully_melted is True
    # after the last solid wax the lump warms with the liquid's heat capacity
    left = 45 * 26 - 47 * 13 - (4 * (45 + 2.2) + 200)
    assert r.peak_cell_c_with_pcm == pytest.approx(47.0 + left / (45 + 2.4)) and r.warnings == [
        f"Wax fully melts {r.hold_time_s:.1f}s into the high-load phase — after that the plateau is gone and cells "
        f"resume climbing. Either add wax or bring airflow in before then."]
    none = pc.evaluate_pcm_buffer(res, lay, pc.PCMAllocation(M, mass_per_cell_g=0.0))
    assert (none.hold_time_s, none.fully_melted, none.peak_cell_c_with_pcm) == (0.0, True, 56.0)
    assert none.warnings == ["PCM mass is zero — no latent buffer; equals bare cell."]
    other = pc.evaluate_pcm_buffer(res, lay, pc.PCMAllocation(M, 1.0), material=pc.PCMMaterial(t_melt_c=60.0))
    assert other.plateau_temp_c == 60.0 and other.fully_melted is False


def test_a_run_that_starts_in_or_above_the_melt():
    res, lay = _pack([45.0, 60.0, 80.0])                             # half molten at the start: 45 J/K, 2 g
    full = 4 * (45 + 2 * 2.2) + 400
    T, start, end = pc._with_wax(res, lay, M, 2.0)
    assert start == 0.0 and end == pytest.approx(10.0 * (full / 2) / (45 * 15))
    assert T[0] == 45.0 and T[1] == pytest.approx(47 + (45 * 15 - full / 2) / (45 + 4.8))
    assert T[2] == pytest.approx(47 + (45 * 35 - full / 2) / (45 + 4.8))
    hot, lay = _pack([50.0, 55.0])
    T, start, end = pc._with_wax(hot, lay, M, 2.0)
    assert (start, end) == (0.0, 0.0) and T[1] == pytest.approx(50 + 45 * 5 / 49.8)
    air, lay = _pack([50.0, 60.0, 80.0])                             # and with 1 W/K to the air, two steps by hand
    air.cooling_w_per_k = np.array([0.0, 1.0, 0.0])
    t1 = 50 + (45 * 10 + 10 * (55 - 50)) / 49.8
    assert pc._with_wax(air, lay, M, 2.0)[0] == pytest.approx([50.0, t1, t1 + (45 * 20 + 10 * (70 - t1)) / 49.8])
    back, lay = _pack([30.0, 60.0, 30.0, 60.0])                      # it melts, freezes and melts again: the first time counts
    assert pc._with_wax(back, lay, M, 1.0)[1:] == pytest.approx(_melts([30.0, 60.0], 1.0))


def test_the_air_cools_the_waxed_cell_less():
    """A bare cell that settles at 50 C still melts all of the wax: the cooler, waxed cell loses less to the air."""
    g, t = 0.2, np.arange(0.0, 3000.0, 0.5)                          # 4 W against 0.2 W/K to air at 30 C
    bare = 30.0 + 20.0 * (1 - np.exp(-g * t / 45.0))
    res, lay = _pack(bare, t=t)
    assert pc.evaluate_pcm_buffer(res, lay, pc.PCMAllocation(M, 3.0)).fully_melted is False    # no cooling given: adiabatic share only
    res.cooling_w_per_k = np.array([9.0, g, 9.0])
    r = pc.evaluate_pcm_buffer(res, lay, pc.PCMAllocation(M, 3.0))
    c, full = 45 + 3 * 2.0, 4 * (45 + 3 * 2.2) + 600
    rate = full / 4                                                  # J per K inside the window
    want = -(rate / g) * math.log((50.0 - 47.0) / (50.0 - 43.0))     # dT/dt = g (50 - T) / rate, from 43 to 47 C
    assert r.fully_melted is True and r.hold_time_s == pytest.approx(want, rel=2e-3)
    T, start, _ = pc._with_wax(res, lay, M, 3.0)
    assert start == pytest.approx(-(c / g) * math.log(7.0 / 20.0), rel=5e-3) and T[-1] == pytest.approx(50.0, abs=0.05)


def test_failures_are_reported_not_raised():
    res, lay = _pack(T_RUN, ok=False)
    r0 = pc.evaluate_pcm_buffer(res, lay, pc.PCMAllocation(M))
    assert r0.ok is False and r0.warnings == ["bare pack-thermal result was not ok"] and r0.provenance == "run failed"
    short, lay = _pack([40.0])
    assert pc.evaluate_pcm_buffer(short, lay, pc.PCMAllocation(M)).warnings == ["temperature history too short"]
    bad, lay = _pack(T_RUN, hot=7)
    r = pc.evaluate_pcm_buffer(bad, lay, pc.PCMAllocation(M))
    assert r.ok is False and r.warnings[0].startswith("PCM evaluation crashed: IndexError(")
    f = pc.PCMResult.failed(["x"])
    assert (f.ok, f.hold_time_s, f.peak_cell_c_with_pcm, f.peak_cell_c_without_pcm, f.fully_melted,
            f.latent_buffer_j_per_cell, f.total_pcm_mass_kg, f.total_pcm_volume_cc, f.synthesized, f.provenance,
            f.warnings) == (False, None, None, None, False, 0.0, 0.0, 0.0, True, "run failed", ["x"])
    assert math.isnan(f.plateau_temp_c)
    zero_c, lay = _pack(T_RUN, mass=0.0)
    assert pc.evaluate_pcm_buffer(zero_c, lay, pc.PCMAllocation(M, 1e-6)).fully_melted is False      # 1e-9 J/K floor


def test_sizing_the_wax_for_a_hold_time():
    T = np.linspace(30.0, 90.0, 61)                                  # 1 K every 10 s: 4.5 W
    res, lay = _pack(T)
    r = pc.size_pcm_for_hold(res, lay, M, 200.0)
    g = r["pcm_mass_per_cell_g"]
    a, b = _melts(T, g)
    assert b - a == pytest.approx(200.0, abs=1e-3)                   # exactly enough
    assert g == pytest.approx((4.5 * 200 - 4 * 45) / (200 + 4 * 2.2), rel=1e-5)
    assert r == {"ok": True, "warnings": [], "required_buffer_j_per_cell": pytest.approx(g * 200), "pcm_mass_per_cell_g": g,
                 "pcm_volume_per_cell_cc": pytest.approx(g / 0.8), "pack_pcm_mass_kg": pytest.approx(g * 420 / 1000),
                 "pack_pcm_volume_cc": pytest.approx(g / 0.8 * 420), "n_cells": 420, "synthesized": True,
                 "provenance": pc._provenance(False, False)}
    long = pc.size_pcm_for_hold(res, lay, M, 1e4)["pcm_mass_per_cell_g"]       # longer than the run: solid wax to its end
    assert _melts(T, long)[1] == math.inf and _melts(T, long * 0.999)[1] < math.inf
    small = pc.size_pcm_for_hold(res, lay, M, 60.0)["pcm_mass_per_cell_g"]     # under the first guess of 1 g
    assert small == pytest.approx((4.5 * 60 - 4 * 45) / (200 + 4 * 2.2), rel=1e-5)
    cold, lay1 = _pack([20.0, 25.0, 30.0, 35.0])
    assert pc.size_pcm_for_hold(cold, lay1, M, 10.0)["pcm_mass_per_cell_g"] == 0.0            # it never melts
    assert pc.size_pcm_for_hold(res, lay, M, 40.0)["pcm_mass_per_cell_g"] == 0.0              # the cell alone takes 40 s
    assert pc.size_pcm_for_hold(res, lay, M, -50.0)["required_buffer_j_per_cell"] == 0.0
    nok, lay1 = _pack(T_RUN, ok=False)
    assert pc.size_pcm_for_hold(nok, lay1, M, 10.0) == {"ok": False, "warnings": ["bare pack-thermal result was not ok"]}
    br, lay1 = _pack(T_RUN, hot=9)
    b = pc.size_pcm_for_hold(br, lay1, M, 10.0)
    assert b["ok"] is False and b["warnings"][0].startswith("PCM sizing crashed: IndexError(")
    cal, lay3 = _pack(T, cal=True)
    z = pc.size_pcm_for_hold(cal, lay3, M, 100.0)
    assert z["synthesized"] is True and z["provenance"] == pc._provenance(True, False)
    z2 = pc.size_pcm_for_hold(cal, lay3, pc.PCMMaterial(calibrated=True, density_g_per_cc=0.0), 100.0)
    assert z2["provenance"] == pc._provenance(True, True)
    cold_wax = pc.PCMMaterial(latent_heat_j_per_g=0.0, cp_solid_j_per_gk=0.0, cp_liquid_j_per_gk=0.0)
    assert pc.size_pcm_for_hold(cal, lay3, cold_wax, 100.0)["ok"] is False                     # nothing in it takes up heat
    assert z2["synthesized"] is False and z2["pcm_volume_per_cell_cc"] == pytest.approx(z2["pcm_mass_per_cell_g"] * 1e9)


def test_the_findings():
    subs = ["cooling", "battery-pack"]
    f = pc.check_pcm(pc.PCMResult.failed(["a", "b"]))
    assert [(x.check, x.severity, x.message, x.subsystems) for x in f] == [
        ("pcm", Severity.MISSING, "PCM evaluation did not complete; a; b", subs)]
    base = dict(ok=True, peak_cell_c_with_pcm=47.0, peak_cell_c_without_pcm=58.4, plateau_temp_c=45.0,
                latent_buffer_j_per_cell=3000.0, total_pcm_mass_kg=6.3, total_pcm_volume_cc=7000.0)
    hold = pc.check_pcm(pc.PCMResult(hold_time_s=None, fully_melted=False, synthesized=False, **base))
    assert [(x.check, x.severity, x.subsystems) for x in hold] == [("pcm-hold", Severity.OK, subs),
                                                                   ("pcm-packaging", Severity.INFO, subs)]
    assert hold[0].message == ("The wax never fully melts over the run — it holds the hottest cell near 45°C for the "
                               "whole stint. (6.30kg / 7000cc of PCM in the pack.)")
    assert hold[0].detail == {"plateau_c": 45.0, "pack_pcm_kg": 6.3}
    assert hold[1].message == ("PCM volume to package: 7000cc (6.30kg) across the pack — check it fits the nylon holder "
                               "and counts against the mass budget.")
    long = pc.check_pcm(pc.PCMResult(hold_time_s=1600.0, fully_melted=True, **base))
    assert long[0].severity == Severity.OK and long[0].message == (
        "Wax holds for 1600s ≥ the 1500s stint before melting out (SYNTHESIZED — uncalibrated).")
    assert long[0].detail == {"hold_time_s": 1600.0}
    edge = pc.check_pcm(pc.PCMResult(hold_time_s=900.0, fully_melted=True, **base), endurance_time_s=900.0)
    assert edge[0].severity == Severity.OK
    short = pc.check_pcm(pc.PCMResult(hold_time_s=600.0, fully_melted=True, **base))
    assert short[0].severity == Severity.WARN and short[0].message == (
        "Wax fully melts 600s into the high-load phase — short of the 1500s stint. After melt-out the hottest cell "
        "resumes climbing toward 58°C (SYNTHESIZED — uncalibrated). Add wax or bring the fan in before melt-out.")
    assert short[0].detail == {"hold_time_s": 600.0, "peak_after_meltout_c": 58.4}
    nohold = pc.check_pcm(pc.PCMResult(hold_time_s=None, fully_melted=True, **{**base, "total_pcm_volume_cc": 0.0}))
    assert len(nohold) == 1 and nohold[0].detail["hold_time_s"] == 0.0 and "melts 0s" in nohold[0].message


def test_two_samples_are_enough_and_the_wax_keeps_its_flag():
    two, lay2 = _pack([44.0, 48.0])
    assert pc.evaluate_pcm_buffer(two, lay2, pc.PCMAllocation(M, 1.0)).ok is True
    cal, lay3 = _pack([30.0, 43.0, 47.0, 50.0], cal=True)
    assert pc.evaluate_pcm_buffer(cal, lay3, pc.PCMAllocation(M, 1.0)).synthesized is True     # the wax is not calibrated


def test_small_windows_volumes_and_the_dictionaries():
    assert pc.PCMMaterial(melt_window_c=0.5).melt_fraction_at(45.125) == pytest.approx(0.75)
    d = pc.PCMAllocation(M, 2.0).as_dict()
    assert set(d) == {"material", "mass_per_cell_g", "set_by", "is_estimate", "latent_buffer_j_per_cell"}
    base = dict(ok=True, hold_time_s=None, peak_cell_c_with_pcm=47.0, peak_cell_c_without_pcm=58.4, plateau_temp_c=45.0,
                fully_melted=False, latent_buffer_j_per_cell=3000.0, total_pcm_mass_kg=0.0005, total_pcm_volume_cc=0.5)
    f = pc.check_pcm(pc.PCMResult(**base))
    assert [x.check for x in f] == ["pcm-hold", "pcm-packaging"]
    subs = ["cooling", "battery-pack"]
    for hold, sev in ((1600.0, "OK"), (600.0, "WARN")):
        g = pc.check_pcm(pc.PCMResult(**{**base, "hold_time_s": hold, "fully_melted": True}))[0]
        assert (g.check, g.severity.name, g.subsystems) == ("pcm-hold", sev, subs)
