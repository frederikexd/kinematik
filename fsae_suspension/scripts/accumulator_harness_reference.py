#!/usr/bin/env python3
# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""Regenerate the accumulator and harness references (docs/ACCUMULATOR_HARNESS_BENCHMARK_PLAN.md).

  h1   ngspice:   harness wire voltage drop with copper's temperature coefficient   -> h1_ngspice_wire_drop.json
  a1   PyBaMM:    pack terminal voltage, current and charge along a lap             -> a1_pybamm_pack_lap.json
  a2   PyBaMM:    lumped pack temperature with cooling over 30 minutes              -> a2_pybamm_pack_thermal.json
  a3   liionpack: a 140s3p pack network, cell by cell, with interconnects           -> a3_liionpack_network.json
  a4   ngspice:   the per-cell pack thermal network (addendum 1)                    -> a4_ngspice_pack_network.json
  b1   ht:        per-row h of a ducted cell bank, three correlations (addendum 2)  -> b1_ht_tube_bank.json
  c1   ht:        still-air h of a cell, horizontal and vertical (addendum 3)      -> c1_ht_still_air.json
  e1   ht:        pressure drop of a cell bank (addendum 5)                        -> e1_ht_pressure_drop.json
  e2   ht:        the same charts between the points KinematiK stores (addendum 5)  -> e2_ht_between_points.json
  f1   scipy:     how a fan's air splits between the cells and open channels (add. 6) -> f1_open_channels.json

Nothing here imports KinematiK except a4, which takes the per-cell convection coefficients from KinematiK's airflow
proxy as recorded inputs (the proxy is not under test there; the network solve is). Needs ngspice on PATH
and `pip install pybamm liionpack ht fluids CoolProp`. tests/test_accumulator_harness_benchmark.py checks KinematiK against the JSON.
"""
import argparse
import json
import math
import re
import subprocess
import tempfile
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "benchmarks" / "electrical" / "accu_harness"
RHO_IACS = 1.7241e-8          # Ω·m, annealed copper at 100 % IACS, 20 °C
TC1 = 0.00393                 # 1/K


def _write(name, d):
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / name).write_text(json.dumps(d, indent=1) + "\n", encoding="utf-8")
    print("wrote", OUT / name)


def _ngspice_version():
    out = subprocess.run(["ngspice", "--version"], capture_output=True, text=True).stdout
    m = re.search(r"ngspice-(\d+)", out)
    return f"ngspice-{m.group(1)}" if m else "ngspice"


def h1():
    rows = []
    current = 10.0
    for awg in (22, 18, 14, 10, 6):
        d_m = 0.127e-3 * 92.0 ** ((36 - awg) / 39.0)
        area = math.pi * d_m * d_m / 4.0
        for length_m in (0.5, 2.0, 5.0):
            r20 = RHO_IACS * length_m / area
            for temp_c in (20.0, 60.0, 105.0):
                net = (f"* wire {awg} AWG {length_m} m at {temp_c} C\n"
                       f"I1 0 n1 DC {current}\n"
                       f"R1 n1 0 {r20!r} tc1={TC1}\n"
                       f".options tnom=20\n.temp {temp_c}\n"
                       ".control\nop\nprint v(n1)\n.endc\n.end\n")
                with tempfile.NamedTemporaryFile("w", suffix=".cir", delete=False) as f:
                    f.write(net)
                out = subprocess.run(["ngspice", "-b", f.name], capture_output=True, text=True).stdout
                v = float(re.search(r"v\(n1\)\s*=\s*([-+0-9.eE]+)", out).group(1))
                rows.append({"awg": awg, "length_m": length_m, "temp_c": temp_c, "current_a": current,
                             "drop_v": v})
    _write("h1_ngspice_wire_drop.json", {"tool": _ngspice_version(), "rho_ohm_m": RHO_IACS, "tc1_per_k": TC1,
                                         "rows": rows})


def _ecm(pybamm, ocv_soc, capacity_ah, r_ohm, soc0, *, heat_capacity=1.0e5, cooling=0.0, ambient_k=298.15):
    model = pybamm.equivalent_circuit.Thevenin(options={"number of rc elements": 0})
    p = model.default_parameter_values
    soc_pts, v_pts = (np.asarray(x, dtype=float) for x in ocv_soc)

    def ocv(soc):
        return pybamm.Interpolant(soc_pts, v_pts, soc, interpolator="linear", extrapolate=True)

    p.update({
        "Open-circuit voltage [V]": ocv,
        "R0 [Ohm]": r_ohm,
        "Cell capacity [A.h]": capacity_ah,
        "Nominal cell capacity [A.h]": capacity_ah,
        "Initial SoC": soc0,
        "Entropic change [V/K]": 0.0,
        "Cell thermal mass [J/K]": heat_capacity,
        "Cell-jig heat transfer coefficient [W/K]": cooling,
        "Jig thermal mass [J/K]": 1.0e15,
        "Jig-air heat transfer coefficient [W/K]": 0.0,
        "Ambient temperature [K]": ambient_k,
        "Initial temperature [K]": ambient_k,
        "Upper voltage cut-off [V]": 1.0e6,
        "Lower voltage cut-off [V]": 0.0,
    }, check_already_exists=False)
    return model, p


def _run_steps(pybamm, model, params, steps):
    exp = pybamm.Experiment(steps)
    sim = pybamm.Simulation(model, parameter_values=params, experiment=exp)
    sol = sim.solve()
    first = []
    all_steps = [st for cyc in sol.cycles for st in cyc.steps]    # each experiment entry is its own cycle
    for s in all_steps:
        first.append((float(s["Voltage [V]"].entries[0]), float(s["Current [A]"].entries[0]),
                      float(s["SoC"].entries[0]), float(s["Cell temperature [K]"].entries[0])))
    last = all_steps[-1]
    end = (float(last["Voltage [V]"].entries[-1]), float(last["Current [A]"].entries[-1]),
           float(last["SoC"].entries[-1]), float(last["Cell temperature [K]"].entries[-1]))
    return first, end


def a1():
    import pybamm
    lap = json.loads((ROOT / "benchmarks" / "electrical" / "spice_pack_lap.json").read_text())["inputs"]
    p, t = np.asarray(lap["p_terminal_w"], float), np.asarray(lap["t_s"], float)
    model, params = _ecm(pybamm, lap["ocv_soc"], lap["capacity_ah"], lap["r_pack_ohm"], lap["soc0"])
    #  KinematiK holds each point's power over the interval that follows it; so does each experiment step.
    steps = [pybamm.step.power(float(p[k]), duration=float(t[k + 1] - t[k]), period=float(t[k + 1] - t[k]))
             for k in range(p.size - 1)]
    first, end = _run_steps(pybamm, model, params, steps)
    first.append(end)                         # the state at the last point
    _write("a1_pybamm_pack_lap.json", {
        "tool": f"PyBaMM {pybamm.__version__} (Thevenin ECM, no RC pairs, power steps)",
        "inputs": {"source": "spice_pack_lap.json"},
        "v_terminal_v": [r[0] for r in first], "i_a": [r[1] for r in first], "soc": [r[2] for r in first],
        "note": "the last point's voltage and current belong to the last step's power, not the last point's"})


def _thermal_profile():
    blocks = []       # (current A, seconds): acceleration, cruise, regen, rest, repeated to 30 minutes
    pattern = [(160.0, 8), (60.0, 20), (-45.0, 6), (100.0, 12), (20.0, 14)]
    total = 0
    while total < 1800:
        for cur, dur in pattern:
            if total >= 1800:
                break
            dur = min(dur, 1800 - total)
            blocks.append((cur, dur))
            total += dur
    return blocks


def a2():
    import pybamm
    blocks = _thermal_profile()
    c, h, r, amb = 40000.0, 10.0, 0.1, 298.15
    model, params = _ecm(pybamm, ([0.0, 1.0], [500.0, 600.0]), 1.0e4, r, 0.9,
                         heat_capacity=c, cooling=h, ambient_k=amb)
    steps = [pybamm.step.current(cur, duration=float(dur), period=1.0) for cur, dur in blocks]
    sol = pybamm.Simulation(model, parameter_values=params, experiment=pybamm.Experiment(steps)).solve()
    times, temps = [], []
    for s in (st for cyc in sol.cycles for st in cyc.steps):
        tt, tk = s["Time [s]"].entries, s["Cell temperature [K]"].entries
        times.extend(float(x) for x in tt)
        temps.extend(float(x) for x in tk)
    grid = np.arange(0.0, 1800.0 + 0.5, 1.0)
    ref = np.interp(grid, np.asarray(times), np.asarray(temps))
    _write("a2_pybamm_pack_thermal.json", {
        "tool": f"PyBaMM {pybamm.__version__} (Thevenin ECM lumped thermal, jig held at ambient)",
        "inputs": {"blocks_a_s": blocks, "heat_capacity_j_k": c, "cooling_w_k": h, "r_pack_ohm": r,
                   "ambient_k": amb, "dt_s": 1.0},
        "t_s": grid.tolist(), "temp_k": ref.tolist()})


def a3():
    import liionpack as lp
    ns, np_, r_cell, v_cell, i_pack = 140, 3, 0.0128, 4.0, 100.0
    cases = {}
    for label, rc, rb in (("ideal", 1e-9, 1e-9), ("realistic", 2e-4, 1e-4)):
        net = lp.setup_circuit(Np=np_, Ns=ns, Ri=r_cell, Rc=rc, Rb=rb, Rt=1e-9, I=i_pack, V=v_cell)
        v_node, i_batt = lp.solve_circuit(net)
        src = net[net.desc.str.startswith("I")].iloc[0]
        cases[label] = {"rc_ohm": rc, "rb_ohm": rb,
                        "terminal_v": float(v_node[int(src.node1)] - v_node[int(src.node2)]),
                        "cell_currents_a": [float(-x) for x in i_batt]}
    _write("a3_liionpack_network.json", {
        "tool": f"liionpack {lp.__version__} (modified nodal analysis, parallel strings, terminals at one end)",
        "inputs": {"n_series": ns, "n_parallel": np_, "r_cell_ohm": r_cell, "v_cell_v": v_cell,
                   "i_pack_a": i_pack},
        "cases": cases})


A4 = {"rows": 4, "cols": 6, "parallel": 6, "pitch_mm": 22.0, "ambient_c": 30.0, "k_cell_cell_w_k": 0.35,
      "cell_mass_kg": 0.070, "cell_cp_j_kgk": 1000.0, "r_cell_ohm": 0.022, "surface_m2": 0.0042,
      "fans": [{"x_mm": 0.0, "y_mm": 44.0, "cfm": 120.0, "throw_mm": 90.0},
               {"x_mm": 132.0, "y_mm": 0.0, "cfm": 80.0, "throw_mm": 60.0}],
      "pattern_a_s": [[90.0, 8], [30.0, 20], [-20.0, 6], [60.0, 12], [10.0, 14]], "seconds": 1200}


def a4_inputs():
    """The pack current at every second and the per-cell h from KinematiK's airflow proxy (an input here)."""
    import sys
    sys.path.insert(0, str(ROOT))
    from suspension.pack_thermal import AirflowParams, CellParams, Fan, PackLayout
    cur = []
    while len(cur) < A4["seconds"] + 1:
        for a, dur in A4["pattern_a_s"]:
            cur.extend([a] * dur)
    cur = cur[:A4["seconds"] + 1]
    cell = CellParams(mass_kg=A4["cell_mass_kg"], cp=A4["cell_cp_j_kgk"], r_internal_ohm=A4["r_cell_ohm"],
                      r_tempco_per_c=0.0, surface_area_m2=A4["surface_m2"], pitch_mm=A4["pitch_mm"])
    lay = PackLayout(rows=A4["rows"], cols=A4["cols"], parallel=A4["parallel"], cell=cell, ambient_c=A4["ambient_c"])
    fans = [Fan(**f) for f in A4["fans"]]
    h = AirflowParams(mode="proxy", enable_wake_warming=False, h_floor=8.0).h_field(lay.positions_mm(), fans)   # as recorded
    return cur, [float(x) for x in h]


def a4():
    cur, h = a4_inputs()
    R, C, n = A4["rows"], A4["cols"], A4["rows"] * A4["cols"]
    cap = A4["cell_mass_kg"] * A4["cell_cp_j_kgk"]
    eps = 1e-4
    lines = ["* pack thermal network: node voltage = temperature (C), current = heat (W)",
             f"Vair air 0 DC {A4['ambient_c']}"]
    for i in range(n):
        lines.append(f"C{i} n{i} 0 {cap} IC={A4['ambient_c']}")
        lines.append(f"Rh{i} n{i} air {1.0 / (h[i] * A4['surface_m2'])!r}")
        pts = [(0.0, cur[1])]
        for k in range(1, len(cur)):
            q = (cur[k] / A4["parallel"]) ** 2 * A4["r_cell_ohm"]       # heat over (t[k-1], t[k]]
            pts += [(k - 1 + eps, q), (float(k), q)]
        pwl = " ".join(f"{t:.6g} {q:.10g}" for t, q in pts)
        lines.append(f"Iq{i} 0 n{i} PWL({pwl})")
    for r in range(R):
        for c in range(C):
            i = r * C + c
            if c + 1 < C:
                lines.append(f"Rk{i}_{i + 1} n{i} n{i + 1} {1.0 / A4['k_cell_cell_w_k']!r}")
            if r + 1 < R:
                lines.append(f"Rk{i}_{i + C} n{i} n{i + C} {1.0 / A4['k_cell_cell_w_k']!r}")
    with tempfile.TemporaryDirectory() as tmp:
        out = Path(tmp) / "t.txt"
        vecs = " ".join(f"v(n{i})" for i in range(n))
        lines += [".options reltol=1e-6", ".control", f"tran 0.5 {A4['seconds']} 0 0.05 uic",
                  f"wrdata {out} {vecs}", ".endc", ".end"]
        cir = Path(tmp) / "t.cir"
        cir.write_text("\n".join(lines) + "\n")
        subprocess.run(["ngspice", "-b", str(cir)], capture_output=True, text=True, check=True)
        data = np.loadtxt(out)
    t = data[:, 0]
    temps = data[:, 1::2]
    grid = np.arange(0.0, A4["seconds"] + 0.5, 1.0)
    ref = np.column_stack([np.interp(grid, t, temps[:, j]) for j in range(n)])
    _write("a4_ngspice_pack_network.json", {
        "tool": f"{_ngspice_version()} (thermal-electrical analogy, max step 0.05 s)",
        "inputs": {**A4, "h_w_m2k": h, "pack_current_a": cur},
        "t_s": grid.tolist(), "temp_c": ref.round(6).tolist()})


B1 = {"d_m": 0.021, "length_m": 0.070, "pitch_m": 0.027, "rows_along_flow": 6, "cells_across": 4,
      "air_c": 30.0, "cfm": [20.0, 40.0, 80.0]}


def b1():
    import CoolProp
    import ht
    from CoolProp.CoolProp import PropsSI
    from ht import conv_tube_bank as tb
    t_k, p_pa = B1["air_c"] + 273.15, 101325.0
    rho = PropsSI("D", "T", t_k, "P", p_pa, "Air")
    mu = PropsSI("V", "T", t_k, "P", p_pa, "Air")
    k = PropsSI("L", "T", t_k, "P", p_pa, "Air")
    pr = PropsSI("Prandtl", "T", t_k, "P", p_pa, "Air")
    d, s_ = B1["d_m"], B1["pitch_m"]
    face = B1["cells_across"] * s_ * B1["length_m"]
    out = {}
    for cfm in B1["cfm"]:
        v_face = cfm * 0.000471947443 / face
        v_max = v_face * s_ / (s_ - d)                   # in-line bank: the gap between cells sets the peak speed
        re = rho * v_max * d / mu

        def mean_h(fn, n):
            if fn is tb.Nu_Grimison_tube_bank:
                return fn(re, pr, d, n, s_, s_) * k / d
            return fn(re, pr, n, s_, s_) * k / d

        rows = {}
        for name, fn in (("zukauskas_bejan", tb.Nu_Zukauskas_Bejan), ("grimison", tb.Nu_Grimison_tube_bank),
                         ("esdu_73031", tb.Nu_ESDU_73031)):
            means = [mean_h(fn, n) for n in range(1, B1["rows_along_flow"] + 1)]
            rows[name] = [means[0]] + [(n + 1) * means[n] - n * means[n - 1] for n in range(1, len(means))]
        out[str(int(cfm))] = {"v_face_m_s": v_face, "v_max_m_s": v_max, "re": re, "h_row_w_m2k": rows}
    _write("b1_ht_tube_bank.json", {
        "tool": f"ht {ht.__version__} (tube-bank correlations), CoolProp {CoolProp.__version__} (air)",
        "inputs": {**B1, "air": {"rho": rho, "mu": mu, "k": k, "pr": pr}, "re_basis": "maximum velocity, D"},
        "flows": out})


E1 = {"d_m": 0.021, "length_m": 0.070, "cells_across": 4, "air_c": 30.0, "rows_along_flow": [6, 20],
      "pitch_m": [0.027, 0.032, 0.042], "cfm": [5.0, 10.0, 20.0, 40.0, 80.0]}


def e1():
    import CoolProp
    import ht
    from CoolProp.CoolProp import PropsSI
    from ht.conv_tube_bank import dP_Zukauskas
    t_k, p_pa = E1["air_c"] + 273.15, 101325.0
    rho, mu = (PropsSI(q, "T", t_k, "P", p_pa, "Air") for q in ("D", "V"))
    d, points = E1["d_m"], []
    for staggered in (False, True):
        for n in E1["rows_along_flow"]:
            for s_ in E1["pitch_m"]:
                for cfm in E1["cfm"]:
                    # the gap across the flow is the narrower one at these pitches, in line and staggered
                    v = cfm * 0.000471947443 / (E1["cells_across"] * s_ * E1["length_m"]) * s_ / (s_ - d)
                    re = rho * v * d / mu
                    # ht reads the in-line chart whenever the two pitches are equal, so a staggered bank with equal
                    # pitches is asked for with one of them a millionth larger
                    dp = dP_Zukauskas(re, n, s_, s_ * (1.000001 if staggered else 1.0), d, rho, v)
                    points.append({"staggered": staggered, "rows": n, "pitch_m": s_, "cfm": cfm, "re": re,
                                   "v_max_m_s": v, "dp_pa": dp})
    _write("e1_ht_pressure_drop.json", {
        "tool": f"ht {ht.__version__} (dP_Zukauskas), CoolProp {CoolProp.__version__} (air)",
        "inputs": {**E1, "air": {"rho": rho, "mu": mu}, "re_basis": "maximum velocity, D"}, "points": points})


def e2():
    import ht
    from ht.conv_tube_bank import dP_Zukauskas
    pts = [{"staggered": st, "re": re, "pitch_over_d": a,
            "f": dP_Zukauskas(re, 1, a, a * (1.000001 if st else 1.0), 1.0, 2.0, 1.0)}      # rho V^2 / 2 = 1, one row
           for st in (False, True) for re in (400.0, 850.0, 2700.0, 7000.0, 14000.0, 25000.0)
           for a in (1.27, 1.35, 1.45, 1.67, 1.87, 2.12, 2.37)]
    _write("e2_ht_between_points.json", {"tool": f"ht {ht.__version__} (dP_Zukauskas)", "points": pts})


F1 = {"channel_width_mm": [2.0, 5.0, 10.0, 20.0], "channels": 2, "free_cfm": 100.0, "stall_pa": 150.0, "loss_k": 1.5}


def f1():
    import CoolProp
    import fluids
    import ht
    import scipy
    from CoolProp.CoolProp import PropsSI
    from ht.conv_tube_bank import dP_Zukauskas
    from scipy.optimize import brentq
    t_k, cfm_si = E1["air_c"] + 273.15, 0.000471947443
    rho, mu = (PropsSI(q, "T", t_k, "P", 101325.0, "Air") for q in ("D", "V"))
    d, high, points = E1["d_m"], E1["length_m"], []

    def friction(re, aspect):
        if re > 2040.0:
            return fluids.friction_factor(re, eD=0.0)
        # fully developed laminar flow in a rectangle, exact series (Darcy)
        tail = sum(math.tanh(n * math.pi / (2 * aspect)) / n ** 5 for n in range(1, 200, 2))
        return 96.0 / ((1 + aspect) ** 2 * (1 - 192 * aspect / math.pi ** 5 * tail)) / re

    for staggered in (False, True):
        for n in E1["rows_along_flow"]:
            for s_ in E1["pitch_m"]:
                face = E1["cells_across"] * s_ * high

                def cells_pa(q, n=n, s_=s_, face=face, st=staggered):
                    v = q * cfm_si / face
                    v_max = v * s_ / (s_ - d)
                    bank = dP_Zukauskas(rho * v_max * d / mu, n, s_, s_ * (1.000001 if st else 1.0), d, rho, v_max)
                    return bank + F1["loss_k"] * 0.5 * rho * v * v

                for w_mm in F1["channel_width_mm"]:
                    w = w_mm / 1000.0
                    dh, aspect, long = 2 * w * high / (w + high), min(w, high) / max(w, high), n * s_

                    def channel_pa(v, dh=dh, aspect=aspect, long=long):
                        return (F1["loss_k"] + friction(rho * v * dh / mu, aspect) * long / dh) * 0.5 * rho * v * v

                    def channels_cfm(pa, w=w, channel_pa=channel_pa):
                        v = brentq(lambda v: channel_pa(v) - pa, 1e-9, 200.0, xtol=1e-12)
                        return F1["channels"] * v * w * high / cfm_si

                    def spare(q, cells_pa=cells_pa, channels_cfm=channels_cfm):
                        pa = cells_pa(q)
                        return F1["stall_pa"] * (1 - (q + channels_cfm(pa)) / F1["free_cfm"]) - pa

                    q = brentq(spare, 0.05, F1["free_cfm"], xtol=1e-10)
                    points.append({"staggered": staggered, "rows": n, "pitch_m": s_, "channel_mm": w_mm,
                                   "cells_cfm": q, "channels_cfm": channels_cfm(cells_pa(q)), "dp_pa": cells_pa(q)})
    _write("f1_open_channels.json", {
        "tool": f"scipy {scipy.__version__} (brentq), fluids {fluids.__version__} (Colebrook), ht {ht.__version__} "
                f"(dP_Zukauskas), CoolProp {CoolProp.__version__} (air)",
        "inputs": {**F1, "bank": E1, "air": {"rho": rho, "mu": mu}}, "points": points})


def c1():
    import CoolProp
    import ht
    from CoolProp.CoolProp import PropsSI
    from ht import conv_free_immersed as fi
    d, length, air_k = 0.021, 0.070, 303.15
    rows = []
    for rise in (5.0, 10.0, 20.0, 40.0):
        tf = air_k + rise / 2.0
        rho, mu = PropsSI("D", "T", tf, "P", 101325.0, "Air"), PropsSI("V", "T", tf, "P", 101325.0, "Air")
        k, cp = PropsSI("L", "T", tf, "P", 101325.0, "Air"), PropsSI("C", "T", tf, "P", 101325.0, "Air")
        pr, nu = cp * mu / k, mu / rho
        gr_d = 9.80665 * (1.0 / tf) * rise * d ** 3 / nu ** 2
        gr_l = 9.80665 * (1.0 / tf) * rise * length ** 3 / nu ** 2
        rows.append({"rise_k": rise,
                     "h_horizontal_w_m2k": fi.Nu_horizontal_cylinder_Churchill_Chu(pr, gr_d) * k / d,
                     "h_vertical_w_m2k": fi.Nu_vertical_cylinder(pr, gr_l, L=length, D=d) * k / length})
    _write("c1_ht_still_air.json", {
        "tool": f"ht {ht.__version__} (Churchill-Chu horizontal; default vertical method), CoolProp "
                f"{CoolProp.__version__}",
        "inputs": {"d_m": d, "length_m": length, "air_c": air_k - 273.15}, "rows": rows})


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("steps", nargs="*", default=["h1", "a1", "a2", "a3", "a4", "b1", "c1", "e1", "e2", "f1"])
    for step in ap.parse_args().steps:
        {"h1": h1, "a1": a1, "a2": a2, "a3": a3, "a4": a4, "b1": b1, "c1": c1, "e1": e1, "e2": e2, "f1": f1}[step]()
