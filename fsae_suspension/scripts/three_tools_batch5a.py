# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""Batch 5, first half: driveline, joints, electrics, tires, uncertainty and the ledger's rules. Run by
three_tools_batch5.py, which says what to install. Each check is a pair of functions: KinematiK's values, and a
dictionary of the references' values in the same order (None where a reference doesn't cover a case)."""
from __future__ import annotations

import inspect
import json
import math
import re
import sqlite3
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "scripts")]
from three_tools_benchmark import _cli, _octave                                             # noqa: E402

BENCH = ROOT / "benchmarks" / "three_tools"
REG = json.loads((BENCH / "limits_batch5.json").read_text())["checks"]
G = 9.81
PATHS: dict = {"openlap": None, "canutils": None}              # folders of the two GPL tools that pip can't install


def _stored(name: str, tool: str) -> list:
    return json.loads((BENCH / "results_batch5.json").read_text())[name]["references"][tool]


def _m(values) -> str:
    """A row of numbers for Octave."""
    return "[" + " ".join(f"{float(v):.12g}" for v in values) + "]"


# ---- gearbox ---------------------------------------------------------------------------------------------------------
def gearbox(c: dict) -> list:
    from suspension import ice_powertrain as ice
    eng, out = ice.EngineMap.representative_600_i4(), []
    for fd in c["final_drives"]:
        gb = ice.Gearbox(final_drive=fd)
        out += [gb.envelope_force(v, eng) for v in c["speeds_ms"]] + list(gb.shift_speeds(eng))
    return out


def _car600():
    from suspension import ice_powertrain as ice
    e, g = ice.EngineMap.representative_600_i4(), ice.Gearbox()
    return np.array(e.rpm, float), np.array(e.torque_nm, float), g.primary, np.array(g.ratios), g.efficiency, g.tire_radius_m


def _gear_openlap(c: dict) -> list:
    """OpenVEHICLE's own lines for the forces per gear, the gear choice and the shift points, on a 0.01 m/s grid."""
    rpm, tq, prim, ratios, eff, r = _car600()
    src = (Path(PATHS["openlap"]) / "OpenVEHICLE.m").read_text(errors="replace")
    body = src[src.index("% wheel speed per gear for every engine speed value"):src.index("% getting engine speed at gear change")]
    body = re.sub(r"dv = [^;]*;", "dv = 0.01 ;", body).replace("vehicle_speed_gear,[],'all'", "vehicle_speed_gear(:)")     # Octave has no 'all'
    body = re.sub(r"^disp\(.*$", "", body, flags=re.M)
    out = []
    for fd in c["final_drives"]:
        code = (f"en_speed_curve={_m(rpm)}'; en_torque_curve={_m(tq)}'; nog={len(ratios)}; ratio_primary={prim}; ratio_final={fd};"
                f"ratio_gearbox={_m(ratios)}'; n_primary={eff}; n_gearbox=1; n_final=1; tyre_radius={r};\n{body}\n"
                f"v=vehicle_speed; f=fx_engine; g=gear(1:length(v)); s=v(find(diff(g)>0)); printf('%.10g ', interp1(v,f,{_m(c['speeds_ms'])}), s);")
        out += _octave(code)
    return out


def _gear_solver(c: dict, make) -> list:
    """Forces and shift speeds from a torque curve `make(rpm, torque)` and a root finder, written out separately."""
    rpm, tq, prim, ratios, eff, r = _car600()
    torque, root = make(rpm, tq)
    out = []
    for fd in c["final_drives"]:
        total = prim * ratios * fd

        def force(v, k, total=total):
            n = v / r * total[k] * 30.0 / math.pi
            return 0.0 if n > rpm[-1] else torque(max(n, rpm[0])) * total[k] * eff / r
        out += [max(force(v, k) for k in range(len(ratios))) for v in c["speeds_ms"]]
        for k in range(len(ratios) - 1):
            top, low = (n * math.pi / 30.0 / total[k] * r for n in (rpm[-1], rpm[0]))
            gap = (lambda v, k=k: force(v, k) - force(v, k + 1))
            out.append(top if gap(top * 0.9999) > 0 else root(gap, max(low * 1.6, 0.6 * top), top * 0.9999))
    return out


def _with_casadi(rpm, tq):
    import casadi as ca
    f = ca.interpolant("t", "linear", [rpm], tq)

    def root(gap, lo, hi):                                     # the gap is piecewise smooth: Newton started in the middle
        x = 0.5 * (lo + hi)
        for _ in range(60):
            slope = (gap(x + 1e-6) - gap(x - 1e-6)) / 2e-6
            x = min(max(x - gap(x) / slope, lo), hi)
        return x
    return (lambda n: float(f(n))), root


def _with_scipy(rpm, tq):
    from scipy.interpolate import make_interp_spline
    from scipy.optimize import brentq
    return make_interp_spline(rpm, tq, k=1), brentq


def gearbox_refs(c: dict) -> dict:
    return {"OpenLAP": _gear_openlap(c) if PATHS["openlap"] else _stored("gearbox", "OpenLAP"),
            "CasADi": _gear_solver(c, _with_casadi), "SciPy": _gear_solver(c, _with_scipy)}


# ---- engine braking --------------------------------------------------------------------------------------------------
def engine_braking(c: dict) -> list:
    from suspension import ice_powertrain as ice
    out = []
    for gear, v, decel, bias in c["cases_gear_speed_decel_bias"]:
        r = ice.brake_balance_with_engine_braking(decel, bias, v, ice.EngineMap.representative_600_i4(), ice.Gearbox(), gear=gear)
        out += [r["engine_braking_n"], r["effective_front_share"]]
    return out


def _brake_case(gear: int):
    from suspension import ice_powertrain as ice
    eng, gb, veh = ice.EngineMap.representative_600_i4(), ice.Gearbox(), ice.ICEVehicle()
    return eng.overrun_torque_nm, gb.primary * gb.ratios[gear] * gb.final_drive, gb.tire_radius_m, veh.mass_kg


def _brake_mujoco(torque, ratio, r, m, v, brakes) -> tuple:
    """(deceleration m/s2, front ground force N, rear) with `brakes` = (front, rear) brake torques, Nm."""
    import mujoco
    wheel = (f'<geom type="ellipsoid" size="{r} {r} {r}" mass="1e-3" friction="8 0 0"/>')
    model = mujoco.MjModel.from_xml_string(
        '<mujoco><option timestep="0.0002" cone="elliptic" impratio="100" integrator="implicitfast"/><default><geom solref="0.004 1" condim="3"/>'
        '</default><worldbody><geom type="plane" size="99 9 1" friction="8 0 0"/><body name="car" pos="0 0 ' f'{r}">'
        '<joint name="x" type="slide" axis="1 0 0"/><joint name="z" type="slide" axis="0 0 1"/><joint name="p" type="hinge" axis="0 1 0"/>'
        f'<inertial pos="0 0 0.05" mass="{m}" diaginertia="100 100 100"/>'
        f'<body pos="0.8 0 0"><joint name="f" type="hinge" axis="0 1 0" armature="1e-4"/>{wheel}</body>'
        f'<body pos="-0.8 0 0"><joint name="r" type="hinge" axis="0 1 0" armature="1e-4"/>{wheel}</body></body>'
        '<body><joint name="e" type="hinge" axis="1 0 0" armature="1e-7"/><inertial pos="0 0 0" mass="1e-6" diaginertia="1e-9 1e-9 1e-9"/></body></worldbody>'
        f'<equality><joint joint1="e" joint2="r" polycoef="0 {ratio} 0 0 0" solref="0.002 1"/></equality></mujoco>')
    data = mujoco.MjData(model)
    adr = {n: model.jnt_dofadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)] for n in "xzpfre"}
    data.qvel[adr["x"]], data.qvel[adr["f"]], data.qvel[adr["r"]], data.qvel[adr["e"]] = v, v / r, v / r, v / r * ratio
    data.qfrc_applied[adr["f"]], data.qfrc_applied[adr["r"]], data.qfrc_applied[adr["e"]] = -brakes[0], -brakes[1], -torque
    log = []
    for k in range(3000):                                      # 0.6 s: the pitch settles, then average 0.2 s
        mujoco.mj_step(model, data)
        if k >= 2000:
            row, f6 = [-data.qacc[adr["x"]], 0.0, 0.0], np.zeros(6)
            for i in range(data.ncon):
                mujoco.mj_contactForce(model, data, i, f6)
                frame = data.contact[i].frame.reshape(3, 3)
                fx = float(f6[:3] @ frame[:, 0])
                row[1 if data.contact[i].pos[0] > data.qpos[adr["x"]] else 2] += abs(fx)
            log.append(row)
    return tuple(np.mean(log, axis=0))


def _brake_ngspice(torque, ratio, r, m, v, brakes) -> tuple:
    """Speeds as voltages and forces as currents: the car is a capacitor, each wheel and the gears are transformers."""
    net = f"""brakes
Ccar x 0 {m} IC={v}
* wheel: speed w = v/r; the ground force is the wheel torque over r
Ef wf 0 x 0 {1 / r}
Vf wf wf2 0
If wf2 0 {brakes[0]}
Ff x 0 Vf {1 / r}
Er wr 0 x 0 {1 / r}
Vr wr wr2 0
Ir wr2 0 {brakes[1]}
Fr x 0 Vr {1 / r}
Ee we 0 wr 0 {ratio}
Ve we we2 0
Ie we2 0 {torque}
Fe wr2 0 Ve {ratio}
.tran 1m 20m uic
.control
run
let a = (v(x)[0]-v(x)[length(v(x))-1])/(time[length(time)-1]-time[0])
let ff = i(Vf)[5]/{r}
let fr = i(Vr)[5]/{r}
print a ff fr
.endc
.end
"""
    text = _cli(["ngspice", "-b", "n.cir"], {"n.cir": net})
    return tuple(float(re.search(rf"^{k} = (\S+)", text, re.M).group(1)) for k in ("a", "ff", "fr"))


def _brake_octave(torque, ratio, r, m, v, brakes) -> tuple:
    """Unknowns: car, front wheel, rear wheel and engine accelerations, two ground forces and the gear torque."""
    code = f"""m={m};r={r};G={ratio};Jw=1e-6;Je=1e-9;
A=[m 0 0 0 1 1 0; 0 Jw 0 0 -r 0 0; 0 0 Jw 0 0 -r G; 0 0 0 Je 0 0 -1; 1 -r 0 0 0 0 0; 1 0 -r 0 0 0 0; 0 0 G -1 0 0 0];
b=[0; -{brakes[0]}; -{brakes[1]}; -{torque}; 0; 0; 0]; x=A\\b; printf('%.10g ', -x(1), x(5), x(6));"""
    return tuple(_octave(code))


def engine_braking_refs(c: dict) -> dict:
    """Each tool finds the brake torque for the wanted deceleration from two runs, then reports the forces of a third."""
    out = {}
    for name, tool in (("MuJoCo", _brake_mujoco), ("ngspice", _brake_ngspice), ("Octave", _brake_octave)):
        out[name] = []
        for gear, v, decel, bias in c["cases_gear_speed_decel_bias"]:
            t, ratio, r, m = _brake_case(gear)
            a0 = tool(t, ratio, r, m, v, (0.0, 0.0))[0]
            a1 = tool(t, ratio, r, m, v, (100.0 * bias, 100.0 * (1 - bias)))[0]
            need = max(100.0 * (decel * G - a0) / (a1 - a0), 0.0)
            _, ff, fr = tool(t, ratio, r, m, v, (need * bias, need * (1 - bias)))
            out[name] += [m * a0, ff / (ff + fr)]
    return out


# ---- welds -----------------------------------------------------------------------------------------------------------
def welds(c: dict) -> list:
    from suspension import bracket_fos as bf
    out = []
    for p, arm, leg, length, lines in c["cases_p_lever_leg_length_lines"]:
        b = bf.Bracket("w", "Steel 1018 CR (cold-rolled)", 200.0, 10.0, p, lever_arm_mm=arm, weld_leg_mm=leg, weld_length_mm=length, weld_lines=lines)
        out.append(next(m.stress_MPa for m in bf.screen_bracket(b).modes if m.mode.startswith("weld")))
    return out


def _weld_opensees(p, arm, throat, line, lines) -> float:
    import openseespy.opensees as ops
    ops.wipe(); ops.model("basic", "-ndm", 2, "-ndf", 3); ops.node(1, 0.0, 0.0); ops.node(2, 0.0, 0.0); ops.fix(1, 1, 1, 1); ops.fix(2, 0, 1, 0)
    ops.uniaxialMaterial("Elastic", 1, 1.0); ops.section("Fiber", 1)
    for k in range(lines):
        z = 5.0 * k
        ops.patch("rect", 1, 400, 1, -line / 2, z, line / 2, z + throat)
    ops.element("zeroLengthSection", 1, 1, 2, 1)
    ops.timeSeries("Linear", 1); ops.pattern("Plain", 1, 1); ops.load(2, p, 0.0, p * arm)
    ops.constraints("Plain"); ops.numberer("RCM"); ops.system("BandGeneral"); ops.algorithm("Linear"); ops.integrator("LoadControl", 1.0)
    ops.analysis("Static"); ops.analyze(1)
    eps, kappa = ops.nodeDisp(2, 1), ops.nodeDisp(2, 3); ops.wipe()
    return math.hypot(eps, kappa * line / 2)                    # with E = 1 strain is stress


def _weld_sections(p, arm, throat, line, lines) -> float:
    from sectionproperties.analysis import Section
    from sectionproperties.pre.library import rectangular_section
    area = inertia = 0.0
    for _ in range(lines):
        s = Section(rectangular_section(d=line, b=throat).create_mesh(mesh_sizes=[1.0]))
        s.calculate_geometric_properties()
        area, inertia = area + s.get_area(), inertia + s.get_ic()[0]
    return math.hypot(p / area, p * arm * line / 2 / inertia)


def welds_refs(c: dict) -> dict:
    cases = [(p, arm, leg / math.sqrt(2), length / n, n) for p, arm, leg, length, n in c["cases_p_lever_leg_length_lines"]]
    return {"OpenSees": [_weld_opensees(*x) for x in cases], "sectionproperties": [_weld_sections(*x) for x in cases]}


# ---- bolted joint ----------------------------------------------------------------------------------------------------
STRESS_AREA = {6.0: 20.1, 8.0: 36.6, 10.0: 58.0}                # ISO 898-1, coarse thread, mm2


def bolted_joint(c: dict) -> list:
    """Per case: highest bolt force, separation load, stiffness of the clamped plates (from the load share)."""
    from suspension import bolted_joint as bj
    out = []
    for d, grip, torque, load in c["cases_d_grip_torque_load"]:
        f = bj.Fastener(nominal_d_mm=d, K_factor=0.2)
        r = bj.analyze_joint(f, bj.ClampedStack("Aluminium 6061", "Aluminium 6061", grip), torque, load)
        kb = 205000.0 * STRESS_AREA[d] / grip
        out += [r.F_bolt_max, r.F_sep, kb * (1 / r.load_factor - 1)]
    return out


def _joint(c: dict) -> list:
    """(bolt stiffness, plate stiffness by Wileman's published fit, preload, load) per case; N, mm."""
    from suspension.flex import MATERIALS
    e = MATERIALS["Aluminium 6061"].E
    return [(205000.0 * STRESS_AREA[d] / g, e * d * 0.78715 * math.exp(0.62873 * d / g), t * 1000 / (0.2 * d), p)
            for d, g, t, p in c["cases_d_grip_torque_load"]]


def _joint_opensees(kb, km, fi, load) -> tuple:
    """A bolt tightened against plates that only push; the load is raised until the plates let go."""
    import openseespy.opensees as ops

    def solve(p):
        ops.wipe(); ops.model("basic", "-ndm", 1, "-ndf", 1); ops.node(1, 0.0); ops.node(2, 0.0); ops.fix(1, 1)
        ops.uniaxialMaterial("Elastic", 1, kb); ops.uniaxialMaterial("InitStrainMaterial", 2, 1, fi / kb + fi / km); ops.uniaxialMaterial("ENT", 3, km)
        ops.element("zeroLength", 1, 1, 2, "-mat", 2, "-dir", 1); ops.element("zeroLength", 2, 1, 2, "-mat", 3, "-dir", 1)
        ops.timeSeries("Linear", 1); ops.pattern("Plain", 1, 1); ops.load(2, p)
        ops.constraints("Plain"); ops.numberer("Plain"); ops.system("FullGeneral"); ops.test("NormDispIncr", 1e-10, 100)
        ops.algorithm("Newton"); ops.integrator("LoadControl", 0.1); ops.analysis("Static")
        if ops.analyze(10):
            raise RuntimeError("OpenSees: the joint did not converge")
        u = ops.nodeDisp(2, 1); ops.wipe()
        return kb * (u + fi / kb + fi / km), max(-km * u, 0.0)
    return solve(load)[0], _root(lambda p: solve(p)[1] > 1e-6 * fi, 0.0, 10 * fi)


def _root(true_below, lo, hi) -> float:
    for _ in range(45):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if true_below(mid) else (lo, mid)
    return (lo + hi) / 2


def _joint_pynite(kb, km, fi, load) -> tuple:
    from Pynite import FEModel3D

    def solve(p):
        """The bolt's stretch at tightening is an equal pair of forces on its ends."""
        f = FEModel3D()
        f.add_node("a", 0, 0, 0); f.add_node("b", 1, 0, 0)
        f.def_support("a", True, True, True, True, True, True); f.def_support("b", False, True, True, True, True, True)
        f.add_spring("bolt", "a", "b", kb); f.add_spring("plates", "a", "b", km, comp_only=True)
        f.add_node_load("b", "FX", p - fi * (1 + kb / km))
        f.analyze(log=False)
        u = f.nodes["b"].DX["Combo 1"]
        return kb * u + fi * (1 + kb / km), max(-km * u, 0.0)
    return solve(load)[0], _root(lambda p: solve(p)[1] > 1e-6 * fi, 0.0, 10 * fi)


def _plates_skfem(e, d, grip) -> float:
    """Stiffness of the clamped plates: an axisymmetric solid under a rigid washer face of 1.5 d, half the grip by symmetry."""
    import skfem
    from skfem.helpers import ddot, sym_grad, trace
    r0, r1, h, far = d / 2, 0.75 * d, grip / 2, 0.75 * d + 2.5 * grip + d
    mesh = skfem.MeshQuad.init_tensor(np.concatenate([np.linspace(r0, r1, 13), r1 + (far - r1) * np.linspace(0, 1, 41)[1:] ** 2]),
                                      h * (1 - np.linspace(1, 0, 25) ** 1.7))
    b = skfem.Basis(mesh, skfem.ElementVector(skfem.ElementQuad2()))
    nu = 0.33
    lam, mu = e * nu / (1 + nu) / (1 - 2 * nu), e / 2 / (1 + nu)

    @skfem.BilinearForm
    def stiff(u, v, w):
        r = w.x[0]
        eu, ev, hu, hv = sym_grad(u), sym_grad(v), u[0] / r, v[0] / r
        return 2 * math.pi * r * (lam * (trace(eu) + hu) * (trace(ev) + hv) + 2 * mu * (ddot(eu, ev) + hu * hv))
    k = stiff.assemble(b)
    low = b.get_dofs(lambda x: x[1] < 1e-9).all("u^2")
    top = b.get_dofs(lambda x: (x[1] > h - 1e-9) & (x[0] < r1 + 1e-9)).all("u^2")
    x = np.zeros(b.N); x[top] = -1.0
    x = skfem.solve(*skfem.condense(k, x=x, D=np.concatenate([low, top])))
    return float(-(k @ x)[top].sum() / 2)


def bolted_joint_refs(c: dict) -> dict:
    from suspension.flex import MATERIALS
    e, none = MATERIALS["Aluminium 6061"].E, [None, None]
    return {"OpenSees": [v for j in _joint(c) for v in (*_joint_opensees(*j), None)],
            "PyNite": [v for j in _joint(c) for v in (*_joint_pynite(*j), None)],
            "scikit-fem": [v for d, g, _, _ in c["cases_d_grip_torque_load"] for v in (*none, _plates_skfem(e, d, g))]}


# ---- battery monitor link --------------------------------------------------------------------------------------------
def _frames(c: dict) -> tuple:
    rng = np.random.default_rng(c["seed"])
    frames = [rng.integers(0, 256, rng.integers(3, 40)).astype(np.uint8).tobytes() for _ in range(500)]
    return frames, [rng.integers(0, 256, 32).astype(np.uint8).tobytes() for _ in range(100)]


def bms_link(c: dict) -> list:
    from suspension import bq796xx as bq
    frames, blocks = _frames(c)
    return [float(bq.crc16(f)) for f in frames] + [round(v / 190.73e-6) for b in blocks for v in bq.decode_cell_block(b, 16)]


def bms_link_refs(c: dict) -> dict:
    import crcmod.predefined
    from crccheck.crc import CrcModbus
    from pymodbus.framer import FramerRTU
    frames, blocks = _frames(c)
    cells = [float(v) for b in blocks for v in np.frombuffer(b, ">i2")[::-1]]
    swap = (lambda n: float((n & 0xFF) << 8 | n >> 8))
    first = FramerRTU.compute_CRC(b"\x01\x02")                                    # some versions return the bytes swapped
    fix = float if first == crcmod.predefined.mkCrcFun("modbus")(b"\x01\x02") else swap
    return {"crcmod": [float(crcmod.predefined.mkCrcFun("modbus")(f)) for f in frames] + cells,
            "crccheck": [float(CrcModbus.calc(f)) for f in frames] + cells,
            "pymodbus": [fix(FramerRTU.compute_CRC(f)) for f in frames] + cells}


# ---- boards ----------------------------------------------------------------------------------------------------------
def pcb_trace_heating(c: dict) -> list:
    """The current for a 20 K rise at 2 and 10 mm, twice: for the bare board and the board with a plane."""
    from suspension import pcb_doctor as pd
    # plane=True is the limit as it was when batch 5 ran; batch 6 checks the limit for boards without one
    return [pd.trace_ampacity_a(w, 20.0, 35.0 / pd.OZ_TO_UM, plane=True) for _ in range(2) for w in c["widths_mm"]]


def _board_skfem(w_mm, plane: bool) -> float:
    """Current for a 20 K mean rise: conduction across a 160 mm wide, 1.6 mm board, 10 W/m2K on both faces."""
    import skfem
    from skfem.helpers import dot, grad
    half = np.concatenate([np.linspace(0, w_mm / 2, 13), w_mm / 2 + (80 - w_mm / 2) * np.linspace(0, 1, 90)[1:] ** 2]) / 1000
    mesh = skfem.MeshQuad.init_tensor(half, np.linspace(0, 1.6e-3, 13)).with_boundaries(
        {"top": lambda x: x[1] > 1.6e-3 - 1e-9, "low": lambda x: x[1] < 1e-9, "trace": lambda x: (x[1] > 1.6e-3 - 1e-9) & (x[0] < w_mm / 2000 + 1e-9)})
    b = skfem.Basis(mesh, skfem.ElementQuad2())
    a = skfem.BilinearForm(lambda u, v, _: 0.3 * dot(grad(u), grad(v))).assemble(b)
    copper = skfem.BilinearForm(lambda u, v, _: 395.0 * 35e-6 * u.grad[0] * v.grad[0])
    film = skfem.BilinearForm(lambda u, v, _: 10.0 * u * v)
    for side in ("top", "low"):
        a = a + film.assemble(b.boundary(side))
    a = a + copper.assemble(b.boundary("trace")) + (copper.assemble(b.boundary("low")) if plane else 0 * a)
    tr = b.boundary("trace")
    load = skfem.LinearForm(lambda v, _: 1.0 * v).assemble(tr)                      # 1 W/m2 on the trace
    rise = float(load @ skfem.solve(a, load)) / load.sum()
    q = 20.0 / rise * w_mm / 1000                                                  # W per metre of trace
    r = 0.0175 * (1 + 0.00395 * 20) / (w_mm * 0.035)                               # ohm per metre at 40 C
    return math.sqrt(q / r)


def pcb_trace_heating_refs(c: dict) -> dict:
    return {"Adam 2004, bare board": [4.0, 12.6, None, None], "Adam 2004, scenario 2": [None, None, 5.7, 18.7],
            "Adam 2004, scenario 3": [None, None, 5.5, 17.0],
            "scikit-fem": [_board_skfem(w, plane) for plane in (False, True) for w in c["widths_mm"]]}


def pcb_impedance(c: dict) -> list:
    from suspension import electronics as el
    out = []
    for w, s in c["w_s_mm"]:
        d = el.DiffPair("x", "electrics", trace_w_mm=w, spacing_mm=s, height_mm=c["h_mm"], eps_r=c["er"], copper_oz=35.0 / el.OZ_TO_UM)
        out += [d.single_ended_z0_ohm(), d.differential_z0_ohm()]
    return out


def _z_from_c(c_full, c_air) -> float:
    return 1.0 / (299792458.0 * math.sqrt(c_full * c_air))


def _strip_skfem(w, s, h, er) -> float:
    """Impedance of one strip over ground (s None), or of the pair, from the field energy in half the cross-section."""
    import skfem
    from skfem.helpers import dot, grad
    x0, x1 = (0.0, w / 2) if s is None else (s / 2, s / 2 + w)
    t, far = 0.035, 40 * h

    def grade(a, b, n, ends):                                       # points crowded at one or both ends
        u = np.linspace(0, 1, n)
        return a + (b - a) * {"both": 0.5 - 0.5 * np.cos(math.pi * u), "low": u ** 2.2, "high": 1 - (1 - u) ** 2.2}[ends]
    xs = [grade(x0, x1, 41, "high" if s is None else "both"), grade(x1, far, 61, "low")] + ([] if s is None else [grade(0.0, x0, 21, "high")])
    ys = [grade(0.0, h, 41, "high"), grade(h, h + t, 13, "both"), grade(h + t, far, 61, "low")]
    x, y = (np.unique(np.round(np.concatenate(v), 9)) for v in (xs, ys))
    b = skfem.Basis(skfem.MeshQuad.init_tensor(x, y), skfem.ElementQuad2())
    tol = 1e-7
    strip = b.get_dofs(lambda p: (p[0] > x0 - tol) & (p[0] < x1 + tol) & (p[1] > h - tol) & (p[1] < h + t + tol)).all()
    inside = b.nodal_dofs[0][(b.mesh.p[0] > x0 - tol) & (b.mesh.p[0] < x1 + tol) & (b.mesh.p[1] > h - tol) & (b.mesh.p[1] < h + t + tol)]
    loc = b.doflocs
    strip = np.unique(np.concatenate([strip, inside, np.flatnonzero((loc[0] > x0 - tol) & (loc[0] < x1 + tol) & (loc[1] > h - tol) & (loc[1] < h + t + tol))]))
    zero = np.flatnonzero((loc[1] < tol) | (loc[1] > far - tol) | (loc[0] > far - tol) | ((loc[0] < tol) if s is not None else False))
    cap = []
    for eps in (er, 1.0):
        k = skfem.BilinearForm(lambda u, v, p, eps=eps: 8.8541878128e-12 * np.where(p.x[1] < h, eps, 1.0) * dot(grad(u), grad(v))).assemble(b)
        u = np.zeros(b.N); u[strip] = 1.0
        u = skfem.solve(*skfem.condense(k, x=u, D=np.concatenate([strip, zero])))
        cap.append(float(u @ k @ u) * (2 if s is None else 1))
    return _z_from_c(*cap) * (1 if s is None else 2)


def _strip_freefem(w, s, h, er) -> float:
    x0, x1, t, far = (0.0, w / 2, 0.035, 40 * h) if s is None else (s / 2, s / 2 + w, 0.035, 40 * h)
    code = f"""real h={h},T={t},a={x0},b={x1},F={far}; int n=30;
border g1(t=0,b*3){{x=t;y=0;label=1;}} border g2(t=b*3,F){{x=t;y=0;label=1;}}
border r0(t=0,h){{x=F;y=t;label=1;}} border r1(t=h,F){{x=F;y=t;label=1;}} border t1(t=F,0){{x=t;y=F;label=1;}}
border l1(t=F,h+T){{x=0;y=t;label=2;}} border l2(t=h,0){{x=0;y=t;label=2;}}
border i1(t=0,a){{x=t;y=h;label=5;}} border i2(t=b,b*3){{x=t;y=h;label=5;}} border i3(t=b*3,F){{x=t;y=h;label=5;}}
border c1(t=a,b){{x=t;y=h;label=3;}} border c2(t=h,h+T){{x=b;y=t;label=3;}} border c3(t=b,a){{x=t;y=h+T;label=3;}} border c4(t=h+T,h){{x=a;y=t;label=3;}}
border m1(t=h+T,h){{x=0;y=t;label=2;}}
mesh Th={'buildmesh(g1(3*n)+g2(n)+r0(3)+r1(n/2)+t1(n/2)+l1(2*n)+l2(2*n)+i2(3*n)+i3(n)+c1(-3*n)+c2(-n/2)+c3(-3*n));' if s is None else 'buildmesh(g1(3*n)+g2(n)+r0(3)+r1(n/2)+t1(n/2)+l1(2*n)+m1(n/2)+l2(2*n)+i1(2*n)+i2(3*n)+i3(n)+c1(-3*n)+c2(-n/2)+c3(-3*n)+c4(-n/2));'}
fespace P(Th,P0); fespace V(Th,P2); V u,v; P e; real[int] C(2);
for (int k=0;k<2;k++) {{
 for (int j=0;j<4;j++) {{
  e = 8.8541878128e-12*(k==0 ? 1.+({er}-1.)*(y<h) : 1.);
  solve L(u,v)=int2d(Th)(e*(dx(u)*dx(v)+dy(u)*dy(v)))+on(1,u=0)+on(3,u=1){'+on(2,u=0)' if s is not None else ''};
  if (j<3) {{ Th=adaptmesh(Th,u,err=0.0008,nbvx=60000,hmin=1e-5); e=e; u=u; }}
 }}
 C[k]=int2d(Th)(e*(dx(u)^2+dy(u)^2));
}}
cout << "RES " << C[0] << " " << C[1] << endl;"""
    text = _cli(["FreeFem++", "-nw", "-v", "0", "a.edp"], {"a.edp": code})
    full, air = (float(v) * (2 if s is None else 1) for v in re.search(r"RES (\S+) (\S+)", text).groups())
    return _z_from_c(full, air) * (1 if s is None else 2)


def _strip_atlc(w, s, h, er) -> float:
    import electrical_reference as ref
    keep, ref.H_MM = ref.H_MM, h
    try:
        z = ref._atlc(ref._microstrip(round(w / ref.PX_MM), *([] if s is None else [round(s / ref.PX_MM)])), er)
    finally:
        ref.H_MM = keep
    return z["Zo"] if s is None else z["Zdiff"]


def pcb_impedance_refs(c: dict) -> dict:
    cases = [(w, x, c["h_mm"], c["er"]) for w, s in c["w_s_mm"] for x in (None, s)]
    return {name: [f(*x) for x in cases] for name, f in (("atlc", _strip_atlc), ("FreeFEM", _strip_freefem), ("scikit-fem", _strip_skfem))}


# ---- wires -----------------------------------------------------------------------------------------------------------
#: IEC 60364-5-52 table B.52.14, ambient correction factors: insulation rating -> factors at 10, 20, 40, 50, 55 C
IEC_FACTORS = {70.0: [1.22, 1.12, 0.87, 0.71, 0.61], 90.0: [1.15, 1.08, 0.91, 0.82, 0.76]}


def _awg_mm2(awg: int) -> float:
    return math.pi / 4 * (0.127 * 92 ** ((36 - awg) / 39)) ** 2


def wire_limits(c: dict) -> list:
    """Derating against 30 C for 70 and 90 C insulation, then the current that melts copper in a given time."""
    from suspension import electronics as el, wiring
    out = [wiring.ampacity_scale(r, a)[0] / wiring.ampacity_scale(r, 30.0)[0] for r in IEC_FACTORS for a in c["ambient_c"]]
    for awg, t in c["fusing_awg_s"]:
        trace = el.Trace("w", "wire", "electrics", width_mm=_awg_mm2(awg) / (el.OZ_TO_UM / 1000.0), copper_oz=1.0)
        out.append(trace.fusing_current_a(t, 25.0))
    return out


def _melt_ngspice(area, t) -> float:
    """Joule heat into the copper's heat capacity, resistivity rising with temperature; time scales with 1/I2."""
    i = 250.0 * area
    net = f"""melt
C1 T 0 {3.45e-3 * area} IC=25
B1 0 T I = {i * i} * {17.241e-6 / area} * (234.5 + V(T)) / 254.5
.tran 1m 5 uic
.control
run
meas tran tm when v(T)=1083
print tm
.endc
.end
"""
    tm = float(re.search(r"tm\s+=\s+(\S+)", _cli(["ngspice", "-b", "n.cir"], {"n.cir": net})).group(1))
    return i * math.sqrt(tm / t)


def _melt_octave(area, t) -> float:
    i = 250.0 * area
    code = f"""f=@(t,T) {i * i}*{17.241e-6 / area}*(234.5+T)/254.5/{3.45e-3 * area};
o=odeset('RelTol',1e-9,'Events',@(t,T) deal(T-1083,1,0)); [tt,TT]=ode45(f,[0 9],25,o); printf('%.10g',tt(end));"""
    return i * math.sqrt(_octave(code)[0] / t)


def wire_limits_refs(c: dict) -> dict:
    scale = [v for r in IEC_FACTORS for v in IEC_FACTORS[r]]
    k = 226.0 * math.sqrt(math.log(1 + (1083.0 - 25.0) / (234.5 + 25.0)))           # IEC 60364-5-54, copper
    fuse = [(_awg_mm2(a), t) for a, t in c["fusing_awg_s"]]
    none = [None] * len(scale)
    return {"IEC 60364-5-52": scale + [None] * len(fuse), "ngspice": none + [_melt_ngspice(*x) for x in fuse],
            "Octave": none + [_melt_octave(*x) for x in fuse], "IEC 60364-5-54": none + [k * a / math.sqrt(t) for a, t in fuse]}


# ---- CAN bus ---------------------------------------------------------------------------------------------------------
#: (period ms, data bytes) in priority order, 125 kbit/s: Davis et al. 2007, tables 3 and 5; the last one is the slow 8-byte message below
CAN_SETS = [[(2.5, 7), (3.5, 7), (3.5, 7)], [(3.0, 8), (4.0, 8), (1000.0, 8)], [(3.0, 8), (4.5, 1), (4.0, 8), (1000.0, 8)]]


def can_load(c: dict) -> list:
    """Longest frame, 11-bit and 29-bit names with 0 to 8 bytes; then each message's longest time to get through, ms."""
    from suspension import daq_plan as dp
    out = [float(dp.can_frame_bits(n, extended=x)) for x in (False, True) for n in range(9)]
    for s in CAN_SETS:
        msgs = [dp.CanMessage(f"m{k}", k + 1, n, 1000.0 / p) for k, (p, n) in enumerate(s)]
        r = dp.bus_load(msgs, dp.BusSpec(bitrate_bps=125000.0))
        out += [min(r.latencies[f"m{k}"] * 1000.0, 1e6) for k, (p, _) in enumerate(s) if p < 1000]
    return out


def _frames_canutils() -> list:
    d = PATHS["canutils"]
    code = """#include <stdio.h>
#include <string.h>
#include <linux/can.h>
#include "canframelen.h"
int main(){for(int x=0;x<2;x++)for(int n=0;n<9;n++){struct canfd_frame f;memset(&f,0,sizeof f);f.can_id=x?CAN_EFF_FLAG|1:1;f.len=n;
printf("%u ",can_frame_length(&f,CFL_WORSTCASE,CAN_MTU));}}"""
    with tempfile.TemporaryDirectory() as t:
        (Path(t) / "m.c").write_text(code)
        subprocess.run(["gcc", "-I", d, "-I", f"{d}/include", "-o", f"{t}/m", f"{t}/m.c", f"{d}/canframelen.c"], check=True, capture_output=True)
        return [float(v) for v in subprocess.run([f"{t}/m"], capture_output=True, text=True).stdout.split()]


def _frames_stuffed() -> list:
    """Frame lengths from the standard's field widths, with the stuffing rule applied to the worst bit pattern."""
    out = []
    for name in (1 + 11 + 1 + 1 + 1, 1 + 11 + 1 + 1 + 18 + 1 + 2):                   # start, name, RTR/SRR, IDE, reserved
        for n in range(9):
            body = name + 4 + 8 * n + 15                                             # up to the end of the checksum is stuffed
            bits, stuffed, run, last, want = 0, 0, 0, None, 0
            while bits < body:                                                       # the sender picks the bits that hurt most
                b = want
                run, last, bits = (run + 1 if b == last else 1), b, bits + 1
                if run == 5 and bits < body:
                    stuffed, last, run, want = stuffed + 1, 1 - b, 1, 1 - b
            out.append(float(body + stuffed + 1 + 2 + 7 + 3))                        # checksum end, acknowledge, end of frame, pause
    return out


def _bits(n: int) -> int:
    return 55 + 10 * n


def _times_pycpa() -> list:
    from pycpa import analysis, model, options, schedulers
    options.init_pycpa(True)
    out = []
    for s in CAN_SETS:
        sys_ = model.System("s"); bus = sys_.bind_resource(model.Resource("can", schedulers.SPNPScheduler()))
        tasks = []
        for k, (p, n) in enumerate(s):
            wcet = _bits(n) * 8                                                      # one bit is 8 us
            t = bus.bind_task(model.Task(f"t{k}", wcet=wcet, bcet=wcet, scheduling_parameter=k + 1))
            t.in_event_model = model.PJdEventModel(P=int(p * 1000), J=0)
            tasks.append(t)
        res = analysis.analyze_system(sys_)
        out += [res[t].wcrt / 1000.0 for t, (p, _) in zip(tasks, s) if p < 1000]
    return out


def _times_simpy() -> list:
    """The bus from its worst start: a lower message has just begun when all higher ones are queued together."""
    import simpy
    out = []
    for s in CAN_SETS:
        for m, (p_m, _) in enumerate(s):
            if p_m >= 1000:
                continue
            env, worst, queue = simpy.Environment(), [0.0], []
            lower = max((_bits(n) * 8 for _, n in s[m + 1:]), default=0)

            def source(k, p, env=env, queue=queue):
                while True:
                    queue.append((k, env.now))
                    yield env.timeout(int(p * 1000))

            def bus(env=env, queue=queue, s=s, m=m, worst=worst, lower=lower):
                yield env.timeout(lower and lower - 1)                               # it began one tick before
                while True:
                    ready = [q for q in queue if q[0] <= m]
                    if not ready:
                        yield env.timeout(1)
                        continue
                    k, t0 = min(ready); queue.remove((k, t0))
                    yield env.timeout(_bits(s[k][1]) * 8)
                    if k == m:
                        worst[0] = max(worst[0], env.now - t0)
            for k in range(m + 1):
                env.process(source(k, s[k][0]))
            env.process(bus()); env.run(until=60000)
            out.append(worst[0] / 1000.0)
    return out


def can_load_refs(c: dict) -> dict:
    times = sum(p < 1000 for s in CAN_SETS for p, _ in s)
    none = [None] * times
    davis = [float(g + 8 * n + 13 + (g + 8 * n - 1) // 4) for g in (34, 54) for n in range(9)]
    return {"Davis et al. 2007": davis + [2.0, None, 3.5, 2.16, 3.24, 2.16, 2.68, 3.76],
            "can-utils": (_frames_canutils() if PATHS["canutils"] else _stored("can_load", "can-utils")[:18]) + none,
            "stuffed bit by bit": _frames_stuffed() + none, "pycpa": [None] * 18 + _times_pycpa(), "SimPy": [None] * 18 + _times_simpy()}


# ---- engine heat to the coolant --------------------------------------------------------------------------------------
def engine_coolant_heat(c: dict) -> list:
    from suspension import ice_powertrain as ice
    return [100.0 * inspect.signature(ice.fuel_for_lap).parameters["coolant_frac"].default]


def engine_coolant_heat_refs(c: dict) -> dict:
    """Percent of the fuel's energy: [lowest, highest]. Korczak: 20.63 kW measured out of 99.02 kW, +-30 % as registered then."""
    k = 100 * 20.63 / 99.02
    return {"Gharehghani et al. 2013, measured": [17.5, 29.2], "Korczak 2009, measured": [0.7 * k, 1.3 * k],
            "Heywood, published range": [17.0, 26.0], "Santana et al., measured": [0.0, 16.9]}


# ---- tire fits -------------------------------------------------------------------------------------------------------
#: AFFDL-TR-76-95, table 9: cornering force (lb) of 6.00-6 tires at 0, 2, ... 12 deg; dry, 1,500 lb, 55 psi, 50 mph
CALSPAN = {"standard production": [46, -135, -309, -454, -591, -708, -821], "circumferential grooves": [38, -89, -224, -350, -487, -602, -713],
           "knobby": [41, -86, -221, -351, -485, -609, -713], "cast": [7, -420, -653, -658, -594, -557, -536]}


def tire_fit(c: dict) -> list:
    """Side force (percent of the highest measured) at 2, 6 and 10 deg, from a fit on 0, 4, 8 and 12 deg."""
    from suspension.tirefit import fit_mf52_lateral
    from suspension.tiremodel import PacejkaLateral
    out = []
    for fy in CALSPAN.values():
        lb, slip = 4.4482216, np.radians([0.0, 4.0, 8.0, 12.0])
        fit = fit_mf52_lateral(np.tile(slip, 13), np.full(52, 1500 * lb), np.tile(np.array(fy[::2], float) * lb, 13))
        tire = PacejkaLateral(fit["coeffs"], fit["FNOMIN"])
        out += [100.0 * float(tire.fy(math.radians(a), 1500 * lb)) / lb / max(map(abs, fy)) for a in (2.0, 6.0, 10.0)]
    return out


def tire_fit_refs(c: dict) -> dict:
    out = {}
    for k, (name, fy) in enumerate(CALSPAN.items()):
        row = [None] * 12
        row[3 * k:3 * k + 3] = [100.0 * v / max(map(abs, fy)) for v in fy[1::2]]
        out["Calspan, " + name] = row
    return out


# ---- Pareto front and pick -------------------------------------------------------------------------------------------
SENSE = {"composure": -1, "laps": 1, "mass": -1, "cost": -1, "yield": 1}


def _fronts(c: dict) -> list:
    """60 sets of 8 to 40 cars, rounded so that ties happen; each a matrix of the five objectives in the order of SENSE."""
    rng = np.random.default_rng(c["seed"])
    scale = np.array([2.0, 40.0, 5.0, 9000.0, 1.0])
    return [np.round(rng.random((rng.integers(8, 41), 5)), 1) * scale for _ in range(60)]


def _untied(m):
    """The same cars moved a little, so that no two score the same and there is one right pick."""
    return m + np.random.default_rng(len(m)).random(m.shape) * 0.01 * np.array([2.0, 40.0, 5.0, 9000.0, 1.0])


def omnicore(c: dict) -> list:
    """For every set: which cars are on the front, then the car picked with extra weight on mass."""
    from suspension import omnicore as oc
    out = []
    for m in _fronts(c):
        pts = [dict(zip(SENSE, map(float, row))) for row in m]
        cfg = [oc.ConfigPoint(k, "s", "a", 0.3, objectives=dict(zip(SENSE, map(float, row)))) for k, row in enumerate(_untied(m))]
        out += [float(v) for v in oc.pareto_mask(pts)] + [float(oc.knee_pick(cfg, oc.MissionSpec("x", priorities={"mass": 1.0})))]
    return out


def omnicore_refs(c: dict) -> dict:
    import paretoset
    from deap import base, creator, tools
    from pymcdm.methods import WSM
    from pymcdm.normalizations import minmax_normalization
    from pymoo.util.nds.non_dominated_sorting import NonDominatedSorting
    from skcriteria import mkdm
    from skcriteria.agg.simple import WeightedSumModel
    sense, w = np.array(list(SENSE.values()), float), np.array([1.0, 1.0, 2.0, 1.0, 1.0])
    if not hasattr(creator, "FitK5"):
        creator.create("FitK5", base.Fitness, weights=tuple(sense)); creator.create("CarK5", list, fitness=creator.FitK5)
    out = {n: [] for n in ("pymoo", "DEAP", "paretoset", "scikit-criteria", "pymcdm")}
    for m in _fronts(c):
        n = len(m)
        front = NonDominatedSorting().do(-m * sense, only_non_dominated_front=True)
        out["pymoo"] += [float(k in set(front)) for k in range(n)] + [None]
        cars = []
        for k, row in enumerate(m):
            car = creator.CarK5(row); car.fitness.values = tuple(row); car.k = k
            cars.append(car)
        best = {x.k for x in tools.sortNondominated(cars, n, first_front_only=True)[0]}
        out["DEAP"] += [float(k in best) for k in range(n)] + [None]
        out["paretoset"] += [float(v) for v in paretoset.paretoset(m, sense=["max" if s > 0 else "min" for s in sense], distinct=False)] + [None]
        good = _untied(m) * sense
        unit = (good - good.min(0)) / np.ptp(good, axis=0)
        rank = WeightedSumModel().evaluate(mkdm(unit + 1e-12, [max] * 5, weights=w / w.sum()))
        out["scikit-criteria"] += [None] * n + [float(np.argmin(rank.rank_))]
        out["pymcdm"] += [None] * n + [float(np.argmax(WSM(minmax_normalization)(_untied(m), w / w.sum(), sense)))]
    return out


# ---- uncertainty -----------------------------------------------------------------------------------------------------
#: (subsystem, quantity, value, grade): a car's ledger; the relative uncertainty of each grade is KinematiK's own
LEDGER = [("chassis", "mass_kg", 62.0, "measured"), ("powertrain", "mass_kg", 74.0, "modelled"), ("suspension", "mass_kg", 41.0, "estimate"),
          ("cooling", "mass_kg", 9.0, "guess"), ("chassis", "cg_z_mm", 260.0, "modelled"), ("powertrain", "cg_z_mm", 240.0, "estimate"),
          ("suspension", "cg_z_mm", 230.0, "measured"), ("powertrain", "peak_power_kw", 70.0, "modelled"), ("electrics", "power_draw_w", 220.0, "estimate"),
          ("cooling", "power_draw_w", 90.0, "measured"), ("powertrain", "heat_reject_w", 1500.0, "estimate"), ("electrics", "heat_reject_w", 180.0, "guess"),
          ("cooling", "cooling_airflow_cms", 0.06, "modelled")]
SHARE = {"guess": 0.40, "estimate": 0.20, "modelled": 0.10, "measured": 0.03}


def proof_planner(c: dict) -> list:
    from suspension import proof_engine as pe
    q = [pe.Quantity(f"{s}.{k}", s, k, k, v, "", pe.EvidenceGrade(g)) for s, k, v, g in LEDGER]
    return [pe.analyze_objective(o, q).total_unc for o in pe.DEFAULT_OBJECTIVES]


def _car_numbers(v) -> list:
    """Mass, lap time, endurance energy and cooling margin from the thirteen numbers of LEDGER, written out."""
    mass = v[0] + v[1] + v[2] + v[3]
    cg = (v[0] * v[4] + v[1] * v[5] + v[2] * v[6]) / (v[0] + v[1] + v[2])
    return [mass, 75.0 + 0.030 * (mass - 230.0) + 0.011 * (cg - 280.0) - 0.15 * (v[7] - 60.0),
            6.0 + 0.012 * (mass - 230.0) + (v[8] + v[9]) * 25.0 / 60.0 / 1000.0, 35.0 - 25.0 * (v[10] + v[11]) / (24000.0 * v[12])]


def proof_planner_refs(c: dict) -> dict:
    import GTC
    import openturns as ot
    from uncertainties import ufloat
    val, unc = [x[2] for x in LEDGER], [x[2] * SHARE[x[3]] for x in LEDGER]
    names = [f"v{k}" for k in range(len(val))]
    exprs = _car_numbers([_Text(n) for n in names])
    ot_out = []
    for e in exprs:
        f = ot.SymbolicFunction(names, [str(e)])
        x = ot.RandomVector(ot.Normal(val, unc, ot.CorrelationMatrix(len(val))))
        ot_out.append(math.sqrt(ot.TaylorExpansionMoments(ot.CompositeRandomVector(f, x)).getCovariance()[0, 0]))
    return {"uncertainties": [y.std_dev for y in _car_numbers([ufloat(a, b) for a, b in zip(val, unc)])],
            "GTC": [float(GTC.uncertainty(y)) for y in _car_numbers([GTC.ureal(a, b) for a, b in zip(val, unc)])], "OpenTURNS": ot_out}


class _Text:
    """Writes a formula out as text, for the tools that read one."""

    def __init__(self, s):
        self.s = str(s)

    def __str__(self):
        return self.s

    def _two(op):                                                                    # noqa: N805
        return (lambda a, b: _Text(f"({a}{op}{b})")), (lambda a, b: _Text(f"({b}{op}{a})"))
    __add__, __radd__ = _two("+")
    __sub__, __rsub__ = _two("-")
    __mul__, __rmul__ = _two("*")
    __truediv__, __rtruediv__ = _two("/")


# ---- brake pad fade --------------------------------------------------------------------------------------------------
#: true onset (C), loss per C, floor, highest temperature tested (C)
FADES = [(350.0, 0.0010, 0.3, 650.0), (280.0, 0.0018, 0.3, 600.0), (300.0, 0.0025, 0.55, 700.0)]


def _fade_data(c: dict) -> list:
    rng = np.random.default_rng(c["seed"])
    out = []
    for onset, slope, floor, top in FADES:
        t = np.linspace(50.0, top, 45)
        out.append((t, np.maximum(1 - slope * np.maximum(t - onset, 0.0), floor) + rng.normal(0, 0.008, t.size)))
    return out


def pad_fade(c: dict) -> list:
    from suspension.measurement_fits import fit_fade_law
    return [f[k] for t, mu in _fade_data(c) for f in (fit_fade_law(t, mu),) for k in ("T_fade_onset_c", "fade_per_C")]


def pad_fade_refs(c: dict) -> dict:
    import lmfit
    import pwlf
    from scipy.optimize import curve_fit

    def law(t, onset, slope, floor):
        return np.maximum(1 - slope * np.maximum(t - onset, 0.0), floor)
    out = {"SciPy": [], "lmfit": [], "pwlf": []}
    for (t, mu), true in zip(_fade_data(c), FADES):
        p, _ = min((curve_fit(law, t, mu, p0=(o, 0.0015, mu.min()), diff_step=1e-3, method="trf") for o in (200.0, 300.0, 400.0)),
                   key=lambda r: np.sum((law(t, *r[0]) - mu) ** 2))
        out["SciPy"] += [float(p[0]), float(p[1])]
        r = min((lmfit.Model(law).fit(mu, t=t, onset=o, slope=0.0015, floor=float(mu.min()), method="nelder") for o in (200.0, 300.0, 400.0)),
                key=lambda r: r.chisqr)
        out["lmfit"] += [r.params["onset"].value, r.params["slope"].value]
        n = 3 if true[2] > 0.5 else 2
        fit = pwlf.PiecewiseLinFit(t, mu, seed=1)
        knots = fit.fit(n)
        out["pwlf"] += [float(knots[1]), float(-fit.calc_slopes()[1])]
    return out


# ---- the integration ledger's rules ----------------------------------------------------------------------------------
PARTS = ["aerodynamics", "brakes", "chassis", "cooling", "data-acquisition", "electrics", "powertrain", "suspension"]
FIELDS = ["mass_kg", "cg_x_mm", "cg_y_mm", "cg_z_mm", "env_x_mm", "env_y_mm", "env_z_mm", "cooling_airflow_cms", "power_draw_w", "voltage_v",
          "peak_torque_nm", "mount_load_n"]
CAR = ["target", "driver", "hv", "lv", "lv_w", "air", "design_load", "torque_limit", "box"]
#: verdict -> what the numbers mean; one column per verdict in every tool
VERDICTS = ["mass missing", "mass total 0/1 OK/2 WARN/3 FAIL", "cg 1 missing/2 known", "cg off centre", "box not declared", "boxes that don't fit",
            "air 0/1 missing/2 FAIL/3 OK", "duct note", "low voltage 0/1 OK/2 FAIL", "high voltage", "torque 0/1 missing/2 FAIL/3 OK", "mounts over",
            "mounts to confirm", "estimates"]


def _cars(c: dict) -> list:
    """300 random cars: (car numbers, 8 rows of FIELDS, carried by the suspension, estimate); a missing number is None."""
    rng = np.random.default_rng(c["seed"])
    lo = [5, 200, -60, 150, 100, 100, 100, 0.01, 20, 12, 50, 500]
    hi = [55, 1500, 60, 400, 900, 700, 700, 0.08, 260, 24, 500, 9000]
    cars = []
    for _ in range(300):
        full = rng.random() < 0.5                                                    # half the cars have most numbers
        rows = [[float(round(rng.uniform(a, b), 3)) if rng.random() < (0.93 if full else 0.6) else None for a, b in zip(lo, hi)] for _ in PARTS]
        if full and rng.random() < 0.7:
            for r in rows:
                r[:4] = [float(round(rng.uniform(a, b), 3)) for a, b in zip(lo[:4], hi[:4])]
        rows[6][9] = float(rng.choice([24.0, 380.0, 400.0, 425.0]))
        car = [230.0, float(rng.choice([0.0, 68.0])), 400.0, 24.0, 600.0, float(rng.choice([0.0, 0.25])),
               *(float(v) if rng.random() < 0.6 else None for v in (4000.0, 300.0)), 1.0 if rng.random() < 0.3 else None]
        cars.append((car, rows, [bool(v) for v in rng.random(8) < 0.4], [bool(v) for v in rng.random(8) < 0.5]))
    return cars


def ledger_rules(c: dict) -> list:
    from suspension import interfaces as it
    out = []
    for car, rows, on_susp, est in _cars(c):
        led = it.IntegrationLedger(target_mass_kg=car[0], includes_driver_kg=car[1], accumulator_voltage_v=car[2], lv_voltage_v=car[3],
                                   lv_supply_capacity_w=car[4], total_cooling_airflow_cms=car[5], upright_design_load_n=car[6],
                                   driveline_torque_limit_nm=car[7], chassis_envelope_mm=(800.0, 600.0, 600.0) if car[8] else None)
        for name, row, s, e in zip(PARTS, rows, on_susp, est):
            led.set(it.SubsystemInterface(name=name, mounts_on="suspension" if s else None, is_estimate=e, **dict(zip(FIELDS, row))))
        f = [(x.check, x.severity.name) for x in led.check_all()]

        def code(check, *levels, f=f):
            return float(next((k for k, lv in enumerate(levels, 1) if (check, lv) in f), 0))
        n = f.count
        out += [code("mass-budget", "MISSING"), code("mass-budget-total", "OK", "WARN", "FAIL"), code("cg", "MISSING", "INFO"), code("cg-lateral", "WARN"),
                code("envelope", "MISSING"), float(n(("envelope-fit", "FAIL"))), code("cooling-airflow", "MISSING", "FAIL", "OK"),
                code("aero-cooling-duct", "INFO"), code("lv-power", "OK", "FAIL"), code("hv-voltage", "WARN"), code("driveline-torque", "MISSING", "FAIL", "OK"),
                float(n(("mount-load", "FAIL"))), float(n(("mount-load", "INFO"))), code("data-provenance", "INFO")]
    return out


_SQL = """
WITH m AS (SELECT car, COUNT(mass_kg) n, SUM(mass_kg) t, SUM(mass_kg*cg_y_mm) my,
                  SUM(mass_kg IS NOT NULL AND (cg_x_mm IS NULL OR cg_y_mm IS NULL OR cg_z_mm IS NULL)) nocg FROM p GROUP BY car),
 b AS (SELECT c.car, CASE WHEN c.box=1 THEN 800 WHEN h.env_x_mm+h.env_y_mm+h.env_z_mm IS NOT NULL THEN h.env_x_mm END x,
              CASE WHEN c.box=1 THEN 600 WHEN h.env_x_mm+h.env_y_mm+h.env_z_mm IS NOT NULL THEN h.env_y_mm END y,
              CASE WHEN c.box=1 THEN 600 WHEN h.env_x_mm+h.env_y_mm+h.env_z_mm IS NOT NULL THEN h.env_z_mm END z
       FROM c JOIN p h ON h.car=c.car AND h.part='chassis'),
 a AS (SELECT c.car, MAX(c.air, COALESCE(k.cooling_airflow_cms,0)) have, (SELECT SUM(cooling_airflow_cms) FROM p WHERE car=c.car AND part<>'cooling') need
       FROM c JOIN p k ON k.car=c.car AND k.part='cooling'),
 e AS (SELECT c.car, SUM(CASE WHEN p.voltage_v IS NULL OR ABS(p.voltage_v-c.lv)<5 THEN p.power_draw_w END) w FROM c JOIN p USING(car) GROUP BY c.car),
 q AS (SELECT c.car, t.peak_torque_nm tq, COALESCE(c.torque_limit, NULLIF(s.peak_torque_nm,0)) lim, t.voltage_v v
       FROM c JOIN p t ON t.car=c.car AND t.part='powertrain' JOIN p s ON s.car=c.car AND s.part='suspension')
SELECT m.n<8,
 CASE WHEN m.n=0 THEN 0 WHEN m.t-(c.target-c.driver)>0.05*(c.target-c.driver) THEN 3 WHEN m.t>c.target-c.driver THEN 2 ELSE 1 END,
 CASE WHEN m.n=0 OR m.nocg>0 THEN 1 ELSE 2 END, COALESCE(m.n>0 AND m.nocg=0 AND ABS(m.my/m.t)>25,0),
 b.x IS NULL,
 (SELECT COUNT(*) FROM p WHERE p.car=c.car AND p.env_x_mm+p.env_y_mm+p.env_z_mm IS NOT NULL AND (p.env_x_mm>b.x OR p.env_y_mm>b.y OR p.env_z_mm>b.z)),
 CASE WHEN a.need IS NULL THEN 0 WHEN a.have<=0 THEN 1 WHEN a.need>a.have THEN 2 ELSE 3 END,
 (SELECT COUNT(*) FROM p x JOIN p y ON x.car=y.car WHERE x.car=c.car AND x.part='aerodynamics' AND x.est=1 AND y.part='cooling' AND y.env_x_mm IS NOT NULL),
 CASE WHEN e.w IS NULL THEN 0 WHEN e.w>c.lv_w THEN 2 ELSE 1 END,
 COALESCE(q.v>60 AND ABS(q.v-c.hv)>0.05*c.hv,0),
 CASE WHEN q.tq IS NULL THEN 0 WHEN q.lim IS NULL THEN 1 WHEN q.tq>q.lim THEN 2 ELSE 3 END,
 (SELECT COUNT(*) FROM p WHERE p.car=c.car AND p.susp=1 AND p.mount_load_n>c.design_load),
 (SELECT COUNT(*) FROM p WHERE p.car=c.car AND p.mount_load_n IS NOT NULL AND NOT COALESCE(p.susp=1 AND p.mount_load_n>c.design_load,0)),
 (SELECT COUNT(*)>0 FROM p WHERE p.car=c.car AND p.est=1 AND (p.known=1))
FROM c JOIN m USING(car) JOIN b USING(car) JOIN a USING(car) JOIN e USING(car) JOIN q USING(car) ORDER BY c.car"""


def _rules_sqlite(cars: list) -> list:
    db = sqlite3.connect(":memory:")
    db.execute(f"CREATE TABLE c (car, {', '.join(CAR)})"); db.execute(f"CREATE TABLE p (car, part, {', '.join(FIELDS)}, susp, est, known)")
    for k, (car, rows, on, est) in enumerate(cars):
        db.execute(f"INSERT INTO c VALUES ({','.join('?' * (len(CAR) + 1))})", [k, *car])
        db.executemany(f"INSERT INTO p VALUES ({','.join('?' * (len(FIELDS) + 5))})",
                       [[k, n, *r, int(o), int(e), int(o or any(v is not None for v in r))] for n, r, o, e in zip(PARTS, rows, on, est)])
    return [float(v) for row in db.execute(_SQL) for v in row]


def _rules_pandas(cars: list) -> list:
    import pandas as pd
    c = pd.DataFrame([x[0] for x in cars], columns=CAR, dtype=float)
    p = pd.concat([pd.DataFrame(rows, columns=FIELDS, dtype=float).assign(car=k, part=PARTS, susp=on, est=est) for k, (_, rows, on, est) in enumerate(cars)])
    g = p.groupby("car")
    one = {n: p[p.part == n].set_index("car") for n in PARTS}
    net, mass, has = c.target - c.driver, g.mass_kg.sum(), g.mass_kg.count()
    noc = p[p.mass_kg.notna() & p[["cg_x_mm", "cg_y_mm", "cg_z_mm"]].isna().any(axis=1)].groupby("car").size().reindex(c.index, fill_value=0)
    known = (has > 0) & (noc == 0)
    y = (p.mass_kg * p.cg_y_mm).groupby(p.car).sum() / mass
    env = ["env_x_mm", "env_y_mm", "env_z_mm"]
    box = one["chassis"][env].where(one["chassis"][env].notna().all(axis=1))
    box[c.box == 1] = [800.0, 600.0, 600.0]
    need = p[env].where(p[env].notna().all(axis=1))
    over = (need.to_numpy() > box.loc[p.car].to_numpy()).any(axis=1)
    air = p[p.part != "cooling"].groupby("car").cooling_airflow_cms.sum(min_count=1)
    have = np.fmax(c.air, one["cooling"].cooling_airflow_cms)
    lv = p.power_draw_w.where(p.voltage_v.isna() | ((p.voltage_v - 24.0).abs() < 5)).groupby(p.car).sum(min_count=1)
    tq, lim, v = one["powertrain"].peak_torque_nm, c.torque_limit.fillna(one["suspension"].peak_torque_nm), one["powertrain"].voltage_v
    hit = p.susp & (p.mount_load_n > c.design_load.loc[p.car].to_numpy())
    some = p[FIELDS].notna().any(axis=1) | p.susp
    cols = [has < 8, np.select([has == 0, mass - net > 0.05 * net, mass > net], [0, 3, 2], 1), np.where(known, 2, 1), known & (y.abs() > 25), box.isna().any(axis=1),
            pd.Series(over, p.car).groupby(level=0).sum(), np.select([air.isna(), have <= 0, air > have], [0, 1, 2], 3),
            one["aerodynamics"].est & one["cooling"].env_x_mm.notna(), np.select([lv.isna(), lv > c.lv_w], [0, 2], 1), (v > 60) & ((v - c.hv).abs() > 0.05 * c.hv),
            np.select([tq.isna(), lim.isna(), tq > lim], [0, 1, 2], 3), hit.groupby(p.car).sum(), (p.mount_load_n.notna() & ~hit).groupby(p.car).sum(),
            (p.est & some).groupby(p.car).any()]
    return [float(v) for v in np.column_stack([np.asarray(x, float) for x in cols]).ravel()]


def _rules_octave(cars: list) -> list:
    nan = (lambda v: "NaN" if v is None else f"{float(v):.10g}")
    car = ";".join(" ".join(map(nan, x[0])) for x in cars)
    part = ";".join(" ".join([*map(nan, r), str(int(o)), str(int(e))]) for _, rows, on, est in cars for r, o, e in zip(rows, on, est))
    code = f"C=[{car}]; P=[{part}];\n" + """
for k=1:rows(C)
 c=C(k,:); p=P(8*(k-1)+(1:8),:); o=zeros(1,14); net=c(1)-c(2); m=p(:,1); d=!isnan(m); t=sum(m(d));
 o(1)=any(!d); if any(d), o(2)=1; if t>net, o(2)=2; end; if t-net>0.05*net, o(2)=3; end; end
 ok=any(d) && !any(any(isnan(p(d,2:4)))); o(3)=1+ok; if ok, o(4)=abs(sum(m(d).*p(d,3))/t)>25; end
 box=p(3,5:7); if any(isnan(box)), box=[NaN NaN NaN]; end; if c(9)==1, box=[800 600 600]; end
 o(5)=isnan(box(1));
 for j=1:8, b=p(j,5:7); if !any(isnan(b)) && any(b>box), o(6)++; end; end
 a=p([1:3 5:8],8); a=a(!isnan(a)); have=max(c(6),p(4,8)); if !isempty(a), if have<=0, o(7)=1; elseif sum(a)>have, o(7)=2; else o(7)=3; end; end
 o(8)=p(1,14)==1 && !isnan(p(4,5));
 low=(isnan(p(:,10)) | abs(p(:,10)-c(4))<5) & !isnan(p(:,9)); if any(low), o(9)=1+(sum(p(low,9))>c(5)); end
 v=p(7,10); o(10)=v>60 && abs(v-c(3))>0.05*c(3);
 q=p(7,11); L=c(8); if isnan(L), L=p(8,11); end; if !isnan(q), if isnan(L), o(11)=1; elseif q>L, o(11)=2; else o(11)=3; end; end
 hit=p(:,13)==1 & p(:,12)>c(7); o(12)=sum(hit); o(13)=sum(!isnan(p(:,12)) & !hit);
 o(14)=any(p(:,14)==1 & (any(!isnan(p(:,1:12)),2) | p(:,13)==1));
 printf('%d ', o);
end"""
    return _octave(code)


def ledger_rules_refs(c: dict) -> dict:
    cars = _cars(c)
    return {"SQLite": _rules_sqlite(cars), "pandas": _rules_pandas(cars), "Octave": _rules_octave(cars)}
