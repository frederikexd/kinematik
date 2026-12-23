# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""Eight more features against three independent tools each. Limits: benchmarks/three_tools/limits_batch2.json,
registered before the new reference models were built.

    pip install openseespy mujoco pin fluids wntr pandapipes ht control PyNiteFEA anastruct wisdem-pyframe3dd
    python scripts/three_tools_batch2.py [results file name]        # also needs ngspice and Octave; exit 1 on any miss
"""
from __future__ import annotations

import json
import math
import re
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "scripts")]
from three_tools_benchmark import _cli, _octave, _unit                                        # noqa: E402

BENCH = ROOT / "benchmarks" / "three_tools"
REG = json.loads((BENCH / "limits_batch2.json").read_text())["checks"]


# ---- coolant pipe -----------------------------------------------------------------------------------------------------
RHO, MU, ROUGH = 983.0, 4.7e-4, 1.5e-6


def coolant_pipe(c: dict) -> list:
    from powertrain.engine import CoolantProps, PipeSegment
    return [PipeSegment(d, length, ROUGH).audit(q, CoolantProps.water())["dp_pa"] for d, length, q in c["pipes_d_length_flow"]]


def _pipe_epanet(d, length, q) -> float:
    import tempfile

    import wntr
    wn = wntr.network.WaterNetworkModel()
    wn.add_reservoir("R", base_head=10.0); wn.add_junction("J", base_demand=q, elevation=0.0)
    wn.add_pipe("P", "R", "J", length=length, diameter=d, roughness=ROUGH)
    h = wn.options.hydraulic
    h.headloss, h.inpfile_units, h.accuracy = "D-W", "LPS", 1e-7
    h.viscosity = MU / RHO / (1.1e-5 * 0.3048 ** 2)                          # relative to EPANET's own water, 1.1e-5 ft2/s
    wn.options.time.duration = 0
    with tempfile.TemporaryDirectory() as tmp:
        r = wntr.sim.EpanetSimulator(wn).run_sim(file_prefix=tmp + "/p")
    return (10.0 - float(r.node["head"]["J"].iloc[0])) * RHO * 32.2 * 0.3048  # EPANET's g is 32.2 ft/s2


def _pipe_pandapipes(d, length, q) -> float:
    import pandapipes as pp
    net = pp.create_empty_network(fluid=pp.create_constant_fluid("coolant", "liquid", density=RHO, viscosity=MU,
                                                                 heat_capacity=4185.0, molar_mass=18.0, compressibility=1.0))
    a, b = (pp.create_junction(net, pn_bar=2.0, tfluid_k=333.15) for _ in range(2))
    pp.create_ext_grid(net, a, p_bar=2.0, t_k=333.15)
    pp.create_sink(net, b, mdot_kg_per_s=RHO * q)
    pp.create_pipe_from_parameters(net, a, b, length_km=length / 1e3, inner_diameter_mm=d * 1e3, k_mm=ROUGH * 1e3)
    pp.pipeflow(net, friction_model="colebrook", tol_p=1e-10, tol_m=1e-10, max_iter_hyd=200, max_iter_colebrook=200)
    return float(net.res_junction.p_bar[a] - net.res_junction.p_bar[b]) * 1e5


def coolant_pipe_refs(c: dict) -> dict:
    import fluids
    out = {"fluids": [], "EPANET": [], "pandapipes": []}
    for d, length, q in c["pipes_d_length_flow"]:
        v = q / (math.pi * d ** 2 / 4)
        f = fluids.friction_factor(Re=RHO * v * d / MU, eD=ROUGH / d, Method="Colebrook")
        out["fluids"].append(f * length / d * 0.5 * RHO * v * v)
        out["EPANET"].append(_pipe_epanet(d, length, q))
        out["pandapipes"].append(_pipe_pandapipes(d, length, q))
    return out


# ---- radiator ---------------------------------------------------------------------------------------------------------
def radiator_effectiveness(c: dict) -> list:
    from suspension.cooling import crossflow_effectiveness
    return [crossflow_effectiveness(n, r) for n in c["ntu"] for r in c["cr"]]


def radiator_effectiveness_refs(c: dict) -> dict:
    import ht
    from radiator_benchmark import _fd
    pts = [(n, r) for n in c["ntu"] for r in c["cr"]]
    # Octave: dT(x, y) = e^-(x+y) I0(2 sqrt(xy)) over the core, integrated; besseli(..., 1) is e^-z I0(z)
    octv = _octave("P=[" + ";".join(f"{n} {r}" for n, r in pts) + """];
for k=1:rows(P) N=P(k,1); M=P(k,1)*P(k,2);
 f=@(x,y) exp(-(sqrt(x)-sqrt(y)).^2).*besseli(0,2*sqrt(x.*y),1); printf('%.12g\\n', dblquad(f,0,N,0,M,1e-9)/M); end""")
    return {"finite difference": [_fd(n, r, "both_unmixed", 200) for n, r in pts],
            "ht": [ht.effectiveness_from_NTU(n, r, subtype="crossflow") for n, r in pts], "Octave": octv}


# ---- load transfer: two rigid-body codes ------------------------------------------------------------------------------
def load_transfer(_c: dict) -> list:
    import load_transfer_benchmark as lt
    return [lt.kinematik(c)[q] for c in lt.REG["cases"].values() for q in lt.REG["quantities"]]


def _car_points(c: dict) -> dict:
    a, length = c["wheelbase_mm"] * (1 - c["weight_dist_front"]), c["wheelbase_mm"]
    tf, tr = c["track_front_mm"] / 2, c["track_rear_mm"] / 2
    return {k: np.array(v, float) for k, v in {
        "cg": (a, 0, c["cg_height_mm"]), "rcf": (0, 0, c["rc_front_mm"]), "rcr": (length, 0, c["rc_rear_mm"]),
        "fl": (0, -tf, 0), "fr": (0, tf, 0), "rl": (length, -tr, 0), "rr": (length, tr, 0)}.items()}


def _jac_mujoco(p: dict) -> dict:
    """Front axle (free) - sprung body (rolls about x at the front roll centre) - rear axle (rolls at the rear one)."""
    import mujoco

    def s(v):
        return " ".join(f"{x:.12g}" for x in v)
    inert, roll = '<inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/>', '<joint type="hinge" axis="1 0 0"/>'

    def sites(names, at):
        return "".join(f'<site name="{n}" pos="{s(p[n] - at)}"/>' for n in names)
    m = mujoco.MjModel.from_xml_string(f"""<mujoco><worldbody><body pos="{s(p['rcf'])}"><freejoint/>{inert}
      {sites(("fl", "fr"), p['rcf'])}<body>{roll}{inert}{sites(("cg",), p['rcf'])}
      <body pos="{s(p['rcr'] - p['rcf'])}">{roll}{inert}{sites(("rl", "rr"), p['rcr'])}</body></body></body></worldbody></mujoco>""")
    d = mujoco.MjData(m); mujoco.mj_forward(m, d)
    out = {}
    for n in ("cg", "fl", "fr", "rl", "rr"):
        out[n] = np.zeros((3, m.nv)); mujoco.mj_jacSite(m, d, out[n], None, m.site(n).id)
    return out


def _jac_pinocchio(p: dict) -> dict:
    import pinocchio as pin
    m = pin.Model()
    front = m.addJoint(0, pin.JointModelFreeFlyer(), pin.SE3(np.eye(3), p["rcf"]), "front")
    body = m.addJoint(front, pin.JointModelRX(), pin.SE3.Identity(), "body")
    rear = m.addJoint(body, pin.JointModelRX(), pin.SE3(np.eye(3), p["rcr"] - p["rcf"]), "rear")
    for n, j, at in (("fl", front, "rcf"), ("fr", front, "rcf"), ("cg", body, "rcf"), ("rl", rear, "rcr"), ("rr", rear, "rcr")):
        m.addFrame(pin.Frame(n, j, 0, pin.SE3(np.eye(3), p[n] - p[at]), pin.FrameType.OP_FRAME))
    d = m.createData()
    pin.computeJointJacobians(m, d, pin.neutral(m)); pin.updateFramePlacements(m, d)
    return {n: pin.getFrameJacobian(m, d, m.getFrameId(n), pin.ReferenceFrame.LOCAL_WORLD_ALIGNED)[:3]
            for n in ("cg", "fl", "fr", "rl", "rr")}


def _equilibrium(jac: dict, c: dict) -> list:
    """Virtual work: springs balance the CG load and the ground reactions, with the patches on the ground."""
    K = np.zeros((8, 8))
    K[6, 6], K[7, 7] = (c[k] * 1000 * 180 / math.pi for k in ("k_front_Nm_deg", "k_rear_Nm_deg"))
    held = np.vstack([jac["fl"][2], jac["fr"][2], jac["rl"][2], jac["rr"][2], jac["fr"][1], jac["rr"][1], jac["fl"][0]])
    mg = c["mass_kg"] * 9.81
    kkt = np.block([[K, -held.T], [held, np.zeros((7, 7))]])
    x = np.linalg.solve(kkt, np.r_[jac["cg"].T @ [0.0, mg * c["lateral_g"], -mg], np.zeros(7)])
    return [*map(float, x[8:12]), -math.degrees(x[6])]


def load_transfer_refs(_c: dict) -> dict:
    import load_transfer_benchmark as lt
    cases = list(lt.REG["cases"].values())
    ops = [lt.opensees(c) for c in cases]
    return {"OpenSees": [o[q] for o in ops for q in lt.REG["quantities"]],
            "MuJoCo": [v for c in cases for v in _equilibrium(_jac_mujoco(_car_points(c)), c)],
            "Pinocchio": [v for c in cases for v in _equilibrium(_jac_pinocchio(_car_points(c)), c)]}


# ---- pedal box --------------------------------------------------------------------------------------------------------
def pedal_box(_c: dict) -> list:
    import pedal_box_benchmark as pb
    from suspension.pedal_box import CircuitSpec, balance_bar_bias
    out = []
    for c in pb.REG["cases"].values():
        r = balance_bar_bias(pedal_force_N=c["pedal_force_N"], pedal_ratio=c["pedal_ratio"],
                             front=CircuitSpec(mc_bore_mm=c["mc_front_mm"], caliper_piston_dia_mm=25.4),
                             rear=CircuitSpec(mc_bore_mm=c["mc_rear_mm"], caliper_piston_dia_mm=25.4),
                             bar_length_mm=c["bar_length_mm"], bar_offset_mm=c["bar_offset_mm"])
        out += [r.force_front_N, r.force_rear_N]
    return out


def pedal_box_refs(_c: dict) -> dict:
    import pedal_box_benchmark as pb
    from anastruct import SystemElements
    from Pynite import FEModel3D
    out = {"OpenSees": [], "PyNite": [], "anaStruct": []}
    for c in pb.REG["cases"].values():
        out["OpenSees"] += pb.opensees(c)
        length, x, f = c["bar_length_mm"], c["bar_length_mm"] / 2 - c["bar_offset_mm"], c["pedal_force_N"] * c["pedal_ratio"]
        m = FEModel3D()
        m.add_material("s", 200000.0, 77000.0, 0.3, 0.0); m.add_section("b", 100.0, 1000.0, 1000.0, 1000.0)
        m.add_node("F", 0, 0, 0); m.add_node("P", x, 0, 0); m.add_node("R", length, 0, 0)
        m.add_member("a", "F", "P", "s", "b"); m.add_member("c", "P", "R", "s", "b")
        m.def_support("F", False, True, True, True, False, False); m.def_support("R", True, True, True, False, False, False)
        m.add_node_load("P", "FY", -f); m.analyze_linear()
        out["PyNite"] += [m.nodes[n].RxnFY["Combo 1"] for n in "FR"]
        a = SystemElements(EA=2e7, EI=2e8)
        a.add_element([[0, 0], [x, 0]]); a.add_element([[x, 0], [length, 0]])
        a.add_support_roll(1); a.add_support_hinged(3); a.point_load(2, Fy=-f); a.solve()
        out["anaStruct"] += [abs(float(a.get_node_results_system(n)["Fy"])) for n in (1, 3)]
    return out


# ---- frame ------------------------------------------------------------------------------------------------------------
def frame(_c: dict) -> list:
    import frame_torsion_opensees_benchmark as ft
    return list(map(float, ft.solve_kinematik()[0].values()))


def _tubes():
    import frame_torsion_opensees_benchmark as ft
    pts, tubes = ft.frame_points()
    names = list(pts)
    secs = {(od, w): (math.pi / 4 * (od ** 2 - (od - 2 * w) ** 2), math.pi / 64 * (od ** 4 - (od - 2 * w) ** 4))
            for *_e, (od, w) in tubes}
    floor = ("mid_loL", "mid_loR", "mh_loL", "mh_loR")
    loads = {"torsion": {"fmR": ft.F, "fmL": -ft.F}, "bending": dict.fromkeys(floor, -ft.F), "mount": {"fmR": ft.F}}
    return ft, pts, tubes, names, secs, loads


def _frame_quantities(ft, pts, uy: dict) -> list:
    """The same three quantities from the vertical displacement at the named nodes."""
    arm = pts["fmR"][0] - pts["fmL"][0]
    theta = math.degrees(math.atan2(uy["torsion"]["fmR"] - uy["torsion"]["fmL"], arm))
    return [ft.F * arm / 1000 / theta, max(abs(v) for v in uy["bending"].values()), ft.F / uy["mount"]["fmR"]]


def frame_refs(_c: dict) -> dict:
    from pyframe3dd.pyframe3dd import ElementData, Frame, NodeData, Options, ReactionData, StaticLoadCase
    from Pynite import FEModel3D
    ft, pts, tubes, names, secs, loads = _tubes()
    E, G = 205000.0, 79500.0
    m = FEModel3D(); m.add_material("s", E, G, 0.29, 0.0)
    for (od, w), (area, i) in secs.items():
        m.add_section(f"{od}x{w}", area, i, i, 2 * i)
    for n, p in pts.items():
        m.add_node(n, *map(float, p))
    for k, (a, b, (od, w)) in enumerate(tubes):
        m.add_member(f"t{k}", a, b, "s", f"{od}x{w}")
    for n in ("rmL", "rmR"):
        m.def_support(n, *[True] * 6)
    for case, ld in loads.items():
        for n, f in ld.items():
            m.add_node_load(n, "FY", f, case=case)
        m.add_load_combo(case, {case: 1.0})
    m.analyze_linear()
    pyn = {case: {n: m.nodes[n].DY[case] for n in names} for case in loads}
    # Frame3DD: mm, N; shear and geometric stiffness off, as in the other models
    n = len(names)
    xyz = np.array([pts[k] for k in names], float).T
    nodes = NodeData(np.arange(1, n + 1), *xyz, np.zeros(n))
    held = np.array([names.index("rmL") + 1, names.index("rmR") + 1])
    react = ReactionData(held, *[np.ones(2)] * 6, 1)
    area, inertia = (np.array([secs[s][k] for *_e, s in tubes]) for k in (0, 1))
    one = np.ones(len(tubes))
    el = ElementData(np.arange(1, len(tubes) + 1), *(np.array([names.index(t[k]) + 1 for t in tubes]) for k in (0, 1)),
                     area, area / 2, area / 2, 2 * inertia, inertia, inertia, E * one, G * one, 0 * one, 7.85e-9 * one)
    fr = Frame(nodes, react, el, Options(False, False, -1))
    for ld in loads.values():
        lc = StaticLoadCase(0.0, 0.0, 0.0)
        ids, z = np.array([names.index(k) + 1 for k in ld]), np.zeros(len(ld))
        lc.changePointLoads(ids, z, np.array(list(ld.values())), z, z, z, z)
        fr.addLoadCase(lc)
    disp = fr.run()[0]
    f3 = {case: dict(zip(names, map(float, disp.dy[k]))) for k, case in enumerate(loads)}
    ops = json.loads((ROOT / "benchmarks" / "frame_torsion_opensees" / "results.json").read_text())["rows"]
    return {"OpenSees": [r["opensees"] for r in ops.values()], "PyNite": _frame_quantities(ft, pts, pyn),
            "Frame3DD": _frame_quantities(ft, pts, f3)}


# ---- compliance steer -------------------------------------------------------------------------------------------------
QUANT = ("compliance_toe_deg", "compliance_camber_deg", "contact_patch_lateral_mm")


def compliance_steer(_c: dict) -> list:
    import compliance_benchmark as cb
    return [cb.kinematik(d)[q] for d in cb.CASES.values() for q in QUANT]


def _upright_pinocchio(cb, case: dict) -> list:
    """The upright as one free body; links are springs along their axes, the damper a rigid distance constraint."""
    import pinocchio as pin
    p, m = cb._points(), pin.Model()
    wc = p["wheel_center"]
    j = m.addJoint(0, pin.JointModelFreeFlyer(), pin.SE3(np.eye(3), wc), "upright")
    for n in {o for o, _ in cb.ENDS.values()} | {"contact_patch", "wheel_center"}:
        m.addFrame(pin.Frame(n, j, 0, pin.SE3(np.eye(3), p[n] - wc), pin.FrameType.OP_FRAME))
    d = m.createData(); pin.computeJointJacobians(m, d, pin.neutral(m)); pin.updateFramePlacements(m, d)

    def jac(n):
        return pin.getFrameJacobian(m, d, m.getFrameId(n), pin.ReferenceFrame.LOCAL_WORLD_ALIGNED)
    K, rod = np.zeros((6, 6)), None
    for name, (o, i) in cb.ENDS.items():
        row = _unit(p[i] - p[o]) @ jac(o)[:3]
        if name in cb.K:
            K += cb.K[name] * np.outer(row, row)
        else:
            rod = row
    f = jac("contact_patch").T @ [case["Fx"], case["Fy"], case["Fz"], 0, 0, case.get("Mz", 0.0)]
    f = f + jac("wheel_center").T @ [case.get("Fx_wc", 0.0), 0, 0, 0, 0, 0]
    u = np.linalg.solve(np.block([[K, rod[:, None]], [rod[None], np.zeros((1, 1))]]), np.r_[f, 0.0])[:6]
    r = cb._result(cb._rot(u[3:]), u[:3], p, wc)
    return [r[q] for q in QUANT]


def _upright_pynite(cb, case: dict) -> list:
    from Pynite import FEModel3D
    p, m = cb._points(), FEModel3D()
    m.add_material("s", 1.0, 1.0, 0.3, 0.0); m.add_section("stiff", 1e11, 1e14, 1e14, 1e14)
    outer = sorted({o for o, _ in cb.ENDS.values()} | {"contact_patch"})
    for n in ["wheel_center", *outer]:
        m.add_node(n, *map(float, p[n]))
    for n in outer:
        m.add_member("w_" + n, "wheel_center", n, "s", "stiff")
    for name, (o, i) in cb.ENDS.items():
        m.add_node("in_" + name, *map(float, p[i])); m.def_support("in_" + name, *[True] * 6)
        m.add_section(name, cb.K.get(name, cb.RIGID) * float(np.linalg.norm(p[i] - p[o])), 1.0, 1.0, 1.0)
        m.add_member(name, "in_" + name, o, "s", name)
        m.def_releases(name, Ryi=True, Rzi=True, Rxj=True, Ryj=True, Rzj=True)
    for q, d in (("Fx", "FX"), ("Fy", "FY"), ("Fz", "FZ"), ("Mz", "MZ")):
        m.add_node_load("contact_patch", d, case.get(q, 0.0))
    m.add_node_load("wheel_center", "FX", case.get("Fx_wc", 0.0))
    m.analyze_linear()
    n = m.nodes["wheel_center"]
    r = cb._result(cb._rot(np.array([getattr(n, k)["Combo 1"] for k in ("RX", "RY", "RZ")])),
                   [getattr(n, k)["Combo 1"] for k in ("DX", "DY", "DZ")], p, p["wheel_center"])
    return [r[q] for q in QUANT]


def compliance_steer_refs(_c: dict) -> dict:
    import compliance_benchmark as cb
    d = list(cb.CASES.values())
    return {"independent": [cb.independent(x)[q] for x in d for q in QUANT],
            "OpenSees": [cb.opensees(x)[q] for x in d for q in QUANT],
            "PyNite": [v for x in d for v in _upright_pynite(cb, x)], "Pinocchio": [v for x in d for v in _upright_pinocchio(cb, x)]}


# ---- precharge --------------------------------------------------------------------------------------------------------
VP, CAP, RP = 400.0, 500e-6, 1000.0


def precharge(c: dict) -> list:
    from suspension.tractive_system import PrechargeCircuit, simulate_precharge
    tr = simulate_precharge(PrechargeCircuit(VP, CAP, RP), t_end_s=2.0, n=2001)
    return [float(np.interp(t, tr.time_s, tr.v_cap_v)) for t in c["times_s"]]


def precharge_refs(c: dict) -> dict:
    import control
    ts = c["times_s"]
    meas = "\n".join(f".meas tran v{k} find v(c) at={t - 1e-9:.12g}" for k, t in enumerate(ts))
    net = f"precharge\nV1 a 0 {VP}\nR1 a c {RP}\nC1 c 0 {CAP} ic=0\n.tran 0.2m 2.001 0 0.2m uic\n{meas}\n.end\n"
    txt = _cli(["ngspice", "-b", "n.cir"], {"n.cir": net})
    grid = np.linspace(0, 2, 2001)
    v = control.forced_response(control.tf([1], [RP * CAP, 1]), grid, np.full(2001, VP)).outputs
    octv = _octave(f"o=odeset('RelTol',1e-9,'AbsTol',1e-9); [t,v]=ode45(@(t,v)({VP}-v)/{RP * CAP},[0 {' '.join(map(str, ts))}],0,o);"
                   "printf('%.12g\\n',v(2:end));")
    return {"ngspice": [float(re.search(rf"^v{k}\s*=\s*(\S+)", txt, re.M).group(1)) for k in range(len(ts))],
            "python-control": [float(np.interp(t, grid, v)) for t in ts], "Octave": octv}


# ---- braking in a turn ------------------------------------------------------------------------------------------------
class _TanhTyre:
    """The check's tyre, SAE-signed as KinematiK expects."""

    def fy(self, alpha, fz):
        return -1.6 * fz * math.tanh(12.0 * alpha)


def brake_in_turn(c: dict) -> list:
    from suspension.brake_in_turn import TwoTrack, simulate
    out = []
    for kw in c["cars"].values():
        h = simulate(TwoTrack(tire=_TanhTyre(), **kw), speed_ms=c["speed_ms"], steer_deg=c["steer_deg"], brake_g=c["brake_g"])
        out += [float(np.interp(t, h["t"], h[q])) for q in ("r", "u", "v") for t in c["times_s"]]
    return out


M_, A_, B_, TF, TR, H_, IZ, SIG, MUX, BIAS, G_ = 300.0, 0.8476, 0.7824, 1.20, 1.18, 0.28, 198.948672, 0.47, 1.6, 0.65, 9.80665


def _wheel_forces(c, kw, t, u, v, r, fy):
    """Written from the module's documented equations: body force X, Y, yaw moment N and the lateral-force build-up."""
    steer = math.radians(c["steer_deg"]) * min(t / 0.4, 1)
    brake = c["brake_g"] * M_ * G_ * min(max(t - 2.5, 0) / 0.15, 1)
    x, y = np.array([A_, A_, -B_, -B_]), np.array([TF, -TF, TR, -TR]) / 2
    fx = -brake / 2 * np.array([BIAS, BIAS, 1 - BIAS, 1 - BIAS])
    side = np.sign(y)
    cy = np.repeat([kw.get("cy_f", 0.0), kw.get("cy_r", 0.0)], 2)
    cx = np.repeat([kw.get("cx_f", 0.0), kw.get("cx_r", 0.0)], 2)
    ang = np.array([steer, steer, 0, 0]) + side * (cy * fy * side - cx * fx)
    X, Y = fx * np.cos(ang) - fy * np.sin(ang), fx * np.sin(ang) + fy * np.cos(ang)
    ax, ay = X.sum() / M_, Y.sum() / M_
    fz = M_ * G_ / 2 / (A_ + B_) * np.array([B_, B_, A_, A_]) - M_ * ax * H_ / 2 / (A_ + B_) * np.array([1, 1, -1, -1])
    fz = np.maximum(fz - side * 0.5 * M_ * ay * H_ / np.array([TF, TF, TR, TR]), 1.0)
    vx, vy = u - r * y, v + r * x
    want = 1.6 * fz * np.tanh(12 * (ang - np.arctan2(vy, vx))) * np.sqrt(1 - np.minimum(np.abs(fx) / (MUX * fz), 1) ** 2)
    return X.sum(), Y.sum(), float((x * Y - y * X).sum()), (want - fy) * vx / SIG


def _turn_mujoco(c, kw) -> list:
    import mujoco
    m = mujoco.MjModel.from_xml_string(f"""<mujoco><option gravity="0 0 0" timestep="1e-4"/><worldbody><body>
      <joint type="slide" axis="1 0 0"/><joint type="slide" axis="0 1 0"/><joint type="hinge" axis="0 0 1"/>
      <inertial pos="0 0 0" mass="{M_}" diaginertia="{IZ} {IZ} {IZ}"/></body></worldbody></mujoco>""")
    d = mujoco.MjData(m); d.qvel[0] = c["speed_ms"]
    fy, rows = np.zeros(4), {}
    for k in range(int(round(4.0 / 1e-4)) + 1):
        psi, r = float(d.qpos[2]), float(d.qvel[2])
        co, si = math.cos(psi), math.sin(psi)
        u, v = co * d.qvel[0] + si * d.qvel[1], -si * d.qvel[0] + co * d.qvel[1]
        for t in c["times_s"]:
            if k == round(t / 1e-4):
                rows[t] = r, float(u), float(v)
        X, Y, N, dfy = _wheel_forces(c, kw, k * 1e-4, u, v, r, fy)
        d.qfrc_applied[:] = co * X - si * Y, si * X + co * Y, N
        mujoco.mj_step(m, d)
        fy = fy + 1e-4 * dfy
    return [rows[t][q] for q in range(3) for t in c["times_s"]]


def _turn_pinocchio(c, kw) -> list:
    import pinocchio as pin
    from scipy.integrate import solve_ivp
    m = pin.Model()
    j = m.addJoint(0, pin.JointModelPlanar(), pin.SE3.Identity(), "car")
    m.appendBodyToJoint(j, pin.Inertia(M_, np.zeros(3), np.eye(3) * IZ), pin.SE3.Identity())
    m.gravity.setZero()
    d, q = m.createData(), pin.neutral(m)                       # the planar joint's velocity is in the body frame

    def rate(t, s):
        X, Y, N, dfy = _wheel_forces(c, kw, t, *s[:3], s[3:])
        return np.r_[pin.aba(m, d, q, s[:3], np.array([X, Y, N])), dfy]
    s = solve_ivp(rate, (0, 4), np.r_[c["speed_ms"], np.zeros(6)], t_eval=c["times_s"], rtol=1e-8, atol=1e-8, max_step=0.01).y
    return [*map(float, s[2]), *map(float, s[0]), *map(float, s[1])]


def _turn_octave(c, kw) -> list:
    g = [kw.get(k, 0.0) for k in ("cy_f", "cy_r", "cx_f", "cx_r")]
    return _octave(f"""1;
function d=car(t,s)
 m={M_};a={A_};b={B_};h={H_};L=a+b;tw=[{TF};{TF};{TR};{TR}];sg=[1;-1;1;-1];xw=[a;a;-b;-b];yw=sg.*tw/2;
 st={math.radians(c['steer_deg'])}*min(t/0.4,1); Fb={c['brake_g'] * M_ * G_}*min(max(t-2.5,0)/0.15,1);
 fb=Fb/2*[{BIAS};{BIAS};{1 - BIAS};{1 - BIAS}]; u=s(1);v=s(2);r=s(3);f=s(4:7);
 dl=[st;st;0;0]+[{g[0]};{g[0]};{g[1]};{g[1]}].*f+sg.*[{g[2]};{g[2]};{g[3]};{g[3]}].*fb;
 X=-fb.*cos(dl)-f.*sin(dl); Y=-fb.*sin(dl)+f.*cos(dl);
 Fz=m*{G_}*[b;b;a;a]/(2*L)-sum(X)*h/(2*L)*[1;1;-1;-1]-sg.*(sum(Y)*h/2)./tw; Fz=max(Fz,1);
 al=dl-atan2(v+r*xw,u-r*yw);
 ft=1.6*Fz.*tanh(12*al).*sqrt(1-min(fb./({MUX}*Fz),1).^2);
 d=[sum(X)/m+r*v; sum(Y)/m-r*u; sum(xw.*Y-yw.*X)/{IZ}; (ft-f).*(u-r*yw)/{SIG}];
end
o=odeset('RelTol',1e-8,'AbsTol',1e-8,'MaxStep',0.01); [t,s]=ode45(@car,[0 {' '.join(map(str, c['times_s']))}],[{c['speed_ms']};zeros(6,1)],o);
printf('%.12g\\n',s(2:end,3),s(2:end,1),s(2:end,2));""")


def brake_in_turn_refs(c: dict) -> dict:
    return {n: [v for kw in c["cars"].values() for v in f(c, kw)]
            for n, f in (("MuJoCo", _turn_mujoco), ("Pinocchio", _turn_pinocchio), ("Octave", _turn_octave))}


# ---- scoring ----------------------------------------------------------------------------------------------------------
def _worst(name: str, c: dict, k, r) -> dict:
    k, r = np.asarray(k, float), np.asarray(r, float)
    if k.shape != r.shape:
        raise RuntimeError(f"{name}: {k.shape} values against {r.shape}")
    d = np.abs(k - r)
    if name == "load_transfer":
        roll = np.arange(len(k)) % 5 == 4
        return {"worst_N": float(d[~roll].max()), "worst_deg": float(d[roll].max()),
                "passes": bool(d[~roll].max() <= c["limit_wheel_load_N"] and d[roll].max() <= c["limit_roll_deg"])}
    if name == "compliance_steer":
        patch = np.arange(len(k)) % 3 == 2
        ok = (d <= np.where(patch, c["limit_patch_mm"], c["limit_angle_deg"])) | (d <= c["limit_rel"] * np.abs(r))
        return {"worst_deg": float(d[~patch].max()), "worst_mm": float(d[patch].max()), "passes": bool(ok.all())}
    if name == "brake_in_turn":
        slip = np.arange(len(k)) % 15 >= 10
        rel = float((d[~slip] / np.abs(r[~slip])).max())
        return {"worst_rel": rel, "worst_lateral_ms": float(d[slip].max()),
                "passes": bool(rel <= c["limit_rel"] and d[slip].max() <= c["limit_lateral_speed_ms"])}
    rel = float(np.max(d / np.abs(r)))
    return {"worst_rel": rel, "passes": bool(rel <= c["limit_rel"])}


def run(names=None) -> dict:
    out = {}
    for name in names or REG:
        c, here = REG[name], globals()
        k, refs = here[name](c), here[name + "_refs"](c)
        out[name] = {"kinematik": k, "references": refs, "scores": {t: _worst(name, c, k, v) for t, v in refs.items()}}
        out[name]["passes"] = all(s["passes"] for s in out[name]["scores"].values()) and len(refs) >= 3
    return out


if __name__ == "__main__":
    res = run()
    (BENCH / (sys.argv[1] if len(sys.argv) > 1 else "results_batch2.json")).write_text(json.dumps(res, indent=1) + "\n")
    for name, r in res.items():
        for tool, s in r["scores"].items():
            nums = "  ".join(f"{k} {v:.2e}" for k, v in s.items() if k != "passes")
            print(f"{name:24s} {tool:18s} {'PASS' if s['passes'] else 'MISS'}  {nums}")
    sys.exit(0 if all(r["passes"] for r in res.values()) else 1)
