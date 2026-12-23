# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""Nine features against three independent tools each. Limits: benchmarks/three_tools/limits.json, registered before the
run. The reference models share no code with KinematiK; they start from the same inputs.

    pip install openseespy mujoco pin CoolProp cantera fluids control scikit-fem      # and ngspice, CalculiX, Octave
    python scripts/three_tools_benchmark.py [results file name]                       # exit 1 on any miss
"""
from __future__ import annotations

import json
import math
import re
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "scripts")]
BENCH = ROOT / "benchmarks" / "three_tools"
REG = json.loads((BENCH / "limits.json").read_text())["checks"]


def _cli(cmd: list, files: dict, read: str | None = None) -> str:
    """Run a command-line tool in a fresh folder holding the files; its output, or the file it wrote."""
    with tempfile.TemporaryDirectory() as d:
        for name, text in files.items():
            (Path(d) / name).write_text(text)
        p = subprocess.run(cmd, cwd=d, capture_output=True, text=True, timeout=300)
        out = (Path(d) / read).read_text() if read else p.stdout
    if not out.strip():
        raise RuntimeError(f"{cmd[0]} gave no output: {p.stderr[-400:]}")
    return out


def _octave(code: str) -> list:
    return [float(v) for v in _cli(["octave", "--no-gui", "--quiet", "run.m"], {"run.m": code}).split()]


# ---- air viscosity ----------------------------------------------------------------------------------------------------
def air_viscosity(c: dict) -> tuple:
    from suspension.aero.scale_model import air_kinematic_viscosity
    return [air_kinematic_viscosity(t) for t in c["temps_c"]]


def air_viscosity_refs(c: dict) -> dict:
    import cantera as ct
    from CoolProp.CoolProp import PropsSI
    from fluids import ATMOSPHERE_1976
    p, out = 101325.0, {"CoolProp": [], "Cantera": [], "fluids": []}
    gas = ct.Solution("air.yaml")
    for t in (t + 273.15 for t in c["temps_c"]):
        out["CoolProp"].append(PropsSI("V", "T", t, "P", p, "Air") / PropsSI("D", "T", t, "P", p, "Air"))
        gas.TP = t, p
        out["Cantera"].append(gas.viscosity / gas.density_mass)
        out["fluids"].append(ATMOSPHERE_1976.viscosity(t) / ATMOSPHERE_1976.density(t, p))
    return out


# ---- compressible flow ------------------------------------------------------------------------------------------------
AREA, P0, T0 = math.pi * 0.020 ** 2 / 4, 101325.0, 298.0


def compressible_flow(c: dict) -> list:
    from suspension.throttle_dynamics import compressible_mass_flow
    return [compressible_mass_flow(AREA, P0, r * P0, T_up_K=T0, Cd=1.0) for r in c["pressure_ratios"]]


def compressible_flow_refs(c: dict) -> dict:
    import cantera as ct
    import fluids
    from CoolProp.CoolProp import PropsSI
    h0, s0 = (PropsSI(k, "T", T0, "P", P0, "Air") for k in "HS")
    gas = ct.Solution("air.yaml")
    gas.TP = T0, P0
    hc, sc = gas.enthalpy_mass, gas.entropy_mass

    def g_coolprop(r):
        return PropsSI("D", "P", r * P0, "S", s0, "Air") * math.sqrt(2 * (h0 - PropsSI("H", "P", r * P0, "S", s0, "Air")))

    def g_cantera(r):
        gas.SP = sc, r * P0
        return gas.density_mass * math.sqrt(2 * max(hc - gas.enthalpy_mass, 0.0))

    def g_fluids(r):
        r = max(r, fluids.P_critical_flow(P0, 1.4) / P0)
        t = fluids.isentropic_T_rise_compression(T0, P0, r * P0, 1.4)
        return r * P0 / (287.05 * t) * math.sqrt(2 * 1.4 / 0.4 * 287.05 * (T0 - t))

    peak = np.linspace(0.45, 0.6, 601)
    out = {}
    for name, g in (("CoolProp", g_coolprop), ("Cantera", g_cantera)):
        flux = [g(r) for r in peak]
        r_star = peak[int(np.argmax(flux))]                 # the throat chokes where the mass flux peaks
        out[name] = [AREA * g(max(r, r_star)) for r in c["pressure_ratios"]]
    out["fluids"] = [AREA * g_fluids(r) for r in c["pressure_ratios"]]
    return out


# ---- flexure ----------------------------------------------------------------------------------------------------------
BL, BB, BT = 60.0, 20.0, 1.0                                 # blade length, width, thickness, mm


def flexure_large_deflection(c: dict) -> list:
    from suspension.flex import MATERIALS
    from suspension.flexgen import BladeSection, FlexureBlade, PRBChain
    mat = next(iter(MATERIALS.values()))
    chain = PRBChain(FlexureBlade(BL, BladeSection(BB, BT), mat, boundary="fixed-free"))
    ei = chain.k[0] * BL / chain.blade.n_seg                 # N mm^2, the stiffness the chain itself uses
    return [abs(chain.solve(fy_n=a * ei / BL ** 2).tip_dy_mm) / BL for a in c["alpha_PL2_over_EI"]]


def _flexure_opensees(alpha: float) -> float:
    import openseespy.opensees as ops
    n, ei = 60, 200000.0 * BB * BT ** 3 / 12
    ops.wipe(); ops.model("basic", "-ndm", 2, "-ndf", 3)
    for i in range(n + 1):
        ops.node(i, BL * i / n, 0.0)
    ops.fix(0, 1, 1, 1)
    ops.geomTransf("Corotational", 1)
    for i in range(n):
        ops.element("elasticBeamColumn", i + 1, i, i + 1, 1e4, 200000.0, BB * BT ** 3 / 12, 1)
    ops.timeSeries("Linear", 1); ops.pattern("Plain", 1, 1); ops.load(n, 0.0, alpha * ei / BL ** 2, 0.0)
    ops.constraints("Plain"); ops.numberer("RCM"); ops.system("FullGeneral"); ops.test("NormDispIncr", 1e-9, 100)
    ops.algorithm("Newton"); ops.integrator("LoadControl", 0.02); ops.analysis("Static")
    if ops.analyze(50) != 0:
        raise RuntimeError("OpenSees: flexure did not converge")
    d = ops.nodeDisp(n, 2); ops.wipe()
    return d / BL


def _flexure_calculix(alpha: float) -> float:
    """Plane-stress quadratic elements, large displacement, Poisson's ratio 0 so the clamp adds no stiffness."""
    nx, ny = 120, 2
    ids, nodes, elems = {}, [], []
    for i in range(2 * nx + 1):
        for j in range(2 * ny + 1):
            if i % 2 and j % 2:
                continue
            ids[i, j] = len(ids) + 1
            nodes.append(f"{ids[i, j]}, {BL * i / (2 * nx):.9f}, {BT * j / (2 * ny) - BT / 2:.9f}, 0")
    for i in range(0, 2 * nx, 2):
        for j in range(0, 2 * ny, 2):
            corner = [(i, j), (i + 2, j), (i + 2, j + 2), (i, j + 2), (i + 1, j), (i + 2, j + 1), (i + 1, j + 2), (i, j + 1)]
            elems.append(f"{len(elems) + 1}, " + ", ".join(str(ids[c]) for c in corner))
    p = alpha * 200000.0 * BB * BT ** 3 / 12 / BL ** 2
    tip = [ids[2 * nx, j] for j in range(2 * ny + 1)]
    weight = [1, 4, 2, 4, 1]                                  # consistent loads of a uniform shear over two elements
    deck = ["*NODE, NSET=ALL", *nodes, "*ELEMENT, TYPE=CPS8, ELSET=E", *elems, "*NSET, NSET=ROOT",
            *[f"{ids[0, j]}," for j in range(2 * ny + 1)], "*NSET, NSET=TIP", f"{ids[2 * nx, ny]},",
            "*MATERIAL, NAME=M", "*ELASTIC", "200000., 0.", "*SOLID SECTION, ELSET=E, MATERIAL=M", f"{BB}",
            "*BOUNDARY", "ROOT, 1, 2", "*STEP, NLGEOM, INC=400", "*STATIC", "0.05, 1., 1e-6, 0.05", "*CLOAD",
            *[f"{n}, 2, {p * w / 12:.9f}" for n, w in zip(tip, weight)], "*NODE PRINT, NSET=TIP, FREQUENCY=1000", "U",
            "*END STEP"]
    dat = _cli(["ccx", "job"], {"job.inp": "\n".join(deck) + "\n"}, "job.dat")
    return float(dat.strip().splitlines()[-1].split()[2]) / BL


def _flexure_elastica(alpha: float) -> float:
    from scipy.optimize import brentq
    from scipy.special import ellipe, ellipeinc, ellipk, ellipkinc

    def parts(phi0):
        k2 = (1 + math.sin(phi0)) / 2
        return k2, math.asin(1 / math.sqrt(2 * k2))
    phi0 = brentq(lambda f: ellipk(parts(f)[0]) - ellipkinc(parts(f)[1], parts(f)[0]) - math.sqrt(alpha), 1e-9, 1.5707)
    k2, th = parts(phi0)
    return 1 - 2 * (ellipe(k2) - ellipeinc(th, k2)) / math.sqrt(alpha)


def flexure_large_deflection_refs(c: dict) -> dict:
    a = c["alpha_PL2_over_EI"]
    return {"OpenSees": [_flexure_opensees(x) for x in a], "CalculiX": [_flexure_calculix(x) for x in a],
            "exact elastica": [_flexure_elastica(x) for x in a]}


# ---- quarter car ------------------------------------------------------------------------------------------------------
def quarter_car(c: dict) -> list:
    from suspension.contact_patch import QuarterCar
    return [float(v) for v in np.abs(QuarterCar(**c["car"]).load_frf(c["freqs_hz"]))]


def quarter_car_refs(c: dict) -> dict:
    import control
    import mujoco
    q, f = c["car"], c["freqs_hz"]
    s = control.tf("s")
    zu_den = (q["m_u"] * s ** 2 + q["c"] * s + q["k"] + q["k_t"]) - (q["c"] * s + q["k"]) ** 2 / (
        q["m_s"] * s ** 2 + q["c"] * s + q["k"])
    g = q["k_t"] * (1 - q["k_t"] / zu_den)
    out = {"python-control": [abs(complex(g(2j * math.pi * x))) for x in f]}
    # MuJoCo: two sliding masses; the stiffness and damping matrices are read from its passive forces
    m = mujoco.MjModel.from_xml_string(f"""<mujoco><option gravity="0 0 0"/><worldbody>
      <body name="u"><joint name="u" type="slide" axis="0 0 1" stiffness="{q['k_t']}"/>
        <inertial pos="0 0 0" mass="{q['m_u']}" diaginertia="1 1 1"/>
        <body name="s"><joint name="s" type="slide" axis="0 0 1" stiffness="{q['k']}" damping="{q['c']}"/>
          <inertial pos="0 0 0" mass="{q['m_s']}" diaginertia="1 1 1"/></body></body></worldbody></mujoco>""")
    d = mujoco.MjData(m)
    mass, stiff, damp = np.zeros((2, 2)), np.zeros((2, 2)), np.zeros((2, 2))
    mujoco.mj_forward(m, d); mujoco.mj_fullM(m, d, mass) if mujoco.__version__ >= "3.4" else mujoco.mj_fullM(m, mass, d.qM)
    for j in range(2):
        for target, field in ((stiff, d.qpos), (damp, d.qvel)):
            field[j] = 1e-3; mujoco.mj_forward(m, d); target[:, j] = -d.qfrc_passive / 1e-3; field[j] = 0.0
    out["MuJoCo"] = [abs(q["k_t"] * (1 - np.linalg.solve(stiff + 2j * math.pi * x * damp - (2 * math.pi * x) ** 2 * mass,
                                                        [q["k_t"], 0.0])[0])) for x in f]
    # ngspice: force is current, velocity is voltage; mass = capacitor, spring = inductor, damper = resistor
    net = f"""quarter car
Vr r 0 dc 0 ac 1
Vm r t dc 0
Lt t u {1 / q['k_t']:.12g}
Cu u 0 {q['m_u']}
Ls u s {1 / q['k']:.12g}
Rs u s {1 / q['c']:.12g}
Cs s 0 {q['m_s']}
.control
set wr_singlescale
set numdgt=12
""" + "\n".join(f"ac lin 1 {x} {x}\nprint mag(i(vm))" for x in f) + "\nquit\n.endc\n.end\n"
    mags = [float(v) for v in re.findall(r"mag\(i\(vm\)\) = (\S+)", _cli(["ngspice", "-b", "n.cir"], {"n.cir": net}))]
    out["ngspice"] = [v * 2 * math.pi * x for v, x in zip(mags, f)]
    return out


# ---- yaw response -----------------------------------------------------------------------------------------------------
def yaw_response(c: dict) -> list:
    from suspension.iso7401 import frequency_response
    from suspension.steering_response import SingleTrack
    q = dict(c["car"]); q["iz_kgm2"] = q.pop("iz")
    r = frequency_response(SingleTrack(**q), c["freqs_hz"])["yaw_rate"]
    return [*map(float, np.abs(r)), *map(float, np.degrees(np.angle(r)))]


def yaw_response_refs(c: dict) -> dict:
    import control
    q, f = c["car"], c["freqs_hz"]
    m, a, b, iz, v = q["mass_kg"], q["a_m"], q["b_m"], q["iz"], q["speed_ms"]
    cf, cr, ef, lag = q["cf_n_per_rad"], q["cr_n_per_rad"], q["e_f_rad_per_n"], q["sigma_m"] / q["speed_ms"]
    # python-control: a block diagram, tyres as first-order lags fed by the slip angles
    P = control.ss([[0, -v], [0, 0]], [[1 / m, 1 / m], [a / iz, -b / iz]], np.eye(2), np.zeros((2, 2)),
                   inputs=["ff", "fr"], outputs=["vy", "r"], name="body")
    front = control.ss([[-(1 + cf * ef) / lag]], [[cf / lag]], [[1]], [[0]], inputs=["af"], outputs=["ff"], name="front")
    rear = control.ss([[-1 / lag]], [[cr / lag]], [[1]], [[0]], inputs=["ar"], outputs=["fr"], name="rear")
    slip = control.ss([], [], [], [[-1 / v, -a / v, 1], [-1 / v, b / v, 0]], inputs=["vy", "r", "d"],
                      outputs=["af", "ar"], name="slip")
    car = control.interconnect([P, front, rear, slip], inputs=["d"], outputs=["r"])
    z = [complex(car(2j * math.pi * x)) for x in f]
    out = {"python-control": [*map(abs, z), *(math.degrees(np.angle(x)) for x in z)]}
    # ngspice: each state is a capacitor charged by controlled sources
    net = f"""single track
Vd d 0 dc 0 ac 1
Cv v 0 {m}
Bv 0 v i=v(ff)+v(fr)-{m * v}*v(r)
Cr r 0 {iz}
Br 0 r i={a}*v(ff)-{b}*v(fr)
Cf ff 0 {lag}
Bf 0 ff i={cf}*(v(d)-{ef}*v(ff)-(v(v)+{a}*v(r))/{v})-v(ff)
Ck fr 0 {lag}
Bk 0 fr i=-{cr}*(v(v)-{b}*v(r))/{v}-v(fr)
Rv v 0 1e12
Rr r 0 1e12
.control
""" + "\n".join(f"ac lin 1 {x} {x}\nprint vr(r) vi(r)" for x in f) + "\nquit\n.endc\n.end\n"
    txt = _cli(["ngspice", "-b", "n.cir"], {"n.cir": net})
    re_, im = ([float(x) for x in re.findall(rf"{k}\(r\) = (\S+)", txt)] for k in ("vr", "vi"))
    z = [complex(p, i) for p, i in zip(re_, im)]
    out["ngspice"] = [*map(abs, z), *(math.degrees(np.angle(x)) for x in z)]
    # Octave: the slip angles eliminated by hand, the 2x2 dynamic-stiffness form solved per frequency
    out["Octave"] = _octave(f"""m={m};a={a};b={b};iz={iz};V={v};lag={lag};f=[{' '.join(map(str, f))}];
for k=1:numel(f) s=2i*pi*f(k); Cf={cf}/(1+{cf * ef}+lag*s); Cr={cr}/(1+lag*s);
 M=[m*s+(Cf+Cr)/V, m*V+(a*Cf-b*Cr)/V; (a*Cf-b*Cr)/V, iz*s+(a^2*Cf+b^2*Cr)/V]; x=M\\[Cf;a*Cf]; g(k)=abs(x(2)); p(k)=angle(x(2))*180/pi; end
printf('%.12g\\n',g,p);""")
    return out


# ---- throttle return --------------------------------------------------------------------------------------------------
def throttle_return(c: dict) -> list:
    from suspension.throttle_return import ReturnResistance, ReturnSpring, ThrottleInertia, simulate_return_snap
    return [simulate_return_snap([ReturnSpring("s", q["torque_closed_Nm"], q["torque_open_Nm"])],
                                 ThrottleInertia(q["inertia_kgm2"], False), ReturnResistance(q["friction_Nm"])).return_time_s
            for q in c["cases"]]


def _throttle_mujoco(q: dict) -> float:
    import mujoco
    op = math.pi / 2
    k = (q["torque_open_Nm"] - q["torque_closed_Nm"]) / op
    m = mujoco.MjModel.from_xml_string(f"""<mujoco><option gravity="0 0 0" timestep="1e-5" integrator="implicitfast"/>
      <compiler angle="radian"/><worldbody><body><joint name="j" type="hinge" axis="0 0 1" stiffness="{k}"
      springref="{-q['torque_closed_Nm'] / k}" frictionloss="{q['friction_Nm']}" solreffriction="0.00002 1"/>
      <inertial pos="0 0 0" mass="1" diaginertia="1 1 {q['inertia_kgm2']}"/></body></worldbody></mujoco>""")
    d = mujoco.MjData(m)
    d.qpos[0] = op
    while d.time < 2.0:
        before, t = float(d.qpos[0]), d.time
        mujoco.mj_step(m, d)
        if d.qpos[0] <= 0:
            return t + (d.time - t) * before / (before - float(d.qpos[0]))
    raise RuntimeError("MuJoCo: the plate did not close")


def throttle_return_refs(c: dict) -> dict:
    out = {"MuJoCo": [_throttle_mujoco(q) for q in c["cases"]], "Octave": [], "ngspice": []}
    for q in c["cases"]:
        i, tc, to, fr = q["inertia_kgm2"], q["torque_closed_Nm"], q["torque_open_Nm"], q["friction_Nm"]
        out["Octave"] += _octave(f"""1; function [v,s,d]=ev(t,y) v=y(1); s=1; d=-1; end
f=@(t,y)[y(2); -({tc}+({to}-{tc})*y(1)/(pi/2)-{fr})/{i}];
o=odeset('RelTol',1e-9,'AbsTol',1e-10,'Events',@ev); [t,y,te]=ode45(f,[0 2],[pi/2;0],o); printf('%.12g\\n',te(1));""")
        net = f"""throttle
Ct a 0 1 ic={math.pi / 2}
Ba 0 a i=v(w)
Cw w 0 {i} ic=0
Bw 0 w i=-({tc}+({to}-{tc})*v(a)/{math.pi / 2}-{fr})
Ra a 0 1e12
Rw w 0 1e12
.tran 1u 0.2 0 2u uic
.meas tran tclose when v(a)=0 fall=1
.end
"""
        out["ngspice"].append(float(re.search(r"tclose\s*=\s*(\S+)", _cli(["ngspice", "-b", "n.cir"], {"n.cir": net})).group(1)))
    return out


# ---- tube buckling ----------------------------------------------------------------------------------------------------
def tube_buckling(c: dict) -> list:
    from suspension.transducer import euler_load_n
    return [euler_load_n(length, od, w, c["E_mpa"]) for od, w, length in c["tubes_od_wall_length_mm"]]


def _tube_opensees(E, od, w, length) -> float:
    """The first bending frequency squared falls linearly with axial load and reaches zero at the buckling load."""
    import openseespy.opensees as ops
    area, inertia, n = math.pi / 4 * (od ** 2 - (od - 2 * w) ** 2), math.pi / 64 * (od ** 4 - (od - 2 * w) ** 4), 40

    def omega2(p):
        ops.wipe(); ops.model("basic", "-ndm", 2, "-ndf", 3)
        for i in range(n + 1):
            ops.node(i, length * i / n, 0.0); ops.mass(i, 1.0, 1.0, 1e-9)
        ops.fix(0, 1, 1, 0); ops.fix(n, 0, 1, 0); ops.geomTransf("Corotational", 1)
        for i in range(n):
            ops.element("elasticBeamColumn", i + 1, i, i + 1, area, E, inertia, 1)
        ops.timeSeries("Linear", 1); ops.pattern("Plain", 1, 1); ops.load(n, -p, 0.0, 0.0)
        ops.constraints("Plain"); ops.numberer("RCM"); ops.system("FullGeneral"); ops.test("NormDispIncr", 1e-9, 50)
        ops.algorithm("Newton"); ops.integrator("LoadControl", 0.1); ops.analysis("Static")
        if ops.analyze(10) != 0:
            raise RuntimeError("OpenSees: strut did not converge")
        lam = min(ops.eigen("-fullGenLapack", 3)); ops.wipe()
        return lam
    p1, w0 = 1000.0, omega2(0.0)
    return p1 * w0 / (w0 - omega2(p1))


def _tube_calculix(E, od, w, length) -> float:
    n = 40
    deck = ["*NODE, NSET=ALL", *[f"{i + 1}, {length * i / (2 * n):.9f}, 0, 0" for i in range(2 * n + 1)],
            "*ELEMENT, TYPE=B32R, ELSET=E", *[f"{i + 1}, {2 * i + 1}, {2 * i + 2}, {2 * i + 3}" for i in range(n)],
            "*MATERIAL, NAME=M", "*ELASTIC", f"{E}, 0.3", "*BEAM SECTION, ELSET=E, MATERIAL=M, SECTION=PIPE",
            f"{od / 2}, {w}", "0, 0, 1", "*BOUNDARY", "1, 1, 4", f"{2 * n + 1}, 2, 3", "*STEP", "*BUCKLE", "2",
            "*CLOAD", f"{2 * n + 1}, 1, -1.", "*END STEP"]
    dat = _cli(["ccx", "job"], {"job.inp": "\n".join(deck) + "\n"}, "job.dat")
    return float(re.search(r"^\s+1\s+(\S+)", dat, re.M).group(1))


def _tube_skfem(E, od, w, length) -> float:
    import skfem
    from scipy.linalg import eigh
    from skfem.helpers import d, dd, ddot, dot
    inertia = math.pi / 64 * (od ** 4 - (od - 2 * w) ** 4)
    basis = skfem.Basis(skfem.MeshLine(np.linspace(0, length, 41)), skfem.ElementLineHermite())
    K = skfem.BilinearForm(lambda u, v, _: E * inertia * ddot(dd(u), dd(v))).assemble(basis).toarray()
    G = skfem.BilinearForm(lambda u, v, _: dot(d(u), d(v))).assemble(basis).toarray()
    free = np.setdiff1d(np.arange(basis.N), basis.get_dofs(lambda x: (x[0] < 1e-9) | (x[0] > length - 1e-9)).all("u"))
    return float(eigh(K[np.ix_(free, free)], G[np.ix_(free, free)], eigvals_only=True)[0])


def tube_buckling_refs(c: dict) -> dict:
    return {n: [f(c["E_mpa"], *t) for t in c["tubes_od_wall_length_mm"]]
            for n, f in (("OpenSees", _tube_opensees), ("CalculiX", _tube_calculix), ("scikit-fem", _tube_skfem))}


# ---- third element: two rigid-body codes ------------------------------------------------------------------------------
def _unit(v):
    return np.asarray(v, float) / np.linalg.norm(v)


class _MuJoCoCorner:
    """The right corner as four rigid bodies; positions and Jacobians come from MuJoCo."""

    def __init__(self, hp, te):
        import mujoco
        self.mj = mujoco

        def s(v):
            return " ".join(f"{x:.12g}" for x in v)
        inert = '<inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/>'

        def body(name, at, axis, pts, inner="", joint=None):
            sites = "".join(f'<site name="{n}" pos="{s(np.subtract(p, at))}"/>' for n, p in pts.items())
            j = joint or f'<joint type="hinge" axis="{s(_unit(axis))}"/>'
            return f'<body name="{name}" pos="{s(at)}">{j}{inert}{sites}{inner}</body>'
        lo = np.array(hp.lower_outer, float)
        upright = body("upright", lo, None, {"ubj": hp.upper_outer, "tro": hp.tie_rod_outer, "wc": hp.wheel_center},
                       joint='<joint type="ball"/>').replace(f'pos="{s(lo)}"', f'pos="{s(lo - hp.lower_front_inner)}"', 1)
        world = (body("low", hp.lower_front_inner, hp.lower_rear_inner - hp.lower_front_inner, {"pro": hp.pushrod_outer}, upright)
                 + body("up", hp.upper_front_inner, hp.upper_rear_inner - hp.upper_front_inner, {"uba": hp.upper_outer})
                 + body("rocker", hp.rocker_pivot, hp.rocker_axis, {"pri": hp.rocker_pushrod, "te": te}))
        self.m = mujoco.MjModel.from_xml_string(f"<mujoco><worldbody>{world}</worldbody></mujoco>")
        self.d = mujoco.MjData(self.m)

    def points(self):
        self.mj.mj_forward(self.m, self.d)
        out = {}
        for n in ("ubj", "uba", "tro", "wc", "pro", "pri", "te"):
            i, jac = self.m.site(n).id, np.zeros((3, self.m.nv))
            self.mj.mj_jacSite(self.m, self.d, jac, None, i)
            out[n] = self.d.site_xpos[i].copy(), jac
        return out

    def move(self, dq):
        self.mj.mj_integratePos(self.m, self.d.qpos, dq, 1.0)


class _PinocchioCorner:
    """The same corner in Pinocchio."""

    def __init__(self, hp, te):
        import pinocchio as pin
        self.pin, m = pin, pin.Model()
        arr = {k: np.array(getattr(hp, k), float) for k in (
            "lower_front_inner", "lower_rear_inner", "lower_outer", "upper_front_inner", "upper_rear_inner", "upper_outer",
            "tie_rod_outer", "wheel_center", "pushrod_outer", "rocker_pivot", "rocker_axis", "rocker_pushrod")}

        def hinge(parent, at, axis, name):
            return m.addJoint(parent, pin.JointModelRevoluteUnaligned(_unit(axis)), pin.SE3(np.eye(3), at), name)

        def point(joint, name, offset):
            m.addFrame(pin.Frame(name, joint, 0, pin.SE3(np.eye(3), offset), pin.FrameType.OP_FRAME))
        lf, uf, rk = arr["lower_front_inner"], arr["upper_front_inner"], arr["rocker_pivot"]
        low = hinge(0, lf, arr["lower_rear_inner"] - lf, "low")
        upright = m.addJoint(low, pin.JointModelSpherical(), pin.SE3(np.eye(3), arr["lower_outer"] - lf), "upright")
        up, rocker = hinge(0, uf, arr["upper_rear_inner"] - uf, "up"), hinge(0, rk, arr["rocker_axis"], "rocker")
        for j, n, p, at in ((low, "pro", arr["pushrod_outer"], lf), (upright, "ubj", arr["upper_outer"], arr["lower_outer"]),
                            (upright, "tro", arr["tie_rod_outer"], arr["lower_outer"]),
                            (upright, "wc", arr["wheel_center"], arr["lower_outer"]), (up, "uba", arr["upper_outer"], uf),
                            (rocker, "pri", arr["rocker_pushrod"], rk), (rocker, "te", np.array(te, float), rk)):
            point(j, n, p - at)
        self.m, self.d, self.q = m, m.createData(), pin.neutral(m)

    def points(self):
        self.pin.computeJointJacobians(self.m, self.d, self.q)
        self.pin.updateFramePlacements(self.m, self.d)
        out = {}
        for n in ("ubj", "uba", "tro", "wc", "pro", "pri", "te"):
            i = self.m.getFrameId(n)
            j = self.pin.getFrameJacobian(self.m, self.d, i, self.pin.ReferenceFrame.LOCAL_WORLD_ALIGNED)
            out[n] = self.d.oMf[i].translation.copy(), j[:3]
        return out

    def move(self, dq):
        self.q = self.pin.integrate(self.m, self.q, dq)


def _te_position(corner_class, hp, te, travel: float) -> np.ndarray:
    """Close the loops (upper ball joint, tie rod, pushrod) with the wheel centre at the travel; the element's end."""
    c, tri = corner_class(hp, te), np.array(hp.tie_rod_inner, float)
    tie = np.linalg.norm(np.subtract(hp.tie_rod_outer, tri))
    rod = np.linalg.norm(np.subtract(hp.pushrod_outer, hp.rocker_pushrod))
    for part in np.linspace(0, travel, 1 + max(1, math.ceil(abs(travel) / 5)))[1:] if travel else [0.0]:
        for _ in range(40):
            p = c.points()
            gap, dt, dp = p["ubj"][0] - p["uba"][0], p["tro"][0] - tri, p["pro"][0] - p["pri"][0]
            r = np.array([*gap, np.linalg.norm(dt) - tie, np.linalg.norm(dp) - rod, p["wc"][0][2] - hp.wheel_center[2] - part])
            if np.max(np.abs(r)) < 1e-10:
                break
            jac = np.vstack([p["ubj"][1] - p["uba"][1], _unit(dt) @ p["tro"][1], _unit(dp) @ (p["pro"][1] - p["pri"][1]), p["wc"][1][2]])
            c.move(np.linalg.solve(jac, -r))
        else:
            raise RuntimeError(f"{corner_class.__name__}: loops did not close at {travel} mm")
    return c.points()["te"][0]


def _te_cases():
    import third_element_opensees_benchmark as t
    return [(t._hardpoints(c), c["rocker_point_mm"], t.kinematik(c)) for c in t.REG["cases"].values()], t.REG["travel_mm"]


def third_element(_c: dict) -> list:
    cases, _ = _te_cases()
    return [v for _hp, _p, k in cases for v in (*k["heave_length_mm"], *k["roll_length_mm"], k["mr_heave"])]


def third_element_refs(_c: dict) -> dict:
    cases, travel = _te_cases()
    out = {}
    for name, cls in (("MuJoCo", _MuJoCoCorner), ("Pinocchio", _PinocchioCorner)):
        rows = []
        for hp, te, _k in cases:
            end = {t: _te_position(cls, hp, te, t) for t in {*travel, -0.5, 0.5}}

            def length(right, left, end=end):
                return float(np.linalg.norm(end[right] - end[left] * [1, -1, 1]))
            rows += [length(t, t) for t in travel] + [length(t, -t) for t in travel] + [length(0.5, 0.5) - length(-0.5, -0.5)]
        out[name] = rows
    ops = json.loads((ROOT / "benchmarks" / "third_element_opensees" / "results.json").read_text())
    out["OpenSees"] = [v for k, r in ops.items() if k != "passed" for v in (
        *r["heave_length_mm"]["opensees"], *r["roll_length_mm"]["opensees"], r["mr_heave"]["opensees"])]
    return out


# ---- ledger -----------------------------------------------------------------------------------------------------------
def ledger_mass_cg(_c: dict) -> list:
    import ledger_mass_cg_benchmark as lb
    return [v for car in lb._random_cars() for v in lb.kinematik(car)]


def ledger_mass_cg_refs(_c: dict) -> dict:
    import ledger_mass_cg_benchmark as lb
    import mujoco
    import pinocchio as pin
    out = {"OpenSees": [], "MuJoCo": [], "Pinocchio": []}
    for car in lb._random_cars():
        out["OpenSees"] += lb.opensees(car)
        geoms = "".join(f'<geom type="sphere" size="0.001" mass="{m:.15g}" pos="{x:.15g} {y:.15g} {z:.15g}"/>' for m, x, y, z in car)
        m = mujoco.MjModel.from_xml_string(f"<mujoco><worldbody><body><freejoint/>{geoms}</body></worldbody></mujoco>")
        d = mujoco.MjData(m); mujoco.mj_forward(m, d)
        out["MuJoCo"] += [float(m.body_subtreemass[1]), *map(float, d.subtree_com[1])]
        pm = pin.Model(); j = pm.addJoint(0, pin.JointModelFreeFlyer(), pin.SE3.Identity(), "car")
        for mass, *at in car:
            pm.appendBodyToJoint(j, pin.Inertia(mass, np.zeros(3), np.zeros((3, 3))), pin.SE3(np.eye(3), np.array(at)))
        pd = pm.createData()
        out["Pinocchio"] += [float(pin.computeTotalMass(pm)), *map(float, pin.centerOfMass(pm, pd, pin.neutral(pm)))]
    return out


# ---- scoring ----------------------------------------------------------------------------------------------------------
def _worst(name: str, c: dict, k, r) -> dict:
    """The worst difference against one tool in the check's own units, and whether it is within the limits."""
    k, r = np.asarray(k, float), np.asarray(r, float)
    if k.shape != r.shape:
        raise RuntimeError(f"{name}: {k.shape} values against {r.shape}")
    if name == "yaw_response":
        n = len(c["freqs_hz"])
        g, p = np.max(np.abs(k[:n] / r[:n] - 1)), np.max(np.abs(k[n:] - r[n:]))
        return {"worst_rel": float(g), "worst_phase_deg": float(p), "passes": bool(g <= c["limit_rel"] and p <= c["limit_phase_deg"])}
    if name == "third_element":
        mr = np.arange(len(k)) % 15 == 14
        length, rel = np.max(np.abs(k - r)[~mr]), np.max(np.abs(k[mr] / r[mr] - 1))
        return {"worst_mm": float(length), "worst_rel": float(rel), "passes": bool(length <= c["limit_length_mm"] and rel <= c["limit_rel"])}
    if name == "ledger_mass_cg":
        d = np.abs(k - r).reshape(-1, 4)
        return {"worst_kg": float(d[:, 0].max()), "worst_mm": float(d[:, 1:].max()),
                "passes": bool(d[:, 0].max() <= c["limit_mass_kg"] and d[:, 1:].max() <= c["limit_cg_mm"])}
    rel = np.max(np.abs(k / r - 1))
    return {"worst_rel": float(rel), "passes": bool(rel <= c["limit_rel"])}


def run(names=None) -> dict:
    out = {}
    for name in names or REG:
        c, here = REG[name], globals()
        k, refs = here[name](c), here[name + "_refs"](c)
        out[name] = {"kinematik": k, "references": refs, "scores": {t: _worst(name, c, k, v) for t, v in refs.items()}}
        out[name]["passes"] = all(s["passes"] for s in out[name]["scores"].values()) and len(refs) == 3
    return out


if __name__ == "__main__":
    res = run()
    (BENCH / (sys.argv[1] if len(sys.argv) > 1 else "results.json")).write_text(json.dumps(res, indent=1) + "\n")
    for name, r in res.items():
        for tool, s in r["scores"].items():
            nums = "  ".join(f"{k} {v:.2e}" for k, v in s.items() if k != "passes")
            print(f"{name:26s} {tool:16s} {'PASS' if s['passes'] else 'MISS'}  {nums}")
    sys.exit(0 if all(r["passes"] for r in res.values()) else 1)
