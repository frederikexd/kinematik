# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""The parts that were still short of three outside checks, each against at least three: tools, published numbers or
measurements. Limits: benchmarks/three_tools/limits_batch3.json, registered before the run.

    pip install casadi mujoco openpiv opencv-python-headless scikit-image pandapower commonroad-vehicle-models
    git clone https://github.com/mc12027/OpenLAP-Lap-Time-Simulator            # GPL-3.0, not part of KinematiK
    git clone https://github.com/teasit/magic-formula-tyre-library             # not part of KinematiK
    python scripts/three_tools_batch3.py --openlap DIR --tyrelib DIR           # also needs Octave; exit 1 on any miss

The SU2 results come from scripts/su2_floor_and_section.py and are read from benchmarks/three_tools/su2.json. Without
--openlap or --tyrelib that reference keeps its stored values.
"""
from __future__ import annotations

import argparse
import json
import math
import re
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "scripts")]
from three_tools_benchmark import _cli, _octave                                               # noqa: E402

BENCH = ROOT / "benchmarks" / "three_tools"
REG = json.loads((BENCH / "limits_batch3.json").read_text())["checks"]
PATHS: dict = {}
G = 9.81


def _stored(check: str, ref: str):
    return json.loads((BENCH / "results_batch3.json").read_text())[check]["references"][ref]


# ---- lap time ---------------------------------------------------------------------------------------------------------
def _lap_row(r: dict) -> list:
    return [r["lap_time_s"], *(r["corner_min_speed_ms"][k] for k in ("R8", "R12", "R15", "R25"))]


def lap_time(_c: dict) -> list:
    import laptime_benchmark as lb
    return _lap_row(lb.kinematik())


def _openlap(folder: str) -> list:
    """OpenLAP's simulate, vehicle_model_lat, vehicle_model_comb, next_point and other_points as published. Only its
    progress bar, its post-processing after the lap time (yaw, steering, files) and MATLAB's findpeaks are replaced."""
    import laptime_benchmark as lb
    v, src = lb.V, (Path(folder) / "OpenLAP.m").read_text()
    start, cut = src.index("function [sim] = simulate"), src.index("    % calculating forces\n")
    lat, flag = src.index("function [v,tps,bps] = vehicle_model_lat"), src.index("function [flag] = flag_update")
    solver = src[start:cut] + "    sim.t = laptime; sim.V = V;\nend\n\n" + src[lat:flag]
    shims = """1;
function [p,i] = findpeaks(y)
  p=[]; i=[]; k=2; n=numel(y);
  while k<n
    if y(k)>y(k-1)
      m=k; while m<n && y(m+1)==y(k) m=m+1; end
      if m<n && y(m+1)<y(k) p(end+1,1)=y(k); i(end+1,1)=k; end
      k=m+1;
    else k=k+1; end
  end
end
function flag = flag_update(flag,j,k,varargin) flag(j,k)=true; end
function progress_bar(varargin) end
"""
    ds, segs = 0.5, lb.segments()
    total = sum(s for s, _ in segs); n = int(round(total / ds)); step = total / n
    curv = [0.0 if not math.isfinite(r) else 1 / r for r in (lb._radius_at((i + 0.5) * step) for i in range(n))]
    main = f"""
veh=struct('M',{v['mass_kg']},'rho',{v['rho_kg_m3']},'A',1,'Cl',{-v['ClA_m2']},'Cd',{-v['CdA_m2']},'Cr',{-v['crr']},'factor_Cl',1,...
 'factor_Cd',1,'factor_grip',1,'factor_power',1,'factor_drive',{1 - v['weight_dist_front']},'factor_aero',{1 - v['weight_dist_front']},...
 'driven_wheels',2,'mu_x',{v['mu']},'mu_y',{v['mu']},'sens_x',0,'sens_y',0,'mu_x_M',70,'mu_y_M',70,'beta',1,'v_max',70);
veh.vehicle_speed=(0:0.05:75)'; veh.fx_engine={v['wheel_power_kW'] * 1000.0}./max(veh.vehicle_speed,0.1);
tr.n={n}; tr.r=[{' '.join(f'{x:.12g}' for x in curv)}]'; tr.dx={step:.12g}*ones(tr.n,1); tr.x=cumsum(tr.dx);
tr.incl=zeros(tr.n,1); tr.bank=tr.incl; tr.factor_grip=ones(tr.n,1); tr.sector=ones(tr.n,1); tr.info.config='Closed'; tr.info.name='b';
logid=fopen('log.txt','w'); sim=simulate(veh,tr,'b',logid);
for r=[8 12 15 25] w(r)=min(sim.V(abs(tr.r-1/r)<1e-9)); end
printf('RESULT %.10g %.10g %.10g %.10g %.10g\\n',sim.t,w(8),w(12),w(15),w(25));
"""
    out = _cli(["octave", "--no-gui", "--quiet", "run.m"], {"run.m": shims + solver + main})
    return [float(x) for x in re.search(r"RESULT (.*)", out).group(1).split()]


def _lap_casadi(ds: float = 0.5) -> list:
    """Minimum time over v^2, drive and brake force in distance; the grip circle, the power limit and the grip-limited
    corner speed are constraints. IPOPT finds where to brake; nothing is marched forwards or backwards."""
    import casadi as ca
    import laptime_benchmark as lb
    v = lb.V
    m, mu, wr, P = v["mass_kg"], v["mu"], 1 - v["weight_dist_front"], v["wheel_power_kW"] * 1000
    kl, kd = 0.5 * v["rho_kg_m3"] * v["ClA_m2"], 0.5 * v["rho_kg_m3"] * v["CdA_m2"]
    total = sum(s for s, _ in lb.segments()); n = int(round(total / ds)); h = total / n
    c = np.array([0.0 if not math.isfinite(r) else 1 / r for r in (lb._radius_at((i + 0.5) * h) for i in range(n))])
    o = ca.Opti()
    e, fd, fb = o.variable(n), o.variable(n), o.variable(n)                 # v^2 at nodes; forces on intervals, kN
    en = ca.vertcat(e[1:], e[0]); em = (e + en) / 2
    N = m * G + kl * em
    o.subject_to(m * (en - e) / (2 * h) == 1000 * (fd - fb) - kd * em - v["crr"] * N)
    lat = (m * em * c / (mu * N)) ** 2
    o.subject_to((1000 * fd / (mu * N * wr)) ** 2 + lat <= 1)
    o.subject_to((1000 * fb / (mu * N)) ** 2 + lat <= 1)
    o.subject_to(1000 * fd * ca.sqrt(em) <= P)
    for node in (e, en):                                                    # both ends of a corner interval
        o.subject_to(m * node * c <= mu * (m * G + kl * node))
    o.subject_to(o.bounded(9, e, 4900)); o.subject_to(fd >= 0); o.subject_to(fb >= 0)
    o.minimize(ca.sum1(2 * h / (ca.sqrt(e) + ca.sqrt(en))))
    o.set_initial(e, 100); o.set_initial(fd, 0.5); o.set_initial(fb, 0.1)
    o.solver("ipopt", {"print_time": False}, {"print_level": 0, "sb": "yes", "max_iter": 2000})
    s = o.solve(); vv = np.sqrt(s.value(e))
    corner = {r: float(vv[np.abs(c - 1 / r) < 1e-9].min()) for r in (8, 12, 15, 25)}
    return [float(s.value(o.f)), *(corner[r] for r in (8, 12, 15, 25))]


def lap_time_refs(_c: dict) -> dict:
    import laptime_benchmark as lb
    return {"TUM laptime-simulation": _lap_row(json.loads((ROOT / "benchmarks" / "laptime" / "results.json").read_text())["tum"]),
            "RK4 integration": _lap_row(lb.exact()),
            "OpenLAP": _openlap(PATHS["openlap"]) if PATHS.get("openlap") else _stored("lap_time", "OpenLAP"),
            "CasADi optimal control": _lap_casadi()}


# ---- tyre formula -----------------------------------------------------------------------------------------------------
def _tyre_points():
    """Every MFeval benchmark point of the MF6.1/6.2 files: (file, rows of Fz, alpha, gamma, Fy)."""
    import csv

    import tyre_benchmark as tb
    for p in sorted(tb.REF.glob("mfeval_ref_*.csv")):
        if int(tb.read_tir(p.with_suffix(".tir"))["FITTYP"]) >= 61:
            yield p.with_suffix(".tir"), np.array([[float(r[k]) for k in ("Fz_N", "alpha_rad", "gamma_rad", "Fy_N")]
                                                   for r in csv.DictReader(p.open())])


def _commonroad_tyre():
    from suspension.tiremodel import _LAT_KEYS, PacejkaLateral
    from vehiclemodels.parameters_vehicle2 import parameters_vehicle2
    p = parameters_vehicle2().tire
    c = REG["tyre_formula"]
    k = PacejkaLateral(coeffs={**dict.fromkeys(_LAT_KEYS, 0.0), "PCY1": p.p_cy1, "PDY1": p.p_dy1, "PEY1": p.p_ey1, "PKY1": p.p_ky1, "PKY2": 1.0, "FITTYP": 6.0},
                       FNOMIN=c["commonroad_fz_N"])
    return p, k, c["commonroad_alpha_rad"], c["commonroad_fz_N"]


def tyre_formula(_c: dict) -> list:
    from suspension.tiremodel import load_tir
    out = []
    for tir, pts in _tyre_points():
        t = load_tir(str(tir))
        out += [float(t.fy(a, fz, g)) for fz, a, g, _ in pts]
    _p, k, alphas, fz = _commonroad_tyre()
    return out + [float(k.fy(a, fz)) for a in alphas]


def _tyre_library(folder: str) -> list:
    import tyre_benchmark as tb
    src = (Path(folder) / "src" / "+magicformula" / "+v61" / "Fy0.m").read_text()
    out = []
    for tir, pts in _tyre_points():
        t = {k: v for k, v in tb.read_tir(tir).items() if re.match(r"^(P[A-Z]Y\d|L[A-Z]+|FNOMIN|NOMPRES)$", k)}
        rows = "\n".join(f"{fz:.15g} {a:.15g} {math.asin(g):.15g}" for fz, a, g, _ in pts)
        fields = "".join(f"p.{k}={v:.15g};" for k, v in t.items())
        run = f"""{fields} m=load('pts.txt'); f=zeros(rows(m),1);
for k=1:rows(m) f(k)=Fy0(p,m(k,2),m(k,1),p.NOMPRES,m(k,3)); end
printf('%.12g\\n',f);"""
        out += [float(v) for v in _cli(["octave", "--no-gui", "--quiet", "run.m"], {"Fy0.m": src, "pts.txt": rows, "run.m": run}).split()]
    return out


def tyre_formula_refs(_c: dict) -> dict:
    from vehiclemodels.utils.tire_model import formula_lateral
    n = sum(len(p) for _, p in _tyre_points())
    p, _k, alphas, fz = _commonroad_tyre()
    lib = _tyre_library(PATHS["tyrelib"]) if PATHS.get("tyrelib") else _stored("tyre_formula", "magic-formula-tyre-library")[:n]
    return {"MFeval": [float(v) for _, pts in _tyre_points() for v in pts[:, 3]] + [None] * len(alphas), "magic-formula-tyre-library": lib + [None] * len(alphas),
            "CommonRoad": [None] * n + [formula_lateral(a, 0.0, fz, p)[0] for a in alphas]}


# ---- brakes -----------------------------------------------------------------------------------------------------------
P18, WPI = REG["brake_pressure"]["polito_18714"], REG["brake_pressure"]["wpi"]
MECH = {"pedal_N": 500.0, "ratio": 4.0, "bar_mm": 60.0, "offset_mm": 6.0, "mc_mm": (15.875, 17.78), "pistons": (4, 2),
        "piston_mm": 24.0, "r_mm": (94.0, 83.0), "mu": 0.4}                                  # the MuJoCo mechanism's own case


def _area(d_mm: float) -> float:
    return math.pi * d_mm ** 2 / 4


def _bar(force_N, ratio, mc_f, mc_r, offset=0.0, length=60.0):
    from suspension.pedal_box import CircuitSpec, balance_bar_bias
    r = balance_bar_bias(pedal_force_N=force_N, pedal_ratio=ratio, front=CircuitSpec(mc_bore_mm=mc_f, caliper_piston_dia_mm=24.0),
                         rear=CircuitSpec(mc_bore_mm=mc_r, caliper_piston_dia_mm=24.0), bar_length_mm=length, bar_offset_mm=offset)
    return r.pressure_front_bar, r.pressure_rear_bar


def brake_pressure(_c: dict) -> list:
    out = [sum(_bar(q["pedal_N"], P18["pedal_ratio"], P18["mc_mm"], P18["mc_mm"])) for q in P18["cases"]]
    out += _bar(WPI["pedal_N"], WPI["pedal_ratio"], WPI["mc_front_mm"], WPI["mc_rear_mm"])
    return out + list(_bar(MECH["pedal_N"], MECH["ratio"], *MECH["mc_mm"], MECH["offset_mm"], MECH["bar_mm"]))


def _contact_sums(m, d) -> np.ndarray:
    """(friction force, normal force) summed over MuJoCo's rubbing contacts. Its contacts chatter from step to step, so the
    models below use time averages, and check them against the load and the friction they were given."""
    import mujoco
    total, f = np.zeros(2), np.zeros(6)
    for i in range(d.ncon):
        mujoco.mj_contactForce(m, d, i, f)
        if math.hypot(f[1], f[2]) > 0.01 * f[0]:
            total += math.hypot(f[1], f[2]), f[0]
    return total


def _mujoco_brakes() -> tuple:
    """((front, rear) line pressure in bar, (front, rear) disc torque in N m), from a mechanism settled to rest: a pedal
    lever, a balance bar that can slide and tilt, two cylinders, two calipers on stiff springs. Then two discs turning
    between friction pads pressed by the caliper forces."""
    import mujoco
    q, half = MECH, MECH["bar_mm"] / 2
    a, b = half - q["offset_mm"], half + q["offset_mm"]                         # pivot to the front and rear clevis
    am = [_area(d) for d in q["mc_mm"]]; ac = [n / 2 * _area(q["piston_mm"]) for n in q["pistons"]]
    slides = "".join(f'<body><joint name="{n}" type="slide" axis="1 0 0" stiffness="{k}" damping="{d}"/>'
                     f'<inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/></body>'
                     for n, k, d in (("y", 0, 50), ("mf", 0, 50), ("mr", 0, 50), ("cf", 20000, 400), ("cr", 20000, 400)))
    hinges = "".join(f'<body><joint name="{n}" type="hinge" axis="0 0 1" damping="{d}"/><inertial pos="0 0 0" mass="1" '
                     f'diaginertia="{i} {i} {i}"/></body>' for n, d, i in (("pedal", 500, 100), ("tilt", 5000, 1000)))
    ties = {"lever": (("y", 1), ("pedal", -1)), "front": (("mf", 1), ("y", -1), ("tilt", -a)), "rear": (("mr", 1), ("y", -1), ("tilt", b)),
            "oilf": (("mf", am[0] / 100), ("cf", -ac[0] / 100)), "oilr": (("mr", am[1] / 100), ("cr", -ac[1] / 100))}
    ten = "".join(f'<fixed name="{n}">' + "".join(f'<joint joint="{j}" coef="{c}"/>' for j, c in t) + "</fixed>" for n, t in ties.items())
    eq = "".join(f'<tendon tendon1="{n}" solref="0.004 1" solimp="0.99 0.9999 0.001"/>' for n in ties)
    m = mujoco.MjModel.from_xml_string(f'<mujoco><compiler angle="radian"/><option gravity="0 0 0" timestep="0.001" integrator="implicitfast"/>'
                                       f'<worldbody>{slides}{hinges}</worldbody><tendon>{ten}</tendon><equality>{eq}</equality></mujoco>')
    d = mujoco.MjData(m)
    d.qfrc_applied[m.joint("pedal").id] = q["pedal_N"] * q["ratio"]            # unit lever arm at the pushrod
    for _ in range(60000):
        mujoco.mj_step(m, d)
    if np.max(np.abs(d.qvel)) > 1e-6:
        raise RuntimeError("the brake mechanism did not settle")
    clamp = [float(d.qpos[m.joint(j).id]) * 20000 for j in ("cf", "cr")]
    torque = []
    for f, r in zip(clamp, q["r_mm"]):
        pads = "".join(f'<body pos="{r / 1000} {s * 0.06} 0"><joint type="slide" axis="0 1 0" damping="20"/><geom type="sphere" size="0.01" '
                       f'mass="50" solref="0.002 1" solimp="0.99 0.999 0.001" friction="{q["mu"]} 0 0" condim="3"/></body>' for s in (-1, 1))
        w = mujoco.MjModel.from_xml_string(f"""<mujoco><option gravity="0 0 0" timestep="0.0002" cone="elliptic" impratio="50"/><worldbody>
          <body><joint name="w" type="hinge" axis="0 1 0"/><geom type="cylinder" size="0.2 0.05" euler="90 0 0" mass="1e6" friction="0 0 0"
          condim="3"/></body>{pads}</worldbody></mujoco>""")
        s = mujoco.MjData(w)
        s.qvel[0] = 2.0; s.qfrc_applied[1], s.qfrc_applied[2] = f, -f
        seen, turn, n = np.zeros(2), 0.0, 5000
        for k in range(2 * n):
            mujoco.mj_step(w, s)
            if k >= n:
                seen += _contact_sums(w, s) / n; turn += float(s.qfrc_constraint[0]) / n
        if abs(seen[0] / seen[1] / q["mu"] - 1) > 0.002 or abs(seen[1] / (2 * f) - 1) > 0.002:
            raise RuntimeError(f"MuJoCo's pads did not deliver the force and friction they were given: {seen}")
        torque.append(abs(turn))
    return [f / x * 10 for f, x in zip(clamp, ac)], torque


def brake_pressure_refs(_c: dict) -> dict:
    return {"Politecnico di Torino thesis": [q["front_bar"] + q["rear_bar"] for q in P18["cases"]] + [None] * 4,
            "WPI report": [None] * 2 + [WPI["front_bar"], WPI["rear_bar"]] + [None] * 2, "MuJoCo": [None] * 4 + list(_mujoco_brakes()[0])}


def brake_bias(_c: dict) -> list:
    from suspension.brake_bias import BrakeHydraulics
    f, r = P18["cases"][0]["front_bar"], P18["cases"][0]["rear_bar"]
    one = BrakeHydraulics(pedal_ratio=3.0, bar_front=f / (f + r), mc_bore_front_mm=16.0, mc_bore_rear_mm=16.0, piston_front_mm=24.0,
                          piston_rear_mm=24.0, pistons_per_side_front=2, pistons_per_side_rear=1, r_eff_front_mm=94.0,
                          r_eff_rear_mm=83.0, mu_pad_front=0.4, mu_pad_rear=0.4)
    two = BrakeHydraulics(bar_front=0.5, mc_bore_front_mm=WPI["mc_front_mm"], mc_bore_rear_mm=WPI["mc_rear_mm"],
                          pistons_per_side_front=1, pistons_per_side_rear=1, r_eff_front_mm=80.0, r_eff_rear_mm=80.0)
    q = MECH
    three = BrakeHydraulics(pedal_ratio=q["ratio"], bar_front=(q["bar_mm"] / 2 + q["offset_mm"]) / q["bar_mm"], mc_bore_front_mm=q["mc_mm"][0],
                            mc_bore_rear_mm=q["mc_mm"][1], piston_front_mm=24.0, piston_rear_mm=24.0, pistons_per_side_front=2,
                            pistons_per_side_rear=1, r_eff_front_mm=94.0, r_eff_rear_mm=83.0, mu_pad_front=0.4, mu_pad_rear=0.4)
    return [one.bias(), two.bias(), three.bias()]


def brake_bias_refs(_c: dict) -> dict:
    t = _mujoco_brakes()[1]
    return {"Politecnico di Torino thesis": [0.65, None, None], "WPI report": [None, 0.719, None], "MuJoCo": [None, None, t[0] / (t[0] + t[1])]}


# ---- stopping energy --------------------------------------------------------------------------------------------------
def stopping_energy(c: dict) -> list:
    from suspension.brake_thermal import BrakeThermalModel, BrakeThermalParams
    m, q = BrakeThermalModel(BrakeThermalParams()), c["car"]
    kw = {"front_bias": 0.6, "diameter_mm": 220.0, "thickness_mm": 5.0}
    turn = 1 + 4 * q["wheel_inertia_kgm2"] / q["wheel_radius_m"] ** 2 / q["mass_kg"]
    return [m.single_stop(mass_kg=1500.0, v0_ms=11.1, rotating_mass_factor=1.0, **kw).q_total_j,
            m.single_stop(mass_kg=q["mass_kg"], v0_ms=q["v0_ms"], rotating_mass_factor=turn, **kw).q_total_j]


def _stop_mujoco(q: dict) -> float:
    """The body slides, four wheels roll with it (constraint), a brake torque at each hub stops the car."""
    import mujoco
    r = q["wheel_radius_m"]
    wheels = "".join(f'<body><joint name="w{i}" type="hinge" axis="0 1 0"/><inertial pos="0 0 0" mass="1e-6" diaginertia="{q["wheel_inertia_kgm2"]} '
                     f'{q["wheel_inertia_kgm2"]} {q["wheel_inertia_kgm2"]}"/></body>' for i in range(4))
    ten = "".join(f'<fixed name="t{i}"><joint joint="x" coef="1"/><joint joint="w{i}" coef="{-r}"/></fixed>' for i in range(4))
    eq = "".join(f'<tendon tendon1="t{i}" solref="0.002 1" solimp="0.9999 0.9999 0.001"/>' for i in range(4))
    m = mujoco.MjModel.from_xml_string(f"""<mujoco><option gravity="0 0 0" timestep="0.0002"/><worldbody><body><joint name="x" type="slide"
      axis="1 0 0"/><inertial pos="0 0 0" mass="{q['mass_kg']}" diaginertia="1 1 1"/>{wheels}</body></worldbody>
      <tendon>{ten}</tendon><equality>{eq}</equality></mujoco>""")
    d = mujoco.MjData(m)
    d.qvel[0] = q["v0_ms"]; d.qvel[1:] = q["v0_ms"] / r
    d.qfrc_applied[1:] = [-300.0, -300.0, -200.0, -200.0]
    heat = 0.0
    while d.qvel[0] > 0 and d.time < 10:
        before = d.qvel[1:].copy()
        mujoco.mj_step(m, d)
        heat -= float(d.qfrc_applied[1:] @ (before + d.qvel[1:])) / 2 * m.opt.timestep
    return heat


def stopping_energy_refs(c: dict) -> dict:
    q = c["car"]
    octv = _octave(f"""m={q['mass_kg']}; I={q['wheel_inertia_kgm2']}; r={q['wheel_radius_m']}; T=1000;
f=@(t,y)[-T/r/(m+4*I/r^2); T*y(1)/r]; function [v,s,d]=stopped(t,y) v=y(1); s=1; d=-1; end
o=odeset('RelTol',1e-9,'AbsTol',1e-9,'Events',@stopped); [t,y]=ode45(f,[0 20],[{q['v0_ms']};0],o); printf('%.12g\\n',y(end,2));""")
    return {"published problem (Cedarville)": [92408.0, None], "MuJoCo": [None, _stop_mujoco(q)], "Octave": [None, octv[0]]}


# ---- PIV --------------------------------------------------------------------------------------------------------------
def _piv_pairs() -> list:
    import cv2
    import openpiv
    base = Path(openpiv.__file__).parent / "data" / "test1"
    real = [cv2.imread(str(base / f"exp1_001_{s}.bmp"), cv2.IMREAD_GRAYSCALE).astype(float) for s in "ab"]
    rng = np.random.default_rng(20261222)
    n, size = 6000, 384
    px, py = rng.uniform(-10, size + 10, n), rng.uniform(-10, size + 10, n)

    def picture(x, y):
        im = np.zeros((size + 40, size + 40)); ix, iy = np.round(x).astype(int), np.round(y).astype(int)
        for u in range(-5, 6):
            for w in range(-5, 6):
                cx, cy = ix + u, iy + w
                ok = (cx > -20) & (cx < size + 20) & (cy > -20) & (cy < size + 20)
                np.add.at(im, (cy[ok] + 20, cx[ok] + 20), 200 * np.exp(-((cx - x) ** 2 + (cy - y) ** 2)[ok] / (2 * 1.2 ** 2)))
        return im[20:-20, 20:-20]
    return [real, [picture(px, py), picture(px + 3.4, py - 1.7)]]


def _piv_kinematik(a, b):
    from suspension.aero import FramePair, PIVProcessor
    from suspension.aero.piv import LaserSheetPlane, PIVProvenance, SheetOrientation
    prov = PIVProvenance(facility="benchmark", plane=LaserSheetPlane(SheetOrientation.XZ_SYMMETRY, 0.0), dt_us=1e6, magnification_m_per_px=1.0)
    f = PIVProcessor(window_px=32, overlap=0.5).process(FramePair(a, b, 1e6), prov)
    return f.u, -f.v, f.valid                                                  # px, image x right and y down


def _windows(shape):
    return [(r, q) for r in range(0, shape[0] - 31, 16) for q in range(0, shape[1] - 31, 16)]


def piv(_c: dict) -> list:
    out = []
    for a, b in _piv_pairs():
        u, v, ok = _piv_kinematik(a, b)
        out += np.where(ok, u, np.nan).ravel().tolist() + np.where(ok, v, np.nan).ravel().tolist()
    return [None if math.isnan(x) else x for x in out]


def _piv_openpiv(a, b):
    from openpiv.pyprocess import extended_search_area_piv
    u, v, *_ = extended_search_area_piv(a.astype(np.int32), b.astype(np.int32), window_size=32, overlap=16, search_area_size=32)
    return np.asarray(u).ravel(), np.asarray(v).ravel()


def _piv_opencv(a, b, reach: int = 12):
    """Each whole window of the first image searched for in a larger region of the second."""
    import cv2
    u, v, big = [], [], cv2.copyMakeBorder(b.astype(np.float32), reach, reach, reach, reach, cv2.BORDER_REFLECT)
    for r, q in _windows(a.shape):
        s = cv2.matchTemplate(big[r:r + 32 + 2 * reach, q:q + 32 + 2 * reach], a[r:r + 32, q:q + 32].astype(np.float32), cv2.TM_CCOEFF_NORMED)
        i, j = np.unravel_index(np.argmax(s), s.shape)

        def part(m, z, p):                                                     # parabola through three scores
            den = m - 2 * z + p
            return 0.0 if den == 0 else 0.5 * (m - p) / den
        dy = part(s[i - 1, j], s[i, j], s[i + 1, j]) if 0 < i < 2 * reach else 0.0
        dx = part(s[i, j - 1], s[i, j], s[i, j + 1]) if 0 < j < 2 * reach else 0.0
        u.append(j - reach + dx); v.append(i - reach + dy)
    return np.array(u), np.array(v)


def _piv_skimage(a, b):
    from skimage.registration import phase_cross_correlation
    uv = [phase_cross_correlation(a[r:r + 32, q:q + 32] - a[r:r + 32, q:q + 32].mean(), b[r:r + 32, q:q + 32] - b[r:r + 32, q:q + 32].mean(),
                                  upsample_factor=50, normalization=None)[0] for r, q in _windows(a.shape)]
    return -np.array(uv)[:, 1], -np.array(uv)[:, 0]


def piv_refs(_c: dict) -> dict:
    out = {}
    for name, f in (("OpenPIV", _piv_openpiv), ("OpenCV", _piv_opencv), ("scikit-image", _piv_skimage)):
        out[name] = [float(x) for a, b in _piv_pairs() for part in f(a, b) for x in part]
    return out


# ---- pressure taps ----------------------------------------------------------------------------------------------------
def _tap_cn(x_up, cp_up, x_lo, cp_lo) -> float:
    """Cp at the taps turned into transducer volts (each channel its own span and zero), then through KinematiK."""
    from suspension.aero.pressure_tap import RawPressureScan, ScanProvenance, TapCalibration, TapLocation, WingSurface
    rng = np.random.default_rng(1)
    prov = ScanProvenance(facility="benchmark", rho=1.225, speed_ms=30.0, p_static_inf_pa=-40.0)
    q, taps, cal, volts = 0.5 * 1.225 * 30.0 ** 2, [], {}, []
    for side, xs, cps in ((WingSurface.SUCTION, x_up, cp_up), (WingSurface.PRESSURE, x_lo, cp_lo)):
        for k, (x, cp) in enumerate(zip(xs, cps)):
            t = TapLocation(f"{side.value}{k}", x_over_c=float(x), surface=side)
            span, zero = rng.uniform(300, 700), rng.uniform(-0.05, 0.05)
            taps.append(t); cal[t.tap_id] = TapCalibration(span, zero, is_calibrated=True); volts.append((cp * q - 40.0) / span + zero)
    return RawPressureScan(np.array([volts, volts]), taps, cal).to_cp(prov).normal_load_coefficient("main")


X30 = 0.5 * (1 - np.cos(math.pi * (np.arange(30) + 0.5) / 30))                             # 30 taps a side, closer at the ends


def _joukowski(alpha: float = math.radians(4.0)):
    """Cp on both sides of a 12 %-class Joukowski aerofoil from the map z = s + 1/s, and its exact normal force."""
    mu = complex(-0.10, 0.08); R = abs(1 - mu); beta = math.asin(mu.imag / R)
    th = np.linspace(-beta + 1e-6, 2 * math.pi - beta - 1e-6, 20001); s = mu + R * np.exp(1j * th); z = s + 1 / s
    gam = 4 * math.pi * R * math.sin(alpha + beta)
    w = (np.exp(-1j * alpha) - R ** 2 * np.exp(1j * alpha) / (s - mu) ** 2 + 1j * gam / (2 * math.pi * (s - mu))) / (1 - 1 / s ** 2)
    cp = 1 - np.abs(w) ** 2; i = int(np.argmin(z.real)); c = z.real.max() - z.real.min(); x = (z.real - z.real.min()) / c
    return x[:i + 1][::-1], cp[:i + 1][::-1], x[i:], cp[i:], 2 * gam / c * math.cos(alpha)


def _su2_section():
    s = json.loads((BENCH / "su2.json").read_text())["section"]
    x, y, cp = (np.array(s[k]) for k in ("x", "y", "cp"))
    camber = np.where(x < 0.4, 0.04 / 0.16 * (0.8 * x - x * x), 0.04 / 0.36 * (0.2 + 0.8 * x - x * x))
    sides = [(x[m][o], cp[m][o]) for m in (y >= camber, y < camber) for o in [np.argsort(x[m])]]
    return sides, s["cn"]


#: Coles and Wadcock, NACA 4412, 13.87 deg, Re 1.52 million: x/c, y/c, Cp from the lower trailing edge round the nose
#: (NASA turbulence modelling resource, naca4412.cp.expt.dat, public domain)
COLES = np.array(json.loads((BENCH / "coles_wadcock_naca4412.json").read_text())["x_y_cp"])


def pressure_taps(_c: dict) -> list:
    xu, cu, xl, cl, _ = _joukowski()
    (su, sl), _ = _su2_section()
    n = int(np.argmin(COLES[:, 0]))
    return [_tap_cn(X30, np.interp(X30, xu, cu), X30, np.interp(X30, xl, cl)),
            _tap_cn(X30, np.interp(X30, *su), X30, np.interp(X30, *sl)),
            _tap_cn(COLES[n:, 0], COLES[n:, 2], COLES[:n + 1, 0], COLES[:n + 1, 2])]


def pressure_taps_refs(_c: dict) -> dict:
    # Octave: the closed contour integral of -Cp dn through the measured points, by the panel normals
    pts = ";".join(f"{x} {y} {c}" for x, y, c in COLES)
    oc = _octave(f"m=[{pts}]; m=[m;m(1,:)]; d=diff(m); c=(m(1:end-1,3)+m(2:end,3))/2; printf('%.12g\\n', abs(sum(c.*d(:,1))));")
    return {"exact Joukowski": [_joukowski()[4], None, None], "SU2": [None, _su2_section()[1], None],
            "measured taps, Octave contour integral": [None, None, oc[0]]}


# ---- underfloor -------------------------------------------------------------------------------------------------------
def underfloor(c: dict) -> list:
    import underbody_diffuser_benchmark as ub
    from suspension.aero import underfloor as uf
    e, k = c["ehirim"], c["kekus_kumor"]
    x = np.linspace(0, k["length_m"], 400); r, ramp = k["nose_radius_m"], k["length_m"] - k["diffuser_length_m"]
    gap = (k["h_m"] + np.where(x < r, r - np.sqrt(np.clip(r * r - (r - x) ** 2, 0, None)), 0)
           + np.where(x > ramp, (x - ramp) * math.tan(math.radians(k["diffuser_deg"])), 0))
    w = np.full_like(x, k["width_m"])
    kk = -uf._solve_channel(x, gap * w, w, 20.0, k["width_m"] * k["height_m"], 1.225, uf.DEFAULT_DISCHARGE).c_lift
    south = ub.S["CL_measured_fig2a"]
    return [*(ub.cl(float(t), float(h)) for t in ("5", "10") for h in south[t]), ub.cl(e["ramp_deg"], e["h_over_d"]), kk,
            *(ub.cl(float(t), float(h)) for t, h in c["su2_cases_theta_h_over_d"])]


def underfloor_refs(c: dict) -> dict:
    import underbody_diffuser_benchmark as ub
    m = [v for t in ("5", "10") for v in ub.S["CL_measured_fig2a"][t].values()]
    out = {"Southampton tunnel 2003": m + [None] * 6, "Cranfield tunnel 2019": [None] * 6 + [c["ehirim"]["cl"]] + [None] * 5,
            "Southampton tunnel, rake body": [None] * 7 + [c["kekus_kumor"]["cl"]] + [None] * 4}
    floor = json.loads((BENCH / "su2.json").read_text()).get("floor")          # registered, but not run to convergence
    if floor:
        su2 = {(f["theta_deg"], f["h_over_d"]): f["cl_floor"] for f in floor}
        out["SU2, two-dimensional"] = [None] * 8 + [su2[float(t), float(h)] for t, h in c["su2_cases_theta_h_over_d"]]
    return out


# ---- voltage drop -----------------------------------------------------------------------------------------------------
def voltage_drop(c: dict) -> list:
    from suspension.harness import WireRun
    return [WireRun("w", "electrics", gauge_awg=int(g), path_mm=[(0, 0, 0), (1e6, 0, 0)], strip_mm=0.0).voltage_drop_v(1.0, t)
            for g in c["nbs_ohm_per_km"] for t in c["temps_c"]]


def _drop_ngspice(c: dict) -> list:
    """The wire as a copper bar with the definition's diameter, split into 20 resistors with a temperature coefficient."""
    out = []
    for g in c["nbs_ohm_per_km"]:
        d = 0.127e-3 * 92 ** ((36 - int(g)) / 39)
        for t in c["temps_c"]:
            r = "".join(f"R{i} {i} {i + 1} {1.7241e-8 * 1000 / 20 / (math.pi * d * d / 4):.12g} tc1=0.00393\n" for i in range(20))
            net = f"wire\nI1 0 0a 0\nI2 20 0 -1\nVg 0 0b 0\nRg 0b 0 1\n{r}Rx 0a 0 1\n.options tnom=20 temp={t}\n.control\nop\nprint v(20)\nquit\n.endc\n.end\n"
            out.append(abs(float(re.search(r"v\(20\) = (\S+)", _cli(["ngspice", "-b", "n.cir"], {"n.cir": net})).group(1))))
    return out


def _drop_pandapower(c: dict) -> list:
    import pandapower as pp
    out = []
    for row in c["nbs_ohm_per_km"].values():
        for r in row:
            net = pp.create_empty_network()
            a, b = (pp.create_bus(net, vn_kv=0.4) for _ in range(2))
            pp.create_ext_grid(net, a); pp.create_load(net, b, p_mw=1e-4)
            pp.create_line_from_parameters(net, a, b, length_km=1.0, r_ohm_per_km=r, x_ohm_per_km=1e-9, c_nf_per_km=0.0, max_i_ka=1.0)
            pp.runpp(net, tolerance_mva=1e-12, numba=False)
            out.append((1 - float(net.res_bus.vm_pu[b])) * 400 / math.sqrt(3) / (float(net.res_line.i_ka.iloc[0]) * 1000))
    return out


def voltage_drop_refs(c: dict) -> dict:
    return {"NBS Handbook 100": [v for row in c["nbs_ohm_per_km"].values() for v in row], "ngspice": _drop_ngspice(c), "pandapower": _drop_pandapower(c)}


# ---- launch -----------------------------------------------------------------------------------------------------------
def _launch(c: dict, cda: float, crr: float) -> float:
    from powertrain.engine import DrivetrainParams, MotorCurve, simulate_launch
    q = c["car"]
    motor = MotorCurve(np.array([0.0, 1e6]), np.array([5000.0, 5000.0]), 1e6)               # far more torque than grip
    return simulate_launch(DrivetrainParams(motor, mass_kg=q["mass_kg"], mu=q["mu"], driven_weight_frac=q["driven_weight_frac"], cg_height_m=q["cg_height_m"],
                                            wheelbase_m=q["wheelbase_m"], cda_m2=cda, crr=crr, rot_inertia_factor=1.0)).time_to_distance_s


def launch(c: dict) -> list:
    return [_launch(c, 0.0, 0.0), _launch(c, 1.1, 0.015)]


def _launch_mujoco(q: dict) -> float:
    """A rigid car standing on four contacts on a heavy belt that moves forward faster than the car, with friction
    under the rear contacts only: the belt pushes with mu times whatever load they carry, as spinning tyres do on a road,
    and the load shift comes from the contacts. (Light spinning wheels do not work: MuJoCo's soft contact stops them with
    almost no force.)"""
    import mujoco
    r, b = 0.05, q["wheelbase_m"]; back = b * (1 - q["driven_weight_frac"])
    w = "".join(f'<geom type="sphere" size="{r}" pos="{x} {y} {r - q["cg_height_m"]}" mass="0" priority="1" friction="{mu} 0 0"/>'
                for x, mu in ((b - back, 0), (-back, q["mu"])) for y in (0.6, -0.6))
    m = mujoco.MjModel.from_xml_string(f"""<mujoco><option timestep="0.0005" gravity="0 0 -9.81" cone="elliptic" impratio="50"/>
      <default><geom solref="0.01 1" solimp="0.95 0.99 0.001"/></default><worldbody>
      <body pos="0 0 -1"><joint name="belt" type="slide" axis="1 0 0"/><geom type="box" size="1000 5 1" mass="1e7" friction="0 0 0"/></body>
      <body pos="0 0 {q['cg_height_m']}"><freejoint/><inertial pos="0 0 0" mass="{q['mass_kg']}" diaginertia="40 120 130"/>{w}</body>
      </worldbody></mujoco>""")
    d = mujoco.MjData(m)
    x = 1                                                                      # the car's own forward coordinate
    for _ in range(2000):                                                      # settle on the contacts, belt still
        mujoco.mj_step(m, d)
    x0, t0, seen = float(d.qpos[x]), d.time, np.zeros(2)
    while d.qpos[x] - x0 < 75.0 and d.time < 30:
        d.qvel[0] = float(d.qvel[x]) + 1.0                                     # the belt stays 1 m/s ahead of the car
        mujoco.mj_step(m, d)
        seen += _contact_sums(m, d)
    if abs(seen[0] / seen[1] / q["mu"] - 1) > 0.002 or abs(d.qpos[4] - 1) > 1e-4:
        raise RuntimeError(f"MuJoCo's contacts did not deliver the friction they were given, or the car pitched: {seen}, {d.qpos}")
    return d.time - t0


def launch_refs(c: dict) -> dict:
    q = c["car"]
    a = q["mu"] * G * q["driven_weight_frac"] / (1 - q["mu"] * q["cg_height_m"] / q["wheelbase_m"])
    octv = _octave(f"""1;
function dy=car(t,y,cda,crr) m={q['mass_kg']};g=9.81;mu={q['mu']};L={q['wheelbase_m']};h={q['cg_height_m']};
 R=0.5*1.225*cda*y(2)^2+crr*m*g; dy=[y(2);(mu*m*g*{q['driven_weight_frac']}-R)/(m*(1-mu*h/L))]; end
function [v,s,d]=done(t,y) v=y(1)-75; s=1; d=1; end
o=odeset('RelTol',1e-9,'AbsTol',1e-9,'Events',@done);
for k=[0 0;1.1 0.015]' [t,y]=ode45(@(t,y)car(t,y,k(1),k(2)),[0 30],[0;0],o); printf('%.12g\\n',t(end)); end""")
    return {"closed form (Gillespie)": [math.sqrt(150 / a), None], "MuJoCo": [_launch_mujoco(q), None], "Octave": octv}


# ---- scoring ----------------------------------------------------------------------------------------------------------
def _worst(name: str, c: dict, k: list, r: list) -> dict:
    """The worst difference over the points this reference covers (None = not covered by it, or not valid)."""
    if len(k) != len(r):
        raise RuntimeError(f"{name}: {len(k)} values against {len(r)}")
    pairs = [(i, a, b) for i, (a, b) in enumerate(zip(k, r)) if a is not None and b is not None]
    i, a, b = (np.array(x, float) for x in zip(*pairs))
    d = np.abs(a - b)
    if name == "lap_time":
        t, v = d[0] / b[0], float((d[1:] / b[1:]).max())
        return {"lap_time_rel": float(t), "corner_speed_rel": v, "passes": bool(t <= c["limit_rel_time"] and v <= c["limit_rel_corner_speed"])}
    if name == "tyre_formula":
        key = [(f.name, *p[[0, 2]]) for f, pts in _tyre_points() for p in pts]
        key += ["commonroad"] * (len(k) - len(key))
        peak: dict = {}
        for n, bb in zip(i.astype(int), b):
            peak[key[n]] = max(peak.get(key[n], 0.0), abs(bb))
        tol = np.array([max(c["limit_abs_N"], c["limit_rel_to_peak"] * peak[key[n]]) for n in i.astype(int)])
        return {"points": len(d), "worst_N": float(d.max()), "worst_of_limit": float((d / tol).max()), "passes": bool((d <= tol).all())}
    if name == "piv":
        med, near = float(np.median(d)), float((d <= 0.5).mean())
        return {"vectors": len(d) // 2, "median_px": med, "within_half_px": near,
                "passes": bool(med <= c["limit_median_px"] and near >= c["limit_fraction_within_half_px"])}
    if name == "brake_bias":
        return {"worst_abs": float(d.max()), "passes": bool(d.max() <= c["limit_abs"])}
    rel = d / np.abs(b)
    lim = c["limit_rel"]
    return {"worst_rel": float(rel.max()), "passes": bool(rel.max() <= lim)}


def run(names=None) -> dict:
    out = {}
    for name in names or REG:
        c, here = REG[name], globals()
        k, refs = here[name](c), here[name + "_refs"](c)
        out[name] = {"kinematik": k, "references": refs, "scores": {t: _worst(name, c, k, v) for t, v in refs.items()}}
        out[name]["passes"] = all(s["passes"] for s in out[name]["scores"].values())
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--openlap"); ap.add_argument("--tyrelib"); ap.add_argument("--only", nargs="*"); ap.add_argument("--out", default="results_batch3.json")
    args = ap.parse_args()
    PATHS.update(openlap=args.openlap, tyrelib=args.tyrelib)
    res = run(args.only)
    if not args.only:
        (BENCH / args.out).write_text(json.dumps(res) + "\n")
    for name, r in res.items():
        for tool, s in r["scores"].items():
            nums = "  ".join(f"{k} {v:.3g}" for k, v in s.items() if k != "passes")
            print(f"{name:16s} {tool:40s} {'PASS' if s['passes'] else 'MISS'}  {nums}")
    sys.exit(0 if all(r["passes"] for r in res.values()) else 1)
