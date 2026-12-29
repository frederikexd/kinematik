# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""The parts that came with the 2027 rules, each against at least three outside checks: tools, official results or
published numbers. Limits: benchmarks/three_tools/limits_batch4.json, registered before the run.

    pip install openseespy mujoco PyNiteFEA scikit-fem sectionproperties shapely pandas      # and CalculiX, Octave
    python scripts/three_tools_batch4.py [results file name]                                 # exit 1 on any miss

The official results are in benchmarks/three_tools/official_results_2026.json. The values of the 2027 SES were read from
the filled-in and recalculated spreadsheet, which is not part of KinematiK.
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
from three_tools_benchmark import _cli                                                        # noqa: E402

BENCH = ROOT / "benchmarks" / "three_tools"
REG = json.loads((BENCH / "limits_batch4.json").read_text())["checks"]
OFFICIAL = json.loads((BENCH / "official_results_2026.json").read_text())
SES = json.loads((BENCH / "ses_2027_values.json").read_text())
G = 9.81
EVENTS = {"accel": "acceleration", "skid": "skidpad", "auto": "autocross", "endur": "endurance"}


# ---- points -----------------------------------------------------------------------------------------------------------
def _official(book: str) -> list:
    """(event, time, fastest time, printed points) of every scored run."""
    res = OFFICIAL[book]["results"]
    best = res.get("best") or {e: min(t for t, _ in rows) for e, rows in res.items()}
    return [(e, t, best[e], p) for e, rows in res.items() if e in EVENTS for t, p in rows]


def event_points(c: dict) -> list:
    from suspension import lapsim, rulebook
    out = []
    for book in ("fsae", "fs", "fsuk"):
        with rulebook.using(book):
            out += [lapsim.event_points(EVENTS[e], t, b) for e, t, b, _ in _official(book)]
    return out


def event_points_refs(c: dict) -> dict:
    names = dict(zip(("fsae", "fs", "fsuk"), ("Formula SAE Michigan 2026", "Formula Student Germany 2026", "Formula Student UK 2026")))
    rows = [(book, p) for book in names for *_, p in _official(book)]
    return {name: [p if b == book else None for b, p in rows] for book, name in names.items()}


# ---- module columns --------------------------------------------------------------------------------------------------
def _columns(c: dict) -> list:
    """(shape, sizes, KinematiK's section, length mm, held) for every registered column."""
    from suspension import module_crush as mc
    out = []
    for shape, *size in c["sections_mm"]:
        s = mc.flat_plate(*size) if shape == "plate" else mc.hollow_box(*size)
        out += [(shape, size, s, ratio * math.sqrt(s.i_min_mm4 / s.area_mm2), held)
                for ratio in c["length_over_sqrt_i_over_a"] for held in (True, False)]
    return out


def module_columns(c: dict) -> list:
    """The registered columns, then the twelve filled-in cases of the SES."""
    from suspension import module_crush as mc
    out = [mc.column_strength_n(s, length, c["e_mpa"], c["strength_mpa"], 0.5 if held else 1.0)[0]
           for _, _, s, length, held in _columns(c)]
    return out + [mc.check_direction(way, kg, [mc.Section(area, i)] * n, length, *mc.MATERIALS_60C[mat], modules_in_row=row).strength_n
                  for mat, kg, way, row, n, area, i, length, _, _ in SES["columns"]]


def _column_opensees(e, a, i, length, held) -> float:
    """The first bending frequency squared falls to zero at the buckling load, found by halving the interval."""
    import openseespy.opensees as ops
    n = 40

    def omega2(p):
        ops.wipe(); ops.model("basic", "-ndm", 2, "-ndf", 3)
        for k in range(n + 1):
            ops.node(k, length * k / n, 0.0); ops.mass(k, 1.0, 1.0, 1e-9)
        ops.fix(0, 1, 1, int(held)); ops.fix(n, 0, 1, int(held)); ops.geomTransf("Corotational", 1)
        for k in range(n):
            ops.element("elasticBeamColumn", k + 1, k, k + 1, a, e, i, 1)
        ops.timeSeries("Linear", 1); ops.pattern("Plain", 1, 1); ops.load(n, -p, 0.0, 0.0)
        ops.constraints("Plain"); ops.numberer("RCM"); ops.system("FullGeneral"); ops.test("NormDispIncr", 1e-9, 50)
        ops.algorithm("Newton"); ops.integrator("LoadControl", 0.1); ops.analysis("Static")
        if ops.analyze(10) != 0:
            raise RuntimeError("OpenSees: column did not converge")
        lam = min(ops.eigen("-fullGenLapack", 3)); ops.wipe()
        return lam
    lo, hi = 0.0, 2.0 * math.pi ** 2 * e * i / (0.5 * length if held else length) ** 2
    for _ in range(14):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if omega2(mid) > 0 else (lo, mid)
    return (lo + hi) / 2


def _column_calculix(e, shape, size, length, held) -> float:
    n = 40
    if shape == "plate":
        sec, dims = "RECT", f"{min(size)}, {max(size)}"                   # first size along the bending direction
    else:
        a, b, t = max(size[:2]), min(size[:2]), size[2]
        sec, dims = "BOX", f"{b}, {a}, {t}, {t}, {t}, {t}"
    ends = "1, 1, 6" if held else "1, 1, 4"
    far = f"{2 * n + 1}, 2, 6" if held else f"{2 * n + 1}, 2, 3"
    deck = ["*NODE, NSET=ALL", *[f"{k + 1}, {length * k / (2 * n):.9f}, 0, 0" for k in range(2 * n + 1)],
            "*ELEMENT, TYPE=B32R, ELSET=E", *[f"{k + 1}, {2 * k + 1}, {2 * k + 2}, {2 * k + 3}" for k in range(n)],
            "*MATERIAL, NAME=M", "*ELASTIC", f"{e}, 0.3", f"*BEAM SECTION, ELSET=E, MATERIAL=M, SECTION={sec}", dims, "0, 0, 1",
            "*BOUNDARY", ends, far, "*STEP", "*BUCKLE", "2", "*CLOAD", f"{2 * n + 1}, 1, -1.", "*END STEP"]
    dat = _cli(["ccx", "job"], {"job.inp": "\n".join(deck) + "\n"}, "job.dat")
    return float(re.search(r"^\s+1\s+(\S+)", dat, re.M).group(1))


def _column_skfem(e, i, length, held) -> float:
    import skfem
    from scipy.linalg import eigh
    from skfem.helpers import d, dd, ddot, dot
    basis = skfem.Basis(skfem.MeshLine(np.linspace(0, length, 41)), skfem.ElementLineHermite())
    k = skfem.BilinearForm(lambda u, v, _: e * i * ddot(dd(u), dd(v))).assemble(basis).toarray()
    g = skfem.BilinearForm(lambda u, v, _: dot(d(u), d(v))).assemble(basis).toarray()
    ends = basis.get_dofs(lambda x: (x[0] < 1e-9) | (x[0] > length - 1e-9))
    free = np.setdiff1d(np.arange(basis.N), ends.all() if held else ends.all("u"))
    return float(eigh(k[np.ix_(free, free)], g[np.ix_(free, free)], eigvals_only=True)[0])


def module_columns_refs(c: dict) -> dict:
    cols, e, no = _columns(c), c["e_mpa"], [None] * len(SES["columns"])
    refs = {"OpenSees": [_column_opensees(e, s.area_mm2, s.i_min_mm4, x, h) for _, _, s, x, h in cols],
            "CalculiX": [_column_calculix(e, shape, size, x, h) for shape, size, _, x, h in cols],
            "scikit-fem": [_column_skfem(e, s.i_min_mm4, x, h) for _, _, s, x, h in cols]}
    return {**{t: v + no for t, v in refs.items()}, "2027 SES": [None] * len(cols) + [row[-1] for row in SES["columns"]]}


# ---- tube sections ---------------------------------------------------------------------------------------------------
def tube_sections(c: dict) -> list:
    from suspension.tubeframe import TubeSpec
    return [v for od, w in c["tubes_od_wall_mm"] for v in (TubeSpec("t", od, w).area_mm2, TubeSpec("t", od, w).I_mm4)]


def tube_sections_refs(c: dict) -> dict:
    from sectionproperties.analysis import Section
    from sectionproperties.pre.library import circular_hollow_section
    from shapely.geometry import Point
    out = {"sectionproperties": [], "Shapely": []}
    for od, w in c["tubes_od_wall_mm"]:
        s = Section(circular_hollow_section(d=od, t=w, n=256).create_mesh(mesh_sizes=[w * w]))
        s.calculate_geometric_properties()
        out["sectionproperties"] += [s.get_area(), s.get_ic()[0]]
        ring = Point(0, 0).buffer(od / 2, quad_segs=1000).difference(Point(0, 0).buffer(od / 2 - w, quad_segs=1000))
        inertia = 0.0
        for line, sign in ((ring.exterior, 1.0), (ring.interiors[0], -1.0)):
            x, y = np.array(line.coords).T
            cross = x[:-1] * y[1:] - x[1:] * y[:-1]
            inertia += sign * abs(np.sum(cross * (y[:-1] ** 2 + y[:-1] * y[1:] + y[1:] ** 2)) / 12.0)
        out["Shapely"] += [ring.area, inertia]
    return {**out, "2027 SES": [float(v) for v in SES["tubes"]]}


# ---- battery mounts --------------------------------------------------------------------------------------------------
def _mount_cases(c: dict) -> list:
    return [(m, "corners", 4) for m in c["pack_kg"]] + [(m, "even", n) for m in c["pack_kg"] for n in c["mounts"]]


def pack_mounts(c: dict) -> list:
    from suspension import module_crush as mc, rulebook
    out = []
    for m, how, n in _mount_cases(c):
        with rulebook.using("fsae" if how == "corners" else "fs"):
            out.append(mc.pack_attachment(m, how == "corners", n)[1])
    return out


def _mount_points(n: int) -> list:
    """n mounts around the pack's center of mass, in pairs on its two sides (m)."""
    xs = np.linspace(-0.25, 0.25, n // 2) if n > 2 else [0.0]
    return [(float(x), y, 0.0) for x in xs for y in (-0.2, 0.2)]


def _mounts_mujoco(m: float, n: int) -> float:
    import mujoco
    eq = "".join(f'<connect body1="p" anchor="{x} {y} {z}" solref="-1e9 -1e5" solimp="0.9999 0.9999 0.001"/>' for x, y, z in _mount_points(n))
    model = mujoco.MjModel.from_xml_string(
        f'<mujoco><option gravity="{40 * G} 0 0" tolerance="1e-14" iterations="500" cone="elliptic"/><worldbody><body name="p"><freejoint/>'
        f'<geom type="box" size="0.25 0.2 0.1" mass="{m}" contype="0" conaffinity="0"/></body></worldbody><equality>{eq}</equality></mujoco>')
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    return float(max(np.linalg.norm(data.efc_force[3 * k:3 * k + 3]) for k in range(n)))


def _mounts_opensees(m: float, n: int) -> float:
    import openseespy.opensees as ops
    ops.wipe(); ops.model("basic", "-ndm", 3, "-ndf", 6); ops.node(0, 0.0, 0.0, 0.0); ops.geomTransf("Linear", 1, 0, 0, 1)
    ops.geomTransf("Linear", 2, 1, 0, 1); ops.uniaxialMaterial("Elastic", 1, 1e6)
    for k, (x, y, z) in enumerate(_mount_points(n), 1):
        ops.node(k, x, y, z); ops.node(100 + k, x, y, z); ops.fix(100 + k, 1, 1, 1, 1, 1, 1)
        ops.element("elasticBeamColumn", k, 0, k, 1.0, 1e13, 1e13, 1.0, 1.0, 1.0, 2 if abs(x) < 1e-9 else 1)
        ops.element("zeroLength", 100 + k, 100 + k, k, "-mat", 1, 1, 1, "-dir", 1, 2, 3)
    ops.fix(0, 0, 0, 0, 0, int(n == 2), 0)                                 # two mounts alone let the pack swing on their line
    ops.timeSeries("Linear", 1); ops.pattern("Plain", 1, 1); ops.load(0, m * 40 * G, 0, 0, 0, 0, 0)
    ops.constraints("Plain"); ops.numberer("RCM"); ops.system("FullGeneral"); ops.algorithm("Linear")
    ops.integrator("LoadControl", 1.0); ops.analysis("Static"); ops.analyze(1); ops.reactions()
    r = max(math.dist(ops.nodeReaction(100 + k)[:3], (0, 0, 0)) for k in range(1, n + 1)); ops.wipe()
    return r


def _mounts_pynite(m: float, n: int) -> float:
    from Pynite import FEModel3D
    f = FEModel3D(); f.add_material("s", 1e10, 4e9, 0.3, 0.0); f.add_section("s", 1.0, 1.0, 1.0, 1.0); f.add_node("c", 0, 0, 0)
    for k, (x, y, z) in enumerate(_mount_points(n)):
        f.add_node(f"m{k}", x, y, z); f.add_member(f"b{k}", "c", f"m{k}", "s", "s")
        for d in ("DX", "DY", "DZ"):
            f.def_support_spring(f"m{k}", d, 1e6)
    f.def_support("c", support_RY=n == 2)                                 # two mounts alone let the pack swing on their line
    f.add_node_load("c", "FX", m * 40 * G)
    f.analyze_linear()
    return max(math.dist((v.RxnFX["Combo 1"], v.RxnFY["Combo 1"], v.RxnFZ["Combo 1"]), (0, 0, 0)) for k, v in f.nodes.items() if k != "c")


def pack_mounts_refs(c: dict) -> dict:
    cases = _mount_cases(c)
    refs = {name: [f(m, n) for m, _, n in cases]
            for name, f in (("MuJoCo", _mounts_mujoco), ("OpenSees", _mounts_opensees), ("PyNite", _mounts_pynite))}
    return {**refs, "2027 SES": [SES["corner_mount_n"][str(m)] if how == "corners" else None for m, how, _ in cases]}


# ---- tilt table ------------------------------------------------------------------------------------------------------
def tilt_angle(c: dict) -> list:
    from suspension import rules_fsae as rf
    return [next(f.value for f in rf.check_vehicle({"track_front_mm": a, "track_rear_mm": b, "cg_height_mm": h,
                                                   "front_weight_pct": 50.0}) if "Rollover" in f.message)
            for a, b, h in c["track_mm_cg_mm"]]


def _bisect(uphill, lo=30.0, hi=80.0) -> float:
    for _ in range(40):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if uphill(mid) else (lo, mid)
    return (lo + hi) / 2


def _tilt_mujoco(tf, tr, h) -> float:
    """A rigid car on four small feet on a tilted table, let go for a short while: the tilt at which it starts to roll over."""
    import mujoco
    feet = "".join(f'<geom type="sphere" size="0.01" pos="{x} {y} {0.01 - h / 1000}"/>'
                   for x, t in ((0.8, tf), (-0.8, tr)) for y in (t / 2000, -t / 2000))
    model = mujoco.MjModel.from_xml_string(
        f'<mujoco><option timestep="0.001" cone="elliptic" impratio="100" solver="Newton" iterations="200" tolerance="1e-12"/>'
        f'<worldbody><geom type="plane" size="9 9 1" friction="50 0 0"/><body name="car" pos="0 0 {h / 1000}"><freejoint/>'
        f'<inertial pos="0 0 0" mass="300" diaginertia="60 150 180"/><geom type="sphere" size="0.001" contype="0" conaffinity="0" mass="0"/>'
        f'{feet.replace("/>", chr(32) + "friction=" + chr(34) + "50 0 0" + chr(34) + " mass=" + chr(34) + "0" + chr(34) + "/>")}'
        f'</body></worldbody></mujoco>')

    def up(deg):
        data = mujoco.MjData(model)
        for k in range(3000):                                              # settle flat first, then tilt and wait 2 s
            a = math.radians(deg) if k >= 1000 else 0.0
            model.opt.gravity[:] = 0.0, -G * math.sin(a), -G * math.cos(a)
            mujoco.mj_step(model, data)
        return bool(abs(2 * data.qpos[4]) < 0.01)                          # rolled less than 0.6 degrees: still on its feet
    return _bisect(up)


def _tilt_opensees(tf, tr, h) -> float:
    """The same car on four supports that only push: the tilt at which the uphill pair is unloaded."""
    import openseespy.opensees as ops

    def up(deg):
        w, s, cs = 300 * G, math.sin(math.radians(deg)), math.cos(math.radians(deg))
        ops.wipe(); ops.model("basic", "-ndm", 3, "-ndf", 6); ops.node(0, 0.0, 0.0, h / 1000); ops.geomTransf("Linear", 1, 0, 1, 0)
        ops.uniaxialMaterial("ENT", 1, 1e7); ops.uniaxialMaterial("Elastic", 2, 1e7); ops.uniaxialMaterial("Elastic", 3, 1e-3)
        ops.uniaxialMaterial("Parallel", 4, 1, 3)
        for k, (x, y) in enumerate(((0.8, tf / 2000), (0.8, -tf / 2000), (-0.8, tr / 2000), (-0.8, -tr / 2000)), 1):
            ops.node(k, x, y, 0.0); ops.node(10 + k, x, y, 0.0); ops.fix(10 + k, 1, 1, 1, 1, 1, 1)
            ops.element("elasticBeamColumn", k, 0, k, 1.0, 1e12, 1e12, 1.0, 1.0, 1.0, 1)
            ops.element("zeroLength", 10 + k, 10 + k, k, "-mat", 2, 2, 4, "-dir", 1, 2, 3)
        ops.timeSeries("Linear", 1); ops.pattern("Plain", 1, 1); ops.load(0, 0, -w * s, -w * cs, 0, 0, 0)
        ops.constraints("Plain"); ops.numberer("RCM"); ops.system("FullGeneral"); ops.test("NormDispIncr", 1e-9, 200)
        ops.algorithm("Newton"); ops.integrator("LoadControl", 1.0); ops.analysis("Static"); ops.analyze(1); ops.reactions()
        force = ops.nodeReaction(11)[2] + ops.nodeReaction(13)[2]; ops.wipe()
        return force > 1e-3 * w * 1e-2
    return _bisect(up)


def tilt_angle_refs(c: dict) -> dict:
    cars = c["track_mm_cg_mm"]
    return {"MuJoCo": [_tilt_mujoco(*x) for x in cars], "OpenSees": [_tilt_opensees(*x) for x in cars],
            "NHTSA static stability factor": [math.degrees(math.atan((a + b) / 2 / (2 * h))) for a, b, h in cars]}


# ---- board gap -------------------------------------------------------------------------------------------------------
def _tracks(c: dict) -> list:
    rng = np.random.default_rng(c["seed"])
    return [(rng.uniform(0, 30, (4, 2)), rng.uniform(0.2, 3.0, 2)) for _ in range(c["random_pairs"])]


def board_gap(c: dict) -> list:
    from suspension import pcb_doctor as pd
    return [float(max(pd._seg_seg_mm(*map(tuple, p)) - w.sum() / 2, 0.0)) for p, w in _tracks(c)]


def _gap_mujoco(p, w) -> float:
    import mujoco
    caps = "".join(f'<geom type="capsule" size="{r / 2}" fromto="{a[0]} {a[1]} 0 {b[0]} {b[1]} 0"/>' for a, b, r in ((p[0], p[1], w[0]), (p[2], p[3], w[1])))
    model = mujoco.MjModel.from_xml_string(f"<mujoco><worldbody>{caps}</worldbody></mujoco>")
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    return max(float(mujoco.mj_geomDistance(model, data, 0, 1, 100.0, None)), 0.0)


def _gap_scipy(p, w) -> float:
    from scipy.optimize import minimize

    def d2(u):
        v = p[0] + u[0] * (p[1] - p[0]) - p[2] - u[1] * (p[3] - p[2])
        return float(v @ v)
    best = min(minimize(d2, s, bounds=[(0, 1)] * 2, method="L-BFGS-B", options={"ftol": 1e-16, "gtol": 1e-12}).fun
                for s in ((0.1, 0.1), (0.9, 0.1), (0.1, 0.9), (0.9, 0.9), (0.5, 0.5)))
    return max(math.sqrt(best) - w.sum() / 2, 0.0)


def board_gap_refs(c: dict) -> dict:
    from shapely.geometry import LineString
    tracks = _tracks(c)
    return {"Shapely": [max(LineString(p[:2]).distance(LineString(p[2:])) - w.sum() / 2, 0.0) for p, w in tracks],
            "MuJoCo": [_gap_mujoco(p, w) for p, w in tracks], "SciPy": [_gap_scipy(p, w) for p, w in tracks]}


# ---- power violations ------------------------------------------------------------------------------------------------
def _logs(c: dict) -> list:
    """Power traces (kW) at 100 Hz, 40 s: random levels held for 0.03 to 1.5 s, quiet at both ends."""
    rng = np.random.default_rng(c["seed"])
    out = []
    for _ in range(c["random_logs"]):
        kw = [np.full(200, 20.0)]
        while sum(map(len, kw)) < 3800:
            kw.append(np.full(rng.integers(3, 150), rng.choice([rng.uniform(20, 78), rng.uniform(82, 105)], p=[0.75, 0.25])))
        out.append(np.concatenate([*kw, np.full(200, 20.0)]))
    return out


def violation_window(c: dict) -> list:
    from suspension import rulebook, rules_fsae as rf
    out = []
    for book in ("fsae", "fs"):
        with rulebook.using(book):
            out += [rf.check_measured(np.arange(len(kw)) / 100.0, np.full(len(kw), 400.0), kw * 2.5).n_violations
                    for kw in _logs(c)]
    return [float(n) for n in out]


def _count(kw, mean, dwell: bool) -> float:
    """Runs of `kw` above 80 for at least 0.1 s (if `dwell`), plus runs of the average above 80 that touch none of them."""
    def runs(mask):
        edge = np.flatnonzero(np.diff(np.concatenate([[0], np.asarray(mask, int), [0]])))
        return list(zip(edge[::2], edge[1::2] - 1))
    held = [r for r in runs(kw > 80.0) if dwell and r[1] - r[0] >= 10]
    return float(len(held) + sum(all(b < x or a > y for x, y in held) for a, b in runs(np.asarray(mean) > 80.0)))


def violation_window_refs(c: dict) -> dict:
    import pandas as pd
    from scipy.ndimage import uniform_filter1d
    logs = _logs(c)
    code = "".join(f"x=[{' '.join(map(repr, kw.tolist()))}]; printf('%.12g ', conv(x, ones(1,50)/50, 'same')); printf('\\n');\n" for kw in logs)
    octave = [np.array(line.split(), float) for line in _cli(["octave", "--no-gui", "--quiet", "run.m"], {"run.m": code}).strip().splitlines()]
    means = {"pandas": [pd.Series(kw).rolling(50, center=True, min_periods=1).mean().to_numpy() for kw in logs],
             "SciPy": [uniform_filter1d(kw, 50) for kw in logs], "Octave": octave}
    return {name: [_count(kw, m, dwell) for dwell in (True, False) for kw, m in zip(logs, ms)] for name, ms in means.items()}


# ---- scoring ---------------------------------------------------------------------------------------------------------
def score(name: str, c: dict, k: list, ref: list, tool: str = "") -> dict:
    """KinematiK against one reference; None in the reference is a case it doesn't have."""
    pairs = [(a, b) for a, b in zip(k, ref) if b is not None]
    if name == "tube_sections" and tool == "2027 SES":
        pairs = [(float(round(a)), b) for a, b in pairs]                    # the SES rounds to whole mm2 and mm4
    key = next(key for key in ("limit_points", "limit_deg", "limit_mm", "limit_count", "limit_rel") if key in c)
    gaps = [abs(a - b) / (abs(b) if key == "limit_rel" else 1.0) for a, b in pairs]
    beyond = sum(g > c[key] for g in gaps)
    return {"cases": len(gaps), key.replace("limit", "worst"): float(max(gaps)), "beyond": beyond, "passes": beyond == 0}


def run(only: list | None = None) -> dict:
    here, out = globals(), {}
    for name, c in REG.items():
        if only and name not in only:
            continue
        k = [float(v) for v in here[name](c)]
        refs = {t: [None if v is None else float(v) for v in r] for t, r in here[name + "_refs"](c).items()}
        scores = {t: score(name, c, k, r, t) for t, r in refs.items()}
        out[name] = {"kinematik": k, "references": refs, "scores": scores, "passes": all(s["passes"] for s in scores.values())}
    return out


if __name__ == "__main__":
    res = run()
    (BENCH / (sys.argv[1] if len(sys.argv) > 1 else "results_batch4.json")).write_text(json.dumps(res) + "\n")
    for name, r in res.items():
        for tool, s in r["scores"].items():
            nums = "  ".join(f"{k} {v:.3g}" for k, v in s.items() if k != "passes")
            print(f"{name:18s} {tool:30s} {'PASS' if s['passes'] else 'MISS'}  {nums}")
    sys.exit(0 if all(r["passes"] for r in res.values()) else 1)
