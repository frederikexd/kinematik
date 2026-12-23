# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""The SU2 runs behind two checks of scripts/three_tools_batch3.py: the underfloor in two dimensions and an aerofoil.

    pip install gmsh          # and SU2 8.1 from github.com/su2code/SU2/releases
    python scripts/su2_floor_and_section.py /path/to/SU2_CFD work_folder      # writes benchmarks/three_tools/su2.json; add --floor for the floor

Floor: the centre section of Ruhrmann and Zhang's body (benchmarks/underbody_diffuser) over a moving ground, 30 m/s, steady
incompressible RANS (SST), walls resolved. In two dimensions no air can enter from the sides. The downforce is the pressure on
the underside only, nose underside included, on the frontal area, as the quasi-1D model computes it.
The floor runs (about 40 minutes a case) were started and stopped after some 1,900 of 6,000 iterations, still swinging, so
no floor value is stored or scored (benchmarks/three_tools/README.md).
Aerofoil: NACA 4412, 4 deg, incompressible Euler, far field 40 chords.
"""
from __future__ import annotations

import csv
import json
import math
import os
import subprocess
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
BENCH = ROOT / "benchmarks" / "three_tools"
REG = json.loads((BENCH / "limits_batch3.json").read_text())["checks"]["underfloor"]
SRC = json.loads((ROOT / "benchmarks" / "underbody_diffuser" / "limits.json").read_text())["source"]
D = SRC["body_d_mm"] / 1000.0
A_REF = (SRC["height_over_d"] * SRC["width_over_d"] - 2 * (1 - math.pi / 4) * 0.35 ** 2) * D * D
U, NU, RHO = 30.0, 1.48e-5, 1.225


def _write(gmsh, path: Path) -> int:
    gmsh.option.setNumber("Mesh.SaveAll", 0)
    gmsh.write(str(path))
    n = len(gmsh.model.mesh.getNodes()[0])
    gmsh.finalize()
    return n


def floor_mesh(path: Path, theta: float, h_d: float, scale: float = 1.0) -> int:
    import gmsh
    gmsh.initialize(); gmsh.option.setNumber("General.Terminal", 0); g = gmsh.model.geo
    h, H = h_d * D, SRC["height_over_d"] * D
    L, xr, nose = SRC["length_over_d"] * D, SRC["ramp_start_over_d"] * D, 2.5 * D
    fine, far = 0.02 * D * scale, 1.5 * D
    zt = h + H / 2
    p = {k: g.addPoint(x, y, 0, s) for k, x, y, s in (
        ("tip", 0, zt, fine), ("c", nose, zt, fine), ("low", nose, h, fine), ("ramp", xr, h, fine),
        ("exit", L, h + (L - xr) * math.tan(math.radians(theta)), fine), ("base", L, h + H, fine), ("top", nose, h + H, fine),
        ("in0", -15 * D, 0, 0.4 * D), ("gA", -3 * D, 0, 0.1 * D), ("gB", 14 * D, 0, 0.1 * D), ("out0", 45 * D, 0, 0.6 * D),
        ("out1", 45 * D, 25 * D, 2 * far), ("in1", -15 * D, 25 * D, 2 * far))}
    under = [g.addEllipseArc(p["tip"], p["c"], p["tip"], p["low"]), g.addLine(p["low"], p["ramp"]), g.addLine(p["ramp"], p["exit"])]
    rest = [g.addLine(p["exit"], p["base"]), g.addLine(p["base"], p["top"]), g.addEllipseArc(p["top"], p["c"], p["tip"], p["tip"])]
    gr = [g.addLine(p["in0"], p["gA"]), g.addLine(p["gA"], p["gB"]), g.addLine(p["gB"], p["out0"])]
    outer = [g.addLine(p["out0"], p["out1"]), g.addLine(p["out1"], p["in1"]), g.addLine(p["in1"], p["in0"])]
    s = g.addPlaneSurface([g.addCurveLoop(gr + outer), g.addCurveLoop(under + rest)])
    g.synchronize()
    f = gmsh.model.mesh.field
    bl = f.add("BoundaryLayer")
    f.setNumbers(bl, "CurvesList", under + rest + gr)
    f.setNumbers(bl, "PointsList", [p["in0"], p["out0"]])
    f.setNumbers(bl, "FanPointsList", [p["exit"], p["base"]])
    for k, v in (("Size", 1.5e-5), ("Ratio", 1.22), ("Thickness", 0.035 * D), ("Quads", 1)):
        f.setNumber(bl, k, v)
    f.setAsBoundaryLayer(bl)
    box = f.add("Box")
    for k, v in (("VIn", 0.025 * D * scale), ("VOut", far), ("XMin", 0), ("XMax", 9 * D), ("YMin", 0), ("YMax", 0.9 * D), ("Thickness", 12 * D)):
        f.setNumber(box, k, v)
    wake = f.add("Box")
    for k, v in (("VIn", 0.08 * D * scale), ("VOut", far), ("XMin", -D), ("XMax", 16 * D), ("YMin", 0), ("YMax", 3.5 * D), ("Thickness", 12 * D)):
        f.setNumber(wake, k, v)
    m = f.add("Min"); f.setNumbers(m, "FieldsList", [box, wake]); f.setAsBackgroundMesh(m)
    for name, curves in (("under", under), ("body", rest), ("ground", gr), ("outlet", [outer[0]]), ("top", [outer[1]]), ("inlet", [outer[2]])):
        gmsh.model.addPhysicalGroup(1, curves, name=name)
    gmsh.model.addPhysicalGroup(2, [s], name="fluid")
    gmsh.model.mesh.generate(2)
    return _write(gmsh, path)


FLOOR_CFG = f"""SOLVER= INC_RANS
KIND_TURB_MODEL= SST
INC_DENSITY_MODEL= CONSTANT
INC_DENSITY_INIT= {RHO}
INC_VELOCITY_INIT= ( {U}, 0.0, 0.0 )
INC_NONDIM= INITIAL_VALUES
VISCOSITY_MODEL= CONSTANT_VISCOSITY
MU_CONSTANT= {NU * RHO:.6e}
FREESTREAM_TURBULENCEINTENSITY= 0.003
FREESTREAM_TURB2LAMVISCRATIO= 5.0
MARKER_HEATFLUX= ( under, 0.0, body, 0.0, ground, 0.0 )
INC_INLET_TYPE= VELOCITY_INLET
MARKER_INLET= ( inlet, 300, {U}, 1.0, 0.0, 0.0 )
INC_OUTLET_TYPE= PRESSURE_OUTLET
MARKER_OUTLET= ( outlet, 0.0 )
MARKER_SYM= ( top )
SURFACE_MOVEMENT= MOVING_WALL
MARKER_MOVING= ( ground )
SURFACE_TRANSLATION_RATE= {U} 0.0 0.0
SURFACE_ROTATION_RATE= 0.0 0.0 0.0
SURFACE_MOTION_ORIGIN= 0.0 0.0 0.0
MARKER_PLOTTING= ( under )
MARKER_MONITORING= ( under )
REF_AREA= {A_REF / (SRC['width_over_d'] * D):.8f}
REF_LENGTH= 1.0
NUM_METHOD_GRAD= GREEN_GAUSS
CFL_NUMBER= 1
CFL_ADAPT= YES
CFL_ADAPT_PARAM= ( 0.1, 1.02, 1, 40, 1E-3, 0 )
CONV_NUM_METHOD_FLOW= FDS
MUSCL_FLOW= YES
SLOPE_LIMITER_FLOW= NONE
CONV_NUM_METHOD_TURB= SCALAR_UPWIND
MUSCL_TURB= NO
TIME_DISCRE_FLOW= EULER_IMPLICIT
TIME_DISCRE_TURB= EULER_IMPLICIT
LINEAR_SOLVER= FGMRES
LINEAR_SOLVER_PREC= ILU
LINEAR_SOLVER_ERROR= 1E-4
LINEAR_SOLVER_ITER= 8
ITER= 6000
CONV_FIELD= RMS_PRESSURE
CONV_RESIDUAL_MINVAL= -9
"""

COMMON = """MESH_FORMAT= SU2
MESH_FILENAME= mesh.su2
TABULAR_FORMAT= CSV
CONV_FILENAME= history
HISTORY_OUTPUT= (ITER, RMS_RES, AERO_COEFF)
SCREEN_OUTPUT= (INNER_ITER, RMS_PRESSURE, LIFT)
OUTPUT_FILES= (SURFACE_CSV, RESTART)
OUTPUT_WRT_FREQ= 1000, 1000
SURFACE_FILENAME= surface
VOLUME_OUTPUT= (COORDINATES, SOLUTION, PRIMITIVE)
SCREEN_WRT_FREQ_INNER= 100
"""


def su2(exe: str, folder: Path, cfg: str) -> None:
    (folder / "run.cfg").write_text(cfg + COMMON)
    env = dict(os.environ, OMP_NUM_THREADS="1")
    with (folder / "log.txt").open("w") as log:
        subprocess.run([exe, "run.cfg"], cwd=folder, env=env, stdout=log, stderr=subprocess.STDOUT, check=True)


def _surface(folder: Path) -> dict:
    """Surface points and Cp. SU2 writes the pressure divided by density times speed squared, so Cp is twice that."""
    rows = list(csv.DictReader((folder / "surface.csv").open(), skipinitialspace=True))
    key = {k.strip().strip('"'): k for k in rows[0]}
    s = {n: np.array([float(r[key[c]]) for r in rows]) for n, c in (("x", "x"), ("y", "y"), ("cp", "Pressure"))}
    s["cp"] = 2 * s["cp"]
    if not 0.9 < s["cp"].max() < 1.1:                                          # the stagnation point, whatever the shape
        i = int(s["cp"].argmax())
        raise RuntimeError(f"stagnation Cp is {s['cp'][i]:.3f} at x = {s['x'][i]:.4f}, not 1")
    return s


def _history_lift(folder: Path) -> np.ndarray:
    rows = list(csv.reader((folder / "history.csv").open()))
    i = [c.strip().strip('"') for c in rows[0]].index("CL")
    return np.array([float(r[i]) for r in rows[1:]])


def floor(exe: str, work: Path, theta: float, h_d: float, scale: float = 1.0) -> dict:
    d = work / f"floor_{theta:g}_{h_d:g}_{scale:g}"; d.mkdir(parents=True, exist_ok=True)
    n = floor_mesh(d / "mesh.su2", theta, h_d, scale)
    su2(exe, d, FLOOR_CFG)
    s = _surface(d); o = np.argsort(s["x"])
    x, cp = s["x"][o], s["cp"][o]
    cl = -float(np.trapezoid(cp, x)) * SRC["width_over_d"] * D / A_REF
    hist = _history_lift(d)[-1000:]
    return {"theta_deg": theta, "h_over_d": h_d, "nodes": n, "cl_floor": cl, "cp_exit": float(cp[-1]),
            "cp_min": float(cp.min()), "last_1000_iterations_cl_spread": float(hist.max() - hist.min())}


def section_mesh(path: Path) -> int:
    import gmsh
    gmsh.initialize(); gmsh.option.setNumber("General.Terminal", 0); g = gmsh.model.geo
    t = np.linspace(0, math.pi, 161); x = 0.5 * (1 + np.cos(t))                       # trailing edge to nose
    yt = 0.6 * (0.2969 * np.sqrt(x) - 0.126 * x - 0.3516 * x ** 2 + 0.2843 * x ** 3 - 0.1036 * x ** 4)   # closed edge
    yc = np.where(x < 0.4, 0.04 / 0.16 * (0.8 * x - x * x), 0.04 / 0.36 * (0.2 + 0.8 * x - x * x))
    th = np.arctan(np.where(x < 0.4, 0.08 / 0.16 * (0.4 - x), 0.08 / 0.36 * (0.4 - x)))
    up = np.c_[x - yt * np.sin(th), yc + yt * np.cos(th)]; lo = np.c_[x + yt * np.sin(th), yc - yt * np.cos(th)][::-1]
    pts = [g.addPoint(*q, 0, 0.004) for q in up] ; low = [g.addPoint(*q, 0, 0.004) for q in lo[1:-1]]
    curves = [g.addSpline(pts), g.addSpline([pts[-1], *low, pts[0]])]
    c = g.addPoint(0.5, 0, 0); ring = [g.addPoint(0.5 + 40 * math.cos(a), 40 * math.sin(a), 0, 4.0) for a in (0, math.pi / 2, math.pi, -math.pi / 2)]
    far = [g.addCircleArc(ring[i], c, ring[(i + 1) % 4]) for i in range(4)]
    s = g.addPlaneSurface([g.addCurveLoop(far), g.addCurveLoop(curves)]); g.synchronize()
    for q in curves:
        gmsh.model.mesh.setTransfiniteCurve(q, 401, "Bump", 0.2)
    f = gmsh.model.mesh.field; near = f.add("Distance"); f.setNumbers(near, "CurvesList", curves); f.setNumber(near, "Sampling", 800)
    grow = f.add("MathEval"); f.setString(grow, "F", f"0.003 + 0.09*F{near}"); f.setAsBackgroundMesh(grow)   # cells grow 9 % per length
    gmsh.model.addPhysicalGroup(1, curves, name="under"); gmsh.model.addPhysicalGroup(1, far, name="far")
    gmsh.model.addPhysicalGroup(2, [s], name="fluid"); gmsh.model.mesh.generate(2)
    return _write(gmsh, path)


def section(exe: str, work: Path) -> dict:
    d = work / "naca4412"; d.mkdir(parents=True, exist_ok=True)
    n = section_mesh(d / "mesh.su2"); a = math.radians(4.0)
    su2(exe, d, f"""SOLVER= INC_EULER
INC_DENSITY_MODEL= CONSTANT
INC_DENSITY_INIT= {RHO}
INC_VELOCITY_INIT= ( {U * math.cos(a)}, {U * math.sin(a)}, 0.0 )
INC_NONDIM= INITIAL_VALUES
MARKER_EULER= ( under )
MARKER_FAR= ( far )
MARKER_PLOTTING= ( under )
MARKER_MONITORING= ( under )
REF_AREA= 1.0
REF_LENGTH= 1.0
NUM_METHOD_GRAD= WEIGHTED_LEAST_SQUARES
CFL_NUMBER= 50
CONV_NUM_METHOD_FLOW= FDS
MUSCL_FLOW= YES
SLOPE_LIMITER_FLOW= NONE
TIME_DISCRE_FLOW= EULER_IMPLICIT
LINEAR_SOLVER= FGMRES
LINEAR_SOLVER_PREC= ILU
LINEAR_SOLVER_ERROR= 1E-4
LINEAR_SOLVER_ITER= 10
ITER= 3000
CONV_FIELD= RMS_PRESSURE
CONV_RESIDUAL_MINVAL= -11
""")
    s = _surface(d); rows = list(csv.reader((d / "history.csv").open()))
    head = [q.strip().strip('"') for q in rows[0]]; last = dict(zip(head, map(float, rows[-1])))
    cn = last["CL"] * math.cos(a) + last["CD"] * math.sin(a)
    return {"nodes": n, "cl": last["CL"], "cd": last["CD"], "cn": cn, "x": s["x"].round(6).tolist(), "y": s["y"].round(6).tolist(),
            "cp": s["cp"].round(6).tolist()}


if __name__ == "__main__":
    exe, work = str(Path(sys.argv[1]).resolve()), Path(sys.argv[2]).resolve()
    out = {"tool": "SU2 8.1.0", "section": section(exe, work)}
    if "--floor" in sys.argv:
        jobs = [(*map(float, c), 1.0) for c in REG["su2_cases_theta_h_over_d"]] + [(5.0, 0.2, 0.7)]     # the last on a finer mesh
        with ProcessPoolExecutor(2) as pool:
            done = list(pool.map(floor, *zip(*((exe, work, *j) for j in jobs))))
        out["floor"], out["finer_mesh"] = done[:-1], done[-1]
    (BENCH / "su2.json").write_text(json.dumps(out) + "\n")
