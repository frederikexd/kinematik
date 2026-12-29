# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""What became of the four misses of batch 5: a trace limit for boards without a copper plane, a range for the coolant heat,
a warning for tire data with a gap, and the cause of the wing's difference. Limits: benchmarks/three_tools/limits_batch6.json.

    pip install scikit-fem aerosandbox PteraSoftware openaerostruct
    python scripts/three_tools_batch6.py                              # exit 1 on any miss
"""
from __future__ import annotations

import csv
import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "scripts")]
import three_tools_batch5a as first                                                         # noqa: E402
import three_tools_batch5b as second                                                        # noqa: E402

BENCH = ROOT / "benchmarks" / "three_tools"
REG = json.loads((BENCH / "limits_batch6.json").read_text())["checks"]


# ---- traces ----------------------------------------------------------------------------------------------------------
def _chart() -> list:
    """IPC-2152's 68 points: (rise C, cross-section sq mil, current A) of 1-oz traces inside a board without planes."""
    rows = csv.DictReader((ROOT / "benchmarks" / "published_ipc2152_jouppi" / "chart_points.csv").read_text().splitlines())
    return [tuple(float(r[k]) for k in ("rise_c", "area_mil2", "current_a")) for r in rows]


def trace_limit_by_board(c: dict) -> list:
    """The current for 20 K at 2 and 10 mm on a bare board, then with a plane, then at the chart's points on a bare board."""
    from suspension import pcb_doctor as pd
    out = [pd.trace_ampacity_a(w, 20.0, 35.0 / pd.OZ_TO_UM, plane=p) for p in (False, True) for w in c["widths_mm"]]
    return out + [pd.trace_ampacity_a(a / pd.MM2_TO_MIL2 / (pd.OZ_TO_UM / 1000.0), rise, 1.0, plane=False) for rise, a, _ in _chart()]


def trace_limit_by_board_refs(c: dict) -> dict:
    chart = [i for *_, i in _chart()]
    no = [None] * len(chart)
    return {"Adam 2004, bare board": [4.0, 12.6, None, None] + no, "scikit-fem, bare board": [first._board_skfem(w, False) for w in c["widths_mm"]] + [None, None] + no,
            "IPC-2152 chart, no planes": [None] * 4 + chart, "Adam 2004, scenario 2": [None, None, 5.7, 18.7] + no, "Adam 2004, scenario 3": [None, None, 5.5, 17.0] + no}


# ---- coolant ---------------------------------------------------------------------------------------------------------
def coolant_heat_range(c: dict) -> list:
    from suspension import ice_powertrain as ice
    return [100.0 * v for v in ice.COOLANT_SHARE_RANGE]


def coolant_heat_range_refs(c: dict) -> dict:
    """Lowest and highest measured share, percent of the fuel's energy."""
    return {"Gharehghani et al. 2013, measured": [17.5, 29.2], "Korczak 2009, measured": [20.8, 20.8], "Heywood, published range": [17.0, 26.0],
            "Santana et al., measured": [12.3, 16.9]}


# ---- tires -----------------------------------------------------------------------------------------------------------
def _tire(fy: list, keep: list):
    """KinematiK's fit on the kept rows of Calspan's table; it asks for 50 points, so each is entered several times."""
    from suspension.tirefit import fit_mf52_lateral
    slip, n = np.radians(np.arange(0.0, 13.0, 2.0)[keep]), 60 // len(keep) + 1
    lb = 4.4482216
    return fit_mf52_lateral(np.tile(slip, n), np.full(n * len(keep), 1500 * lb), np.tile(np.array(fy, float)[keep] * lb, n))


def tire_fit_left_out(c: dict) -> list:
    """Per tire: the force (percent of its measured peak) at 2 to 10 deg, each from a fit without that angle; then 1 if the fit
    on 0, 4, 8 and 12 deg warns of a gap, and 1 if the fit on all angles does."""
    from suspension.tiremodel import PacejkaLateral
    out = []
    for fy in first.CALSPAN.values():
        for k in range(1, 6):
            fit = _tire(fy, [j for j in range(7) if j != k])
            tire = PacejkaLateral(fit["coeffs"], fit["FNOMIN"])
            out.append(100.0 * float(tire.fy(math.radians(2.0 * k), 1500 * 4.4482216)) / 4.4482216 / max(map(abs, fy)))
        out += [float(bool(_tire(fy, keep)["warnings"])) for keep in ([0, 2, 4, 6], list(range(7)))]
    return out


def tire_fit_left_out_refs(c: dict) -> dict:
    out = {}
    for k, (name, fy) in enumerate(first.CALSPAN.items()):
        row: list = [None] * 28
        row[7 * k:7 * k + 7] = [*(100.0 * v / max(map(abs, fy)) for v in fy[1:6]), float(name == "cast"), 0.0]
        out["Calspan, " + name] = row
    return out


# ---- the wing's wake -------------------------------------------------------------------------------------------------
def _own_lattice(h: float, follow: bool = True, local: bool = True, ns: int = 40, nc: int = 10) -> float:
    """Lift coefficient of batch 5's wing from a separate horseshoe lattice with the road as a mirror. The legs of each vortex
    either follow the wing to its trailing edge and then go downstream (`follow`), or go straight back at once. The lift is
    summed with the air's speed at each vortex (`local`), or with the free stream's."""
    ang = math.radians(second.ANGLE)
    chord, span = second.CHORD, second.SPAN
    y = np.linspace(-span / 2, span / 2, ns + 1)

    def at(frac, yy):
        s = np.asarray(frac) * chord
        return np.stack(np.broadcast_arrays(s * math.cos(ang), yy, h - s * math.sin(ang)), -1)
    i, j = (v.ravel() for v in np.meshgrid(np.arange(nc), np.arange(ns), indexing="ij"))
    a, b = at((i + 0.25) / nc, y[j]), at((i + 0.25) / nc, y[j + 1])
    point = at((i + 0.75) / nc, (y[j] + y[j + 1]) / 2)
    far = np.array([500.0, 0.0, 0.0])
    path = [(at(1.0, y[j]) + far, at(1.0, y[j])), (at(1.0, y[j]), a), (a, b), (b, at(1.0, y[j + 1])), (at(1.0, y[j + 1]), at(1.0, y[j + 1]) + far)] \
        if follow else [(a + far, a), (a, b), (b, b + far)]

    def induced(p, p0, p1):
        """Velocity at every point p from unit vortices along every segment p0 to p1 (Biot and Savart)."""
        r1, r2 = p[:, None] - p0[None], p[:, None] - p1[None]
        cross, r0 = np.cross(r1, r2), (p1 - p0)[None]
        n1, n2, c2 = np.linalg.norm(r1, axis=-1), np.linalg.norm(r2, axis=-1), (cross ** 2).sum(-1)
        c2 = np.where(c2 < 1e-14, np.inf, c2)
        return cross * (((r0 * r1).sum(-1) / n1 - (r0 * r2).sum(-1) / n2) / c2 / (4 * math.pi))[..., None]

    def total(p):
        flip = np.array([1.0, 1.0, -1.0])
        return sum(induced(p, p0, p1) - induced(p, p0 * flip, p1 * flip) for p0, p1 in path)
    normal = np.array([math.sin(ang), 0.0, math.cos(ang)])
    g = np.linalg.solve(total(point) @ normal, np.full(i.size, -normal[0]))
    mid = (a + b) / 2
    u = local * (total(mid) * g[None, :, None]).sum(1) + np.array([1.0, 0.0, 0.0])           # the speed at each bound vortex
    return 2.0 * abs(float((g[:, None] * np.cross(u, b - a))[:, 2].sum())) / (chord * span)


def wing_wake(c: dict) -> list:
    """The three heights at 1 deg, then half a chord at 4 deg."""
    keep, second.ANGLE = second.ANGLE, 1.0
    try:
        one = second.wing_ground_effect({"h_over_c": [1000.0, 1.0, 0.5]})
    finally:
        second.ANGLE = keep
    return one + second.wing_ground_effect({"h_over_c": [0.5]})


def wing_wake_refs(c: dict) -> dict:
    keep, out = second.ANGLE, {}
    half = 0.5 * second.CHORD
    for name, f in (("AeroSandbox", second._wing_aerosandbox), ("PteraSoftware", second._wing_ptera), ("OpenAeroStruct", second._wing_oas)):
        second.ANGLE = 1.0
        try:
            out[name] = [f(h * second.CHORD) for h in (1000.0, 1.0, 0.5)] + [None]
        finally:
            second.ANGLE = keep
    for name, f in (("AeroSandbox", second._wing_aerosandbox), ("PteraSoftware", second._wing_ptera), ("OpenAeroStruct", second._wing_oas)):
        out[name][3] = f(half)
    return {**out, "separate lattice": [None] * 3 + [_own_lattice(half)]}


def wing_causes() -> dict:
    """At 4 deg and half a chord, the separate lattice three ways: complete; summed with the free stream's speed, as KinematiK
    did until batch 6; and with its wake straight back, which was thought to explain AeroSandbox's lower value and doesn't."""
    half = 0.5 * second.CHORD
    return {"complete": _own_lattice(half), "free stream's speed": _own_lattice(half, local=False), "wake straight back": _own_lattice(half, follow=False)}


# ---- scoring ---------------------------------------------------------------------------------------------------------
def score(name: str, c: dict, k: list, ref: list, tool: str = "") -> dict:
    """KinematiK against one reference; None in the reference is a case it doesn't have."""
    if name == "coolant_heat_range":
        ok = k[0] <= ref[0] and ref[1] <= k[1]
        return {"cases": 2, "worst": max(k[0] - ref[0], ref[1] - k[1], 0.0), "beyond": int(not ok), "passes": bool(ok)}
    if name == "tire_fit_left_out":
        gaps = [(abs(a - b), 0.0 if i % 7 > 4 else 100.0 * c["limit_of_peak"]) for i, (a, b) in enumerate(zip(k, ref)) if b is not None]
    else:
        lim = c["limit_cause"] if tool.startswith("separate") else c["limit_rel"]
        gaps = [(abs(a / b - 1), lim) for a, b in zip(k, ref) if b is not None]
    beyond = int(sum(g > lim + 1e-12 for g, lim in gaps))
    return {"cases": len(gaps), "worst": float(max(g for g, _ in gaps)), "beyond": beyond, "passes": beyond == 0}


def run(only: list | None = None) -> dict:
    here, out = globals(), {}
    for name in only or REG:
        c = REG[name]
        k = [float(v) for v in here[name](c)]
        refs = {t: [None if v is None else float(v) for v in r] for t, r in here[name + "_refs"](c).items()}
        scores = {t: score(name, c, k, r, t) for t, r in refs.items()}
        out[name] = {"kinematik": k, "references": refs, "scores": scores, "passes": all(s["passes"] for s in scores.values())}
        if name == "wing_wake":
            out[name]["causes"] = wing_causes()
    return out


if __name__ == "__main__":
    res = run()
    (BENCH / "results_batch6.json").write_text(json.dumps(res) + "\n")
    for name, r in res.items():
        for tool, s in r["scores"].items():
            print(f"{name:22s} {tool:40s} {'PASS' if s['passes'] else 'MISS'}  " + "  ".join(f"{k} {v:.3g}" for k, v in s.items() if k != "passes"))
    print("the wing's causes:", {k: round(v, 4) for k, v in res["wing_wake"]["causes"].items()})
    sys.exit(0 if all(r["passes"] for r in res.values()) else 1)
