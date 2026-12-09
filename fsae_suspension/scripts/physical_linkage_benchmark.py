# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""Camber change of a cardboard double wishbone, built by hand: KinematiK's solver against a ruler.

Protocol and limits: docs/CARDBOARD_LINKAGE_TEST.md. Predictions: benchmarks/physical_linkage/predictions.json.

    python scripts/physical_linkage_benchmark.py predict    # writes the locked predictions
    python scripts/physical_linkage_benchmark.py check      # today's solver still gives the locked numbers
    python scripts/physical_linkage_benchmark.py score --measured benchmarks/physical_linkage/measured.csv
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import statistics
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from suspension.kinematics import Hardpoints, SuspensionKinematics  # noqa: E402

BENCH = ROOT / "benchmarks" / "physical_linkage"
PRED = BENCH / "predictions.json"

# Front view, (y outboard, z up) in mm, measured from the base sheet's bottom-left corner. The linkage is planar:
# each inner pivot is one paper fastener, modelled as a wishbone whose two inner points sit 100 mm either side of the
# sheet. The tie rod copies the lower arm 60 mm behind it, so the upright cannot steer.
BUILDS = {
    "design":  {"upper_inner": (250, 360), "lower_inner": (100, 60), "ubj": (430, 300), "lbj": (460, 80)},
    "control": {"upper_inner": (70, 280), "lower_inner": (100, 60), "ubj": (430, 300), "lbj": (460, 80)},
}
TRAVEL_MM = list(range(-50, 51, 10))       # lower ball joint height from static, mm (+ = up)
BUILD_TOL_MM = 1.0                         # each hole, each axis, uniform
MEASURE_ALLOWANCE_DEG = 0.5                # ruler reading, setting the height, fastener play
N_MC, SEED = 300, 20261209


def _hardpoints(b: dict) -> Hardpoints:
    def p(x, yz):
        return np.array([x, yz[0], yz[1]], float)
    return Hardpoints(
        upper_front_inner=p(-100, b["upper_inner"]), upper_rear_inner=p(100, b["upper_inner"]),
        lower_front_inner=p(-100, b["lower_inner"]), lower_rear_inner=p(100, b["lower_inner"]),
        upper_outer=p(0, b["ubj"]), lower_outer=p(0, b["lbj"]),
        tie_rod_inner=p(60, b["lower_inner"]), tie_rod_outer=p(60, b["lbj"]),
        wheel_center=p(0, (b["lbj"][0] + 60, (b["ubj"][1] + b["lbj"][1]) / 2)),
        contact_patch=p(0, (b["lbj"][0] + 60, 0)), static_camber=0.0, static_toe=0.0)


def camber_curve(b: dict) -> dict:
    """Camber change (deg) at each travel, solved outward from static with warm starts."""
    k = SuspensionKinematics(_hardpoints(b))
    out = {}
    for sign in (1, -1):
        seed = None
        for t in sorted((t for t in TRAVEL_MM if t * sign >= 0), key=abs):
            s = k.solve_at_travel(float(t), seed=seed)
            if not s.converged:
                raise RuntimeError(f"no solution at {t} mm")
            seed = np.concatenate([s.lower_outer, s.upper_outer, s.tie_rod_outer])
            out[t] = (s.camber, s)
    return out


def predict() -> dict:
    rng = np.random.default_rng(SEED)
    res = {"travel_mm": TRAVEL_MM, "build_tol_mm": BUILD_TOL_MM, "measure_allowance_deg": MEASURE_ALLOWANCE_DEG}
    for name, b in BUILDS.items():
        nom = camber_curve(b)
        dev = []
        for _ in range(N_MC):
            bp = {k: tuple(np.array(v, float) + rng.uniform(-BUILD_TOL_MM, BUILD_TOL_MM, 2)) for k, v in b.items()}
            cc = camber_curve(bp)
            dev.append([cc[t][0] - nom[t][0] for t in TRAVEL_MM])
        p95 = np.percentile(np.abs(np.array(dev)), 95, axis=0)
        res[name] = {
            "points_mm": b,
            "camber_deg": [round(nom[t][0], 2) for t in TRAVEL_MM],
            "limit_deg": [round(MEASURE_ALLOWANCE_DEG + x, 1) for x in p95],
            "ubj_mm": [[round(float(nom[t][1].upper_outer[1]), 1), round(float(nom[t][1].upper_outer[2]), 1)]
                       for t in TRAVEL_MM],
            "lbj_mm": [[round(float(nom[t][1].lower_outer[1]), 1), round(float(nom[t][1].lower_outer[2]), 1)]
                       for t in TRAVEL_MM],
        }
    return res


def _lean(row: dict) -> float:
    """Lean of the upright (deg, + = top inboard) from each fastener centre's distance to the sheet's right edge
    (mm) and the upright's measured hole spacing (mm). The edge only has to be straight: its tilt cancels against
    the static reading."""
    dy = float(row["ubj_to_edge_mm"]) - float(row["lbj_to_edge_mm"])
    return math.degrees(math.asin(dy / float(row["upright_mm"])))


def score(measured: Path, locked: dict) -> int:
    with measured.open(newline="") as fh:
        rows = list(csv.DictReader(fh))
    fails = 0
    for build in ("design", "control"):
        L = locked[build]
        by_t: dict = {}
        for r in rows:
            if r["build"].strip() == build:
                by_t.setdefault(int(r["travel_mm"]), []).append(_lean(r))
        if 0 not in by_t:
            print(f"{build}: no static (0 mm) reading, not scored")
            fails += 1
            continue
        static = statistics.fmean(by_t[0])
        print(f"\n## {build}\n\n| Travel (mm) | Predicted (deg) | Measured | Error | Limit | |\n|---|---|---|---|---|---|")
        for t, pred, lim in zip(locked["travel_mm"], L["camber_deg"], L["limit_deg"]):
            if t not in by_t:
                print(f"| {t:+d} | {pred:+.2f} | not measured | | ±{lim:.1f} | MISS |")
                fails += 1
                continue
            meas = -(statistics.fmean(by_t[t]) - static)      # top moving inboard = negative camber
            err = meas - pred
            ok = abs(err) <= lim
            fails += not ok
            print(f"| {t:+d} | {pred:+.2f} | {meas:+.2f} | {err:+.2f} | ±{lim:.1f} | {'pass' if ok else 'MISS'} |")
    print(f"\n**{'PASS' if fails == 0 else f'{fails} MISS(ES)'}**")
    return 1 if fails else 0


def main() -> int:
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("predict")
    sub.add_parser("check")
    sub.add_parser("score").add_argument("--measured", type=Path, required=True)
    a = ap.parse_args()
    if a.cmd == "predict":
        res = predict()
        BENCH.mkdir(parents=True, exist_ok=True)
        PRED.write_text(json.dumps(res, indent=1) + "\n")
        print(json.dumps({k: res[k]["camber_deg"] for k in BUILDS}, indent=1))
        return 0
    locked = json.loads(PRED.read_text())
    if a.cmd == "check":
        bad = []
        for n, b in BUILDS.items():
            now = camber_curve(b)
            bad += [(n, t) for t, x in zip(TRAVEL_MM, locked[n]["camber_deg"]) if abs(now[t][0] - x) > 0.01]
        print("check:", "ok" if not bad else f"differ at {bad}")
        return 1 if bad else 0
    return score(a.measured, locked)


if __name__ == "__main__":
    sys.exit(main())
