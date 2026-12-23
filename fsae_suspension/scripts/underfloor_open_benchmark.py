# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""The open-floor model (suspension/aero/underfloor.py, solve_open_floor): the body its two constants were fitted on, two
bodies held out, and two blind tests. Registration, predictions and measured values: benchmarks/underfloor_open.

    python scripts/underfloor_open_benchmark.py             # score; exit 1 if any registered point misses
    python scripts/underfloor_open_benchmark.py --after     # the model as it is now, changed after the test: not blind

predictions.json was written by the model as registered and is not rewritten.
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "scripts")]
import underbody_diffuser_benchmark as ub                                                    # noqa: E402
from suspension.aero import underfloor as uf                                                 # noqa: E402

BENCH = ROOT / "benchmarks" / "underfloor_open"
REG = json.loads((BENCH / "registration.json").read_text())
TOP_CP = REG["constants"]["body_top_cp"]
D = ub.D


def southampton_shape(theta: float, h_d: float, fences: bool = True) -> float:
    """C_L (downforce positive, frontal area) of the 2003 body or one of its shape, with or without ramp side plates."""
    xs, area, w = ub.duct(theta, h_d)
    side = xs < ub.S["ramp_start_over_d"] * D if fences else True
    return (uf.solve_open_floor(xs, area / w, w, side)[1] + TOP_CP * xs[-1] * w[0]) / ub.A_REF


def rake_body(rake_deg: float) -> float:
    c = REG["rake_body"]
    x = np.linspace(0, c["length_m"], 400)
    r, ramp = c["nose_radius_m"], c["length_m"] - c["diffuser_length_m"]
    nose = np.where(x < r, r - np.sqrt(np.clip(r * r - (r - x) ** 2, 0, None)), 0)
    gap = (c["h1_m"] + nose + np.clip(x - r, 0, None) * math.tan(math.radians(rake_deg)) + np.clip(x - ramp, 0, None)
           * (math.tan(math.radians(rake_deg + c["diffuser_deg"])) - math.tan(math.radians(rake_deg))))
    w = np.full_like(x, c["width_m"])
    return (uf.solve_open_floor(x, gap, w, x < ramp)[1] + TOP_CP * c["length_m"] * c["width_m"]) / (c["width_m"] * c["height_m"])


def delft_car(theta: float) -> float:
    """Downforce of the underbody only, N."""
    c = REG["delft_car"]
    x = np.linspace(0, c["floor_m"] + c["diffuser_m"], 400)
    gap = c["h_m"] + np.clip(x - c["floor_m"], 0, None) * math.tan(math.radians(theta))
    return uf.solve_open_floor(x, gap, np.full_like(x, c["width_m"]), x < c["floor_m"])[1] * 0.5 * c["rho"] * c["speed_ms"] ** 2


def predict() -> dict:
    return {
        "fitted_2003": {f"{t} deg, h/d {h}": southampton_shape(float(t), float(h)) for t, p in ub.S["CL_measured_fig2a"].items() for h in p},
        "held_out": {"Cranfield 17 deg, h/d 0.191": southampton_shape(17.0, 0.191), "rake body, no rake": rake_body(0.0),
                     "rake body, 4.8 deg rake": rake_body(4.8)},
        "blind_no_fences": {f"{t:g} deg, h/d {h}": southampton_shape(t, h, fences=False) for t, h in ((10.0, 0.0446), (15.0, 0.0446), (17.0, 0.0573))},
        "blind_delft_N": {f"{t:g} deg": delft_car(t) for t in (5.0, 10.0, 15.0, 20.0)}}


def score() -> dict:
    measured = json.loads((BENCH / "measured.json").read_text())
    frozen, lim = json.loads((BENCH / "predictions.json").read_text()), REG["limit_relative"]
    out = {}
    for group, points in measured.items():
        if group != "sources":
            out[group] = {k: {"predicted": frozen[group][k], "measured": m, "rel": frozen[group][k] / m - 1,
                              "passes": bool(abs(frozen[group][k] / m - 1) <= lim)} for k, m in points.items()}
    return out


if __name__ == "__main__":
    if "--after" in sys.argv:
        out = predict()
        (BENCH / "after_change.json").write_text(json.dumps(out, indent=1) + "\n")
        print(json.dumps(out, indent=1))
        sys.exit(0)
    res = score()
    (BENCH / "results.json").write_text(json.dumps(res, indent=1) + "\n")
    for g, rows in res.items():
        for k, r in rows.items():
            print(f"{g:16s} {k:28s} predicted {r['predicted']:7.3f}  measured {r['measured']:7.3f}  {100 * r['rel']:+6.0f} % {'PASS' if r['passes'] else 'MISS'}")
    sys.exit(0 if all(r["passes"] for g in res.values() for r in g.values()) else 1)
