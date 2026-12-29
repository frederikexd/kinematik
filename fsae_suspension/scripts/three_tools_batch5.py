# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""The 22 parts that had fewer than three outside checks, each against at least three: tools, published numbers or
measurements. Limits: benchmarks/three_tools/limits_batch5.json, registered before the run.

    pip install openseespy mujoco pin PyNiteFEA scikit-fem sectionproperties casadi crcmod crccheck pymodbus pymoo deap \\
        paretoset scikit-criteria pymcdm uncertainties GTC openturns chaospy lmfit pwlf simpy aerosandbox PteraSoftware \\
        openaerostruct gmsh git+https://github.com/IDA-TUBS/pycpa
    apt install ngspice octave calculix-ccx atlc freefem++ gcc
    git clone https://github.com/mc12027/OpenLAP-Lap-Time-Simulator       # GPL-3.0, not part of KinematiK
    git clone https://github.com/linux-can/can-utils                      # not part of KinematiK
    python scripts/three_tools_batch5.py --openlap DIR --canutils DIR     # exit 1 on any miss

Without a folder, that one reference keeps its stored values. The checks are in three_tools_batch5a.py and ...5b.py.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "scripts")]
import three_tools_batch5a as first                                                         # noqa: E402
import three_tools_batch5b as second                                                        # noqa: E402

BENCH, REG = first.BENCH, first.REG


def _module(name: str):
    return first if hasattr(first, name) else second


def limits(name: str, c: dict, n: int, tool: str) -> list:
    """Per case (is it relative, the limit)."""
    if name == "bolted_joint" and tool == "scikit-fem":
        return [(True, c["limit_rel_solid"])] * n
    if name == "pcb_impedance":
        return [(True, c["limit_rel_differential" if k % 2 else "limit_rel_single"]) for k in range(n)]
    if name == "wire_limits":
        k = n - len(c["fusing_awg_s"])
        return [(True, c["limit_rel_scale"])] * k + [(True, c["limit_rel_fusing"])] * (n - k)
    if name == "stochastic":
        return [(False, c["limit_yield"] if k % 6 == 0 else c["limit_spread_of_band"]) for k in range(n)]
    if name == "pad_fade":
        return [(True, c["limit_rel_slope"]) if k % 2 else (False, c["limit_c"]) for k in range(n)]
    if name == "inverse_genesis":
        return [(False, c["limit_deg"])] * (n - 1) + [(False, 0.0)]
    if name == "tire_fit":
        return [(False, 100.0 * c["limit_of_peak"])] * n                            # the values are percent of the peak
    for key, rel in (("limit_rel", True), ("limit_count", False), ("limit_k", False)):
        if key in c:
            return [(rel, c[key])] * n
    raise KeyError(name)


def score(name: str, c: dict, k: list, ref: list, tool: str = "") -> dict:
    """KinematiK against one reference; None in the reference is a case it doesn't have. `worst` is the largest difference,
    relative or in the check's own unit, whichever its limit uses; `beyond` counts the cases over their limit."""
    if name == "engine_coolant_heat":                                               # [lowest, highest]
        return {"cases": 1, "worst": max(ref[0] - k[0], k[0] - ref[1], 0.0), "beyond": int(not ref[0] <= k[0] <= ref[1]), "passes": ref[0] <= k[0] <= ref[1]}
    if name == "bearing_tearout":                                                   # not above the collapse load, at least 40 % of it
        share = [a / b for a, b in zip(k, ref)]
        beyond = sum(not 0.4 <= s <= 1.0 for s in share)
        return {"cases": len(share), "worst": max(share), "beyond": beyond, "passes": beyond == 0}
    gaps = [(abs(a - b) / (abs(b) if rel else 1.0), lim) for a, b, (rel, lim) in zip(k, ref, limits(name, c, len(k), tool)) if b is not None]
    beyond = sum(g > lim + 1e-12 for g, lim in gaps)
    return {"cases": len(gaps), "worst": max(g for g, _ in gaps), "beyond": beyond, "passes": beyond == 0}


def run(only: list | None = None) -> dict:
    out = {}
    for name in only or REG:
        c, mod = REG[name], _module(name)
        k = [float(v) for v in getattr(mod, name)(c)]
        refs = {t: [None if v is None else float(v) for v in r] for t, r in getattr(mod, name + "_refs")(c).items()}
        scores = {t: score(name, c, k, r, t) for t, r in refs.items()}
        out[name] = {"kinematik": k, "references": refs, "scores": scores, "passes": all(s["passes"] for s in scores.values())}
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--openlap"); ap.add_argument("--canutils"); ap.add_argument("--only", nargs="*"); ap.add_argument("--out", default="results_batch5.json")
    args = ap.parse_args()
    first.PATHS.update(openlap=args.openlap, canutils=args.canutils)
    path = BENCH / args.out
    res = run(args.only)
    keep = json.loads(path.read_text()) if args.only and path.exists() else {}
    path.write_text(json.dumps({n: {**keep, **res}[n] for n in REG if n in {**keep, **res}}) + "\n")
    for name, r in res.items():
        for tool, s in r["scores"].items():
            print(f"{name:20s} {tool:36s} {'PASS' if s['passes'] else 'MISS'}  " + "  ".join(f"{k} {v:.3g}" for k, v in s.items() if k != "passes"))
    sys.exit(0 if all(r["passes"] for r in res.values()) else 1)
