# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""KinematiK's tyre fit against measured tyre data it was not fitted to.

Data: Dell'Orto, Moore, Mastinu & Happee, "Bicycle Tyre Data - Lateral Characteristics", Zenodo 2023,
doi:10.5281/zenodo.7866645, CC BY 4.0. Tyre T03 on rim R01, camber 0, at 300, 400 and 500 kPa, three vertical loads
each, measured on Politecnico di Milano's VeTyT rig. Stored here as 0.25° slip bins (mean of at least 20 samples).

Registered before any force value was read (benchmarks/tyre_bicycle/registration.json): fit_mf52_lateral on the
lightest and heaviest loads, the middle load predicted; limit 10 % of the held-out curve's measured peak at every
slip angle up to the peak, each side. Bicycle tyres, not FSAE slicks, and slip only to about 7°: this tests the fit
and its load scaling, not FSAE grip.

    python scripts/tyre_bicycle_benchmark.py      # exit 1 on a miss
"""
from __future__ import annotations

import csv
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from suspension.tirefit import fit_mf52_lateral  # noqa: E402
from suspension.tiremodel import PacejkaLateral  # noqa: E402

BENCH = ROOT / "benchmarks" / "tyre_bicycle"
LIMIT = 0.10


def _rows():
    with (BENCH / "T03R01_camber0_binned.csv").open(newline="") as fh:
        return [{k: float(v) for k, v in r.items()} for r in csv.DictReader(fh)]


def run() -> dict:
    rows = _rows()
    out = {"limit_pct_of_peak": 100 * LIMIT, "pressures": {}}
    for p in sorted({r["pressure_kpa"] for r in rows}):
        rp = [r for r in rows if r["pressure_kpa"] == p]
        loads = sorted({r["fz_n"] for r in rp})
        fit_l, held = [loads[0], loads[-1]], loads[1]
        fr = [r for r in rp if r["fz_n"] in fit_l]
        res = fit_mf52_lateral(np.radians([r["alpha_deg"] for r in fr]), [r["fz_n"] for r in fr],
                               [r["fy_n"] for r in fr])
        tire = PacejkaLateral(coeffs=res["coeffs"], FNOMIN=res["FNOMIN"])
        hr = [r for r in rp if r["fz_n"] == held]
        a = np.array([r["alpha_deg"] for r in hr])
        meas = np.array([r["fy_n"] for r in hr])
        pred = np.array([tire.fy(np.radians(x), held) for x in a])
        if np.corrcoef(pred, meas)[0, 1] < 0:          # the data's sign convention against the model's
            meas = -meas
        sides = {}
        for name, sel in (("positive slip", a > 0), ("negative slip", a < 0)):
            i = int(np.argmax(np.abs(meas[sel])))
            a_pk, f_pk = abs(a[sel][i]), abs(meas[sel][i])
            use = sel & (np.abs(a) <= a_pk)
            err = np.abs(pred[use] - meas[use]) / f_pk
            sides[name] = {"peak_at_deg": a_pk, "worst_pct": 100 * float(err.max()),
                           "median_pct": 100 * float(np.median(err)), "passed": bool(err.max() <= LIMIT)}
        out["pressures"][f"{p:g} kPa"] = {"loads_n": loads, "fit_on_n": fit_l, "held_out_n": held,
                                          "fit_r2": res["r2"], "sides": sides,
                                          "passed": all(s["passed"] for s in sides.values())}
    out["passed"] = all(v["passed"] for v in out["pressures"].values())
    return out


def main() -> int:
    r = run()
    (BENCH / "results.json").write_text(json.dumps(r, indent=1) + "\n")
    for p, v in r["pressures"].items():
        print(p, "PASS" if v["passed"] else "MISS",
              {k: round(s["worst_pct"], 1) for k, s in v["sides"].items()})
    return 0 if r["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
