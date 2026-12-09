# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""Two measured car radiators at three air speeds against KinematiK's effectiveness-NTU with a fixed UA.

Data: Keklik & Hosoz, Journal of Polytechnic 23(4) 2020 1121-1130, water coolant, read off Figures 8 and 9 (the
paper's own averages in its text agree within 0.1 kW). Coolant in at 90 °C, 0.1 and 0.3 l/s; air in at 25 and 35 °C.
Registered before the results were seen (benchmarks/tyre_bicycle/registration.json, radiator_test): UA set from the
middle air speed (3 m/s), 2 and 4 m/s predicted, limit 10 %. KinematiK takes UA as a fixed input, so this measures
what that assumption costs.

    python scripts/radiator_measured_benchmark.py      # exit 1 on a miss
"""
from __future__ import annotations

import csv
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from suspension.cooling import radiator_heat_w  # noqa: E402

BENCH = ROOT / "benchmarks" / "radiator_measured"
LIMIT = 0.10
RHO_AIR = {25.0: 1.184, 35.0: 1.146}     # kg/m³ at the inlet temperature
WATER_RHO, WATER_CP = 968.0, 4198.0      # at about 85 °C


def _q_kw(ua, v, row):
    return radiator_heat_w(ua_w_per_k=ua, air_mass_flow_kg_s=RHO_AIR[row["air_in_c"]] * v * row["frontal_area_m2"],
                           coolant_mass_flow_kg_s=row["coolant_l_s"] * WATER_RHO / 1000.0,
                           coolant_cp_j_kgk=WATER_CP, coolant_in_c=90.0, air_in_c=row["air_in_c"])["q_w"] / 1000.0


def _ua_for(q_kw, v, row):
    lo, hi = 1.0, 1e5
    for _ in range(200):                       # bisection: Q rises with UA
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if _q_kw(mid, v, row) < q_kw else (lo, mid)
    return 0.5 * (lo + hi)


def run() -> dict:
    with (BENCH / "keklik2020_water.csv").open(newline="") as fh:
        rows = [{k: (v if k == "radiator" else float(v)) for k, v in r.items()} for r in csv.DictReader(fh)]
    out = []
    for r in rows:
        ua = _ua_for(r["q_kw_3ms"], 3.0, r)
        e2 = _q_kw(ua, 2.0, r) / r["q_kw_2ms"] - 1.0
        e4 = _q_kw(ua, 4.0, r) / r["q_kw_4ms"] - 1.0
        out.append({"case": f"{r['radiator']}, air {r['air_in_c']:g} °C, coolant {r['coolant_l_s']:g} l/s",
                    "ua_w_per_k_at_3ms": ua, "rel_2ms": e2, "rel_4ms": e4})
    worst = max(max(abs(x["rel_2ms"]), abs(x["rel_4ms"])) for x in out)
    return {"limit_pct": 100 * LIMIT, "cases": out, "worst_pct": 100 * worst, "passed": worst <= LIMIT,
            "points_over_limit": sum(abs(x[k]) > LIMIT for x in out for k in ("rel_2ms", "rel_4ms"))}


def main() -> int:
    r = run()
    (BENCH / "results.json").write_text(json.dumps(r, indent=1) + "\n")
    for c in r["cases"]:
        print(f"{c['case']}: 2 m/s {100 * c['rel_2ms']:+.1f} %, 4 m/s {100 * c['rel_4ms']:+.1f} %")
    print("PASS" if r["passed"] else f"MISS: worst {r['worst_pct']:.1f} %, {r['points_over_limit']} of 16 points over")
    return 0 if r["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
