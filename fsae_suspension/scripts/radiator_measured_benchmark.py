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
from suspension.cooling import radiator_heat_w, ua_at_flow  # noqa: E402

BENCH = ROOT / "benchmarks" / "radiator_measured"
LIMIT = 0.10
RHO_AIR = {25.0: 1.184, 35.0: 1.146}     # kg/m³ at the inlet temperature
WATER_RHO, WATER_CP = 968.0, 4198.0      # at about 85 °C


def _q_kw(ua, v, row):
    return radiator_heat_w(ua_w_per_k=ua, air_mass_flow_kg_s=RHO_AIR[row["air_in_c"]] * v * row["frontal_area_m2"],
                           coolant_mass_flow_kg_s=row["coolant_l_s"] * WATER_RHO / 1000.0,
                           coolant_cp_j_kgk=WATER_CP, coolant_in_c=90.0, air_in_c=row["air_in_c"])["q_w"] / 1000.0


def _air(v, row):
    return RHO_AIR[row["air_in_c"]] * v * row["frontal_area_m2"]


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
    res = {"limit_pct": 100 * LIMIT, "cases": out, "worst_pct": 100 * worst, "passed": worst <= LIMIT,
           "points_over_limit": sum(abs(x[k]) > LIMIT for x in out for k in ("rel_2ms", "rel_4ms"))}
    res["scaled_hindcast"] = scaled(rows)
    return res


def scaled(rows) -> dict:
    """The flow-scaled UA (cooling.ua_at_flow, constants registered before this scoring and not fitted here) on the
    same data: a hindcast, since the data prompted the change. R2: UA set at 3 m/s, 2 and 4 m/s predicted. R3: UA
    set at 0.1 l/s, 0.3 l/s predicted at each air speed, same core and air temperature."""
    r2 = []
    for r in rows:
        ua = _ua_for(r["q_kw_3ms"], 3.0, r)
        for v, key in ((2.0, "q_kw_2ms"), (4.0, "q_kw_4ms")):
            q = radiator_heat_w(ua_w_per_k=ua_at_flow(ua, _air(3.0, r), _air(v, r)), air_mass_flow_kg_s=_air(v, r),
                                coolant_mass_flow_kg_s=r["coolant_l_s"] * WATER_RHO / 1000.0,
                                coolant_cp_j_kgk=WATER_CP, coolant_in_c=90.0, air_in_c=r["air_in_c"])["q_w"] / 1000.0
            r2.append(q / r[key] - 1.0)
    r3 = []
    for lo in (r for r in rows if r["coolant_l_s"] == 0.1):
        hi = next(r for r in rows if r["radiator"] == lo["radiator"] and r["air_in_c"] == lo["air_in_c"]
                  and r["coolant_l_s"] == 0.3)
        for v, key in ((2.0, "q_kw_2ms"), (3.0, "q_kw_3ms"), (4.0, "q_kw_4ms")):
            ua_lo = _ua_for(lo[key], v, lo)
            m_lo, m_hi = 0.1 * WATER_RHO / 1000.0, 0.3 * WATER_RHO / 1000.0
            q = radiator_heat_w(ua_w_per_k=ua_at_flow(ua_lo, _air(v, lo), _air(v, hi), m_lo, m_hi),
                                air_mass_flow_kg_s=_air(v, hi), coolant_mass_flow_kg_s=m_hi,
                                coolant_cp_j_kgk=WATER_CP, coolant_in_c=90.0, air_in_c=hi["air_in_c"])["q_w"] / 1000.0
            r3.append(q / hi[key] - 1.0)
    return {"R2_air_speed": {"rel": r2, "worst_pct": 100 * max(map(abs, r2)), "passed": max(map(abs, r2)) <= LIMIT},
            "R3_coolant_flow": {"rel": r3, "worst_pct": 100 * max(map(abs, r3)), "passed": max(map(abs, r3)) <= LIMIT}}


def main() -> int:
    r = run()
    (BENCH / "results.json").write_text(json.dumps(r, indent=1) + "\n")
    for c in r["cases"]:
        print(f"{c['case']}: 2 m/s {100 * c['rel_2ms']:+.1f} %, 4 m/s {100 * c['rel_4ms']:+.1f} %")
    print("PASS" if r["passed"] else f"MISS: worst {r['worst_pct']:.1f} %, {r['points_over_limit']} of 16 points over")
    for k, v in r["scaled_hindcast"].items():
        print(f"scaled UA, {k}: worst {v['worst_pct']:.1f} %, " + ", ".join(f"{100 * e:+.1f}" for e in v["rel"]))
    return 0 if r["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
