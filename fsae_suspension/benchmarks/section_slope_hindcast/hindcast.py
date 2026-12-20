"""Hindcast: the section lift-slope correction (suspension/aero/section_slope.py) on the 45 wings already scored.

Not a blind test: every wing here was seen before the correction was written. It checks that the correction, with
its default rule fixed beforehand (0.100 per degree for airfoil sections, none for sharp flat plates), does not break
the datasets that already passed. Ratios use each wing's stated planform; the lattice applies the same ratio from its
own grid (tests/test_section_slope.py).
"""
import json
import math
import statistics
import sys
from collections import Counter
from pathlib import Path

HERE = Path(__file__).resolve().parent
B = HERE.parent
sys.path.insert(0, str(B.parent))
from suspension.aero import section_slope as ss  # noqa: E402

TN2445_FLAT = {18, 19, 20}


def wings():
    out = []
    for line in (B / "published_arc_cp916" / "RESULTS.md").read_text().splitlines():
        cells = [c.strip() for c in line.strip("|").split("|")]
        if len(cells) == 5 and cells[0].replace(".", "").isdigit():
            out.append(("ARC CP-916", f"A {cells[0]}", float(cells[0]), 0.0, 1.0, False, float(cells[1]), float(cells[2])))
    for x in json.loads((B / "published_naca_tn1669" / "results.json").read_text())["points"]:
        out.append(("NACA TN 1669", f"wing {x['wing']}", x["aspect_ratio"], x["sweep_deg"], 1.0, False,
                    x["measured_per_deg"], x["predicted_per_deg"]))
    for x in json.loads((B / "published_naca_tn1671" / "results.json").read_text())["points"]:
        out.append(("NACA TN 1671", f"taper {x['taper']}", 2.61, 45.0, x["taper"], False,
                    x["measured_per_deg"], x["predicted_per_deg"]))
    for x in json.loads((B / "published_naca_tn2445" / "results.json").read_text()):
        out.append(("NACA TN 2445", f"model {x['model']}", x["ar"], x["sweep"], x["taper"],
                    x["model"] in TN2445_FLAT, x["measured"], x["predicted"]))
    return out


def verdict(e):
    return "hit" if abs(e) <= 5 else "partial" if abs(e) <= 10 else "miss"


def main():
    k = ss.kappa(ss.TEXTBOOK_SECTION_SLOPE_PER_DEG)
    rows = []
    for ds, label, ar, sw, lam, flat, meas, pred in wings():
        tc2 = math.tan(math.radians(sw)) - (4.0 / ar) * 0.25 * (1.0 - lam) / (1.0 + lam)
        r = 1.0 if flat else ss.helmbold_ratio(ar, tc2, k)
        rows.append(dict(dataset=ds, wing=label, measured=meas, before=pred, after=round(pred * r, 5),
                         before_pct=round((pred - meas) / meas * 100, 1),
                         after_pct=round((pred * r - meas) / meas * 100, 1)))
    summary = {}
    for ds in [r["dataset"] for r in rows if r["dataset"] not in summary] + ["all"]:
        rr = [r for r in rows if ds == "all" or r["dataset"] == ds]
        summary[ds] = {"wings": len(rr),
                       "before": dict(Counter(verdict(r["before_pct"]) for r in rr)),
                       "after": dict(Counter(verdict(r["after_pct"]) for r in rr)),
                       "median_before_pct": round(statistics.median(r["before_pct"] for r in rr), 1),
                       "median_after_pct": round(statistics.median(r["after_pct"] for r in rr), 1)}
    (HERE / "hindcast.json").write_text(json.dumps({"summary": summary, "wings": rows}, indent=1) + "\n")
    return summary


if __name__ == "__main__":
    for ds, s in main().items():
        print(ds, s)
