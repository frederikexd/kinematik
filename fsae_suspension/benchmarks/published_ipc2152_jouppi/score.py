"""Score KinematiK against the IPC-2152 chart points, by the rule fixed in REGISTRATION.md before the curves were read.

Input: chart_points.csv with columns rise_c, area_mil2, current_a: the chart's current for each registered rise
and cross-section, read from the PDF's vector paths. Grid points where a curve is not drawn inside the plot are left
out of the file and are not scored.

Per point: KinematiK's rise at the chart's current, against the curve's rise. Within 15 % of the curve's rise or
2 C, whichever is larger, passes (docs/MEASURED_VALIDATION_PROTOCOL.md, section B). The current difference is
reported too.

Verdict for the chart: hit if every point passes; partial if at least 75 % pass; miss below that.

    python score.py chart_points.csv
"""
import csv
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from predict import AREAS_MIL2, RISES_C, current_for_rise_a, trace_for_area

REL_BAND = 0.15        # fraction of the curve's rise (unitless)
ABS_FLOOR_C = 2.0      # C
PARTIAL_SHARE = 0.75   # share of points that must pass for a partial (unitless)


def score(rows: list[dict]) -> dict:
    out = []
    for r in rows:
        rise_c, area_mil2, chart_a = float(r["rise_c"]), float(r["area_mil2"]), float(r["current_a"])
        if rise_c not in RISES_C or area_mil2 not in AREAS_MIL2:
            raise ValueError(f"({rise_c} C, {area_mil2} sq mil) is not a registered point")
        model_rise_c = trace_for_area(area_mil2).temp_rise_c(chart_a)
        tol_c = max(REL_BAND * rise_c, ABS_FLOOR_C)
        model_a = current_for_rise_a(area_mil2, rise_c)
        out.append({"rise_c": rise_c, "area_mil2": area_mil2, "chart_current_a": round(chart_a, 3),
                    "kinematik_current_a": round(model_a, 3),
                    "current_difference_pct": round(100.0 * (model_a / chart_a - 1.0), 1),
                    "kinematik_rise_at_chart_current_c": round(model_rise_c, 2), "tolerance_c": tol_c,
                    "passes": abs(model_rise_c - rise_c) <= tol_c})
    n_pass = sum(p["passes"] for p in out)
    share = n_pass / len(out) if out else 0.0
    verdict = "hit" if out and n_pass == len(out) else ("partial" if share >= PARTIAL_SHARE else "miss")
    return {"points": out, "passed": n_pass, "scored": len(out), "verdict": verdict}


def main(path: str) -> None:
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    res = score(rows)
    Path(__file__).with_name("results.json").write_text(json.dumps(res, indent=1) + "\n")
    print(f"{res['passed']} of {res['scored']} points pass; verdict: {res['verdict']}")


if __name__ == "__main__":
    main(sys.argv[1])
