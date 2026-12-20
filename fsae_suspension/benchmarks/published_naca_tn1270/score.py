"""Score the registered A/B predictions (predictions.json) against Table II of NACA TN 1270 (measured.json)."""
import json
import statistics
from collections import Counter
from pathlib import Path

HERE = Path(__file__).resolve().parent


def verdict(e):
    return "hit" if abs(e) <= 5 else "partial" if abs(e) <= 10 else "miss"


def main():
    pred = json.loads((HERE / "predictions.json").read_text())["lift_slope_per_deg"]
    meas = json.loads((HERE / "measured.json").read_text())["lift_slope_per_deg"]
    rows = []
    for w, p in pred.items():
        m = meas[w]["measured"]
        b = (p["before_per_deg"] - m) / m * 100
        a = (p["after_per_deg"] - m) / m * 100
        rows.append(dict(wing=w, R=meas[w]["R"], measured=m, before=p["before_per_deg"], after=p["after_per_deg"],
                         before_pct=round(b, 1), after_pct=round(a, 1), before_verdict=verdict(b),
                         after_verdict=verdict(a)))
    summary = {}
    for k in ("before", "after"):
        summary[k] = {"verdicts": dict(Counter(r[k + "_verdict"] for r in rows)),
                      "median_abs_pct": round(statistics.median(abs((r[k] - r["measured"]) / r["measured"] * 100)
                                                                for r in rows), 2),
                      "median_signed_pct": round(statistics.median((r[k] - r["measured"]) / r["measured"] * 100
                                                                   for r in rows), 2)}
    b, a = summary["before"], summary["after"]
    summary["correction_judged_better"] = (a["verdicts"].get("hit", 0) > b["verdicts"].get("hit", 0)
                                           and a["median_abs_pct"] < b["median_abs_pct"])
    (HERE / "results.json").write_text(json.dumps({"summary": summary, "wings": rows}, indent=1) + "\n")
    return summary, rows


if __name__ == "__main__":
    s, rows = main()
    for r in rows:
        print(r)
    print(json.dumps(s, indent=1))
