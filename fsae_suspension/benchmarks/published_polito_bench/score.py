"""Score the PoliTO bench predictions against the thesis's measurements, by the rule fixed in REGISTRATION.md.

Input: measured.csv with columns mounting_position, wc_rise_mm, metric, value: the measured change from travel 0,
read from the thesis's chapter 3 test-bench plots, in the conventions of predictions.json. Points the thesis does
not plot are left out of the file and are not scored.

    python score.py measured.csv
"""
import csv
import json
import sys
from pathlib import Path

BANDS = {  # metric: (hit, partial), same unit as the metric
    "d_wc_x_forward_mm": (3.0, 6.0), "d_wc_y_left_mm": (3.0, 6.0),
    "d_camber_deg": (0.5, 1.0), "d_caster_deg": (0.5, 1.0), "d_steer_deg": (0.5, 1.0)}


def verdict(diff: float, metric: str) -> str:
    hit, partial = BANDS[metric]
    return "hit" if abs(diff) <= hit else ("partial" if abs(diff) <= partial else "miss")


def score(rows: list[dict]) -> dict:
    pred = {(p["mounting_position"], p["wc_rise_mm"]): p
            for p in json.loads(Path(__file__).with_name("predictions.json").read_text())["predictions"]}
    points = []
    for r in rows:
        key = (r["mounting_position"], float(r["wc_rise_mm"]))
        metric, measured = r["metric"], float(r["value"])
        predicted = pred[key][metric]
        points.append({"mounting_position": key[0], "wc_rise_mm": key[1], "metric": metric, "measured": measured,
                       "predicted": predicted, "difference": round(predicted - measured, 3),
                       "verdict": verdict(predicted - measured, metric)})
    summary = {}
    for p in points:
        s = summary.setdefault(p["metric"], {"hit": 0, "partial": 0, "miss": 0})
        s[p["verdict"]] += 1
    return {"points": points, "summary": summary}


def main(path: str) -> None:
    with open(path, newline="") as f:
        res = score(list(csv.DictReader(f)))
    Path(__file__).with_name("results.json").write_text(json.dumps(res, indent=1) + "\n")
    for metric, s in res["summary"].items():
        print(f"{metric}: {s['hit']} hit, {s['partial']} partial, {s['miss']} miss")


if __name__ == "__main__":
    main(sys.argv[1])
