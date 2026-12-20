"""Score the registered predictions (predictions.json) against the digitized measurements (measured.json)."""
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent


def verdict(err):
    return "hit" if abs(err) <= 5 else "partial" if abs(err) <= 10 else "miss"


def main():
    pred = json.loads((HERE / "predictions.json").read_text())["lift_slope_per_deg"]
    meas = json.loads((HERE / "measured.json").read_text())
    rows = []
    for m, p in pred.items():
        mv = meas[m]["lift_slope_per_deg"]
        err = (p["lift_slope_per_deg"] - mv) / mv * 100
        rows.append(dict(model=int(m), sweep=p["sweep_qc_deg"], ar=p["aspect_ratio"], taper=p["taper"],
                         measured=mv, predicted=p["lift_slope_per_deg"], error_pct=round(err, 1),
                         verdict=verdict(err), figure=meas[m]["figure"], method=meas[m]["method"]))
    (HERE / "results.json").write_text(json.dumps(rows, indent=1) + "\n")
    return rows


if __name__ == "__main__":
    for r in main():
        print(r)
