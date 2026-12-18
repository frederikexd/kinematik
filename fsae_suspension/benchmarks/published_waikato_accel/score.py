"""Score the W-FS-18 acceleration predictions by the rule fixed in REGISTRATION.md.

Input: measured.csv with columns rear_sprocket, quantity, value. quantity is one of
    t_75m_s, trap_speed_kmh            as in predictions.json
    t_0_<v>_kmh_s                      time from rest to v km/h
    t_<d>m_s                           time from rest to d metres (any distance up to 150 m)
    v_<d>m_kmh                         speed at d metres
    t_<v1>_<v2>_kmh_s                  time from v1 to v2 km/h (a rolling-start split)
value as measured (the mean of the runs when several are reported). Anything predictions.json does not list is
computed by predict.py's own launch, unchanged.

    python score.py measured.csv
"""
import csv
import json
import re
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import predict

HIT, PARTIAL = 0.03, 0.06     # fraction of the measured value (unitless)


def predicted(rear: int, quantity: str) -> float:
    rows = {r["rear_sprocket"]: r for r in json.loads(Path(__file__).with_name("predictions.json").read_text())
            ["predictions"]}
    if quantity in rows[rear] and rows[rear][quantity] is not None:
        return float(rows[rear][quantity])
    res = predict.launch(rear, distance_m=150.0)
    m = re.fullmatch(r"t_0_([\d.]+)_kmh_s", quantity)
    if m:
        val = predict.time_to(res, float(m.group(1)))
    elif (m := re.fullmatch(r"t_([\d.]+)m_s", quantity)):
        val = predict.time_to_distance(res, float(m.group(1)))
    elif (m := re.fullmatch(r"v_([\d.]+)m_kmh", quantity)):
        x = np.asarray(res.x_m)
        val = float(np.interp(float(m.group(1)), x, np.asarray(res.v_ms) * 3.6)) if x[-1] >= float(m.group(1)) else None
    elif (m := re.fullmatch(r"t_([\d.]+)_([\d.]+)_kmh_s", quantity)):
        val = predict.time_between(res, float(m.group(1)), float(m.group(2)))
    else:
        raise ValueError(f"unknown quantity {quantity}")
    if val is None:
        raise ValueError(f"the prediction does not reach {quantity} within 150 m")
    return float(val)


def spearman(a, b) -> float:
    def ranks(xs):
        order = sorted(range(len(xs)), key=lambda i: xs[i])
        r = [0.0] * len(xs)
        for k, i in enumerate(order):
            r[i] = float(k)
        return r
    ra, rb = ranks(a), ranks(b)
    n = len(a)
    return 1.0 - 6.0 * sum((x - y) ** 2 for x, y in zip(ra, rb)) / (n * (n * n - 1))


def score(rows: list[dict]) -> dict:
    points = []
    for r in rows:
        rear, q, meas = int(r["rear_sprocket"]), r["quantity"], float(r["value"])
        pred = predicted(rear, q)
        rel = (pred - meas) / meas
        points.append({"rear_sprocket": rear, "quantity": q, "measured": meas, "predicted": pred,
                       "difference_pct": round(100 * rel, 2),
                       "verdict": "hit" if abs(rel) <= HIT else ("partial" if abs(rel) <= PARTIAL else "miss")})
    out = {"points": points}
    t75 = [p for p in points if p["quantity"] == "t_75m_s"]
    if len(t75) >= 3:
        out["order_spearman"] = round(spearman([p["measured"] for p in t75], [p["predicted"] for p in t75]), 3)
    return out


def main(path: str) -> None:
    with open(path, newline="") as f:
        res = score(list(csv.DictReader(f)))
    Path(__file__).with_name("results.json").write_text(json.dumps(res, indent=1) + "\n")
    for p in res["points"]:
        print(p["rear_sprocket"], p["quantity"], p["measured"], p["predicted"], p["verdict"])
    if "order_spearman" in res:
        print("order (Spearman):", res["order_spearman"])


if __name__ == "__main__":
    main(sys.argv[1])
