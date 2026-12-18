"""Score the SC18 prediction by the rule fixed in REGISTRATION.md.

Input: measured.csv with columns quantity, value, read from the thesis's logged run. quantity is one of
    t_75m_s, speed_75m_kmh       as in predictions.json
    t_0_<v>_kmh_s                time from the first motion to v km/h
    t_<d>m_s                     time from the first motion to d metres
    v_<d>m_kmh                   speed at d metres
    v_<t>s_kmh                   speed t seconds after the first motion
Anything not in predictions.json is computed by predict.py's own run (the primary mass), unchanged.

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


def predicted(quantity: str) -> float:
    primary = json.loads(Path(__file__).with_name("predictions.json").read_text())["primary"]
    if primary.get(quantity) is not None:
        return float(primary[quantity])
    res, times = predict.run(distance_m=150.0)
    s, v, t = np.asarray(res.s), np.asarray(res.v), np.asarray(times)
    if (m := re.fullmatch(r"t_0_([\d.]+)_kmh_s", quantity)):
        val = predict.time_to_speed(times, res.v, float(m.group(1)))
    elif (m := re.fullmatch(r"t_([\d.]+)m_s", quantity)):
        val = float(np.interp(float(m.group(1)), s, t))
    elif (m := re.fullmatch(r"v_([\d.]+)m_kmh", quantity)):
        val = float(np.interp(float(m.group(1)), s, v)) * 3.6
    elif (m := re.fullmatch(r"v_([\d.]+)s_kmh", quantity)):
        val = float(np.interp(float(m.group(1)), t, v)) * 3.6 if float(m.group(1)) <= t[-1] else None
    else:
        raise ValueError(f"unknown quantity {quantity}")
    if val is None:
        raise ValueError(f"the prediction does not reach {quantity}")
    return float(val)


def score(rows: list[dict]) -> dict:
    points = []
    for r in rows:
        q, meas = r["quantity"], float(r["value"])
        pred = predicted(q)
        rel = (pred - meas) / meas
        points.append({"quantity": q, "measured": meas, "predicted": round(pred, 3),
                       "difference_pct": round(100 * rel, 2),
                       "verdict": "hit" if abs(rel) <= HIT else ("partial" if abs(rel) <= PARTIAL else "miss")})
    return {"points": points}


def main(path: str) -> None:
    with open(path, newline="") as f:
        res = score(list(csv.DictReader(f)))
    Path(__file__).with_name("results.json").write_text(json.dumps(res, indent=1) + "\n")
    for p in res["points"]:
        print(p["quantity"], p["measured"], p["predicted"], p["verdict"])


if __name__ == "__main__":
    main(sys.argv[1])
