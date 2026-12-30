"""Registered prediction: a car radiator's heat at two air speeds, from its measured heat at two others.

Data: Taler (2012), Table 1, one car radiator in 57 runs. At each of three water flows, two runs (1.00 and 1.77 m/s) are
given to suspension.radiator_from_point, which predicts the heat in the runs at 1.27 and 2.20 m/s from their own water flow
and inlet temperatures. Limits and what was seen beforehand: benchmarks/published_taler_radiator/REGISTRATION.md.

    python scripts/taler_radiator_predict.py           # print
    python scripts/taler_radiator_predict.py --write   # write predictions.json
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from suspension import radiator_from_point as rp  # noqa: E402

BENCH = ROOT / "benchmarks" / "published_taler_radiator"
FACE_M2 = 0.520 * 0.359                         # the core's width times its height, as printed
# run: air speed m/s, water flow L/h, water inlet °C, water outlet °C, air inlet °C
START = {1: (1.00, 872.40, 71.08, 61.83, 15.23), 36: (1.77, 863.40, 63.93, 52.22, 13.17),
         9: (1.00, 1488.60, 69.48, 63.67, 14.86), 41: (1.77, 1476.60, 63.36, 55.44, 13.00),
         18: (1.00, 2190.60, 66.73, 62.83, 14.27), 46: (1.77, 2186.40, 62.89, 57.26, 13.00)}
# run: air speed m/s, water flow L/h, water inlet °C, air inlet °C (the outlet was not read)
SCORED = {19: (1.27, 865.80, 66.33, 14.11), 47: (2.20, 865.20, 62.28, 13.12),
          27: (1.27, 1478.40, 65.36, 14.02), 52: (2.20, 1476.60, 61.65, 12.73),
          35: (1.27, 2188.80, 64.73, 13.42), 57: (2.20, 2186.40, 61.00, 12.70)}
SERIES = ((1, 36, (19, 47)), (9, 41, (27, 52)), (18, 46, (35, 57)))
PARTIAL = 0.10


def _start(run: int) -> rp.MeasuredPoint:
    v, flow, t_in, t_out, t_air = START[run]
    return rp.MeasuredPoint(v * FACE_M2 * 3600.0, flow / 60.0, t_in, t_air, coolant_drop_c=t_in - t_out)


def _heat(p: rp.MeasuredPoint, run: int, second: rp.MeasuredPoint | None = None) -> dict:
    v, flow, t_in, t_air = SCORED[run]
    return rp.predict(p, [v * FACE_M2 * 3600.0], second=second, coolant_in_c=t_in, air_in_c=t_air,
                      coolant_lpm=flow / 60.0)["rows"][0]


def predictions() -> dict:
    """The registered heat and its range (kW) for each scored run."""
    out = {}
    for a, b, runs in SERIES:
        for run in runs:
            r = _heat(_start(a), run, _start(b))
            out[str(run)] = {k: round(r[k], 3) for k in ("heat_kw", "low_kw", "high_kw")}
    return out


def heat_kw(run: int, water_out_c: float) -> float:
    """Measured heat (kW) of a scored run from its water outlet temperature (°C), with the tool's own water properties."""
    v, flow, t_in, t_air = SCORED[run]
    return rp.measured_heat_w(rp.MeasuredPoint(v * FACE_M2 * 3600.0, flow / 60.0, t_in, t_air,
                                               coolant_drop_c=t_in - water_out_c)) / 1000.0


def heat_unchanged_kw(run: int) -> float:
    """The comparison without a model: the heat (kW) of the starting run at 1.77 m/s, scaled only with the difference
    between the inlet temperatures. Not scored."""
    b = next(s[1] for s in SERIES if run in s[2])
    return rp.measured_heat_w(_start(b)) / 1000.0 * (SCORED[run][2] - SCORED[run][3]) / (START[b][2] - START[b][4])


def score(water_out_c: dict) -> dict:
    """Score the measured water outlet temperatures (°C) by run. The worst run decides."""
    pred, points = predictions(), []
    for run in SCORED:
        q, p = heat_kw(run, water_out_c[run]), pred[str(run)]
        e = p["heat_kw"] / q - 1.0
        points.append(dict(run=run, measured_kw=round(q, 3), predicted_kw=p["heat_kw"], low_kw=p["low_kw"],
                           high_kw=p["high_kw"], error=e, error_heat_unchanged_not_scored=heat_unchanged_kw(run) / q - 1.0,
                           verdict="hit" if p["low_kw"] <= q <= p["high_kw"] else "partial" if abs(e) <= PARTIAL else "miss"))
    order = ("hit", "partial", "miss")
    return dict(verdict=max((p["verdict"] for p in points), key=order.index), points=points)


if __name__ == "__main__":
    text = json.dumps(predictions(), indent=1) + "\n"
    if "--write" in sys.argv:
        (BENCH / "predictions.json").write_text(text, encoding="utf-8")
    print(text)
