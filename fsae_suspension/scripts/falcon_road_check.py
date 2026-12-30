"""Open check, not a blind test: the heat of a Ford Falcon's radiator while driving on a road, from two measured points.

Data: Ng (2002), graphs of the heat (Specific Dissipation: heat over coolant inlet minus ambient temperature, W/K) and of the
measured mean air speed through the core. Part A starts from two road runs, part B from two wind tunnel runs; both predict
the same 19 road runs. How it was done: benchmarks/falcon_road/README.md.

    python scripts/falcon_road_check.py           # print
    python scripts/falcon_road_check.py --write   # write results.json
"""
from __future__ import annotations

import csv
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from suspension import radiator_from_point as rp  # noqa: E402

BENCH = ROOT / "benchmarks" / "falcon_road"
FACE_M2 = 0.605 * 0.430                                             # the radiator's width times height, as stated
COOLANT_L_S = {42: 1.0, 60: 1.0, 80: 1.20, 88: 1.28, 100: 1.36}     # by road speed in km/h
with open(BENCH / "road_runs.csv", encoding="utf-8", newline="") as _f:
    DATA = [(r["configuration"], int(r["road_km_h"]), float(r["core_air_m_s"]), float(r["heat_w_per_k"]), float(r["uneven"]))
            for r in csv.DictReader(_f)]
CORE_M_S = {(c, s): v for c, s, v, _, _ in DATA}     # mean air speed through the core (m/s), Figure 7.32
MEASURED = {(c, s): q for c, s, _, q, _ in DATA}     # heat (W/K), Figure 7.30
UNEVEN = {(c, s): u for c, s, _, _, u in DATA}       # mean deviation from the mean air speed, share of it, Figure 7.33
UNEVEN_START = {"A": (0.278, 0.150), "B": (0.283, 0.302)}   # part B: tunnel runs at 40, and between 60 and 80 km/h, Figure 7.9
ROAD_C, TUNNEL_C = (90.0, 15.0), (66.0, 20.0)       # coolant and air inlet, °C: typical values, they barely matter
# air speed m/s, heat W/K, temperatures °C; coolant 1.0 L/s
START = {"A": ((1.477, 297.3, ROAD_C), (4.249, 618.2, ROAD_C)),           # road: Mod 2 at 42 km/h, Mod 7 at 60 km/h
         "B": ((1.738, 339.2, TUNNEL_C), (4.121, 619.3, TUNNEL_C))}       # tunnel: BL at 33 and 73 km/h
STARTS_A = (("Mod 2", 42), ("Mod 7", 60))
RUNS = [run for run in CORE_M_S if run not in STARTS_A]
HIT, PARTIAL, SHARE = 0.10, 0.20, 17                                      # SHARE: runs of 19 that must be hits


def _point(v: float, sd: float, temps: tuple) -> rp.MeasuredPoint:
    return rp.MeasuredPoint(v * FACE_M2 * 3600.0, 60.0, temps[0], temps[1], heat_kw=sd * (temps[0] - temps[1]) / 1000.0)


def key(run: tuple) -> str:
    """'configuration, speed km/h' for a road run."""
    return f"{run[0]}, {run[1]} km/h"


def predictions() -> dict:
    """The predicted heat (W/K) for each part and road run, with the tool's own range (W/K)."""
    out = {}
    for part, (a, b) in START.items():
        out[part] = {}
        for run in RUNS:
            r = rp.predict(_point(*a), [CORE_M_S[run] * FACE_M2 * 3600.0], second=_point(*b),
                           coolant_in_c=ROAD_C[0], air_in_c=ROAD_C[1], coolant_lpm=60.0 * COOLANT_L_S[run[1]])["rows"][0]
            out[part][key(run)] = [round(1000.0 * r[k] / (ROAD_C[0] - ROAD_C[1]), 1) for k in ("heat_kw", "low_kw", "high_kw")]
    return out


def _uneven_share(pts: tuple, v: float, uneven: float, coolant_l_s: float, temps: tuple, streams: int = 48) -> float:
    """Heat with uneven air over heat with even air at the same mean speed v (m/s), dimensionless. The air speeds are spread
    evenly about the mean, with the measured mean deviation, and each stream follows the rule fitted to the two points."""
    speeds = [v * (1.0 + 2.0 * uneven * (2.0 * (k + 0.5) / streams - 1.0)) for k in range(streams)]
    r = rp.predict(pts[0], [u * FACE_M2 * 3600.0 for u in speeds + [v]], second=pts[1], coolant_in_c=temps[0], air_in_c=temps[1],
                   coolant_lpm=60.0 * coolant_l_s)["rows"]
    return sum(q["heat_kw"] for q in r[:-1]) / streams / r[-1]["heat_kw"]


def with_uneven_air(part: str) -> dict:
    """The part's error (share of the measured heat, dimensionless) by run once the measured unevenness of the starting and
    predicted runs is taken into account. Done after the results were known; KinematiK's own method does not do this."""
    start, share = START[part], [1.0, 1.0]
    for _ in range(8):
        pts = tuple(_point(v, sd / f, t) for (v, sd, t), f in zip(start, share))
        share = [_uneven_share(pts, v, u, 1.0, t) for (v, _, t), u in zip(start, UNEVEN_START[part])]
    out = {}
    for run in RUNS:
        flow = COOLANT_L_S[run[1]]
        even = rp.predict(pts[0], [CORE_M_S[run] * FACE_M2 * 3600.0], second=pts[1], coolant_in_c=ROAD_C[0], air_in_c=ROAD_C[1],
                          coolant_lpm=60.0 * flow)["rows"][0]["heat_kw"] * 1000.0 / (ROAD_C[0] - ROAD_C[1])
        out[key(run)] = even * _uneven_share(pts, CORE_M_S[run], UNEVEN[run], flow, ROAD_C) / MEASURED[run] - 1.0
    return out


def unchanged(part: str, run: tuple) -> float:
    """The comparison without a model (W/K): the heat of the starting run nearest in air speed."""
    v = CORE_M_S[run]
    return min(START[part], key=lambda p: abs(p[0] - v))[1]


def score(measured: dict | None = None) -> dict:
    """Compare each part with the measured heat (W/K) by run, by default the published one."""
    measured = measured or MEASURED
    pred, out = predictions(), {}
    for part in START:
        pts = []
        for run in RUNS:
            m, (p, lo, hi) = measured[run], pred[part][key(run)]
            e = p / m - 1.0
            pts.append(dict(run=key(run), measured=m, predicted=p, error=round(e, 4), in_tool_range=lo <= m <= hi,
                            error_unchanged=round(unchanged(part, run) / m - 1.0, 4),
                            verdict="hit" if abs(e) <= HIT else "partial" if abs(e) <= PARTIAL else "miss"))
        n = {v: sum(q["verdict"] == v for q in pts) for v in ("hit", "partial", "miss")}
        verdict = "miss" if n["miss"] > len(pts) - SHARE else "hit" if n["hit"] >= SHARE and not n["miss"] else "partial"
        out[part] = dict(verdict=verdict, counts=n, points=pts)
    return out


if __name__ == "__main__":
    text = json.dumps(score(), indent=1) + "\n"
    if "--write" in sys.argv:
        (BENCH / "results.json").write_text(text, encoding="utf-8")
    print(text)
