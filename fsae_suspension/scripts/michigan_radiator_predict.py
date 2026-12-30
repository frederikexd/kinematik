"""Registered prediction for the air side of a plain-finned car radiator core (Yang and Clark 1975, University of
Michigan): the Colburn factor j = Nu / (Re Pr^(1/3)) (dimensionless) from the core's stated geometry alone.

    python scripts/michigan_radiator_predict.py           # print the predictions
    python scripts/michigan_radiator_predict.py --write   # write predictions.json
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from suspension import radiator_geometry as rg  # noqa: E402

OUT = ROOT / "benchmarks" / "published_michigan_radiator" / "predictions.json"
AIR_C = 20.0                                   # room air, no value stated; j barely depends on it
RE_POINTS = (500, 1000, 1500, 2000)            # Re = 4 r_h G / mu, the paper's definition
TUBE_M, TUBE_PITCH_M, FACE_M = 0.0033, 0.0127, 0.305
FIN_PITCH_M, FIN_T_M, DEPTH_M = 0.01 / 3.94, 7.62e-5, 0.070


def core() -> rg.FlatTubeCore:
    """The core as stated (lengths in m): the tube rows as one deep tube, the fins as straight plates in the gaps."""
    return rg.FlatTubeCore(core_height_m=FACE_M, core_width_m=FACE_M, core_depth_m=DEPTH_M,
                           n_channels=round(FACE_M / TUBE_PITCH_M), channel_inner_height_m=TUBE_M - 0.0006,
                           channel_inner_depth_m=DEPTH_M - 0.0006, fins_per_row=round(FACE_M / FIN_PITCH_M),
                           gap_m=TUBE_PITCH_M - TUBE_M, fin_thickness_m=FIN_T_M)


def j_factor(re: float) -> float:
    """Colburn j (dimensionless) at the paper's Reynolds number re (dimensionless), plain straight fins, no factor."""
    c = core()
    mu, k, pr = rg.air_props(AIR_C)
    w, h = c.core_width_m / c.fins_per_row - c.fin_thickness_m, c.gap()
    dh = 2.0 * w * h / (w + h)
    free = (c.n_channels - 1) * c.fins_per_row * w * h
    out = rg.ua_from_geometry(c, re * mu / dh * free, 1.0, AIR_C, 88.0)
    return out["h_air"] * dh / k / (out["re_air"] * pr ** (1.0 / 3.0))


def predictions() -> dict:
    """The registered j (dimensionless) at each Reynolds number, and the same times 1.4, which is not scored."""
    return {"air_c": AIR_C, "points": [{"re": r, "j": round(j_factor(r), 6),
                                        "j_times_1_4_not_scored": round(1.4 * j_factor(r), 6)} for r in RE_POINTS]}


if __name__ == "__main__":
    text = json.dumps(predictions(), indent=1) + "\n"
    if "--write" in sys.argv:
        OUT.write_text(text, encoding="utf-8")
    print(text)
