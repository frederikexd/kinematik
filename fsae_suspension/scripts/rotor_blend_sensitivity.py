# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""How much the unmeasured 0-4.5 m/s convection blend can move a rotor temperature at an FSAE endurance driver change.

Nothing between standstill and 4.5 m/s has been measured on a car, so the blend's shape is unknown. This bounds it: the
same stint, crawl and stop are run with the straight blend KinematiK uses and with the two extreme shapes, still air
all the way up to 4.5 m/s (least cooling) and the 4.5 m/s line all the way down to the stop (most cooling). A
sensitivity study, not a validation.

    python scripts/rotor_blend_sensitivity.py      # writes benchmarks/rotor_standstill/blend_sensitivity.json
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from suspension import brake_thermal as bt  # noqa: E402

OUT = ROOT / "benchmarks" / "rotor_standstill" / "blend_sensitivity.json"
DT = 0.5
# A hot stint: 120 s of hard braking duty at 15 m/s average (about 2 kW into a front rotor on average, to about 400 °C), then the
# pit-lane crawl into the driver-change zone at 2 m/s for 30 s, then the 3-minute driver change standing still.
STINT = [(2000.0, 15.0)] * int(120 / DT)
CRAWL = [(0.0, 2.0)] * int(30 / DT)
STOP = [(0.0, 0.0)] * int(180 / DT)


def _run(shape: str) -> dict:
    real = bt.h_rotating_disc
    line_lo = bt._H_CAR0 + bt._H_CAR1 * bt._V_CAR_MIN

    def h(d, v, **kw):
        if kw.get("crossflow_ms") is None and abs(v) < bt._V_CAR_MIN and shape != "straight blend (KinematiK)":
            still = bt.h_still_air_disc(d, kw.get("t_disc_c", 100.0), kw.get("t_amb_c", 25.0))
            if shape == "still air up to 4.5 m/s (least cooling)":
                return still if v > 0 else real(d, v, **kw)
            return line_lo if v > 0 else real(d, v, **kw)     # "line down to the stop (most cooling)"
        return real(d, v, **kw)

    bt.h_rotating_disc = h
    try:
        seq = STINT + CRAWL + STOP
        tr = bt.TwoNodeRotorPad(bt.TwoNodeParams()).simulate([p for p, _ in seq], DT, v_series=[v for _, v in seq])
    finally:
        bt.h_rotating_disc = real
    i_stint, i_crawl = len(STINT) - 1, len(STINT) + len(CRAWL) - 1
    return {"end_of_stint_c": tr.T_rotor_c[i_stint], "end_of_crawl_c": tr.T_rotor_c[i_crawl],
            "end_of_stop_c": tr.T_rotor_c[-1]}


def run() -> dict:
    shapes = ["straight blend (KinematiK)", "still air up to 4.5 m/s (least cooling)",
              "line down to the stop (most cooling)"]
    res = {s: _run(s) for s in shapes}
    base = res[shapes[0]]
    spread = {k: max(r[k] for r in res.values()) - min(r[k] for r in res.values()) for k in base}
    return {"scenario": "120 s stint at 2 kW and 15 m/s, 30 s crawl at 2 m/s, 180 s stop; default 220 mm rotor",
            "shapes": res, "spread_c": spread}


def main() -> int:
    r = run()
    OUT.write_text(json.dumps(r, indent=1) + "\n")
    for s, v in r["shapes"].items():
        print(f"{s}: " + ", ".join(f"{k} {x:.1f}" for k, x in v.items()))
    print("spread (°C):", {k: round(x, 1) for k, x in r["spread_c"].items()})
    return 0


if __name__ == "__main__":
    sys.exit(main())
