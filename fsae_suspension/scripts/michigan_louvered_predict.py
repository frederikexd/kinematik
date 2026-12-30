"""Registered prediction: a louvered car radiator's overall heat transfer at other air flows, from its value at one.

The one measured point is U at Reynolds number 1000 (benchmarks/published_michigan_louvered/REGISTRATION.md). The
prediction is U(Re) / U(1000), dimensionless, from cooling.ua_at_flow as it stands: at one core size and air
temperature the Reynolds number is proportional to the air flow, and U to UA.

    python scripts/michigan_louvered_predict.py           # print
    python scripts/michigan_louvered_predict.py --write   # write predictions.json
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from suspension.cooling import ua_at_flow  # noqa: E402

BENCH = ROOT / "benchmarks" / "published_michigan_louvered"
REFERENCE_RE = 1000.0
RE_POINTS = (500.0, 1500.0, 2000.0)
HIT, PARTIAL = 0.20, 0.35


def predictions() -> dict:
    """The registered U(Re) / U(1000) (dimensionless) at each scored Reynolds number."""
    return {"reference_re": REFERENCE_RE,
            "u_over_u_reference": {f"{re:g}": round(ua_at_flow(1.0, REFERENCE_RE, re), 4) for re in RE_POINTS}}


def score(u_measured: dict) -> dict:
    """Score measured U (W/m²K) by Reynolds number, 1000 included, against the registered ratios."""
    ref, points = u_measured[REFERENCE_RE], []
    for re in RE_POINTS:
        u = ref * predictions()["u_over_u_reference"][f"{re:g}"]
        e = u / u_measured[re] - 1.0
        points.append(dict(re=re, u_measured=u_measured[re], u_predicted=round(u, 1), error=e,
                           verdict="hit" if abs(e) <= HIT else "partial" if abs(e) <= PARTIAL else "miss",
                           within_10_pct=abs(e) <= 0.10, error_without_scaling_not_scored=ref / u_measured[re] - 1.0))
    order = ("hit", "partial", "miss")
    return dict(verdict=max((p["verdict"] for p in points), key=order.index), points=points)


if __name__ == "__main__":
    text = json.dumps(predictions(), indent=1) + "\n"
    if "--write" in sys.argv:
        (BENCH / "predictions.json").write_text(text, encoding="utf-8")
    print(text)
