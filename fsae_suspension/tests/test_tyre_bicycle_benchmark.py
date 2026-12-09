# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""Measured tyre data the fit never saw (benchmarks/tyre_bicycle, CC BY 4.0). Registered before any force value was
read: fitted on the lightest and heaviest loads, the middle load predicted within 10 % of its peak."""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from scripts import tyre_bicycle_benchmark as tb  # noqa: E402


def test_the_held_out_load_is_predicted_at_every_pressure():
    r = tb.run()
    assert r["passed"] and len(r["pressures"]) == 3
    for v in r["pressures"].values():
        assert v["fit_on_n"] == [v["loads_n"][0], v["loads_n"][-1]] and v["held_out_n"] == v["loads_n"][1]
        for s in v["sides"].values():
            assert s["worst_pct"] < 6.0 and s["peak_at_deg"] > 5.0      # well inside 10 %, curves reach near peak
