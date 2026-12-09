# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""Measured radiators (Keklik & Hosoz 2020) against a fixed UA set at 3 m/s. Registered limit 10 %: a narrow miss,
kept. A fixed UA reads high at lower air speed (too much heat rejected: coolant temperatures read low, the unsafe
side) and low at higher air speed."""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from scripts import radiator_measured_benchmark as rb  # noqa: E402


def test_a_fixed_ua_misses_narrowly_and_is_kept():
    r = rb.run()
    assert not r["passed"] and 10.0 < r["worst_pct"] < 12.0 and r["points_over_limit"] == 3
    assert all(c["rel_2ms"] > 0 and c["rel_4ms"] < 0 for c in r["cases"])   # UA really grows with air flow
    by = {c["case"]: c["ua_w_per_k_at_3ms"] for c in r["cases"]}
    assert by["R1 round tube, air 25 °C, coolant 0.3 l/s"] > 1.3 * by["R1 round tube, air 25 °C, coolant 0.1 l/s"]
