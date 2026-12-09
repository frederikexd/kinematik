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


def test_flow_scaled_ua_fixes_air_speed_but_not_all_coolant_flow():
    # Hindcast on the same data (the constants were registered first and not fitted here): the air-speed error falls
    # from 11.4 % to about 5 %; the coolant-flow step misses on the round-tube core, reading low (safe side).
    h = rb.run()["scaled_hindcast"]
    assert h["R2_air_speed"]["passed"] and h["R2_air_speed"]["worst_pct"] < 6.0
    assert not h["R3_coolant_flow"]["passed"] and 14.0 < h["R3_coolant_flow"]["worst_pct"] < 16.0
    assert min(h["R3_coolant_flow"]["rel"]) < 0                     # the misses under-predict heat rejected


def test_a_radiator_it_never_saw_passes_blind():
    # Rosa et al. 2009, a manufacturer's wind-tunnel curve, opened after cooling.py was frozen: 18 of 18 points
    # within 10 % over a tenfold air flow range. A fixed UA also passes on this core, which the registration says.
    hb = rb.rosa_blind()
    assert hb["passed"] and len(hb["rel_scaled"]) == 18 and hb["worst_scaled_pct"] < 8.0
    assert hb["worst_fixed_pct"] < 10.0
