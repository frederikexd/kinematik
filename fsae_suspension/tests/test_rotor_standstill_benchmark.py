# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""A stationary disc in still air (benchmarks/rotor_standstill). Registered before the full paper was read: KinematiK's
standstill convection misses, several times too high; the textbook correlation misses; one factor fitted on the solid
disc predicts the two curved-vane discs but not the radial-vane disc."""
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from scripts import rotor_standstill_benchmark as rs  # noqa: E402


def test_kinematik_standstill_convection_misses_high_and_is_kept():
    r1 = rs.run()["runs"]["R1_as_is"]                       # 1.7.13, kept from results_first_run.json
    assert not r1["passed"]
    for d in r1["discs"].values():
        assert min(d["rel_on_car"]) > 4.0        # 5 to 11 times the measured value: parked rotors read too cool
        assert min(d["rel_dyno"]) > 1.0          # the 12 W/m²K floor is still 2 to 4 times too high


def test_textbook_correlation_misses_and_is_kept():
    r2 = rs.run()["runs"]["R2_textbook"]
    assert not r2["passed"]
    assert all(min(d["rel"]) > 0 for d in r2["discs"].values())     # always too much cooling


def test_solid_disc_factor_predicts_curved_vanes_not_radial():
    r3 = rs.run()["runs"]["R3_calibrated"]
    assert not r3["passed"]
    assert r3["factor_from_solid"] == pytest.approx(0.531, abs=0.005)
    passed = {name for name, d in r3["discs"].items() if d["passed"]}
    assert passed == {"ventilated, curved vanes (Lotus Elise S2)",
                      "ventilated, curved vanes, cross-drilled (Lotus Elise S2)"}
    radial = r3["discs"]["ventilated, radial vanes (VW Passat front)"]
    assert all(e < 0 for e in radial["rel"])     # it under-predicts cooling there: rotor temperatures read high


def test_churchill_chu_matches_a_hand_calculation():
    # 286 mm plate at 95 °C in 20 °C air: Ra about 1.0e8, Nu about 62, h about 6.1 W/m²K
    assert rs.churchill_chu_h(286.0, 95.0) == pytest.approx(6.12, abs=0.05)


def test_the_model_now_uses_the_calibrated_standstill_value():
    runs = rs.run()["runs"]
    for name, d in runs["R4_model_now"]["discs"].items():
        assert d["predicted"] == pytest.approx(runs["R3_calibrated"]["discs"][name]["predicted"], rel=2e-3)
    from suspension import brake_thermal as bt
    assert bt.STILL_AIR_FACTOR == pytest.approx(runs["R3_calibrated"]["factor_from_solid"], abs=5e-4)
