"""The registered prediction for the Michigan radiator core is reproduced, and the core is the one the paper states."""
import json
from pathlib import Path

import pytest

from scripts import michigan_radiator_predict as m


def test_the_registered_prediction_is_reproduced():
    folder = Path(__file__).resolve().parents[1] / "benchmarks" / "published_michigan_radiator"
    saved = json.loads((folder / "predictions.json").read_text(encoding="utf-8"))
    assert saved == m.predictions()


def test_the_core_matches_the_papers_own_derived_numbers():
    c = m.core()
    w, h = c.core_width_m / c.fins_per_row - c.fin_thickness_m, c.gap()
    assert 2 * w * h / (w + h) == pytest.approx(4 * 0.000976, rel=0.01)                      # 4 r_h, m
    assert w / (w + c.fin_thickness_m) * h / m.TUBE_PITCH_M == pytest.approx(0.719, rel=0.01)  # free flow / frontal
