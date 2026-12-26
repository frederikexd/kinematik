"""The home upright rig (benchmarks/home_upright_rig): the prediction stays as registered, and the limits read as written."""
import json
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from scripts import home_upright_rig as hur  # noqa: E402

REG = json.loads((hur.ROOT / "benchmarks" / "home_upright_rig" / "registration.json").read_text(encoding="utf-8"))


def test_prediction_is_the_registered_one():
    assert hur.string_pull_kg() == pytest.approx(REG["prediction_kg"], abs=5e-4)


def test_solver_agrees_with_the_lever():
    assert hur.string_pull_kg(0.3, 150.0, 120.0) == pytest.approx(0.3 * 150.0 / 120.0, rel=1e-9)


@pytest.mark.parametrize("shown,expected", [(1.0, "hit"), (1.1, "hit"), (1.2, "hit"), (0.9, "partial"), (1.3, "partial"),
                                            (0.6, "miss"), (1.4, "miss")])
def test_verdicts(shown, expected):
    assert hur.verdict(shown) == expected


def test_limits_match_the_registration():
    lim = REG["limits_on_display_kg"]
    assert (list(hur.HIT_KG), list(hur.PARTIAL_KG)) == (lim["hit"], lim["partial"])


def test_command_line_scores_a_reading(capsys):
    hur.main(["--shown", "1.1"])
    assert "1.102 kg" in (out := capsys.readouterr().out) and "hit" in out
