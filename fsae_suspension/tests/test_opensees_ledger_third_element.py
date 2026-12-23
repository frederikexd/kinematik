"""The third element and the ledger's mass/CG against OpenSeesPy and a published car (scripts/*_benchmark.py)."""
import json
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
BENCH = ROOT / "benchmarks"


@pytest.mark.parametrize("folder", ["third_element_opensees", "ledger_mass_cg"])
def test_the_stored_run_passed(folder):
    assert json.loads((BENCH / folder / "results.json").read_text())["passed"]


def test_the_first_third_element_run_is_kept_as_a_miss():
    first = json.loads((BENCH / "third_element_opensees" / "first_run.json").read_text())
    assert first["passed"] is False
    assert first["steeper_arms"]["heave_wheel_rate_n_per_mm"]["rel"] == pytest.approx(0.0724, abs=1e-3)


def test_live_third_element_run_passes():
    pytest.importorskip("openseespy")
    import third_element_opensees_benchmark as bench
    assert bench.run()["passed"]


def test_live_ledger_run_passes():
    pytest.importorskip("openseespy")
    import ledger_mass_cg_benchmark as bench
    assert bench.run()["passed"]
