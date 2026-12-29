"""What became of the four misses of batch 5 (scripts/three_tools_batch6.py): the trace limit missed again in its first run and
was corrected, as was KinematiK's lift near the ground."""
import importlib.util
import json
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
import three_tools_batch6 as bench  # noqa: E402

ROUND1, STORED = (json.loads((bench.BENCH / f).read_text()) for f in ("results_batch6_round1.json", "results_batch6.json"))
NEEDS = {"trace_limit_by_board": ("skfem",), "coolant_heat_range": (), "tire_fit_left_out": (), "wing_wake": ("aerosandbox", "pterasoftware", "openaerostruct")}
#: percent of peak force. Four to six slip angles do not pin the tire fit down: several curves fit them equally well, and which
#: one the solver lands on depends on the processor's rounding (up to 4.2 in 42 runs with the start nudged by 1e-13 to 1e-6).
#: No verdict changed in those runs, and the live run below checks the verdicts themselves.
TIRE_ROUNDING = 6.0


def _misses(results):
    return {(n, t) for n, r in results.items() for t, s in r["scores"].items() if not s["passes"]}


def test_every_follow_up_passes_and_the_first_run_is_kept():
    assert set(STORED) == set(ROUND1) == set(bench.REG) and _misses(STORED) == set()
    assert all(len(r["references"]) >= 3 for r in STORED.values())
    assert _misses(ROUND1) == {("trace_limit_by_board", "IPC-2152 chart, no planes"), ("wing_wake", "separate lattice, wake along the wing")}


def test_why_the_wing_read_high():
    """KinematiK summed lift with the free stream's speed; the wake, the first guess, had nothing to do with it."""
    w, old = STORED["wing_wake"]["causes"], ROUND1["wing_wake"]["kinematik"][3]
    assert old == pytest.approx(w["free stream's speed"], rel=1e-3) and STORED["wing_wake"]["kinematik"][3] == pytest.approx(w["complete"], rel=1e-3)
    assert w["wake straight back"] > w["complete"] > STORED["wing_wake"]["references"]["AeroSandbox"][3]


@pytest.mark.parametrize("name", list(bench.REG))
def test_the_stored_scores_follow_from_the_stored_values(name):
    for results in (ROUND1, STORED):
        r = results[name]
        assert {t: bench.score(name, bench.REG[name], r["kinematik"], ref, t) for t, ref in r["references"].items()} == r["scores"]


@pytest.mark.parametrize("name", list(bench.REG))
def test_the_scoring_rejects_a_wrong_result(name):
    r = STORED[name]
    off = [20.0, 22.0] if name == "coolant_heat_range" else [1.5 * v + 0.5 for v in r["kinematik"]]
    for tool, ref in r["references"].items():
        assert not bench.score(name, bench.REG[name], off, ref, tool)["passes"] or tool == "Korczak 2009, measured", tool


@pytest.mark.parametrize("name", list(bench.REG))
def test_kinematik_still_gives_the_stored_numbers(name):
    got = [float(v) for v in getattr(bench, name)(bench.REG[name])]
    assert got == pytest.approx(STORED[name]["kinematik"], rel=1e-6, abs=TIRE_ROUNDING if name == "tire_fit_left_out" else 1e-6)


@pytest.mark.filterwarnings("ignore")
@pytest.mark.parametrize("name", list(NEEDS))
def test_live_run_gives_the_same_verdicts(name):
    for tool in NEEDS[name]:
        if importlib.util.find_spec(tool) is None:
            pytest.skip(tool + " is not installed")
    assert _misses(bench.run([name])) == set()
