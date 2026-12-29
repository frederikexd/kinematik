"""The parts that came with the 2027 rules, each against at least three outside checks (scripts/three_tools_batch4.py).
Two references miss: one row of the UK's official endurance points, and CalculiX on wide plates held at both ends."""
import importlib.util
import json
import shutil
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
import three_tools_batch4 as bench  # noqa: E402

ROUND1, STORED = (json.loads((bench.BENCH / f).read_text()) for f in ("results_batch4_round1.json", "results_batch4.json"))
MISSES = {("event_points", "Formula Student UK 2026"), ("module_columns", "CalculiX")}
NEEDS = {"event_points": (), "module_columns": ("openseespy", "skfem", "ccx"), "tube_sections": ("sectionproperties", "shapely"),
         "pack_mounts": ("mujoco", "openseespy", "Pynite"), "tilt_angle": ("mujoco", "openseespy"),
         "board_gap": ("shapely", "mujoco"), "violation_window": ("pandas", "octave")}


def _misses(results):
    return {(n, t) for n, r in results.items() for t, s in r["scores"].items() if not s["passes"]}


def test_every_registered_part_was_run_and_the_misses_are_the_known_ones():
    assert set(STORED) == set(ROUND1) == set(bench.REG)
    assert all(len(r["references"]) >= 3 for r in STORED.values())
    assert _misses(STORED) == MISSES
    fixed = {(n, t) for n in ("tilt_angle", "board_gap") for t in STORED[n]["references"]}      # missed first, then corrected
    assert _misses(ROUND1) == MISSES | fixed


def test_the_two_misses():
    uk = STORED["event_points"]["scores"]["Formula Student UK 2026"]
    assert uk["beyond"] == 1 and uk["cases"] == 20 and uk["worst_points"] < 0.41
    r = STORED["module_columns"]
    off = [(k, c) for k, c in zip(r["kinematik"], r["references"]["CalculiX"]) if c is not None and abs(k / c - 1) > 0.02]
    assert len(off) == 6 and all(k < c for k, c in off)                          # KinematiK's is the lower strength


@pytest.mark.parametrize("name", list(bench.REG))
def test_the_stored_scores_follow_from_the_stored_values(name):
    for results in (ROUND1, STORED):
        r = results[name]
        assert {t: bench.score(name, bench.REG[name], r["kinematik"], ref, t) for t, ref in r["references"].items()} == r["scores"]


@pytest.mark.parametrize("name", list(bench.REG))
def test_the_scoring_rejects_a_wrong_result(name):
    off = [1.05 * v + 0.1 for v in STORED[name]["kinematik"]]
    for tool, ref in STORED[name]["references"].items():
        assert not bench.score(name, bench.REG[name], off, ref, tool)["passes"], tool


@pytest.mark.parametrize("name", list(bench.REG))
def test_kinematik_still_gives_the_stored_numbers(name):
    assert getattr(bench, name)(bench.REG[name]) == pytest.approx(STORED[name]["kinematik"], rel=1e-9, abs=1e-9)


@pytest.mark.filterwarnings("ignore")                      # the reference tools' own deprecations
@pytest.mark.parametrize("name", list(NEEDS))
def test_live_run_gives_the_same_verdicts(name):
    for tool in NEEDS[name]:
        if (shutil.which(tool) if tool in ("ccx", "octave") else importlib.util.find_spec(tool)) is None:
            pytest.skip(tool + " is not installed")
    assert _misses(bench.run([name])) == {m for m in MISSES if m[0] == name}
