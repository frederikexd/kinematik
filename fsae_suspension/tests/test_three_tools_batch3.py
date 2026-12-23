"""Ten more parts against at least three outside checks each (scripts/three_tools_batch3.py): nine within their limits, and
the underfloor model, which misses every one of its references."""
import importlib.util
import json
import shutil
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
import three_tools_batch3 as bench  # noqa: E402

STORED = json.loads((bench.BENCH / "results_batch3.json").read_text())
NEEDS = {  # what each live run needs; OpenLAP and the tyre library are read from the stored run
    "lap_time": ("casadi",), "tyre_formula": ("vehiclemodels",), "brake_pressure": ("mujoco",), "brake_bias": ("mujoco",),
    "stopping_energy": ("mujoco", "octave"), "piv": ("openpiv", "cv2", "skimage"), "pressure_taps": ("octave",),
    "voltage_drop": ("pandapower", "ngspice"), "launch": ("mujoco", "octave")}


def _need(name):
    for tool in NEEDS.get(name, ()):
        if tool in ("octave", "ngspice"):
            if shutil.which(tool) is None:
                pytest.skip(tool + " is not installed")
        elif importlib.util.find_spec(tool) is None:
            pytest.skip(tool + " is not installed")


def test_every_registered_part_was_run_and_only_the_underfloor_misses():
    assert set(STORED) == set(bench.REG)
    assert {n for n, r in STORED.items() if not r["passes"]} == {"underfloor"}
    assert all(len(r["references"]) >= 3 for r in STORED.values())


@pytest.mark.parametrize("name", list(bench.REG))
def test_the_stored_scores_follow_from_the_stored_values(name):
    r = STORED[name]
    for tool, ref in r["references"].items():
        assert bench._worst(name, bench.REG[name], r["kinematik"], ref)["passes"] == r["scores"][tool]["passes"], tool


@pytest.mark.parametrize("name", [n for n in bench.REG if n != "underfloor"])
def test_the_scoring_rejects_a_wrong_result(name):
    r = STORED[name]
    off = [None if v is None else v + 0.6 if name == "piv" else 1.05 * v for v in r["kinematik"]]
    for tool, ref in r["references"].items():
        assert not bench._worst(name, bench.REG[name], off, ref)["passes"], tool


def test_the_underfloor_reads_high_against_every_reference():
    r = STORED["underfloor"]
    for tool, ref in r["references"].items():
        pairs = [(a, b) for a, b in zip(r["kinematik"], ref) if b is not None]
        assert not r["scores"][tool]["passes"] and all(a > b for a, b in pairs), tool


@pytest.mark.parametrize("name", list(bench.REG))
def test_kinematik_still_gives_the_stored_numbers(name):
    if name in NEEDS and name in ("tyre_formula", "piv"):                      # their inputs come from the tool's package
        _need(name)
    now = getattr(bench, name)(bench.REG[name])
    assert [v is None for v in now] == [v is None for v in STORED[name]["kinematik"]]
    assert [v for v in now if v is not None] == pytest.approx([v for v in STORED[name]["kinematik"] if v is not None], rel=1e-6, abs=1e-6)


@pytest.mark.filterwarnings("ignore")                      # the reference tools' own deprecations
@pytest.mark.parametrize("name", list(NEEDS))
def test_live_run_passes(name):
    _need(name)
    r = bench.run([name])[name]
    assert r["passes"], r["scores"]
