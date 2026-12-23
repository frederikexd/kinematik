"""Seventeen features against three independent tools each (scripts/three_tools_benchmark.py, three_tools_batch2.py)."""
import importlib
import json
import shutil
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
BENCH = ROOT / "benchmarks" / "three_tools"
BATCHES = {"three_tools_benchmark": ("limits.json", "results.json"),
           "three_tools_batch2": ("limits_batch2.json", "results_batch2.json")}
CHECKS = [(script, name) for script, (limits, _) in BATCHES.items()
          for name in json.loads((BENCH / limits).read_text())["checks"]]
NEEDS = {  # Python packages and command-line tools each check's references use
    "air_viscosity": ("CoolProp", "cantera", "fluids"), "compressible_flow": ("CoolProp", "cantera", "fluids"),
    "flexure_large_deflection": ("openseespy", "ccx"), "quarter_car": ("control", "mujoco", "ngspice"),
    "yaw_response": ("control", "ngspice", "octave"), "throttle_return": ("mujoco", "octave", "ngspice"),
    "tube_buckling": ("openseespy", "ccx", "skfem"), "third_element": ("mujoco", "pinocchio"),
    "ledger_mass_cg": ("openseespy", "mujoco", "pinocchio"), "coolant_pipe": ("fluids", "wntr", "pandapipes"),
    "radiator_effectiveness": ("ht", "octave"), "load_transfer": ("openseespy", "mujoco", "pinocchio"),
    "pedal_box": ("openseespy", "Pynite", "anastruct"), "frame": ("Pynite", "pyframe3dd"),
    "compliance_steer": ("openseespy", "Pynite", "pinocchio"), "precharge": ("ngspice", "control", "octave"),
    "brake_in_turn": ("mujoco", "pinocchio", "octave")}


def _need(name):
    for tool in NEEDS[name]:
        if tool in ("ccx", "ngspice", "octave"):
            if shutil.which(tool) is None:
                pytest.skip(tool + " is not installed")
        else:
            pytest.importorskip(tool)


def _stored(script, name):
    limits, results = (json.loads((BENCH / f).read_text()) for f in BATCHES[script])
    return limits["checks"][name], results[name]


@pytest.mark.parametrize("script,name", CHECKS)
def test_the_stored_run_is_within_the_registered_limits(script, name):
    limits, stored = _stored(script, name)
    assert len(stored["references"]) >= 3
    worst = importlib.import_module(script)._worst
    for tool, ref in stored["references"].items():
        assert worst(name, limits, stored["kinematik"], ref)["passes"], tool


@pytest.mark.parametrize("script,name", CHECKS)
def test_the_scoring_rejects_a_result_4_percent_off(script, name):
    limits, stored = _stored(script, name)
    worst = importlib.import_module(script)._worst
    off = [1.04 * v for v in stored["kinematik"]]
    assert not any(worst(name, limits, off, ref)["passes"] for ref in stored["references"].values())


@pytest.mark.parametrize("script,name", CHECKS)
def test_kinematik_still_gives_the_stored_numbers(script, name):
    limits, stored = _stored(script, name)
    now = getattr(importlib.import_module(script), name)(limits)
    assert now == pytest.approx(stored["kinematik"], rel=1e-6, abs=1e-6)


@pytest.mark.filterwarnings("ignore")                      # the reference tools' own deprecations
@pytest.mark.parametrize("script,name", CHECKS)
def test_live_run_passes(script, name):
    _need(name)
    r = importlib.import_module(script).run([name])[name]
    assert r["passes"], r["scores"]
