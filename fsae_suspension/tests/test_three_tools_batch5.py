"""The 22 parts that had fewer than three outside checks (scripts/three_tools_batch5.py). Three were wrong in the first run
and were corrected: the CAN response time, the wax hold time and the pad fade fit. The wing near the ground was corrected in
batch 6. Four references still miss here; batch 6 says what became of them."""
import importlib.util
import json
import shutil
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
import three_tools_batch5 as bench  # noqa: E402

ROUND1, STORED = (json.loads((bench.BENCH / f).read_text()) for f in ("results_batch5_round1.json", "results_batch5.json"))
MISSES = {("pcb_trace_heating", "Adam 2004, bare board"), ("pcb_trace_heating", "scikit-fem"), ("engine_coolant_heat", "Santana et al., measured"),
          ("tire_fit", "Calspan, cast")}
FIXED = {("wing_ground_effect", "AeroSandbox"), ("can_load", "Davis et al. 2007"), ("can_load", "pycpa"), ("can_load", "SimPy"), ("pcm_buffer", "ngspice"), ("pcm_buffer", "Octave"),
         ("pcm_buffer", "CasADi and SUNDIALS"), ("pad_fade", "SciPy"), ("pad_fade", "lmfit"), ("pad_fade", "pwlf")}
#: what each live run needs; the slow ones (field solvers, plastic collapse, the inverse solve) and the ones that read a GPL
#: tool's own source are checked from the stored run
NEEDS = {"engine_braking": ("mujoco", "ngspice", "octave"), "welds": ("openseespy", "sectionproperties"), "bolted_joint": ("openseespy", "Pynite", "skfem"),
         "bms_link": ("crcmod", "crccheck", "pymodbus"), "pcb_trace_heating": ("skfem",), "wire_limits": ("ngspice", "octave"),
         "pcm_buffer": ("ngspice", "octave", "casadi"), "engine_coolant_heat": (), "tire_fit": (), "thermic_patch": ("ngspice", "octave", "casadi"),
         "stochastic": ("pinocchio", "casadi", "openturns", "chaospy"), "omnicore": ("pymoo", "deap", "paretoset", "skcriteria", "pymcdm"),
         "proof_planner": ("uncertainties", "GTC", "openturns"), "pad_fade": ("lmfit", "pwlf"), "ledger_rules": ("pandas", "octave")}
#: percent of peak force. Four to six slip angles do not pin the tire fit down: several curves fit them equally well, and which
#: one the solver lands on depends on the processor's rounding (up to 4.2 in 42 runs with the start nudged by 1e-13 to 1e-6).
#: No verdict changed in those runs, and the live run below checks the verdicts themselves.
TIRE_ROUNDING = 6.0


def _misses(results):
    return {(n, t) for n, r in results.items() for t, s in r["scores"].items() if not s["passes"]}


def test_every_registered_part_was_run_and_the_misses_are_the_known_ones():
    assert set(STORED) == set(ROUND1) == set(bench.REG) and len(STORED) == 22
    assert all(len(r["references"]) + len(bench.REG[n].get("stored", [])) >= 3 for n, r in STORED.items())
    assert _misses(STORED) == MISSES and _misses(ROUND1) == MISSES | FIXED


def test_which_way_the_misses_go():
    k = STORED["pcb_trace_heating"]
    assert all(a > 1.2 * b for a, b in zip(k["kinematik"], k["references"]["Adam 2004, bare board"]) if b)      # too much current on a bare board
    assert STORED["engine_coolant_heat"]["kinematik"][0] > 16.9                                                 # more heat than measured: a larger radiator
    assert STORED["tire_fit"]["scores"]["Calspan, cast"]["beyond"] == 1


@pytest.mark.parametrize("name", list(bench.REG))
def test_the_stored_scores_follow_from_the_stored_values(name):
    for results in (ROUND1, STORED):
        r = results[name]
        assert {t: bench.score(name, bench.REG[name], r["kinematik"], ref, t) for t, ref in r["references"].items()} == r["scores"]


@pytest.mark.parametrize("name", list(bench.REG))
def test_the_scoring_rejects_a_wrong_result(name):
    off = [2.6 * v + 60.0 for v in STORED[name]["kinematik"]]
    for tool, ref in STORED[name]["references"].items():
        assert not bench.score(name, bench.REG[name], off, ref, tool)["passes"], tool


@pytest.mark.parametrize("name", [n for n in bench.REG if n != "inverse_genesis"])                              # a minute of solving
def test_kinematik_still_gives_the_stored_numbers(name):
    mod = bench._module(name)
    got = [float(v) for v in getattr(mod, name)(bench.REG[name])]
    assert got == pytest.approx(STORED[name]["kinematik"], rel=1e-6, abs=TIRE_ROUNDING if name == "tire_fit" else 1e-6)


@pytest.mark.filterwarnings("ignore")                      # the reference tools' own deprecations
@pytest.mark.parametrize("name", list(NEEDS))
def test_live_run_gives_the_same_verdicts(name):
    for tool in NEEDS[name]:
        if (shutil.which(tool) if tool in ("ngspice", "octave") else importlib.util.find_spec(tool)) is None:
            pytest.skip(tool + " is not installed")
    assert _misses(bench.run([name])) == {m for m in MISSES if m[0] == name}
