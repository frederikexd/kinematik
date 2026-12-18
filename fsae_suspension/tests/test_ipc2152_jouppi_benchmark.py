"""The IPC-2152 chart blind test: predictions as registered, the published score reproducible from the chart points."""
import csv
import hashlib
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parents[1] / "benchmarks" / "published_ipc2152_jouppi"
REGISTERED_SHA256 = "d926e2cae276f3a6a6d59e7feb0bdabc01303048151dd160eae966c7944bba2e"


def _load_score():
    sys.path.insert(0, str(HERE))
    import score
    return score


def test_predictions_are_the_registered_ones():
    assert hashlib.sha256((HERE / "predictions.json").read_bytes()).hexdigest() == REGISTERED_SHA256
    assert REGISTERED_SHA256 in (HERE / "REGISTRATION.md").read_text()


def test_published_score_follows_from_the_chart_points():
    score = _load_score()
    with (HERE / "chart_points.csv").open(newline="") as f:
        res = score.score(list(csv.DictReader(f)))
    assert res == json.loads((HERE / "results.json").read_text())
    assert (res["passed"], res["scored"], res["verdict"]) == (23, 68, "miss")


# ---- the IPC-2152 baseline model added after the miss (a calibration on this chart, not a test of it) ---- #

def test_baseline_fit_reproduces_the_chart_it_was_fitted_to():
    from suspension.electronics import IPC2152_BASE_AREA_EXP, IPC2152_BASE_DT_EXP, IPC2152_BASE_K
    with (HERE / "chart_points.csv").open(newline="") as f:
        rows = list(csv.DictReader(f))
    worst = max(abs(IPC2152_BASE_K * float(r["rise_c"]) ** IPC2152_BASE_DT_EXP
                    * float(r["area_mil2"]) ** IPC2152_BASE_AREA_EXP / float(r["current_a"]) - 1.0) for r in rows)
    assert worst < 0.056


def test_ledger_warns_where_ipc2221_passes_a_wide_trace_that_ipc2152_runs_too_hot():
    from suspension.electronics import BoardLedger, Trace
    from suspension.interfaces import Severity
    board = BoardLedger()
    board.set_trace(Trace(name="wide", net="lv_bus", owner_subsystem="electrics", feeds="bms", width_mm=13.0))
    found = board.check_traces({"wide": 30.0})
    assert not [f for f in found if f.check == "trace-heating" and f.severity == Severity.FAIL]
    hit = [f for f in found if f.check == "trace-heating-ipc2152"]
    assert hit and hit[0].severity == Severity.WARN
    assert hit[0].detail["temp_c_ipc2152_baseline"] > board.max_trace_temp_c >= hit[0].detail["temp_c_ipc2221"]


def test_ledger_quiet_on_a_narrow_trace():
    from suspension.electronics import BoardLedger, Trace
    board = BoardLedger()
    board.set_trace(Trace(name="sig", net="sensor", owner_subsystem="electrics", feeds="bms", width_mm=0.5))
    assert not [f for f in board.check_traces({"sig": 2.0}) if f.check == "trace-heating-ipc2152"]


def test_doctor_notes_a_wide_trace_inside_the_ipc2221_budget():
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from test_pcb_doctor import _demo_setup
    from suspension.interfaces import Severity
    from suspension.pcb_doctor import diagnose
    board, assignments = _demo_setup(fan_a=15.0)
    nid = next(k for k, v in board.nets.items() if v == "FAN_PWR")
    for s in board.segments:
        if s.net == nid:
            s.width_mm = 15.0
    rep = diagnose(board, assignments)
    notes = [f for f in rep.findings if f.check == "IPC-2152 worst case — FAN_PWR"]
    assert notes and notes[0].severity == Severity.INFO
    assert not [f for f in rep.findings if f.check.startswith("trace ampacity — FAN_PWR")]
    board, assignments = _demo_setup()
    assert not [f for f in diagnose(board, assignments).findings if f.check.startswith("IPC-2152 worst case")]
