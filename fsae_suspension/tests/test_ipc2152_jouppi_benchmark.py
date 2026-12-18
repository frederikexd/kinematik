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
