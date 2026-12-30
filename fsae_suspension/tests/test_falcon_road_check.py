"""The open check on a road car: its published numbers follow from the data, and the counts it is quoted with hold."""
import json

import pytest

from scripts import falcon_road_check as f


def test_the_published_results_are_reproduced():
    assert json.loads((f.BENCH / "results.json").read_text(encoding="utf-8")) == f.score()
    assert len(f.RUNS) == 19 and not set(f.STARTS_A) & set(f.RUNS)


@pytest.mark.parametrize("part, verdict, within_10, worst", [("A", "hit", 17, 0.115), ("B", "partial", 15, 0.155)])
def test_the_quoted_counts(part, verdict, within_10, worst):
    r = f.score()[part]
    assert r["verdict"] == verdict and r["counts"]["hit"] == within_10 and r["counts"]["miss"] == 0
    assert max(abs(p["error"]) for p in r["points"]) < worst


@pytest.mark.parametrize("off, factor, expected", [(0, 1.0, "hit"), (2, 1.15, "hit"), (3, 1.15, "partial"), (1, 1.30, "partial"),
                                                   (3, 1.30, "miss")])
def test_the_limits(off, factor, expected):
    p = f.predictions()["A"]
    m = {r: p[f.key(r)][0] / (factor if i < off else 1.0) for i, r in enumerate(f.RUNS)}
    assert f.score(m)["A"]["verdict"] == expected


def test_uneven_air_explains_little_of_the_error():
    for part, worst in (("A", 0.105), ("B", 0.165)):
        before = {p["run"]: p["error"] for p in f.score()[part]["points"]}
        after = f.with_uneven_air(part)
        assert max(abs(after[k] - before[k]) for k in after) < 0.03
        assert max(abs(e) for e in after.values()) < worst
    assert sum(after.values()) / 19 > sum(before.values()) / 19                 # part B: slightly further off
