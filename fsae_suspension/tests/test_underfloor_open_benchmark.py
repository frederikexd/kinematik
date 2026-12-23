"""The open-floor model against measured bodies (benchmarks/underfloor_open): the registered verdict, kept with its misses,
and the numbers the model gives now."""
import json
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
import underbody_diffuser_benchmark as ub  # noqa: E402
import underfloor_open_benchmark as bench  # noqa: E402


def test_the_registered_verdict_is_kept():
    res = json.loads((bench.BENCH / "results.json").read_text())
    assert res == json.loads(json.dumps(bench.score()))
    assert [sum(p["passes"] for p in res[g].values()) for g in ("held_out", "blind_no_fences", "blind_delft_N")] == [1, 0, 0]


def test_the_model_still_gives_the_stored_numbers():
    stored = json.loads((bench.BENCH / "after_change.json").read_text())
    for group, points in bench.predict().items():
        assert points == pytest.approx(stored[group], rel=1e-6, abs=1e-6), group


def test_the_fitted_body_is_within_20_percent_and_better_ranked_than_the_first_model():
    rows = [{"theta_deg": float(t), "h_over_d": float(h), "measured": m, "kinematik": bench.southampton_shape(float(t), float(h))}
            for t, p in ub.S["CL_measured_fig2a"].items() for h, m in p.items()]
    assert all(abs(r["kinematik"] / r["measured"] - 1) < 0.2 for r in rows)
    assert ub.run_ranking(rows)["fraction"] > 31 / 34
