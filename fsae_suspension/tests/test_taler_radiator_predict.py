"""The registered two-point prediction is reproduced, and its scoring follows the registered limits."""
import json

import pytest

from scripts import taler_radiator_predict as t


def _outlets(factor):
    """Made-up water outlets (°C) that give the predicted heat times factor in run 57, and the predicted heat elsewhere."""
    out = {}
    for run in t.SCORED:
        t_in = t.SCORED[run][2]
        per_degree = t.heat_kw(run, t_in - 1.0)                      # kW for each °C of drop
        out[run] = t_in - t.predictions()[str(run)]["heat_kw"] * (factor if run == 57 else 1.0) / per_degree
    return out


def test_the_registered_prediction_is_reproduced():
    assert json.loads((t.BENCH / "predictions.json").read_text(encoding="utf-8")) == t.predictions()


@pytest.mark.parametrize("factor, expected", [(1.0, "hit"), (1.045, "hit"), (0.95, "hit"), (1.07, "partial"),
                                              (0.92, "partial"), (1.15, "miss"), (0.85, "miss")])
def test_the_worst_run_decides(factor, expected):
    r = t.score(_outlets(factor))
    assert r["verdict"] == expected
    assert [p["verdict"] for p in r["points"][:5]] == ["hit"] * 5


def test_the_starting_runs_balance_between_water_and_air():
    from suspension.radiator_check import air_density_kg_m3
    air_out = {1: 54.98, 36: 42.85, 9: 57.33, 41: 47.11, 18: 56.75, 46: 49.32}
    for run, (v, _, _, _, t_air) in t.START.items():
        air_w = v * t.FACE_M2 * air_density_kg_m3(t_air) * 1007.0 * (air_out[run] - t_air)
        assert t.rp.measured_heat_w(t._start(run)) == pytest.approx(air_w, rel=0.05)


def test_the_published_result_follows_from_the_measured_outlets():
    r = json.loads((t.BENCH / "results.json").read_text(encoding="utf-8"))
    again = t.score({p["run"]: p["water_out_c"] for p in r["points"]})
    assert r["verdict"] == again["verdict"] == "hit"
    assert [p["error"] for p in r["points"]] == pytest.approx([p["error"] for p in again["points"]], abs=1e-4)
    assert max(abs(p["error"]) for p in r["points"]) < 0.05
