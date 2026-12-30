"""The registered one-point prediction is reproduced, and its scoring follows the registered limits."""
import json

import pytest

from scripts import michigan_louvered_predict as m


def test_the_registered_prediction_is_reproduced():
    assert json.loads((m.BENCH / "predictions.json").read_text(encoding="utf-8")) == m.predictions()


@pytest.mark.parametrize("factor, expected", [(1.0, "hit"), (1.24, "hit"), (1.26, "partial"), (1.5, "partial"),
                                              (1.6, "miss")])
def test_the_worst_point_decides(factor, expected):
    ratios = m.predictions()["u_over_u_reference"]
    u = {1000.0: 80.0, **{re: 80.0 * ratios[f"{re:g}"] for re in m.RE_POINTS}}
    u[2000.0] *= factor                                        # predicted / measured = 1 / factor
    assert m.score(u)["verdict"] == expected


def test_the_open_practice_radiators_are_within_5_percent():
    practice = json.loads((m.BENCH / "practice.json").read_text(encoding="utf-8"))["u_w_m2k"]
    for name in ("plain", "perforated"):
        r = m.score({float(k): v for k, v in practice[name].items()})
        assert max(abs(p["error"]) for p in r["points"]) < 0.05
        assert max(abs(p["error_without_scaling_not_scored"]) for p in r["points"]) > 0.20
