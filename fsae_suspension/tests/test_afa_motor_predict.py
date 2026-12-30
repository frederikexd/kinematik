"""The registered motor prediction and its scoring rule."""
import json

from scripts import afa_motor_predict as m


def test_the_registered_rule():
    reg = json.loads((m.BENCH / "predictions.json").read_text(encoding="utf-8"))
    h = reg["highest"]
    assert h["low_c"] < h["temp_c"] < h["high_c"]
    assert m.verdict(h["temp_c"] - 3.9, 0.95, reg) == "hit"
    assert m.verdict(h["temp_c"] - 3.9, 0.85, reg) == "partial" == m.verdict(h["high_c"] - 0.1, 1.0, reg)
    assert m.verdict(h["low_c"] - 1.0, 0.95, reg) == "miss" == m.verdict(h["high_c"] + 1.0, 0.95, reg)
    assert abs(reg["not_scored"]["straight_line_highest_c"] - h["temp_c"]) > m.HIT_C


def test_the_published_result_follows_from_the_registered_rule():
    reg, r = (json.loads((m.BENCH / n).read_text(encoding="utf-8")) for n in ("predictions.json", "results.json"))
    assert m.verdict(r["measured_highest_c"], r["share_inside"], reg) == r["verdict"] == "hit"
    assert r["measured_highest_c"] == 57.5 and r["share_inside_with_the_first_5_min_not_scored"] < m.HIT_SHARE


def test_the_same_log_as_the_battery_test():
    from scripts import afa_battery_predict as b
    assert m.SHA256 == b.SHA256 and m.STOP_S == b.STOP_S
