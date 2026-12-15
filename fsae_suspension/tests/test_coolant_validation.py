# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""coolant_validation scores KinematiK's coolant temperature against a logged run: a log the model reproduces is a
hit, offsets grade partial then miss, clock times and the sync check work, and bad input says why."""
import json
import sys

import numpy as np
import pytest

from suspension import coolant_validation as cv

LOOP = {"thermal_mass_j_k": 6000.0, "ua_ref_w_per_k": 60.0, "ua_ref_air_speed_m_s": 10.0,
        "core_face_area_m2": 0.04, "flow_lpm": 5.0}


def _coolant_cfg(**kw):
    cfg = {"loop": dict(LOOP), "window_s": [100.0, 700.0], "start_c": 20.0, "ambient_c": 20.0,
           "log_columns": {"time": "clock", "coolant_c": "temp_c"}, "log_sync": [0.0, 100.0]}
    cfg.update(kw)
    return cfg


def _trace():
    t = np.arange(0.0, 800.0, 0.5)
    lines = ["time_s,heat_w,speed_m_s"] + [f"{x},{800.0 if (x // 60) % 2 == 0 else 200.0},{12.0}" for x in t]
    return "\n".join(lines) + "\n"


def _coolant_log(cfg, offset_k=0.0, hms=False):
    pred = cv.predict_coolant(cfg, _trace())
    lines = ["clock,temp_c"]
    for t, c in zip(pred["time_s"][::5], pred["coolant_c"][::5]):
        s = t - 100.0
        stamp = f"00:{int(s // 60):02d}:{s % 60:06.3f}" if hms else f"{s}"
        lines.append(f"{stamp},{c + offset_k}")
    return "\n".join(lines) + "\n"


def test_coolant_log_the_model_reproduces_is_a_hit():
    cfg = _coolant_cfg()
    r = cv.validate_coolant(cfg, _trace(), _coolant_log(cfg))
    assert r["passed"] and r["peak_verdict"] == r["rms_verdict"] == "hit"
    assert abs(r["peak_err_k"]) < 1e-9 and r["rms_k"] < 1e-9
    assert "PASS" in cv.render(r)


def test_coolant_offset_grades_partial_then_miss():
    cfg = _coolant_cfg()
    r = cv.validate_coolant(cfg, _trace(), _coolant_log(cfg, offset_k=-4.0))
    assert (r["peak_verdict"], r["rms_verdict"]) == ("partial", "partial") and not r["passed"]
    r = cv.validate_coolant(cfg, _trace(), _coolant_log(cfg, offset_k=-7.0))
    assert (r["peak_verdict"], r["rms_verdict"]) == ("miss", "miss")
    assert r["peak_err_k"] == pytest.approx(7.0) and r["rms_k"] == pytest.approx(7.0)
    assert "MISS" in cv.render(r)


def test_coolant_reads_clock_times_and_reports_the_sync_check():
    cfg = _coolant_cfg(sync_check_s=20.0)
    r = cv.validate_coolant(cfg, _trace(), _coolant_log(cfg, hms=True))
    assert r["rms_k"] < 1e-6
    assert r["rms_range_k"][1] > r["rms_range_k"][0] == pytest.approx(r["rms_k"], abs=1e-9)
    assert r["sync_check_s"] == 20.0


def test_coolant_battery_power_becomes_heat_by_the_efficiencies():
    cfg = _coolant_cfg(power={"kind": "battery", "motor_eff": 0.9, "inverter_eff": 0.95, "coolant_fraction": 0.8})
    p = cv.predict_coolant(cfg, _trace())
    assert p["heat_share"] == pytest.approx((1 - 0.9 * 0.95) * 0.8)
    with pytest.raises(ValueError):
        cv.predict_coolant(_coolant_cfg(power={"kind": "shaft"}), _trace())


def test_coolant_bad_window_or_sync_says_why():
    with pytest.raises(ValueError, match="window"):
        cv.predict_coolant(_coolant_cfg(window_s=[5000.0, 6000.0]), _trace())
    cfg = _coolant_cfg()
    with pytest.raises(ValueError, match="log_sync"):
        cv.validate_coolant(_coolant_cfg(log_sync=[0.0, 9000.0]), _trace(), _coolant_log(cfg))


def test_coolant_command_writes_report_and_chart(tmp_path):
    cfg = _coolant_cfg()
    (tmp_path / "run.json").write_text(json.dumps(cfg))
    (tmp_path / "trace.csv").write_text(_trace())
    (tmp_path / "log.csv").write_text(_coolant_log(cfg, offset_k=-7.0))
    code = cv.main(["--config", str(tmp_path / "run.json"), "--trace", str(tmp_path / "trace.csv"),
                    "--log", str(tmp_path / "log.csv"), "--report", str(tmp_path / "r.md"),
                    "--plot", str(tmp_path / "c.html")])
    assert code == 1
    assert "| Peak |" in (tmp_path / "r.md").read_text()
    assert (tmp_path / "c.html").stat().st_size > 1000
    spec = cv.coolant_figure(cv.validate_coolant(cfg, _trace(), _coolant_log(cfg)))
    assert [d["name"] for d in spec["data"]][0] == "Logged"


def test_bad_input_exits_2(tmp_path, capsys):
    (tmp_path / "run.json").write_text("{}")
    (tmp_path / "t.csv").write_text(_trace())
    (tmp_path / "l.csv").write_text("clock,temp_c\n0,20\n")
    assert cv.main(["--config", str(tmp_path / "run.json"), "--trace", str(tmp_path / "t.csv"),
                    "--log", str(tmp_path / "l.csv")]) == 2
    assert "coolant_validation:" in capsys.readouterr().err


def test_app_panel_renders_and_waits_for_the_three_files():
    pytest.importorskip("streamlit")
    from streamlit.testing.v1 import AppTest
    at = AppTest.from_string("from ui import coolant_validation\ncoolant_validation.render()\n").run()
    assert not at.exception
    assert any("Add all three files" in i.value for i in at.info)


def test_app_template_is_a_valid_run():
    from ui.coolant_validation import TEMPLATE
    cfg = json.loads(json.dumps(TEMPLATE))
    cfg.update(trace_columns={"time_s": "time_s", "power_w": "heat_w", "speed_m_s": "speed_m_s"},
               power={"kind": "heat"}, window_s=[100.0, 700.0], log_sync=[0.0, 100.0],
               log_columns={"time": "clock", "coolant_c": "temp_c"})
    r = cv.validate_coolant(cfg, _trace(), _coolant_log(cfg))
    assert r["rms_k"] < 1e-9


# --- two sensors: swapped labels, a collapsing gap and the energy balance ---------------------------------------

def _two_sensor_log(cfg, offset_k=0.2, swap=False, collapse=None):
    from suspension import cooling_transient as ct
    trace = _trace()
    pred = cv.predict_coolant(cfg, trace)
    loop = ct.TransientLoop(**cfg["loop"])
    t, c, v = pred["time_s"], pred["coolant_c"], pred["speed_m_s"]
    rows = [r.split(",") for r in trace.splitlines()[1:]]
    heat = np.interp(t, [float(r[0]) for r in rows], [float(r[1]) for r in rows]) * cfg.get("heat_scale", 1.0)
    res = ct.simulate(loop, list(t), list(heat), list(v), cfg["ambient_c"], cfg["start_c"])
    c = np.array(res["coolant_c"])
    out = np.array(res["radiator_out_c"]) - offset_k
    lines = ["clock,in_c,out_c"]
    for i in range(0, len(t), 5):
        a, b = (out[i], c[i]) if swap else (c[i], out[i])
        if collapse and collapse[0] <= t[i] <= collapse[1]:
            b = a + 0.5
        lines.append(f"{t[i] - 100.0},{a},{b}")
    return "\n".join(lines) + "\n"


def _still_start_trace():
    t = np.arange(0.0, 800.0, 0.5)
    lines = ["time_s,heat_w,speed_m_s"]
    for x in t:
        moving = x >= 160.0
        lines.append(f"{x},{(800.0 if (x // 60) % 2 == 0 else 200.0) if moving else 0.0},{12.0 if moving else 0.0}")
    return "\n".join(lines) + "\n"


def _balance_cfg():
    return _coolant_cfg(log_columns={"time": "clock", "coolant_c": "in_c", "outlet_c": "out_c"})


def test_balance_recovers_the_model_heat_and_radiator_from_a_consistent_log(monkeypatch):
    monkeypatch.setattr(sys.modules[__name__], "_trace", _still_start_trace)
    cfg = _balance_cfg()
    r = cv.validate_coolant(cfg, _trace(), _two_sensor_log(cfg))
    b = r["balance"]
    assert b["warnings"] == []
    assert b["offset_k"] == pytest.approx(0.2, abs=0.02)
    assert b["shed_w"] == pytest.approx(b["model_radiator_w"], rel=0.1)
    assert b["heat_in_w"] == pytest.approx(r["mean_heat_w"] * (540 / 600), rel=0.15)
    assert "energy balance" in cv.render(r)


def test_swapped_labels_are_flagged_and_no_balance_is_drawn(monkeypatch):
    monkeypatch.setattr(sys.modules[__name__], "_trace", _still_start_trace)
    cfg = _balance_cfg()
    b = cv.validate_coolant(cfg, _trace(), _two_sensor_log(cfg, swap=True))["balance"]
    assert any("swapped" in w for w in b["warnings"]) and "shed_w" not in b


def test_a_gap_collapsing_while_moving_is_flagged(monkeypatch):
    monkeypatch.setattr(sys.modules[__name__], "_trace", _still_start_trace)
    cfg = _balance_cfg()
    b = cv.validate_coolant(cfg, _trace(), _two_sensor_log(cfg, collapse=(500.0, 560.0)))["balance"]
    assert any("pump stopping" in w for w in b["warnings"])


def test_no_still_start_means_no_balance():
    cfg = _balance_cfg()
    b = cv.validate_coolant(cfg, _trace(), _two_sensor_log(cfg))["balance"]
    assert "shed_w" not in b and "not enough" in b["warnings"][0]


# --- calibration from the two sensors, and the in-sample label ------------------------------------------------

def test_calibration_recovers_heat_and_radiator_scales(monkeypatch):
    monkeypatch.setattr(sys.modules[__name__], "_trace", _still_start_trace)
    truth = _balance_cfg()
    truth["heat_scale"] = 0.5
    truth["loop"] = {**truth["loop"], "ua_scale": 1.4}
    log = _two_sensor_log(truth)
    cal = cv.calibrate(_balance_cfg(), _trace(), log)
    assert cal["heat_scale"] == pytest.approx(0.5, rel=0.12)
    assert cal["loop"]["ua_scale"] == pytest.approx(1.4, rel=0.15)
    r = cv.validate_coolant(cal, _trace(), log)
    assert r["in_sample"] and "NOT A TEST" in cv.render(r) and "in-sample" in cv.summary(r)
    assert r["rms_k"] < 0.5


def test_calibration_needs_an_outlet_column():
    with pytest.raises(ValueError, match="outlet"):
        cv.calibrate(_coolant_cfg(), _trace(), _coolant_log(_coolant_cfg()))


def test_calibrated_settings_on_another_window_are_not_in_sample():
    cfg = _coolant_cfg(calibration={"from_window_s": [5000.0, 6000.0]})
    assert not cv.validate_coolant(cfg, _trace(), _coolant_log(cfg))["in_sample"]


def test_ua_scale_scales_the_radiator_and_must_be_positive():
    from suspension import cooling_transient as ct
    base = dict(LOOP)
    q1 = ct.simulate(ct.TransientLoop(**base), [0.0], [0.0], [10.0], 20.0, 60.0)["q_rad_w"][0]
    q2 = ct.simulate(ct.TransientLoop(**base, ua_scale=2.0), [0.0], [0.0], [10.0], 20.0, 60.0)["q_rad_w"][0]
    assert q2 > q1
    with pytest.raises(ValueError):
        ct.TransientLoop(**base, ua_scale=0.0)
