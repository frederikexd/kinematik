"""The competitions in suspension/rulebook.py, pinned to the clause each figure comes from: the Formula Student Rules
2027, version 1.1 (FS), and the Formula Student UK 2027 Supplementary Rules, version 1.0 (UK)."""
import math

import numpy as np
import pytest

from suspension import express, laptime, lapsim, module_crush as mc, pcb_doctor as pd, rulebook as rb
from suspension import ice_powertrain as ice, rules_fsae as rf, tractive_system as ts, tubeframe as tf
from suspension.interfaces import Severity

FS_BOOKS = ("fs", "fsuk")


# ------------------------------------------------------------------ the choice itself
def test_formula_sae_is_the_default_and_using_is_undone():
    assert rb.current() is rb.BOOKS["fsae"] is rb.get(None) is rb.get("") is rb.get("fsg")
    with rb.using("fs") as book:
        assert book is rb.current() is rb.BOOKS["fs"]
        with rb.using(None):
            assert rb.current().key == "fs"
        with rb.using("fsuk"):
            assert rb.current().key == "fsuk"
        assert rb.current().key == "fs"
    with pytest.raises(RuntimeError), rb.using("fs"):
        raise RuntimeError
    assert rb.current().key == "fsae" and [b.key for b in rb.BOOKS.values()] == ["fsae", "fs", "fsuk"] == list(rb.BOOKS)


def test_every_book_names_itself_in_full():
    assert [b.label() for b in rb.BOOKS.values()] == [
        "Formula SAE Rules 2027, version 1.0", "Formula Student Rules 2027, version 1.1",
        "Formula Student Rules 2027, with the UK supplement, version 1.0"]
    assert rb.BOOKS["fs"].ref("board") == "Formula Student Rules 2027, EV 4.3.6"
    for b in rb.BOOKS.values():
        assert set(rb.BOOKS["fsae"].cite) <= set(b.cite) and set(b.scoring) == {"accel", "skid", "auto", "endur"}
        assert (b.max_current_a is None) == ("current" not in b.cite)


@pytest.mark.parametrize("text, key", [
    ("check our FSUK car", "fsuk"), ("Formula Student UK, 80 kW", "fsuk"), ("we race at Silverstone", "fsuk"),
    ("our car for FSG", "fs"), ("Formula Student car, 80 kW", "fs"), ("fs czech in august", "fs"), ("FS-Austria", "fs"),
    ("our FSAE car", "fsae"), ("Formula SAE Michigan", "fsae"),
    ("80 kW car", None), ("fs a", None), ("fs = 100 Hz", None), ("offset", None)])
def test_a_request_can_name_its_competition(text, key):
    assert rb.from_text(text) == key


def test_the_choice_in_the_app_reaches_the_checks():
    apptest = pytest.importorskip("streamlit.testing.v1")

    def page():
        import streamlit as st
        from suspension import lapsim, rulebook
        st.session_state.rulebook = st.radio("c", list(rulebook.BOOKS), key="pick")
        st.write(f"{rulebook.current().key} {lapsim.event_points('accel', 4.0, 4.0):g}")
    at = apptest.AppTest.from_function(page, default_timeout=60).run()
    assert at.markdown[0].value == "fsae 100"
    assert at.radio(key="pick").set_value("fs").run().markdown[0].value == "fs 50"
    assert at.radio(key="pick").set_value("fsuk").run().markdown[0].value == "fsuk 70"
    assert rb.current().key == "fsae"                                      # nothing leaks out of that session


# ------------------------------------------------------------------ points: FS D 9.1.1 and Tables 1 and 9; UK D4.4 to D7.8
@pytest.mark.parametrize("event, pmax, pmin, tmax", [("accel", 50.0, 2.5, 1.7), ("skidpad", 50.0, 2.5, 1.35),
                                                     ("autocross", 100.0, 10.0, 1.4), ("endurance", 250.0, 25.0, 1.5)])
def test_formula_student_points(event, pmax, pmin, tmax):
    with rb.using("fs"):
        assert lapsim.event_points(event, 50.0, 50.0) == pytest.approx(pmax) == lapsim.event_points(event, 45.0, 50.0)
        assert lapsim.event_points(event, 60.0, 50.0) == pytest.approx(
            (pmax - pmin) * ((tmax * 50 - 60) / (tmax * 50 - 50)) ** 2 + pmin)
        assert lapsim.event_points(event, 50.0 * tmax, 50.0) == pmin == lapsim.event_points(event, 500.0, 50.0)
        assert laptime.event_points_estimate(60.0, 50.0, event) == lapsim.event_points(event, 60.0, 50.0)
        assert lapsim.event_points(event, 60.0, 50.0, max_time=40.0) == pmax
        assert lapsim.event_points("sprint", 60.0, 50.0) == lapsim.event_points("autocross", 60.0, 50.0) > 0


@pytest.mark.parametrize("event, speed, kept, tmax, n", [("accel", 65.0, 5.0, 1.5, 1), ("skidpad", 70.0, 5.0, 1.25, 2),
                                                         ("autocross", 95.0, 5.0, 1.45, 1), ("endurance", 225.0, 25.0, 1.45, 1)])
def test_formula_student_uk_points(event, speed, kept, tmax, n):
    with rb.using("fsuk"):
        assert lapsim.event_points(event, 50.0, 50.0) == speed + kept
        assert lapsim.event_points(event, 60.0, 50.0) == pytest.approx(
            speed * ((tmax * 50 / 60) ** n - 1) / (tmax ** n - 1) + kept)
        assert lapsim.event_points(event, 50.0 * tmax, 50.0) == kept == lapsim.event_points(event, 500.0, 50.0)


# ------------------------------------------------------------------ tubes: T 3.2.1, T 3.2.5
@pytest.mark.parametrize("book", FS_BOOKS)
@pytest.mark.parametrize("cls, od, wall, ok", [
    ("main_hoop", 25.0, 2.5, True), ("main_hoop", 24.0, 3.0, False),
    ("side_impact", 25.4, 1.6, True), ("side_impact", 24.0, 2.0, False), ("side_impact", 24.5, 2.0, True),
    ("side_impact", 30.0, 1.2, False), ("side_impact", 28.0, 1.4, False),   # 117 mm²: enough at Formula SAE, not here
    ("front_bulkhead_support", 25.4, 1.2, True), ("bent_upper_side_impact", 25.4, 1.6, True),
    ("ts_component_protection", 25.4, 1.2, False), ("shoulder_harness_bracing", 25.4, 1.2, False)])
def test_formula_student_tubes(book, cls, od, wall, ok):
    with rb.using(book):
        chk = tf.size_check(tf.TubeSpec("t", od, wall), cls)
        assert chk["passes"] is ok and chk["od_min_mm"] == 0.0 and chk["od_ok"] is True
        note = tf.equivalency_check(tf.TubeSpec("t", od, wall), cls)["note"]
        assert "Formula Student Rules 2027" in note and "T 3.2.1" in note
    assert tf.size_check(tf.TubeSpec("t", 28.0, 1.4), "side_impact")["passes"] is True


def test_member_sizes_follow_the_choice():
    assert [tf.member_size(c) for c in ("bent_upper_side_impact", "ts_component_protection", "main_hoop", "?")] == ["D", "C", "A", "C"]
    with rb.using("fs"):
        assert [tf.member_size(c) for c in ("bent_upper_side_impact", "ts_component_protection", "main_hoop", "?")] == ["B", "B", "A", "C"]


# ------------------------------------------------------------------ belts: T 4.5.3, T 4.5.4
@pytest.mark.parametrize("book", FS_BOOKS)
def test_formula_student_belts(book):
    with rb.using(book):
        r = tf.harness_attachment_loads()
    assert [p["rule_min_N"] for p in r["points"]] == [13000.0, 13000.0, 6500.0] == [p["design_N"] for p in r["points"]]
    assert [b["P_N"] for b in r["bracket_ready"]] == [13000.0, 13000.0, 6500.0] and "19.5 kN" in r["note"]


# ------------------------------------------------------------------ battery mounts: EV 5.5.8, EV 5.5.9, T 3.3.1
def test_formula_student_battery_mounts():
    with rb.using("fs"):
        for corners in (True, False):
            assert mc.pack_attachment(50.0, corners) == (2, pytest.approx(50.0 * 40.0 * 9.81 / 4))
        assert mc.pack_attachment(50.0, False, 2) == (2, pytest.approx(50.0 * 40.0 * 9.81 / 2))
        with pytest.raises(ValueError):
            mc.pack_attachment(50.0, False, 0)


# ------------------------------------------------------------------ the electric rules
def test_precharge_and_the_status_light():
    assert ts.default_rules() == ts.Rules() and rb.current().status_light == "TSSI"
    slow = ts.PrechargeCircuit(400.0, 1e-3, 2000.0)              # 90 % after 4.6 s, 95 % only after 6.0 s of the 5 allowed
    assert not [f for f in ts.check_precharge(slow) if f.severity == Severity.FAIL and "recharge" in f.message]
    for book in FS_BOOKS:
        with rb.using(book):
            assert ts.default_rules() == ts.Rules(precharge_fraction=0.95) and rb.current().status_light == "TSAL"
            assert ts.check_precharge(slow) != ts.check_precharge(slow, ts.Rules())
            assert ts.check_precharge(slow) == ts.check_precharge(slow, ts.Rules(precharge_fraction=0.95))


def test_the_board_check_names_the_rulebook():
    b = pd.parse_kicad_pcb(
        '(kicad_pcb (version 20221018) (layers (0 "F.Cu" signal)) (net 0 "") (net 1 "HV_BUS") (net 2 "CAN_H") '
        '(segment (start 0 0) (end 30 0) (width 1.0) (layer "F.Cu") (net 1)) '
        '(segment (start 0 3) (end 30 3) (width 1.0) (layer "F.Cu") (net 2)))')
    a = pd.auto_assign_net_currents(b, ledger=None)
    pd.declare_net_current(a, 1, 0.05, voltage_v=300.0)
    for book, text in (("fsae", "Formula SAE Rules 2027, EV.7.5.7"), ("fs", "Formula Student Rules 2027, EV 4.3.6")):
        with rb.using(book):
            assert any(text in f.message and "10 mm" in f.message for f in pd.diagnose(b, a).findings)


def test_the_rule_list_of_each_book():
    for book, rows in (("fsae", rf.RULES), ("fs", rf.RULES_FS), ("fsuk", rf.RULES_FSUK)):
        with rb.using(book):
            assert rf.active_rules() is rows and rf.coverage() == (sum(r.checkable for r in rows), len(rows))
            assert sum(len(v) for v in rf.rules_by_section().values()) == len(rows)
            assert rf.ruleset().title == rb.current().title and rb.current().published in rf.ruleset().label()
            assert any(rf.ruleset().title in line for line in rf.banner())
    with rb.using("fs"):
        assert rf.ruleset() == rf.Ruleset("Formula Student Rules 2027", "1.1", "25 November 2026", True, rb.BOOKS["fs"].note)
        assert rf.ruleset().label() == "Formula Student Rules 2027 (rev 1.1, 25 November 2026)"
    fs = {r.key: (r.rid, r.limit) for r in rf.RULES_FS}
    assert fs["EV.3.3.1"] == ("EV 2.2.1", 80.0) and fs["current"] == ("EV 2.2.2", 500.0) and fs["EV.3.3.2"] == ("EV 4.1.1", 600.0)
    assert fs["EV.5.6.1a"] == ("EV 5.7.1", 95.0) and fs["discharge"] == ("EV 6.1.5", 5.0) and fs["EV.8.5.2"] == ("EV 5.8.4", 60.0)
    assert [fs[k][1] for k in ("EV.5.1.1a", "EV.5.1.1b", "EV.5.1.1c")] == [120.0, 6.0, 12.0]
    assert [fs[k] for k in ("V.1.2", "V.1.3.2", "V.3.1.1", "V.3.2.5", "IN.11.2.2")] == [
        ("T 2.9.1", 1525.0), ("T 2.9.2", 75.0), ("T 2.5.1", 50.0), ("T 2.8.4", 7.0), ("IN 7.1.3", 60.0)]
    assert not {"EV.3.3.3", "EV.3.4.1", "EV.3.5.2", "EV.4.7.1"} & set(fs)          # not in the Formula Student rules
    uk = {r.key: (r.rid, r.limit) for r in rf.RULES_FSUK}
    assert uk["EV.4.7.1"] == ("EV6.3.11", 25.0) and uk["EV.4.7.2"] == ("EV6.3.12", 5.0) and uk["EV.3.4.1b"] == ("D9.4.1", 0.5)
    assert uk["penalty"][0] == "D9.4.2" and uk["EV.5.5.1d"][0] == "EV4.8.2" and set(fs) < set(uk)
    assert all(r.rid not in {x.rid for x in rf.RULES} for r in rf.RULES_FS)


def test_the_same_question_under_another_number():
    with rb.using("fs"):
        assert (rf.rule_id("EV.3.3.1"), rf.rule_id("EV.3.3.3"), rf.limit("EV.3.3.3"), rf.limit("nope")) == ("EV 2.2.1", "EV.3.3.3", None, None)
        found = rf.check_declared({"power_kw": 85.0, "pack_kwh": 7.0})
        car = rf.check_vehicle({"wheelbase_mm": 1500.0})
    assert [f.rid for f in found] == ["EV 2.2.1", "EV 4.1.1", "EV 5.3.4", "EV 5.3.4", "EV 5.3.4", "EV 5.3.4"]
    assert found[0].severity == "violation" and found[0].rule.title == "Maximum power"          # also outside the block
    assert (car[0].rid, car[0].severity) == ("T 2.9.1", "violation")


def _log(kw=60.0, amps=None, spike_kw=100.0, spike_s=0.3):
    t = np.arange(0, 20, 0.01)
    v = np.full_like(t, 400.0)
    i = np.full_like(t, amps or kw * 2.5)
    i[(t > 5.0) & (t < 5.0 + spike_s)] = spike_kw * 2.5
    return t, v, i


def test_a_logged_violation_is_counted_by_the_chosen_rules():
    short = _log(spike_s=0.3)                                    # 60 kW with 100 kW for 0.3 s: averages 84 kW over 0.5 s
    brief = _log(spike_s=0.15)                                   # and for 0.15 s: 72 kW, but over the 100 ms dwell
    assert [rf.check_measured(*x).n_violations for x in (short, brief)] == [1, 1]
    for book in FS_BOOKS:
        with rb.using(book):
            a, b = rf.check_measured(*short), rf.check_measured(*brief, speed_ms=np.zeros_like(brief[0]))
        assert (a.n_violations, b.n_violations) == (1, 0) and "500 ms moving average" in a.power_events[0][2]
        assert math.isnan(a.endurance_penalty_s) and a.per_violation_s is None
        assert [f.rid for f in b.findings] == ["EV 2.2.1", "EV 4.1.1", "EV 2.2.2"] and not b.regen_events
    assert rf.check_measured(*short).endurance_penalty_s == 60.0


def test_the_current_limit():
    t = np.arange(0, 20, 0.01)
    log = (t, np.full_like(t, 100.0), np.where((t > 5) & (t < 7), 600.0, 200.0))         # 60 kW at 600 A
    fsae = rf.check_measured(*log)
    assert (fsae.n_violations, math.isnan(fsae.peak_a)) == (0, True)
    with rb.using("fs"):
        r = rf.check_measured(*log)
    assert (len(r.current_events), r.n_violations, r.peak_a) == (1, 1, 600.0) and r.findings[2].severity == "violation"
    with rb.using("fsuk"):                                       # D9.4.1 counts power and voltage only
        r = rf.check_measured(*log)
    assert r.n_violations == 0 and r.findings[2].severity == "violation"


def test_a_log_too_slow_or_too_short():
    t = np.arange(0, 20, 0.2)                                    # 5 Hz: no 100 ms dwell, but two samples in 500 ms
    args = (t, np.full_like(t, 400.0), np.full_like(t, 150.0))
    assert rf.check_measured(*args).rate_adequate is False
    with rb.using("fs"):
        assert rf.check_measured(*args).rate_adequate is True
        assert rf.check_measured(*(x[:5] for x in args)).findings[0].rid == "D 10.4.1"
    assert rf.check_measured(*(x[:5] for x in args)).findings[0].rid == "EV.3.4.1"


# ------------------------------------------------------------------ fuel, and a whole request
def test_the_fuel_limit():
    thirsty = ice.FuelResult(0.0, 0.5, 0.0, 0.0, 60.0, 1000.0, 3.0, 9000.0, 18000.0, 0.0)           # 50 L/100 km
    within = []
    for book in rb.BOOKS:
        with rb.using(book):
            within.append(ice.endurance_fuel(thirsty).within_fuel_limit)
    assert within == [False, True, False]
    assert [rb.BOOKS[k].fuel_limit_l_per_100km for k in rb.BOOKS] == [26.0, None, 26.0] and ice.FUEL_LIMIT_L_PER_100KM == 26.0


def test_a_request_is_checked_by_the_competition_it_names():
    def md(text):
        run = express.run_express(text)
        assert not run.failed
        return "\n".join(a.data.decode() for a in run.artifacts if a.path.startswith("rules/") and a.path.endswith(".md"))
    assert "Formula Student Rules 2027" in md("are we legal at FSG? 85 kW, 400 V system voltage") and rb.current().key == "fsae"
    assert "EV 2.2.1" in md("are we legal at FSUK? 85 kW, 400 V system voltage")
    assert "Formula SAE Rules 2027" in md("are we legal? 85 kW, 400 V system voltage")
