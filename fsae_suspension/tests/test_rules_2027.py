"""The figures of the Formula SAE Rules 2027, version 1.0 (1 September 2026), pinned to the clause each comes from, for
the parts of KinematiK that size something by them: frame tubes, belts, battery mounts, spacing on a board, the status
light, the whole car, and the points."""
import math

import pytest

from suspension import module_crush as mc
from suspension import pcb_doctor as pd
from suspension import rules_fsae as rf
from suspension import tractive_system as ts
from suspension import tubeframe as tf
from suspension.interfaces import Severity


# ------------------------------------------------------------------ F.3.4.1, F.3.2.1: tubes
@pytest.mark.parametrize("cls, od, wall, ok", [
    ("main_hoop", 25.0, 2.5, True), ("main_hoop", 25.4, 2.4, True),        # the rule's own example tubes
    ("side_impact", 25.4, 1.6, True), ("front_bulkhead_support", 25.4, 1.2, True),
    ("bent_upper_side_impact", 35.0, 1.2, True), ("shoulder_harness_bracing", 25.4, 1.2, True),
    ("main_hoop", 28.6, 2.0, False),               # stiff enough, too little area
    ("side_impact", 30.0, 1.2, False),
    ("side_impact", 24.0, 2.0, False),             # area and more, too small outside
    ("front_bulkhead_support", 22.2, 2.1, False),
    ("side_impact", 40.0, 1.0, False),             # everything but the wall
    ("bent_upper_side_impact", 30.0, 1.6, False)])
def test_a_tube_must_meet_all_four_minimums(cls, od, wall, ok):
    spec = tf.TubeSpec("t", od, wall)
    chk = tf.size_check(spec, cls)
    assert chk["passes"] is ok is tf.size_meets_minimum(spec, cls) is tf.equivalency_check(spec, cls)["passes"]
    assert ok is all(chk[k] for k in ("I_ok", "area_ok", "od_ok", "wall_ok"))


def test_the_size_minimums_are_the_rulebooks():
    assert tf.SIZE_MINIMUMS == {"A": (11320.0, 173.0, 25.0, 2.0), "B": (8509.0, 114.0, 25.0, 1.2),
                                "C": (6695.0, 91.0, 25.0, 1.2), "D": (18015.0, 126.0, 34.9, 1.2)}


# ------------------------------------------------------------------ F.7.9.1, T.2.4.3: belts
def test_every_belt_mount_is_sized_for_at_least_15_kn():
    r = tf.harness_attachment_loads()
    assert all(p["rule_min_N"] == 15000.0 == p["design_N"] > p["belt_tension_N"] for p in r["points"])
    assert [b["P_N"] for b in r["bracket_ready"]] == [15000.0] * 3 and "30 kN" in r["note"]
    hard = tf.harness_attachment_loads(decel_g=100.0)["points"]
    assert hard[0]["design_N"] == hard[0]["belt_tension_N"] > 15000.0


# ------------------------------------------------------------------ F.10.5: the battery pack's mounts
def test_the_pack_mounts():
    assert mc.pack_attachment(60.0, corners=True) == (8, pytest.approx(60.0 * 40.0 * 9.81 / 4))
    for kg, n in ((5.0, 4), (19.9, 4), (20.0, 6), (29.9, 6), (30.0, 8), (39.9, 8), (40.0, 10), (90.0, 10)):
        assert mc.pack_attachment(kg, corners=False) == (n, 15000.0)
    with pytest.raises(ValueError, match="^the pack's mass and the number of attachments must be positive$"):
        mc.pack_attachment(0.0, corners=True)


# ------------------------------------------------------------------ EV.7.5.7: spacing on one board
@pytest.mark.parametrize("volts, bare, coated", [(48.0, 4.0, 1.0), (50.0, 4.0, 1.0), (120.0, 5.0, 1.0), (300.0, 10.0, 2.0),
                                                 (301.0, 20.0, 4.0), (600.0, 20.0, 4.0), (700.0, 20.0, 4.0)])
def test_the_spacing_between_high_and_low_voltage(volts, bare, coated):
    assert pd.ts_lv_spacing_mm(volts) == (bare, coated)


def _board(gap_mm, other="CAN_H", layer="F.Cu", volts=300.0, other_volts=5.0):
    b = pd.parse_kicad_pcb(
        f'(kicad_pcb (version 20221018) (layers (0 "F.Cu" signal) (31 "B.Cu" signal)) (net 0 "") (net 1 "HV_BUS") '
        f'(net 2 "{other}") (segment (start 0 0) (end 30 0) (width 1.0) (layer "F.Cu") (net 1)) '
        f'(segment (start 0 {gap_mm + 1.0}) (end 30 {gap_mm + 1.0}) (width 1.0) (layer "{layer}") (net 2)))')
    a = pd.auto_assign_net_currents(b, ledger=None)
    for nid, v in ((1, volts), (2, other_volts)):
        pd.declare_net_current(a, nid, 0.05, voltage_v=v)
    return b, a


def _hv(b, a):
    return [(f.check, f.severity) for f in pd.diagnose(b, a).findings if f.check.startswith(("HV to low", "HV clearance"))]


def test_tracks_that_cross_have_no_gap():
    """A low voltage track across the high-voltage one, on another layer: the ends are 15 mm away, the tracks 0 mm."""
    b, a = _board(5.0, layer="B.Cu")
    b.segments[1].start, b.segments[1].end = (15.0, -15.0), (15.0, 15.0)
    found = [f for f in pd.diagnose(b, a).findings if f.check == "HV to low voltage spacing — HV_BUS"]
    assert [f.severity for f in found] == [Severity.FAIL] and "comes within 0.00 mm of 'CAN_H'" in found[0].message


@pytest.mark.parametrize("layer", ["F.Cu", "B.Cu"])                       # traces on different layers count too
def test_the_board_check_uses_the_rules_spacing(layer):
    name = "HV to low voltage spacing — HV_BUS"
    assert _hv(*_board(1.5, layer=layer)) == [(name, Severity.FAIL)]      # too close even with coating
    assert _hv(*_board(5.0, layer=layer)) == [(name, Severity.WARN)]      # needs coating
    assert _hv(*_board(10.5, layer=layer)) == []


def test_the_other_side_of_the_battery_is_not_low_voltage():
    assert _hv(*_board(3.0, other="HV_NEG", other_volts=0.0)) == []       # 3 mm is enough between two high-voltage nets
    assert _hv(*_board(1.0, other="HV_NEG", other_volts=0.0)) == [("HV clearance — HV_BUS", Severity.WARN)]
    assert _hv(*_board(3.0, other="PRECHARGE", other_volts=300.0)) == []
    assert all(pd._TS_NAME.search(n) for n in ("TS-", "TS_NEG", "HV+", "ACCU_N", "DC_LINK", "DCLINK-"))
    assert not any(pd._TS_NAME.search(n) for n in ("LIGHTS", "GND", "CAN_H", "BATT_12V", "OUTPUTS"))


# ------------------------------------------------------------------ EV.6.1.7: the status light
def test_the_formula_sae_status_light():
    ok = ts.check_tssi(3.0, green_steady_without_fault=True, green_off_on_fault=True)
    assert [f.severity for f in ok] == [Severity.OK] * 4 and all(f.subsystems == ["electrics", "tractive"] for f in ok)
    assert [f.check for f in ok] == ["tssi-flash", "tssi-duty", "tssi-green", "tssi-fault"]
    assert ok[0].message == "Status indicator (EV.6.1.7): the red light flashes at 3 Hz; the rules ask 2.5 to 5 Hz."
    assert ok[1].message == "Status indicator (EV.6.1.7): the red light is on 50 % of the time; the rules ask 50 %."
    assert "green must be on all the time and red off when there is no fault, also with high voltage" in ok[2].message
    assert ok[3].message.endswith("green must go off when the BMS or the IMD reports a fault.")

    def bad(hz=3.0, steady=True, off=True, duty=50.0, rules=None):
        return [f.check for f in ts.check_tssi(hz, green_steady_without_fault=steady, green_off_on_fault=off,
                                               duty_pct=duty, rules=rules) if f.severity == Severity.FAIL]
    assert bad(2.5) == bad(5.0) == bad(duty=45.0) == bad(duty=55.0) == []
    assert bad(2.4) == bad(5.1) == ["tssi-flash"]                         # 2.4 Hz would pass as Formula Student's light
    assert bad(duty=44.0) == bad(duty=56.0) == ["tssi-duty"]
    assert bad(steady=False) == ["tssi-green"] and bad(off=False) == ["tssi-fault"]
    assert bad(1.0, rules=ts.Rules(tssi_flash_hz_min=0.5)) == []


# ------------------------------------------------------------------ V.1, V.3, IN.11: the whole car
CAR = dict(wheelbase_mm=1550.0, track_front_mm=1200.0, track_rear_mm=1150.0, travel_front_mm=52.0, travel_rear_mm=60.0,
           steering_play_deg=3.0, cg_height_mm=280.0)


def test_the_whole_car():
    got = {f.rid: (f.severity, f.value) for f in rf.check_vehicle(CAR)}
    assert list(got) == ["V.1.2", "V.1.3.2", "V.3.1.1", "V.3.2.5", "IN.11.2.2"]
    assert got["V.1.2"][1] == 1550.0 and got["V.1.3.2"] == ("ok", 95.8) and got["V.3.1.1"][1] == 52.0
    assert got["IN.11.2.2"][1] == math.floor(math.degrees(math.atan(575.0 / 280.0)) * 10) / 10 == 64.0
    assert not [s for s, _ in got.values() if s in ("violation", "unknown")]

    def bad(**kw):
        return [f.rid for f in rf.check_vehicle({**CAR, **kw}) if f.severity == "violation"]
    assert bad(wheelbase_mm=1524.0) == ["V.1.2"] and bad(wheelbase_mm=1525.0) == []
    assert bad(track_rear_mm=899.9, cg_height_mm=200.0) == ["V.1.3.2"] == bad(track_front_mm=862.0, cg_height_mm=200.0)
    assert bad(travel_front_mm=49.0) == ["V.3.1.1"] == bad(travel_rear_mm=49.0)
    assert bad(steering_play_deg=8.0) == ["V.3.2.5"]
    assert bad(cg_height_mm=335.0) == ["IN.11.2.2"] and bad(cg_height_mm=330.0) == []


@pytest.mark.parametrize("front, track", [(None, 1000.0), (50.0, 1125.0), (40.0, 1100.0), (100.0, 1250.0)])
def test_the_tilt_uses_the_track_where_the_weight_is(front, track):
    """A rigid car rolls over the line between its two outer tires, so the track at the CG counts; without the weight
    split, the narrower axle."""
    car = {**CAR, "track_front_mm": 1250.0, "track_rear_mm": 1000.0, "cg_height_mm": 320.0, "front_weight_pct": front}
    tilt = next(f for f in rf.check_vehicle(car) if f.rid == "IN.11.2.2").value
    assert tilt == math.floor(math.degrees(math.atan(track / 2.0 / 320.0)) * 10) / 10


def test_missing_numbers_are_unknown_not_ok():
    assert [f.severity for f in rf.check_vehicle({})] == ["unknown"] * 5
    for k, rids in (("track_front_mm", ["V.1.3.2", "IN.11.2.2"]), ("track_rear_mm", ["V.1.3.2", "IN.11.2.2"]),
                    ("travel_front_mm", ["V.3.1.1"]), ("travel_rear_mm", ["V.3.1.1"]), ("cg_height_mm", ["IN.11.2.2"]),
                    ("steering_play_deg", ["V.3.2.5"]), ("wheelbase_mm", ["V.1.2"])):
        for v in (None, math.nan) if k == "steering_play_deg" else (None, math.nan, 0.0, -1.0):
            assert [f.rid for f in rf.check_vehicle({**CAR, k: v}) if f.severity == "unknown"] == rids
    assert [f.message for f in rf.check_vehicle({})] == [f"{title}: nothing to check it against — {why}." for title, why in (
        ("Wheelbase", "no wheelbase stated"), ("Track ratio", "front and rear track are both needed"),
        ("Wheel travel", "front and rear wheel travel are both needed"),
        ("Steering free play", "no steering free play stated"),
        ("Rollover on the tilt table", "both tracks and the CG height with driver are needed"))]
    assert next(f for f in rf.check_vehicle({**CAR, "steering_play_deg": 0.0}) if f.rid == "V.3.2.5").severity == "ok"


def test_the_panel_rows():
    from ui import rules_quick
    rows = rules_quick.rows(CAR)
    assert [r["Rule"] for r in rows] == ["V.1.2", "V.1.3.2", "V.3.1.1", "V.3.2.5", "IN.11.2.2"]
    assert {r[""] for r in rules_quick.rows({})} == {"⚪"} and rules_quick.rows({**CAR, "wheelbase_mm": 1500.0})[0][""] == "❌"


def test_the_panel_starts_without_guessing():
    apptest = pytest.importorskip("streamlit.testing.v1")

    def page():
        from ui import rules_quick
        rules_quick.render({"wheelbase": 1550.0, "track_front": 1200.0, "track_rear": 1180.0, "cg_height": 300.0})
    at = apptest.AppTest.from_function(page, default_timeout=60).run()
    assert not at.exception
    assert list(at.dataframe[0].value[""]) == ["✅", "✅", "⚪", "⚪", "✅"]      # travel and free play: nobody typed them yet
    at.number_input(key="_rq_tf").set_value(55.0)
    at.number_input(key="_rq_tr").set_value(45.0)
    at.number_input(key="_rq_play").set_value(6.0)
    at.number_input(key="_rq_cg").set_value(345.0).run()
    assert list(at.dataframe[0].value[""]) == ["✅", "✅", "❌", "✅", "❌"]
    assert any("not the whole" in c.value for c in at.caption)
