"""CAN definition check: DBC parsing, bit layout, and rules R1-R9 on small hand-made files."""
from __future__ import annotations

import io
import zipfile
from pathlib import Path

import pytest

from suspension import can_check as cc
from ui import can_check as panel

DBC = """VERSION ""

BU_: TB BMS

BO_ 238 M238_BMS_IDS: 8 BMS
 SG_ Avg_Voltage : 56|8@1+ (0.01,1.8) [1.8|4.35] "" Vector__XXX
 SG_ A_Top : 0|4@1+ (1,0) [0|15] "" Vector__XXX

BO_ 16 M010_Pack_Errors: 4 TB
 SG_ Err : 0|8@1+ (1,0) [0|255] "" Vector__XXX

BO_ 6 M006_Pack_Sense: 2 TB
 SG_ Too_Long : 8|16@1+ (1,0) [0|65535] "" Vector__XXX

BO_ 7 M007_Overlap: 2 TB
 SG_ A : 0|8@1+ (1,0) [0|255] "" Vector__XXX
 SG_ B : 4|8@1+ (1,0) [0|255] "" Vector__XXX

BO_ 8 M008_Range: 2 TB
 SG_ Temp : 0|8@1+ (0.25,0) [0|100] "" Vector__XXX
 SG_ Unset : 8|4@1+ (1,0) [0|0] "" Vector__XXX

BO_ 2566869223 Elcon_Status: 8 CART
 SG_ Volts : 7|16@0+ (0.1,0) [0|6553.5] "" Vector__XXX

BO_ 9 M009_Mux: 3 TB
 SG_ Sel M : 0|8@1+ (1,0) [0|255] "" Vector__XXX
 SG_ X m0 : 8|16@1+ (1,0) [0|65535] "" Vector__XXX
 SG_ Y m1 : 8|16@1+ (1,0) [0|65535] "" Vector__XXX

BO_ 12 M012_Float: 8 TB
 SG_ F : 0|32@1- (1,0) [-1e9|1e9] "" Vector__XXX

BA_ "GenMsgCycleTime" BO_ 238 100;
SIG_VALTYPE_ 12 F : 1;
"""


def _msgs():
    return cc.parse_dbc(DBC, "EV.dbc")


def _by_name(name):
    return next(m for m in _msgs() if m.name == name)


def test_parse_messages_and_extended_flag():
    ms = _msgs()
    assert [m.name for m in ms][:2] == ["M238_BMS_IDS", "M010_Pack_Errors"]
    el = _by_name("Elcon_Status")
    assert el.extended and el.id == 0x18FF50E7
    s = _by_name("M238_BMS_IDS").signals[0]
    assert (s.start, s.length, s.little_endian, s.signed, s.factor, s.offset) == (56, 8, True, False, 0.01, 1.8)
    assert (s.minimum, s.maximum) == (1.8, 4.35)


def test_mux_and_float_flags():
    mux = _by_name("M009_Mux")
    assert [s.mux for s in mux.signals] == ["M", "m0", "m1"]
    assert _by_name("M012_Float").signals[0].is_float


def test_signal_bits_intel_and_motorola():
    intel = cc.DbcSignal("a", 4, 6, True, False, 1, 0, 0, 0)
    assert cc.signal_bits(intel) == [4, 5, 6, 7, 8, 9]
    moto = cc.DbcSignal("m", 7, 16, False, False, 1, 0, 0, 0)     # big-endian u16 in bytes 0-1
    assert cc.signal_bits(moto) == [7, 6, 5, 4, 3, 2, 1, 0, 15, 14, 13, 12, 11, 10, 9, 8]
    moto2 = cc.DbcSignal("m", 3, 6, False, False, 1, 0, 0, 0)
    assert cc.signal_bits(moto2) == [3, 2, 1, 0, 15, 14]


def test_reachable_range_signed_and_unsigned():
    u = cc.DbcSignal("u", 0, 8, True, False, 0.25, 0, 0, 0)
    assert cc.reachable_range(u) == (0, 63.75)
    s = cc.DbcSignal("s", 0, 8, True, True, 1, -10, 0, 0)
    assert cc.reachable_range(s) == (-138, 117)
    neg = cc.DbcSignal("n", 0, 4, True, False, -2, 0, 0, 0)
    assert cc.reachable_range(neg) == (-30, 0)


def _rules(findings, rule, level=None):
    return [f for f in findings if f.rule == rule and (level is None or f.level == level)]


def test_r2_name_digits_differ_from_id():
    f = _rules(cc.check(_msgs(), []), "R2")
    assert len(f) == 1 and "M010_Pack_Errors" in f[0].message and "ID 16" in f[0].message


def test_r4_past_frame_and_overlap_but_not_between_mux_branches():
    f = _rules(cc.check(_msgs(), []), "R4")
    msgs = sorted(x.message for x in f)
    assert any("Too_Long" in m and "outside" in m for m in msgs)
    assert any("A and B share bits" in m for m in msgs)
    assert not any("M009_Mux" in m for m in msgs)       # X and Y are different branches
    assert len(f) == 2


def test_r4_mux_branch_against_base_signal():
    dbc = ("BO_ 1 M001_X: 2 TB\n SG_ Sel M : 0|8@1+ (1,0) [0|255] \"\" X\n"
           " SG_ P m0 : 4|8@1+ (1,0) [0|255] \"\" X\n")
    f = _rules(cc.check(cc.parse_dbc(dbc, "a.dbc"), []), "R4")
    assert len(f) == 1 and ("P and Sel" in f[0].message or "Sel and P" in f[0].message)


def test_r8_unreachable_range_unset_and_float_skipped():
    f = cc.check(_msgs(), [])
    bad = _rules(f, "R8", "mismatch")
    assert len(bad) == 1 and "Temp" in bad[0].message and "[0|63.75]" in bad[0].message
    info = _rules(f, "R8", "info")
    assert [x.message.split()[0] for x in info] == ["Unset"]
    assert not any("F in M012_Float" in x.message for x in f)


def test_r8_tolerance_half_a_step():
    ok = cc.DbcSignal("t", 0, 8, True, False, 0.25, 0, 0, 63.8)        # 0.05 over, under half a step
    msg = cc.DbcMessage("a.dbc", 1, False, "M001_T", 1, "X", [ok])
    assert not _rules(cc.check([msg], []), "R8", "mismatch")
    ok.maximum = 64.0                                                    # 0.25 over: a full step
    assert _rules(cc.check([msg], []), "R8", "mismatch")


def test_read_defines_selects_id_names_only():
    src = """
#define CAN_ID_ERRORS       10
#define CAN_ID_ELCON_CURRENT    0x18FF50E7
#define CAN_CHARGING_TO_PACK     20
#define CAN_ID_CHARGING_TO_ELCON 0x1806E7F4  // comment
#define CAN_U8_MAX  255.0f
#define CAN_CELL_V_SCALE 0.01
#define BMS_CAN_STATS_PERIOD_MS 1000
#define CAN_RX_FILTER_ID 0x000
#define CAN_ID_WRAPPED (12u)
#define BMS_CAN_IDS_PERIOD_MS 2000
#define BMS_CAN_IDS_OFFSET_MS 300
#define MY_CAN_ID 7
"""
    ids = cc.read_defines(src, "comms_config.h")
    assert [(i.name, i.value) for i in ids] == [
        ("CAN_ID_ERRORS", 10), ("CAN_ID_ELCON_CURRENT", 0x18FF50E7), ("CAN_CHARGING_TO_PACK", 20),
        ("CAN_ID_CHARGING_TO_ELCON", 0x1806E7F4), ("CAN_ID_WRAPPED", 12), ("MY_CAN_ID", 7)]
    assert ids[0].line == 2 and ids[1].text == "0x18FF50E7"


def _fw(name, value, file="HV/TB/comms_config.h", text=None):
    return cc.FirmwareId(file, 1, name, value, text or str(value))


def test_r1_with_name_hint_is_a_mismatch_otherwise_check():
    f = cc.check(_msgs(), [_fw("CAN_ID_ERRORS", 10), _fw("CAN_ID_NOWHERE", 99), _fw("CAN_ID_IDS", 238)])
    hint = _rules(f, "R1", "mismatch")
    assert len(hint) == 1 and "M010_Pack_Errors (named for 10) is at ID 16" in hint[0].message
    plain = _rules(f, "R1", "check")
    assert len(plain) == 1 and "CAN_ID_NOWHERE" in plain[0].message


def test_r5_extended_vs_standard():
    f = cc.check(_msgs(), [_fw("CAN_ID_ELCON", 0x18FF50E7, text="0x18FF50E7")])
    assert not _rules(f, "R5") and not _rules(f, "R1")
    std = cc.DbcMessage("b.dbc", 0x100, True, "Odd", 8, "X")
    f2 = cc.check([std], [_fw("CAN_ID_ODD", 0x100)])
    r5 = _rules(f2, "R5")
    assert len(r5) == 1 and "a standard ID in the firmware but an extended ID in the DBC" in r5[0].message


def test_r6_range_gaps():
    ids = [_fw("CAN_ID_BMS_DATA_START", 236), _fw("CAN_ID_BMS_DATA_END", 239)]
    f = _rules(cc.check(_msgs(), ids), "R6")
    assert len(f) == 1 and "3 ID(s)" in f[0].message and "236, 237, 239" in f[0].message
    assert not _rules(cc.check(_msgs(), ids), "R1")      # range ends are not reported as single IDs


def test_r3_same_id_two_files():
    a = cc.parse_dbc("BO_ 10 Br_Temp: 8 X\n", "sensors.dbc")
    b = cc.parse_dbc("BO_ 10 Pack_Err: 8 X\n", "EV.dbc")
    f = _rules(cc.check(a + b, []), "R3")
    assert len(f) == 1 and f[0].level == "check"
    assert not _rules(cc.check(a + cc.parse_dbc("BO_ 10 Br_Temp: 8 X\n", "EV.dbc"), []), "R3")


def test_r7_projects_disagree():
    ids = [_fw("CAN_ID_BMS_IDS", 238, "HV/Tractive_Battery/a.h"), _fw("CAN_ID_BMS_AVGS", 238, "HV/Charging_Cart/b.h"),
           _fw("CAN_ID_BSM", 2, "HV/Tractive_Battery/a.h"), _fw("CAN_ID_BSM", 3, "HV/Charging_Cart/b.h")]
    f = _rules(cc.check([], ids), "R7")
    assert len(f) == 2 and all(x.level == "info" for x in f)


def test_scan_skips_vendor_folders_and_main_exit_codes(tmp_path: Path, capsys):
    (tmp_path / "CAN").mkdir()
    (tmp_path / "CAN" / "EV.dbc").write_text(DBC)
    (tmp_path / "TB" / "inc").mkdir(parents=True)
    (tmp_path / "TB" / "inc" / "comms.h").write_text("#define CAN_ID_ERRORS 10\n")
    (tmp_path / "TB" / "Drivers").mkdir()
    (tmp_path / "TB" / "Drivers" / "hal.h").write_text("#define CAN_ID_VENDOR 1234\n")
    msgs, ids, files = cc.scan(tmp_path)
    assert [i.name for i in ids] == ["CAN_ID_ERRORS"] and "CAN/EV.dbc" in files
    assert cc.main([str(tmp_path)]) == 1
    assert "[mismatch] R1" in capsys.readouterr().out
    assert cc.main([str(tmp_path), "--json"]) == 1
    assert cc.main([]) == 2
    clean = tmp_path / "clean"
    clean.mkdir()
    (clean / "a.dbc").write_text("BO_ 5 M005_Ok: 1 X\n SG_ S : 0|8@1+ (1,0) [0|255] \"\" X\n")
    assert cc.main([str(clean)]) == 0


def test_r9_one_bit_signed_flag():
    dbc = ("BO_ 1 M001_F: 1 X\n SG_ Life : 0|1@1- (1,0) [0|1] \"\" X\n"
           " SG_ Ok : 1|1@1+ (1,0) [0|1] \"\" X\n SG_ Wide : 2|2@1- (1,0) [-2|1] \"\" X\n")
    f = _rules(cc.check(cc.parse_dbc(dbc, "a.dbc"), []), "R9")
    assert len(f) == 1 and "Life" in f[0].message and "0 or -1" in f[0].message


def test_zero_length_signal_is_reported_not_a_crash():
    dbc = "BO_ 1 M001_Z: 1 X\n SG_ Z : 0|0@1+ (1,0) [0|1] \"\" X\n"
    f = _rules(cc.check(cc.parse_dbc(dbc, "a.dbc"), []), "R4")
    assert len(f) == 1 and "zero length" in f[0].message


@pytest.mark.parametrize("line", ["BO_ 5 M005_Ok: 1 X", "BO_ 5 M005_Ok : 1 X"])
def test_bo_spacing(line):
    assert cc.parse_dbc(line + "\n", "a.dbc")[0].name == "M005_Ok"


def _zip(entries: dict[str, bytes]) -> bytes:
    buf = io.BytesIO()
    with zipfile.ZipFile(buf, "w") as z:
        for name, data in entries.items():
            z.writestr(name, data)
    return buf.getvalue()


def test_unpack_reads_a_repository_zip_like_the_folder(tmp_path: Path):
    tree = {"CAN/EV.dbc": DBC.encode(), "TB/inc/comms.h": b"#define CAN_ID_ERRORS 10\n",
            "TB/Drivers/hal.h": b"#define CAN_ID_VENDOR 1234\n", "README.md": b"#define CAN_ID_NOT_CODE 5\n"}
    for name, data in tree.items():
        (tmp_path / name).parent.mkdir(parents=True, exist_ok=True)
        (tmp_path / name).write_bytes(data)
    files, skipped = cc.unpack([("repo.zip", _zip({f"repo-main/{n}": d for n, d in tree.items()}))])
    assert [n for n, _ in files] == ["CAN/EV.dbc", "TB/inc/comms.h"] and skipped == []
    assert cc.read_texts(files) == cc.scan(tmp_path)


def test_unpack_keeps_paths_when_the_zip_has_no_single_top_folder():
    files, _ = cc.unpack([("a.zip", _zip({"EV.dbc": b"", "TB/comms.h": b""}))])
    assert [n for n, _ in files] == ["EV.dbc", "TB/comms.h"]


def test_unpack_plain_files_and_what_is_left_out(monkeypatch):
    monkeypatch.setattr(cc, "MAX_FILE_BYTES", 10)
    monkeypatch.setattr(cc, "MAX_TOTAL_BYTES", 15)
    files, skipped = cc.unpack([("EV.dbc", b"BO_"), ("big.dbc", b"x" * 11), ("bad.zip", b"not a zip"),
                                ("t.zip", _zip({"a.h": b"y" * 11, "b.h": b"y" * 10, "c.h": b"y" * 6, "d.h": b"y"}))])
    assert files == [("EV.dbc", "BO_"), ("b.h", "y" * 10)]
    assert [s.split(":")[0] for s in skipped] == ["big.dbc", "bad.zip", "a.h", "t.zip"]
    assert "stopped at c.h" in skipped[-1]


def test_panel_escape():
    assert panel.escape("M0_A [0|6553.6] <b> $x$") == r"M0\_A \[0\|6553.6\] \<b\> \$x\$"


def _panel(uploads):
    from streamlit.testing.v1 import AppTest
    root = str(Path(__file__).resolve().parents[1])
    return AppTest.from_string(
        f"import sys\nsys.path.insert(0, {root!r})\n"
        "import streamlit as st\nfrom ui import can_check\n"
        "class U:\n    def __init__(s, n, d): s.name, s.d = n, d\n    def getvalue(s): return s.d\n"
        f"_real = st.file_uploader\nst.file_uploader = lambda *a, **k: [U(n, d) for n, d in {uploads!r}]\n"
        "try:\n    can_check.render()\nfinally:\n    st.file_uploader = _real\n", default_timeout=60).run()


def test_panel_empty_no_dbc_and_findings():
    pytest.importorskip("streamlit")
    at = _panel([])
    assert not at.exception and not at.info
    at = _panel([("a.h", b"#define CAN_ID_ERRORS 10\n")])
    assert not at.exception and "No DBC messages" in at.info[0].value
    at = _panel([("EV.dbc", DBC.encode()), ("a.h", b"#define CAN_ID_ERRORS 10\n")])
    text = "\n".join(m.value for m in at.markdown)
    assert not at.exception and "Disagrees" in text and "M010\\_Pack\\_Errors" in text
    assert "**1** firmware IDs" in text and any("a.h:1 CAN_ID_ERRORS = 10" in c.value for c in at.code)


def test_panel_clean_file_without_firmware():
    pytest.importorskip("streamlit")
    at = _panel([("EV.dbc", b'BO_ 5 M005_A: 1 TB\n SG_ A : 0|8@1+ (1,0) [0|255] "" X\n')])
    assert not at.exception and at.success and "only the DBC files" in at.info[0].value
