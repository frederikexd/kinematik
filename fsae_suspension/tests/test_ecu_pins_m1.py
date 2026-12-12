# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""MoTeC M1 pin check on synthetic Wiring Summaries laid out as the M1 Tune manual describes them (no team file)."""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from suspension import ecu_pins_m1 as m1  # noqa: E402

# Pin, type, name, abbreviation: the columns M1 Tune User Manual section 11.11 lists.
_SUMMARY_ROWS = [["Pin", "Type", "Name", "Abbreviation"],
                 ["A19", "Injector Peak Hold", "Fuel Injector Primary 1", "Inj Pri 1"],
                 ["A03", "Low Side Ignition", "Ignition Output 1", "Ign 1"],
                 ["A18", "Half Bridge Output", "Fuel Pump", "Fuel Pump"],
                 ["A31", "Half Bridge Output", "Coolant Fan", "Fan"],
                 ["B01", "Universal Digital Input", "Engine Speed Sensor", "Eng Spd"]]

_HARNESS = [["ID", "From", "To", "Signal"],
            ["W1", "ECU A19", "INJ1.1", "Injector 1"],
            ["W2", "ECU A03", "COIL1.2", "Ignition 1"],
            ["W3", "ECU A18", "K3 - Fuel Pump.85", "Fuel pump relay"],
            ["W4", "ECU A31", "K5 - Fan.85", "Fan relay"],
            ["W5", "ECU B01", "CRANK.2", "Crank sensor engine speed"],
            ["W6", "ECU A26", "FB.F1", "Battery positive"],
            ["W7", "ECU A10", "GND.1", "Ground"]]


def _csv(rows):
    return "\n".join(",".join(r) for r in rows).encode()


def test_csv_summary_reads_type_name_and_abbreviation():
    pins = m1.read_wiring_summary("summary.csv", _csv(_SUMMARY_ROWS))
    assert pins[("A", 19)] == m1.M1Pin("Injector Peak Hold", "Fuel Injector Primary 1", "Inj Pri 1")
    assert set(pins) == {("A", 19), ("A", 3), ("A", 18), ("A", 31), ("B", 1)}


def test_text_summary_split_on_tabs_or_wide_spaces():
    text = ("Package Wiring\n"
            "A19\tInjector Peak Hold\tFuel Injector Primary 1\tInj Pri 1\n"
            "A 3   Low Side Ignition   Ignition Output 1   Ign 1\n"
            "A 5V sensor supply line is not a pin\n")
    pins = m1.read_wiring_summary("summary.txt", text.encode())
    assert pins[("A", 19)].abbreviation == "Inj Pri 1"
    assert pins[("A", 3)] == m1.M1Pin("Low Side Ignition", "Ignition Output 1", "Ign 1")
    assert ("A", 5) not in pins


def test_html_summary_reads_table_cells():
    html = ("<table><tr><th>Pin</th><th>Type</th><th>Name</th></tr>"
            "<tr><td>A18</td><td>Half Bridge Output</td><td><b>Fuel Pump</b></td></tr></table>")
    assert m1.read_wiring_summary("wiring.html", html.encode()) == {("A", 18): m1.M1Pin("Half Bridge Output",
                                                                                         "Fuel Pump")}


def test_a_file_with_no_pins_is_refused():
    with pytest.raises(ValueError, match="no M1 connector pins"):
        m1.read_wiring_summary("notes.txt", b"Fuel map notes\nnothing here\n")


def test_harness_needs_an_ecu_prefix_for_a_pin():
    rows = [["ECU_A.12", "x"], ["M150 C07", "y"], ["ECU-B-3", "z"], ["CRANK A1", "not the ECU"],
            ["ECU Battery", "no pin"], ["ECU CAN 1", "no pin"]]
    assert set(m1.harness_pins(rows)) == {("A", 12), ("C", 7), ("B", 3)}


def test_matching_harness_gives_no_problem_and_skips_supplies():
    rep = m1.check(m1.read_wiring_summary("s.csv", _csv(_SUMMARY_ROWS)), m1.harness_pins(_HARNESS))
    assert rep.problems == []
    assert len([f for f in rep.findings if f.level == "ok"]) == 5


def test_output_moved_to_another_pin_is_caught_both_ways():
    """The fan wired to A32 while the package puts it on A31: one pin unwired, one wired to nothing."""
    harness = [r if r[0] != "W4" else ["W4", "ECU A32", "K5 - Fan.85", "Fan relay"] for r in _HARNESS]
    rep = m1.check(m1.read_wiring_summary("s.csv", _csv(_SUMMARY_ROWS)), m1.harness_pins(harness))
    levels = {(f.pin, f.level) for f in rep.problems}
    assert levels == {(("A", 31), "not wired"), (("A", 32), "check")}
    assert "A31 Half Bridge Output for 'Coolant Fan (Fan)'" in next(f.message for f in rep.problems
                                                                     if f.pin == ("A", 31))


def test_name_that_disagrees_with_the_harness_is_a_check():
    harness = [r if r[0] != "W3" else ["W3", "ECU A18", "K7 - Spare.85", "Spare output relay"] for r in _HARNESS]
    rep = m1.check(m1.read_wiring_summary("s.csv", _csv(_SUMMARY_ROWS)), m1.harness_pins(harness))
    (f,) = rep.problems
    assert f.level == "check" and f.pin == ("A", 18) and "share no word" in f.message


def test_run_adds_relay_chains_hashes_and_report(tmp_path):
    harness = _HARNESS + [["W8", "K1 - ECU Power.87", "S12", ""], ["W9", "S12", "K2 - Injectors.86", ""],
                          ["W10", "K2 - Injectors.87", "S13", ""], ["W11", "S13", "K5 - Fan.86", ""]]
    rep = m1.run(("s.csv", _csv(_SUMMARY_ROWS)), [("h.csv", _csv(harness))])
    assert any("K5 (Fan) coil 86 is fed from K2" in f.message for f in rep.problems)
    assert [n for n, _ in rep.inputs] == ["s.csv", "h.csv"]
    text = m1.format_report(rep)
    assert text.startswith("ECU pin check (MoTeC M1 Wiring Summary)")
    assert "not yet tested on a real Wiring Summary" in text


def test_command_line_exit_codes(tmp_path, capsys):
    s, h = tmp_path / "s.csv", tmp_path / "h.csv"
    s.write_bytes(_csv(_SUMMARY_ROWS))
    h.write_bytes(_csv(_HARNESS))
    assert m1.main([str(s), str(h)]) == 0
    h.write_bytes(_csv(_HARNESS[:-3]))                    # B01 left unwired
    assert m1.main([str(s), str(h)]) == 1
    assert m1.main([str(s)]) == 2
    assert "usage" in capsys.readouterr().out


def test_panel_asks_for_files_before_checking():
    pytest.importorskip("streamlit")
    from streamlit.testing.v1 import AppTest
    root = str(Path(__file__).resolve().parents[1])
    at = AppTest.from_string(f"import sys\nsys.path.insert(0, {root!r})\nfrom ui import ecu_pins\n"
                             f"ecu_pins.render_m1()\n")
    at.run()
    assert not at.exception and any("Add at least one wiring table" in i.value for i in at.info)


# A few rows re-typed in the layout of MoTeC's M1 GPR Package datasheet (part 23072): a page header, a section per
# ECU, a row whose full name wraps onto the next lines, and pins with no example use.
_DATASHEET = """DATASHEET PART 23072
EXAMPLE GPR M150 PINOUT - COYOTE V8
M150 Connector D - 26 way
Pin Designation Full Name OE Pin Function Description
D01 UDIG1 Universal Digital Input 1 Engine Speed Sensor
D02 UDIG2 Universal Digital Input 2
D03 AT1 Analogue Temperature
Input 1
1k Pull up to SEN_5V_A Inlet Manifold Temperature Sensor
D07 KNOCK1 Knock Input 1 Knock Sensor 1
D13 KNOCK2 Knock Input 2 Knock Sensor 1
D23 ETH_TX+ Ethernet Transmit+ Ethernet Green/White
EXAMPLE GPR M130 4 CYLINDER GENERIC PINOUT
M130 Connector A - 34 way
Pin Designation Full Name Example Use
A23 INJ_LS1 Low Side Injector 1 Fuel Pump Output
A26 BAT_POS Battery Positive ECU Battery Voltage
A33 OUT_HB5 Half Bridge Output 5 Tachometer
Output
"""


def test_datasheet_sections_read_example_uses_and_join_wrapped_rows():
    secs = m1.datasheet_sections(_DATASHEET)
    m150, m130 = secs["EXAMPLE GPR M150 PINOUT - COYOTE V8"], secs["EXAMPLE GPR M130 4 CYLINDER GENERIC PINOUT"]
    assert m150[("D", 3)] == m1.M1Pin("Analogue Temperature Input 1", "Inlet Manifold Temperature Sensor", "AT1")
    assert ("D", 2) not in m150 and ("D", 23) not in m150          # no example use; a network pin
    assert m130 == {("A", 23): m1.M1Pin("Low Side Injector 1", "Fuel Pump Output", "INJ_LS1"),
                    ("A", 33): m1.M1Pin("Half Bridge Output 5", "Tachometer Output", "OUT_HB5")}


def test_datasheet_with_several_pinouts_needs_a_section():
    with pytest.raises(ValueError, match="choose one of the datasheet's 2 example pinouts"):
        m1.read_wiring_summary("gpr.txt", _DATASHEET.encode())
    with pytest.raises(ValueError, match="no example pinout matches 'M190'"):
        m1.read_wiring_summary("gpr.txt", _DATASHEET.encode(), section="M190")
    assert set(m1.read_wiring_summary("gpr.txt", _DATASHEET.encode(), section="m130")) == {("A", 23), ("A", 33)}


def test_two_pins_with_one_name_are_a_check():
    """MoTeC's own M150 example names both knock inputs 'Knock Sensor 1'."""
    rep = m1.check(m1.read_wiring_summary("gpr.txt", _DATASHEET.encode(), section="M150"), {})
    (dup,) = [f for f in rep.problems if "share the name" in f.message]
    assert dup.message.startswith("D07 (KNOCK1), D13 (KNOCK2) share the name 'Knock Sensor 1'")


def test_datasheet_pdf_is_read(tmp_path):
    pytest.importorskip("pypdf")
    canvas = pytest.importorskip("reportlab.pdfgen.canvas")
    path = tmp_path / "gpr.pdf"
    c = canvas.Canvas(str(path))
    for i, line in enumerate(_DATASHEET.splitlines()):
        c.drawString(40, 800 - 14 * i, line)
    c.save()
    pins = m1.read_wiring_summary("gpr.pdf", path.read_bytes(), section="M130")
    assert pins[("A", 23)].name == "Fuel Pump Output"


def test_command_line_section(tmp_path, capsys):
    s, h = tmp_path / "gpr.txt", tmp_path / "h.csv"
    s.write_text(_DATASHEET)
    h.write_bytes(_csv([["ID", "From", "To"], ["W1", "ECU A23", "K3 - Fuel Pump.85"],
                        ["W2", "ECU A33", "TACHO.1"]]))
    assert m1.main(["--section", "M130", str(s), str(h)]) == 0
    assert m1.main([str(s), str(h), "--section"]) == 2


def test_pin_column_table_is_read_and_audited_without_a_summary():
    """A harness kept as one row per ECU pin: wired pins come from the pin column, collisions are reported."""
    table = [["Pin Number", "Designation", "Function", "Sensor Pin Number", "ENGINE BulkHead Position",
              "Description"],
             ["A19", "INJ_PH1", "Injector 1", "1 - INJ1", "26", "Injector 1"],
             ["A26", "BAT_POS", "Battery +12V", "2 - INJ1", "26", "Injector 1 feed"],
             ["B12", "BAT_BAK", "NOT USED", "", "", ""]]
    rep = m1.run(None, [("loom.csv", _csv(table))])
    assert set(rep.wired) == {("A", 19), ("A", 26)} and rep.inputs[0][0] == "loom.csv"
    (f,) = rep.problems
    assert f.message.startswith("bulkhead position used by more than one circuit: 26:")
    assert "none given (wiring tables audited alone)" in m1.format_report(rep)
