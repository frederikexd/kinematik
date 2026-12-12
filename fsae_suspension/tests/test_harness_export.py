# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""Wire-list checks on a synthetic export laid out like harness.design's 'All' sheet (no real harness used)."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from suspension import harness_export as hx  # noqa: E402

_HEAD = ["ID", "Color", "Part Number", "Gauge", "From", "From Contact", "To", "To Contact", "Twisted With", "Ident",
         "Net", "Length (in)"]
_ROWS = [_HEAD,
         ["W1", "Violet", "M22759", "22 AWG", "Logger.1", "PIN-M", "Display.2", "PIN-M", "", "", "Can H", 60],
         ["W2", "Brown", "M22759", "22 AWG", "Logger.2", "PIN-M", "Display.3", "PIN-M", "", "", "CAN L", 60],
         ["W3", "Red", "M22759", "22 AWG", "T1", "", "Panel A.1", "PIN-M", "", "", "BAT +", 40],
         ["W4", "Black", "M22759", "22 AWG", "T2", "", "Panel A.2", "PIN-M", "", "", "BAT -", 40],
         ["W5", "Orange", "M22759", "22 AWG", "Loom 1.1", "PIN-M", "Panel A.3", "PIN-M", "", "", "PUMP", 30],
         ["W6", "Red", "M22759", "22 AWG", "Panel B.1", "SKT-F", "S1", "", "", "", "BAT +", 0],
         ["W7", "Black", "M22759", "8 AWG", "Panel B.2", "SKT-F", "T3", "", "", "", "BAT -", 12],
         ["W8", "Orange", "M22759", "22 AWG", "Panel B.3", "SKT-F", "Pump:C4.1", "PIN-M", "", "", "PUMP", 20],
         ["W9", "Red", "M22759", "22 AWG", "S1", "", "Pump:C5.1", "PIN-M", "", "", "BAT +", 5],
         ["Cavity", "Destination", "ID"]]
_PARTS = "PIN-M Maker Crimp, Male, 24–22 AWG contact\nSKT-F Maker Crimp, Female, 24–20 AWG contact\n"


def test_reads_wires_and_stops_at_the_per_connector_sheets():
    wires = hx.read_wires(_ROWS)
    assert [w.id for w in wires] == [f"W{i}" for i in range(1, 10)]
    assert wires[6].gauge == 8 and wires[5].length_in == 0
    assert hx.parse_end("Pump:C4.1") == hx.End("Pump", "C4", "1") and hx.parse_end("S1") is None


def test_contact_ranges_from_a_parts_list():
    assert hx.contact_ranges(_PARTS) == {"PIN-M": (22, 24), "SKT-F": (20, 24)}


def test_each_check_on_the_synthetic_export():
    found = [f.message for f in hx.check(hx.read_wires(_ROWS), hx.contact_ranges(_PARTS))]
    assert any(m.startswith("W7: 8 AWG wire at Panel B.2 on contact SKT-F, rated 24–20 AWG") for m in found)
    assert any(m.startswith("W6 (Panel B.1 to S1) has a length of 0") for m in found)
    assert any(m.startswith("2 connectors are named 'Pump' (C4 carries PUMP; C5 carries BAT +)") for m in found)
    assert any(m.startswith("W1, W2 (CAN L, Can H) form a differential pair") for m in found)
    assert any(m.startswith("Panel A.2 (W4, 22 AWG) and Panel B.2 (W7, 8 AWG) look like the two halves") for m in found)
    assert len(found) == 5                          # BAT + and BAT - are a supply, not a differential pair


def test_twisted_pair_and_supply_nets_are_left_alone():
    rows = [_HEAD, ["W1", "", "", "22 AWG", "A.1", "", "B.1", "", "W2", "", "CAN_HI", 10],
            ["W2", "", "", "22 AWG", "A.2", "", "B.2", "", "W1", "", "CAN_LO", 10],
            ["W3", "", "", "18 AWG", "A.3", "", "B.3", "", "", "", "12V +", 10]]
    assert hx.check(hx.read_wires(rows)) == []


def test_command_line(tmp_path, capsys):
    path = tmp_path / "wires.csv"
    path.write_text("\n".join(",".join(str(c) for c in r) for r in _ROWS))
    assert hx.main([str(path)]) == 1
    assert "add the drawing PDF" in capsys.readouterr().out
    assert hx.main([]) == 2


def test_panel_asks_for_a_table_first():
    import pytest
    pytest.importorskip("streamlit")
    from streamlit.testing.v1 import AppTest
    root = str(Path(__file__).resolve().parents[1])
    at = AppTest.from_string(f"import sys\nsys.path.insert(0, {root!r})\nfrom ui import ecu_pins\n"
                             f"ecu_pins.render_harness_export()\n")
    at.run()
    assert not at.exception and any("Add a wiring table" in i.value for i in at.info)
