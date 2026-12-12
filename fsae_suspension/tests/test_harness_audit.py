# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""Harness audit on a synthetic pin-column table: an ECU pin per row, branch rows under a supply, other looms."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from suspension import harness_audit as ha  # noqa: E402

_HEAD = ["Pin Number", "Designation", "Full Name", "Function", "Wire Gauge", "Sensor Pin Number",
         "ENGINE BulkHead Position", "Description"]
_TABLE = [_HEAD,
          ["A02", "SEN_5V0_A", "Sensor 5.0V A", "Pedal +5V", "20", "1 - PEDAL", "", "Pedal supply"],
          ["", "", "", "Oil pressure +5V", "20", "1 - OILP", "", "Oil pressure supply"],
          ["", "", "", "Throttle +5V", "20", "1 - TPS", "2", "Throttle supply"],
          ["A19", "INJ_PH1", "Peak Hold Injector 1", "Injector 1", "18", "1 - INJ1", "26", "Injector 1"],
          ["A26", "BAT_POS", "Battery Positive", "Battery +12V", "18", "2 - INJ1", "27", "Injector 1 feed"],
          ["", "", "", "Battery +12V", "18", "", "2", "Throttle feed"],
          ["B05", "AT3", "Analogue Temperature Input 3", "1k Pullup to SEN_5V_A", "20", "1 - OILP", "",
           "Oil temperature"],
          ["B12", "BAT_BAK", "Battery Backup", "NOT USED", "", "", "", ""],
          ["X1", "Alt Loom", "Alternator", "Alternator light", "20", "1-DTM4", "", "To dash"],
          ["", "Front Loom", "OBD power", "", "18", "1-DTM4", "", "OBD"]]


def test_branch_rows_belong_to_the_pin_above_and_other_looms_stand_alone():
    rows = ha.read_pin_column_table(_TABLE)
    assert [r.ecu_pin for r in rows[:3]] == [("A", 2)] * 3
    assert rows[5].ecu_pin == ("A", 26) and rows[5].description == "Throttle feed"
    assert rows[8].ecu_pin is None and rows[8].circuit() == "X1: Alternator light"
    assert rows[9].ecu_pin is None and rows[9].label == "Front Loom"
    assert rows[6].circuit() == "B05 Oil temperature"                   # a pull-up note is not the use


def test_connector_pin_claimed_by_two_nets_is_reported():
    (dtm4, oilp) = ha.connector_collisions(ha.read_pin_column_table(_TABLE))
    assert oilp.message.startswith("connector 'OILP' has pins claimed by different circuits (pin 1: A02 Oil "
                                   "pressure +5V / B05 Oil temperature)")
    assert "pin 1: X1: Alternator light / Front Loom: OBD)" in dtm4.message


def test_branches_of_one_supply_never_collide():
    table = [_HEAD, ["A02", "SEN_5V0_A", "", "Pedal +5V", "20", "1 - SPLICE", "", ""],
             ["", "", "", "Throttle +5V", "20", "1 - SPLICE", "", ""]]
    assert ha.audit(table)[1] == []


def test_bulkhead_position_claimed_by_two_nets_is_reported():
    (f,) = ha.bulkhead_collisions(ha.read_pin_column_table(_TABLE))
    assert f.message.startswith("bulkhead position used by more than one circuit: 2: A02 Throttle +5V "
                                "(Throttle supply) / A26 Battery +12V (Throttle feed)")


def test_table_without_a_pin_column_header_is_not_read():
    assert ha.read_pin_column_table([["ID", "From", "To"], ["W1", "ECU A12", "K1.85"]]) == []


def test_command_line(tmp_path, capsys):
    bad, good = tmp_path / "bad.csv", tmp_path / "good.csv"
    bad.write_text("\n".join(",".join(r) for r in _TABLE))
    good.write_text("\n".join(",".join(r) for r in _TABLE[:4]))
    assert ha.main([str(bad)]) == 1
    assert ha.main([str(good)]) == 0
    assert "No connector pin or bulkhead position" in capsys.readouterr().out
    assert ha.main([]) == 2
