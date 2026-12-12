# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""
Harness table audit: connector pins and bulkhead positions that two different circuits claim.

Many teams keep the harness as one table with a row per ECU pin, its designation and function, then the wire, the
sensor connector pin ('1 - DTM6', '3 - Bosch Black') and a bulkhead position, with extra rows under a pin for every
branch of a spliced supply. This module reads that layout, where the ECU pin sits in its own column ('A12', or blank
on a branch row), and reports two kinds of collision:

  * a connector pin ('1' of 'Bosch Black') given to circuits from different ECU pins: either one physical pin carries
    two signals, or two connectors share a name, which a text export cannot tell apart;
  * a bulkhead position given to circuits from different ECU pins.

Branches of one ECU pin (a 5 V supply fanned out to several sensors) are one net, so they never collide with each
other. Rows of other looms (no ECU pin) count as their own circuit.
"""
from __future__ import annotations

import re
from dataclasses import dataclass

from suspension.ecu_pins import Finding

Pin = tuple[str, int]

_ECU_PIN = re.compile(r"^\s*([A-D])\s*0*(\d{1,2})\s*$", re.I)
_CONNECTOR_PIN = re.compile(r"^\s*(\d{1,3})\s*-\s*(\S.*?)\s*$")


@dataclass
class HarnessRow:
    """One row of a pin-column harness table (unitless): its ECU pin, or None on another loom's row."""
    ecu_pin: Pin | None
    label: str              # 'A12', or the loom name on a row with no ECU pin
    function: str
    description: str
    connector: tuple[str, str] | None     # ('bosch black', '1'): connector name, lower case, and its pin
    connector_text: str
    bulkhead: str

    def circuit(self) -> str:
        """'A19 Injector 1', or 'Inertia Switch: Feed from inertia switch' for another loom's row (unitless)."""
        note = re.match(r"\d+k Pull", self.function, re.I)         # a pull-up note says nothing about the use
        what = (self.description if note else self.function) or self.description
        head = f"{self.ecu_pin[0]}{self.ecu_pin[1]:02d}" if self.ecu_pin else self.label
        return f"{head} {what}".strip() if self.ecu_pin else f"{head}: {what}".strip(": ")


def _norm(cell) -> str:
    return " ".join(str(cell).split()) if cell is not None else ""


def _header_map(cells: list[str]) -> dict[str, int] | None:
    low = [c.lower() for c in cells]
    if not any(c.startswith("pin") for c in low) or not any(c in ("designation", "function", "description")
                                                            or c.startswith(("designation", "function"))
                                                            for c in low):
        return None
    col: dict[str, int] = {}
    for i, c in enumerate(low):
        if c.startswith("pin") and "pin" not in col:
            col["pin"] = i
        elif c.startswith("designation"):
            col["designation"] = i
        elif c.startswith("function"):
            col["function"] = i
        elif c.startswith("description"):
            col["description"] = i
        elif "bulkhead" in c:
            col["bulkhead"] = i
        elif ("sensor pin" in c or "cavity" in c or ("connector" in c and "pin" in c)) and "connector" not in col:
            col["connector"] = i
    return col


def read_pin_column_table(rows) -> list[HarnessRow]:
    """The harness rows of a table whose ECU pin sits in its own column; [] when it has no such header (unitless).

    A header row is one with a 'Pin' column and a 'Designation', 'Function' or 'Description' column. Under it, a row
    with an ECU pin ('A12') starts that pin; a row with the pin cell and designation cell both blank is a branch of
    the pin above; any other row (another loom, 'X1', 'SHIELD') stands on its own.
    """
    out: list[HarnessRow] = []
    col: dict[str, int] | None = None
    current: Pin | None = None
    for raw in rows:
        cells = [_norm(c) for c in raw]
        head = _header_map(cells)
        if head:
            col, current = head, None
            continue
        if col is None or not any(cells):
            continue

        def get(key: str) -> str:
            i = col.get(key)
            return cells[i] if i is not None and i < len(cells) else ""

        pin_cell, designation = get("pin"), get("designation")
        m = _ECU_PIN.match(pin_cell)
        if m:
            current = (m.group(1).upper(), int(m.group(2)))
            label = pin_cell
        elif not pin_cell and not designation:
            label = ""                               # a branch of the pin above (current stays)
        else:
            current, label = None, pin_cell or designation
        conn_text = get("connector")
        c = _CONNECTOR_PIN.match(conn_text)
        connector = (c.group(2).lower(), c.group(1)) if c else None
        if current and not label:
            label = f"{current[0]}{current[1]:02d}"
        out.append(HarnessRow(current, label, get("function"), get("description"), connector, conn_text,
                              get("bulkhead")))
    return out


def _distinct(rows: list[HarnessRow]) -> bool:
    """True when the rows are more than one net: different ECU pins, or another loom's row among them."""
    nets = {r.ecu_pin if r.ecu_pin else ("loom", r.circuit()) for r in rows}
    return len(nets) > 1


def connector_collisions(rows: list[HarnessRow]) -> list[Finding]:
    """One finding per connector name whose pins two different nets claim (unitless)."""
    by_pin: dict[tuple[str, str], list[HarnessRow]] = {}
    for r in rows:
        if r.connector:
            by_pin.setdefault(r.connector, []).append(r)
    by_conn: dict[str, list[str]] = {}
    shown: dict[str, str] = {}
    for (conn, pin), rs in sorted(by_pin.items(), key=lambda kv: (kv[0][0], int(kv[0][1]))):
        if _distinct(rs):
            by_conn.setdefault(conn, []).append(f"pin {pin}: " + " / ".join(r.circuit() for r in rs))
            shown.setdefault(conn, rs[0].connector_text.split("-", 1)[1].strip())
    return [Finding(
        "check", None,
        f"connector '{shown[conn]}' has pins claimed by different circuits ({'; '.join(lines)}). Either two "
        f"connectors share this name, which a text or Excel export cannot tell apart, or one pin carries two "
        f"signals. Give each connector a unique name, or fix the pin.") for conn, lines in by_conn.items()]


def bulkhead_collisions(rows: list[HarnessRow]) -> list[Finding]:
    """One finding listing every bulkhead position that two different nets claim (unitless)."""
    by_pos: dict[str, list[HarnessRow]] = {}
    for r in rows:
        if r.bulkhead and re.fullmatch(r"\d{1,3}", r.bulkhead):
            by_pos.setdefault(r.bulkhead, []).append(r)
    lines = [f"{pos}: " + " / ".join(f"{r.circuit()}" + (f" ({r.description})" if r.description
                                                         and r.description not in r.circuit() else "")
                                     for r in rs)
             for pos, rs in sorted(by_pos.items(), key=lambda kv: int(kv[0])) if _distinct(rs)]
    if not lines:
        return []
    return [Finding("check", None,
                    f"bulkhead position{'s' if len(lines) > 1 else ''} used by more than one circuit: "
                    f"{'; '.join(lines)}. Each position is one pin, so either two wires share it or a number was "
                    f"copied from another row.")]


def audit(rows) -> tuple[list[HarnessRow], list[Finding]]:
    """The pin-column rows of a table and every collision found in them (unitless)."""
    hrows = read_pin_column_table(rows)
    return hrows, bulkhead_collisions(hrows) + connector_collisions(hrows)


def main(argv: list[str] | None = None) -> int:
    """Command line: python -m suspension.harness_audit TABLE [TABLE ...]; exit 1 on a collision (unitless)."""
    import sys
    from pathlib import Path

    from suspension.ecu_pins import table_rows
    args = sys.argv[1:] if argv is None else argv
    if not args:
        print("usage: python -m suspension.harness_audit WIRING_TABLE.(xlsx|csv) [MORE_TABLES ...]")
        return 2
    found = 0
    for a in args:
        hrows, findings = audit(table_rows(Path(a).name, Path(a).read_bytes()))
        print(f"{Path(a).name}: {len(hrows)} rows read in the pin-column layout")
        for f in findings:
            print(f"  [{f.level}] {f.message}")
        found += len(findings)
    if not found:
        print("No connector pin or bulkhead position is claimed by two circuits.")
    return 1 if found else 0


if __name__ == "__main__":
    raise SystemExit(main())
