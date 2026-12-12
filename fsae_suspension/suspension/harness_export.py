# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""
Checks on a harness tool's wire list: the 'All' sheet harness.design exports (ID, Color, Part Number, Gauge, From,
From Contact, To, To Contact, Twisted With, Ident, Net, Length), with ends written 'Bulk Head C.5', 'Injector
1:C4.2' (two connectors sharing a name, told apart by their C-number), 'T1' (a terminal) or 'S1' (a splice).

Each check reads only what the export states, and each finding is a prompt to look, not proof of a fault:

  * gauge outside the contact's rated range, when the drawing's parts list (PDF) gives the range ('Crimp, Female,
    24–20 AWG');
  * a wire with a length of zero or none;
  * two connectors sharing one name;
  * a differential pair (CAN H / CAN L, ..._HI / ..._LO, ...+ / ...-) not marked as twisted;
  * a gauge change across mated connectors: two connectors with the same cavities whose named nets match cavity by
    cavity (a bulkhead pair), where one cavity's wire is a different gauge on each side.
"""
from __future__ import annotations

import re
import sys
from dataclasses import dataclass
from pathlib import Path

from suspension.ecu_pins import Finding, table_rows


@dataclass
class Wire:
    """One wire of the export (lengths in inches, as harness.design writes them)."""
    id: str
    gauge: int | None       # AWG
    ends: list[tuple[str, str]]   # (end as written, contact part number or '')
    twisted_with: str
    net: str
    length_in: float | None


@dataclass
class End:
    """A wire end: connector name, its C-number when the export adds one, and the cavity (unitless)."""
    name: str
    cid: str
    cavity: str


_END = re.compile(r"^(?P<name>.+?)(?::(?P<cid>C\d+))?\.(?P<cav>[0-9A-Za-z]+)$")
_AWG = re.compile(r"(\d{1,2})\s*AWG", re.I)
_RANGE = re.compile(r"^(\S+)\s.*?(\d{1,2})\s*[–-]\s*(\d{1,2})\s*AWG", re.I)


def parse_end(text: str) -> End | None:
    """'Injector 1:C4.2' -> End('Injector 1', 'C4', '2'); a terminal or splice ('T1', 'S2') -> None (unitless)."""
    m = _END.match(text.strip())
    return End(m.group("name").strip(), m.group("cid") or "", m.group("cav")) if m else None


def _num(x) -> float | None:
    try:
        return float(x)
    except (TypeError, ValueError):
        return None


def read_wires(rows) -> list[Wire]:
    """The wires under the first header row that has From, To and Gauge columns, up to the next header (unitless)."""
    wires: list[Wire] = []
    col: dict[str, int] | None = None
    for raw in rows:
        cells = [" ".join(str(c).split()) if c is not None else "" for c in raw]
        low = [c.lower() for c in cells]
        if {"from", "to"} <= set(low):
            if col is not None:
                break
            col = {k: low.index(k) for k in low if k}
            continue
        if col is None:
            continue
        if any(c.lower() == "cavity" for c in cells[:1]):
            break

        def get(*names: str) -> str:
            for n in names:
                i = col.get(n)
                if i is not None and i < len(cells):
                    return cells[i]
            return ""

        if not get("from") and not get("to"):
            continue
        g = _AWG.search(get("gauge"))
        wires.append(Wire(get("id"), int(g.group(1)) if g else None,
                          [(get("from"), get("from contact")), (get("to"), get("to contact"))],
                          get("twisted with"), get("net"), _num(get("length (in)", "length"))))
    return wires


def contact_ranges(text: str) -> dict[str, tuple[int, int]]:
    """Part number -> (smallest, largest wire) in AWG from a parts list's lines ('... 24–20 AWG ...').

    Returned as (min AWG number, max AWG number): 24–20 AWG gives (20, 24).
    """
    out: dict[str, tuple[int, int]] = {}
    for line in text.splitlines():
        m = _RANGE.match(line.strip())
        if m:
            a, b = int(m.group(2)), int(m.group(3))
            out.setdefault(m.group(1), (min(a, b), max(a, b)))
    return out


def gauge_vs_contact(wires: list[Wire], ranges: dict[str, tuple[int, int]]) -> list[Finding]:
    """A wire whose gauge lies outside a contact's rated range at either end (unitless)."""
    out = []
    for w in wires:
        for end, contact in w.ends:
            r = ranges.get(contact)
            if w.gauge is not None and r and not r[0] <= w.gauge <= r[1]:
                out.append(Finding("mismatch", None,
                                   f"{w.id}: {w.gauge} AWG wire at {end} on contact {contact}, rated "
                                   f"{r[1]}–{r[0]} AWG: it cannot be crimped as drawn."))
    return out


def lengths(wires: list[Wire]) -> list[Finding]:
    """A wire with a length of zero or none (unitless)."""
    return [Finding("check", None, f"{w.id} ({w.ends[0][0]} to {w.ends[1][0]}) has "
                    f"{'no length' if w.length_in is None else 'a length of 0'}: a wire needs a length to be cut, "
                    f"and a parts list total that includes it is short.")
            for w in wires if not w.length_in]


def shared_names(wires: list[Wire]) -> list[Finding]:
    """Two or more connectors sharing one name, told apart only by the export's C-number (unitless)."""
    ids: dict[str, dict[str, set[str]]] = {}
    for w in wires:
        for end, _ in w.ends:
            e = parse_end(end)
            if e and e.cid:
                ids.setdefault(e.name, {}).setdefault(e.cid, set()).add(w.net)
    out = []
    for name, cids in sorted(ids.items()):
        if len(cids) > 1:
            parts = "; ".join(f"{c} carries {', '.join(sorted(n for n in nets if n)) or 'unnamed nets'}"
                              for c, nets in sorted(cids.items(), key=lambda kv: int(kv[0][1:])))
            out.append(Finding("check", None,
                               f"{len(cids)} connectors are named '{name}' ({parts}). Anyone working from the drawing "
                               f"or a sheet name can swap them; give each its own name."))
    return out


#: Supply nets come in + and - too, but a battery feed and its return are not a differential pair.
_SUPPLY = re.compile(r"^(?:BAT|BATT|BATTERY|VBAT|PWR|POWER|SUPPLY|SPA|\d+(?:\.\d+)?V)$")


def _pair_key(net: str) -> tuple[str, str] | None:
    """('CAN', '+') for 'Can H', ('ETH_TX', '-') for 'ETH_TX-'; None for anything else, supplies included."""
    n = " ".join(net.upper().split())
    m = (re.match(r"^(.*\S)[ _-](H|L)$", n) or re.match(r"^(.*\S?)[ _-]?(HI|LO|HIGH|LOW)$", n)
         or re.match(r"^(.*\S)\s*([+-])$", n))
    if not m or not m.group(1):
        return None
    base = m.group(1).rstrip(" _-")
    if _SUPPLY.match(base):
        return None
    return base, "+" if m.group(2) in ("H", "HI", "HIGH", "+") else "-"


def untwisted_pairs(wires: list[Wire]) -> list[Finding]:
    """A differential pair (both sides present, e.g. CAN H and CAN L) with neither wire marked twisted (unitless)."""
    sides: dict[str, dict[str, list[Wire]]] = {}
    for w in wires:
        k = _pair_key(w.net) if w.net else None
        if k:
            sides.setdefault(k[0], {}).setdefault(k[1], []).append(w)
    out = []
    for base, s in sorted(sides.items()):
        if {"+", "-"} <= set(s):
            pair = s["+"] + s["-"]
            if not any(w.twisted_with for w in pair):
                out.append(Finding("check", None,
                                   f"{', '.join(w.id for w in pair)} ({', '.join(sorted({w.net for w in pair}))}) form "
                                   f"a differential pair but 'Twisted With' is empty: whoever builds from the wire "
                                   f"list will not twist them."))
    return out


def gauge_across_mates(wires: list[Wire]) -> list[Finding]:
    """A gauge change at a mated pair of connectors: same cavities, named nets matching cavity by cavity (unitless)."""
    conn: dict[str, dict[str, Wire]] = {}
    for w in wires:
        for end, _ in w.ends:
            e = parse_end(end)
            if e:
                conn.setdefault(end.rsplit(".", 1)[0], {})[e.cavity] = w
    names = sorted(conn)
    out = []
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            ca, cb = conn[a], conn[b]
            if set(ca) != set(cb):
                continue
            named = [c for c in ca if ca[c].net and cb[c].net]
            if len(named) < 3 or any(ca[c].net != cb[c].net for c in named):
                continue
            for c in sorted(ca, key=lambda x: (len(x), x)):
                wa, wb = ca[c], cb[c]
                if wa is not wb and wa.gauge and wb.gauge and wa.gauge != wb.gauge:
                    out.append(Finding("check", None,
                                       f"{a}.{c} ({wa.id}, {wa.gauge} AWG) and {b}.{c} ({wb.id}, {wb.gauge} AWG) look "
                                       f"like the two halves of one mated connector, but the wire changes gauge "
                                       f"there: the thinner wire sets the current the circuit can carry."))
    return out


def check(wires: list[Wire], ranges: dict[str, tuple[int, int]] | None = None) -> list[Finding]:
    """Every check above on one export (unitless)."""
    return (gauge_vs_contact(wires, ranges or {}) + lengths(wires) + shared_names(wires) + untwisted_pairs(wires)
            + gauge_across_mates(wires))


def main(argv: list[str] | None = None) -> int:
    """Command line: python -m suspension.harness_export WIRES.xlsx [DRAWING.pdf]; exit 1 on a finding (unitless)."""
    args = sys.argv[1:] if argv is None else argv
    if not args or len(args) > 2:
        print("usage: python -m suspension.harness_export WIRING_TABLE.(xlsx|csv) [DRAWING_WITH_PARTS_LIST.pdf]")
        return 2
    wires = read_wires(table_rows(Path(args[0]).name, Path(args[0]).read_bytes()))
    ranges: dict[str, tuple[int, int]] = {}
    if len(args) == 2:
        from suspension.ecu_pins_m1 import pdf_text
        ranges = contact_ranges(pdf_text(Path(args[1]).read_bytes()))
    findings = check(wires, ranges)
    print(f"{len(wires)} wires read; contact ratings for {len(ranges)} part numbers"
          + ("" if ranges else " (add the drawing PDF to check gauge against contacts)"))
    for f in findings:
        print(f"[{f.level}] {f.message}")
    if not findings:
        print("No finding.")
    return 1 if findings else 0


if __name__ == "__main__":
    raise SystemExit(main())
