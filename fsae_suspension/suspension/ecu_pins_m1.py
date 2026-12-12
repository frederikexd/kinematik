# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""
ECU pin check for MoTeC M1 ECUs: the package's Wiring Summary against the harness wiring tables.

M1 Tune generates a Wiring Summary for the loaded package (Help » Package Wiring): "the pin number used for each
input and output, along with its type, name and abbreviation" (MoTeC, M1 Tune User Manual, section 11.11). That
summary is MoTeC's own statement of what the package expects on each pin, so this check needs no transcribed
pinout: it compares the summary with every ECU pin the wiring tables reference and reports where they disagree.
Package files (.m1pkg-archive) are not read.

Not yet tested on a real Wiring Summary: the parser is written from the manual's description, and accepts the
summary saved or copied as text, CSV, an Excel sheet, HTML or PDF. It also reads the example pinouts in MoTeC's
package datasheets (for example 'EXAMPLE GPR M130 4 CYLINDER GENERIC PINOUT' in the M1 GPR Package datasheet,
part 23072): each pin's designation, full name and example use, where a pin with an example use counts as allocated. Pins are M1 connector pins, a connector letter and a
number ('A12', 'B03', 'C-7'). Wiring tables name an ECU pin with an 'ECU' or 'M1xx' prefix: 'ECU A12', 'ECU_A.12',
'M150 C07', 'ECU-B-3'. A bare 'A12' is not read as an ECU pin, since connector cavities of other parts look the
same.
"""
from __future__ import annotations

import hashlib
import re
import sys
from dataclasses import dataclass
from pathlib import Path

from suspension import harness_audit
from suspension.ecu_pins import EcuPinReport, Finding, relay_chains, table_rows, wiring_label

Pin = tuple[str, int]

#: A whole cell, or the start of a text line, that is an M1 connector pin: 'A12', 'A 12', 'B-03', 'C.7'.
_PIN_CELL = re.compile(r"^\s*([A-D])\s*[-_. ]?\s*0*(\d{1,2})\s*$", re.I)
_PIN_LINE = re.compile(r"^\s*([A-D])\s*[-_. ]?\s*0*(\d{1,2})\b\s*(.*)$", re.I)
#: An ECU pin in a wiring table needs an ECU or M1 model prefix: 'ECU A12', 'ECU_A.12', 'M150 C07', 'ECU-B-3'.
_ECU_REF = re.compile(r"\b(?:ECU|M1\d{0,2})[\s_.:-]*(?:Conn(?:ector)?[\s_.:-]*)?([A-D])[\s_.:-]*0*(\d{1,2})\b", re.I)
#: Rows about supplies, grounds and networks. The Wiring Summary lists inputs and outputs, so these pins are
#: expected in the harness without a summary entry.
_SUPPLY = re.compile(r"\b(?:gnd|ground|0\s?v|bat(?:t(?:ery)?)?|5\s?v|6\.3\s?v|sensor\s+supply|supply|can|ethernet|eth"
                     r"|shield|screen)\b", re.I)


@dataclass
class M1Pin:
    """One Wiring Summary line: the pin's type, name and abbreviation as M1 Tune prints them (unitless)."""
    type: str
    name: str
    abbreviation: str = ""

    def label(self) -> str:
        """The name, with the abbreviation if it adds anything (unitless)."""
        extra = f" ({self.abbreviation})" if self.abbreviation and self.abbreviation != self.name else ""
        return f"{self.name}{extra}"


def pin_label(pin: Pin) -> str:
    """'A12' for ('A', 12) (unitless)."""
    return f"{pin[0]}{pin[1]:02d}"


def _from_cells(cells: list[str]) -> tuple[Pin, M1Pin] | None:
    for i, c in enumerate(cells):
        m = _PIN_CELL.match(c)
        if m:
            rest = [x for x in cells[i + 1:] if x]
            if not rest:
                return None
            if len(rest) == 1:
                return (m.group(1).upper(), int(m.group(2))), M1Pin("", rest[0])
            return (m.group(1).upper(), int(m.group(2))), M1Pin(rest[0], rest[1], rest[2] if len(rest) > 2 else "")
    return None


def _cells_of_line(line: str) -> list[str]:
    """A text line split into cells: on tabs, else on runs of two or more spaces (unitless)."""
    parts = line.split("\t") if "\t" in line else re.split(r"\s{2,}", line)
    return [p.strip() for p in parts if p.strip()]


#: Words every pin name or wiring row shares, so they prove nothing about which function is on a pin.
_GENERIC = {"output", "input", "sensor", "signal", "digital", "analog", "analogue", "out", "bank", "main",
            "voltage", "and", "the", "ecu"}


def _function_words(text: str) -> set[str]:
    return {w for w in re.findall(r"[a-z]+", text.lower()) if len(w) >= 3} - _GENERIC


def _shares(name: str, texts: list[str]) -> bool:
    """True when the name and the rows share a function word, one a prefix of the other ('inj', 'injector')."""
    mine, theirs = _function_words(name), set().union(*(_function_words(t) for t in texts))
    return any(a.startswith(b) or b.startswith(a) for a in mine for b in theirs)


# MoTeC datasheet example pinouts: 'A19 INJ_PH1 Peak Hold Injector 1 Fuel Cylinder 1 Output', a section per ECU.
_DS_SECTION = re.compile(r"^EXAMPLE\b.*\bPINOUT\b", re.I)
_DS_SKIP = re.compile(r"^(?:DATASHEET\b|©|M1\d0 Connector\b|Mating Connector\b|Pin Designation\b)", re.I)
_DS_ROW = re.compile(r"^([A-D])(\d{2})\s+([A-Z][A-Z0-9_+\-]*)\s+(.*)$")
_FULL_NAME = re.compile(
    r"^(Peak Hold Injector \d+|Low Side Injector \d+|Low Side Ignition \d+|Half Bridge Output \d+|"
    r"Universal Digital Input \d+|Digital Input \d+|Analogue Voltage Input \d+|Analogue Temperature Input \d+|"
    r"Knock Input \d+|Lambda Narrow Input \d+|Battery Negative|Battery Positive|Battery Backup|"
    r"Sensor [\d.]+V(?: [A-C])?|CAN Bus \d (?:High|Low)|LIN Bus|RS232 (?:Receive|Transmit)|"
    r"Ethernet (?:Transmit|Receive)[+-])\s*(.*)$")
_PULLUP = re.compile(r"^\d+k Pull up to \S+\s*", re.I)
#: Supplies, grounds and networks: their 'use' column holds wire colours or a supply name, not a package function.
_NOT_A_FUNCTION = re.compile(r"^(?:BAT_|SEN_|CAN|ETH_|LIN\b|RS232)", re.I)


def datasheet_sections(text: str) -> dict[str, dict[Pin, M1Pin]]:
    """The example pinouts of a MoTeC package datasheet, per section title: the pins given an example use (unitless).

    Each pin becomes M1Pin(full name, example use, designation). A row that wraps onto the next lines is joined;
    page headers are skipped. Pins with no example use, and supply, ground and network pins, are left out.
    """
    sections: dict[str, dict[Pin, M1Pin]] = {}
    title, rows, joinable = None, [], False
    for raw in text.splitlines():
        line = " ".join(raw.split())
        if not line:
            continue
        if _DS_SECTION.match(line):
            title, rows, joinable = line, [], False
            sections[title] = {}
            continue
        if title is None:
            continue
        if _DS_SKIP.match(line):
            joinable = False
            continue
        m = _DS_ROW.match(line)
        if m:
            rows.append([(m.group(1).upper(), int(m.group(2))), m.group(3), m.group(4)])
            joinable = True
        elif joinable:
            rows[-1][2] += " " + line
        sections[title] = _datasheet_pins(rows)
    return sections


def _datasheet_pins(rows) -> dict[Pin, M1Pin]:
    out: dict[Pin, M1Pin] = {}
    for pin, designation, rest in rows:
        m = _FULL_NAME.match(rest)
        full, use = (m.group(1), m.group(2)) if m else ("", rest)
        use = _PULLUP.sub("", use).strip()
        if use and not _NOT_A_FUNCTION.match(designation):
            out.setdefault(pin, M1Pin(full, use, designation))
    return out


def pdf_text(data: bytes) -> str:
    """The text of every page of a PDF, page by page (pypdf; unitless)."""
    import io

    from pypdf import PdfReader
    return "\n".join(p.extract_text() or "" for p in PdfReader(io.BytesIO(data)).pages)


def _pick(sections: dict[str, dict[Pin, M1Pin]], section: str | None) -> dict[Pin, M1Pin]:
    names = list(sections)
    if section:
        names = [n for n in names if section.lower() in n.lower()]
    if len(names) != 1:
        listed = "; ".join(sections)
        raise ValueError(f"choose one of the datasheet's {len(sections)} example pinouts: {listed}" if len(names) > 1
                         else f"no example pinout matches '{section}': {listed}")
    if not sections[names[0]]:
        raise ValueError(f"'{names[0]}' gives no pin an example use")
    return sections[names[0]]


def _html_rows(text: str) -> list[list[str]]:
    rows = []
    for tr in re.findall(r"<tr\b.*?</tr>", text, re.I | re.S):
        cells = re.findall(r"<t[dh]\b[^>]*>(.*?)</t[dh]>", tr, re.I | re.S)
        rows.append([re.sub(r"\s+", " ", re.sub(r"<[^>]+>", " ", c)).strip() for c in cells])
    return rows


def read_wiring_summary(name: str, data: bytes, section: str | None = None) -> dict[Pin, M1Pin]:
    """Every pin of an M1 Wiring Summary (text, CSV, Excel, HTML or PDF): {('A', 12): M1Pin(...)} (unitless).

    A row counts when one of its cells is a connector pin and at least a name follows it. With two or more cells
    after the pin they are read as type, name, abbreviation, the column order the manual gives. A MoTeC datasheet's
    example pinouts are read instead when the file has them; `section` picks one by part of its title when there
    are several. Raises ValueError when no pin is found, so a wrong file is not mistaken for a package with nothing
    wired.
    """
    low = name.lower()
    if low.endswith((".xlsx", ".xlsm", ".csv")):
        rows = [[str(c).strip() if c is not None else "" for c in r] for r in table_rows(name, data)]
    else:
        text = pdf_text(data) if low.endswith(".pdf") else data.decode("utf-8-sig", errors="replace")
        sections = datasheet_sections(text)
        if sections:
            return _pick(sections, section)
        if low.endswith((".htm", ".html")) or re.search(r"<tr\b", text, re.I):
            rows = _html_rows(text)
        else:
            rows = []
            for line in text.splitlines():
                m = _PIN_LINE.match(line)
                if m:
                    rows.append([f"{m.group(1)}{m.group(2)}", *_cells_of_line(m.group(3))])
    found: dict[Pin, M1Pin] = {}
    for r in rows:
        hit = _from_cells(r)
        if hit:
            found.setdefault(*hit)
    if not found:
        raise ValueError("no M1 connector pins found: is this a Wiring Summary (Help » Package Wiring)?")
    return found


def harness_pins(rows) -> dict[Pin, list[str]]:
    """Every M1 ECU pin a wiring table references, with the text of the rows that mention it (unitless)."""
    found: dict[Pin, list[str]] = {}
    for row in rows:
        text = " | ".join(str(c) for c in row if c not in (None, ""))
        pins = {(m.group(1).upper(), int(m.group(2))) for m in _ECU_REF.finditer(text)}
        for pin in sorted(pins):
            found.setdefault(pin, []).append(text)
    return found


def check(summary: dict[Pin, M1Pin], wired: dict[Pin, list[str]]) -> EcuPinReport:
    """Compare the Wiring Summary with the wiring tables; one finding per pin that disagrees (unitless)."""
    rep = EcuPinReport({pin_label(p): s.label() for p, s in summary.items()}, wired)
    for pin, s in sorted(summary.items()):
        where = f"{pin_label(pin)} {s.type}".strip()
        if pin not in wired:
            rep.findings.append(Finding(
                "not wired", pin,
                f"the package uses {where} for '{s.label()}', but no wiring table wires that pin: a missing wire, "
                f"or a channel the package allocates but the car doesn't use?"))
        elif _shares(f"{s.name} {s.abbreviation}", wired[pin]):
            rep.findings.append(Finding("ok", pin, f"{where} '{s.label()}' matches the wiring table"))
        else:
            rep.findings.append(Finding(
                "check", pin,
                f"the package puts '{s.label()}' on {where}, but the wiring table rows for that pin share no word "
                f"with it: {wiring_label(wired[pin])}"))
    by_name: dict[str, list[Pin]] = {}
    for pin, s in sorted(summary.items()):
        by_name.setdefault(" ".join(s.name.lower().split()), []).append(pin)
    for pins in by_name.values():
        if len(pins) > 1:
            listed = ", ".join(f"{pin_label(p)} ({summary[p].abbreviation or summary[p].type})" for p in pins)
            rep.findings.append(Finding(
                "check", pins[0],
                f"{listed} share the name '{summary[pins[0]].name}': normal for one function on several pins "
                f"(a motor driven by two half bridges), otherwise a copied name left unchanged?"))
    for pin, texts in sorted(wired.items()):
        if pin in summary or any(_SUPPLY.search(t) for t in texts):
            continue
        rep.findings.append(Finding(
            "check", pin,
            f"the wiring tables wire {pin_label(pin)} ({wiring_label(texts)}), but the package's pin list has "
            f"nothing on that pin: a wire on the wrong pin, or a function the package never allocated?"))
    return rep


CAVEAT = ("Only each pin's name in the package's pin list was compared with the wiring tables. A match means the "
          "package and the harness agree on where each function is wired, not that the outputs behave correctly. "
          "Supply, ground, CAN and Ethernet pins are not in the pin list and are not checked. The Wiring Summary "
          "reader is written from MoTeC's M1 Tune manual and not yet tested on a real Wiring Summary; the datasheet "
          "reader was tested on MoTeC's M1 GPR Package datasheet (part 23072).")
CONFIRM = ("Then, in M1 Tune, test each output from the package's diagnostics with the car on the bench: a name in "
           "the summary does not prove the physical wiring; switching the output does.")


def format_report(rep: EcuPinReport) -> str:
    """The check as plain text (unitless)."""
    out = ["ECU pin check (MoTeC M1 Wiring Summary)" + (f", KinematiK {rep.version}" if rep.version else ""), ""]
    if rep.inputs:
        out.append("Inputs (SHA-256):")
        out += [f"  {name}  {digest}" for name, digest in rep.inputs]
        out.append("")
    out.append(f"Pins in the package's pin list: {len(rep.names) or 'none given (wiring tables audited alone)'}")
    out.append(f"ECU pins referenced by the wiring tables: {len(rep.wired)}")
    out.append("")
    out += [f"[{f.level}] {f.message}" for f in rep.findings]
    if not rep.problems:
        out.append("No disagreement between the pin list and the wiring tables, and no collision in the tables.")
    out += ["", CONFIRM, "", CAVEAT]
    return "\n".join(out)


def table_pins(rows) -> tuple[dict[Pin, list[str]], list[Finding]]:
    """The ECU pins a wiring table wires, and its harness collisions (unitless).

    A table with the ECU pin in its own column (pin, designation, function... and branch rows under a pin) is read
    by suspension.harness_audit, which also reports connector pins and bulkhead positions two circuits claim; any
    other table is searched for 'ECU A12'-style references.
    """
    hrows, findings = harness_audit.audit(rows)
    if not hrows:
        return harness_pins(rows), []
    wired: dict[Pin, list[str]] = {}
    for r in hrows:
        if r.ecu_pin and not re.fullmatch(r"(?i)\s*not used\s*", r.function or r.description):
            text = " | ".join(x for x in (r.function, r.description, r.connector_text) if x)
            wired.setdefault(r.ecu_pin, []).append(text or r.label)
    return wired, findings


def run(summary: tuple[str, bytes] | None, tables: list[tuple[str, bytes]],
        section: str | None = None) -> EcuPinReport:
    """The whole check from file names and bytes, with each input's SHA-256 and the tool version (unitless).

    With no summary, only the wiring tables are audited (relay chains, connector and bulkhead collisions).
    """
    wired: dict[Pin, list[str]] = {}
    extra: list[Finding] = []
    for name, data in tables:
        rows = list(table_rows(name, data))
        pins_here, collisions = table_pins(rows)
        for pin, texts in pins_here.items():
            wired.setdefault(pin, []).extend(texts)
        extra += collisions + relay_chains(rows)
    if summary is None:
        rep = EcuPinReport({}, wired)
    else:
        rep = check(read_wiring_summary(*summary, section=section), wired)
    rep.findings += extra
    rep.inputs = [(n, hashlib.sha256(d).hexdigest()) for n, d in ([summary] if summary else []) + list(tables)]
    from suspension.consistency_check import tool_version
    rep.version = tool_version()
    return rep


def main(argv: list[str] | None = None) -> int:
    """Command line: python -m suspension.ecu_pins_m1 SUMMARY TABLE [TABLE ...]; exit 1 on a problem (unitless)."""
    args = list(sys.argv[1:] if argv is None else argv)
    section = None
    if "--section" in args:
        i = args.index("--section")
        section = args[i + 1] if i + 1 < len(args) else ""
        del args[i:i + 2]
    if len(args) < 2 or section == "":
        print("usage: python -m suspension.ecu_pins_m1 [--section TITLE] WIRING_SUMMARY.(txt|csv|xlsx|html|pdf) "
              "WIRING_TABLE.(xlsx|csv) [MORE_TABLES ...]")
        return 2
    files = [(Path(a).name, Path(a).read_bytes()) for a in args]
    rep = run(files[0], files[1:], section)
    print(format_report(rep))
    return 1 if rep.problems else 0


if __name__ == "__main__":
    raise SystemExit(main())
