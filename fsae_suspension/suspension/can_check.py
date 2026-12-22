# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""
CAN definition check: a team's .dbc files against the CAN IDs its firmware defines.

The DBC is what the logger and the dashboard decode with; the firmware headers are
what the car actually sends. Nothing ties the two together, so an ID typed in hex
in one and in decimal in the other, a signal that runs past the end of its frame,
or a range in the DBC that a scale cannot reach survives until someone wonders why
a logged channel is empty. This module reads both and reports where they disagree.

What it reads and what it does not:
  * DBC: `BO_` messages and their `SG_` signals (start bit, length, byte order,
    sign, factor, offset, [min|max], multiplexing), and `SIG_VALTYPE_` float flags.
    Other sections are ignored.
  * Firmware: `#define NAME value` lines in team-written C files, where the name
    contains `CAN_ID` or starts with `CAN_` and contains `_TO_` (a message named by
    its direction, e.g. `CAN_CHARGING_TO_PACK`). Folders named Drivers, CMSIS or
    Middlewares (vendor code) are skipped.
  * It does not read which payload length or byte packing the C code really sends,
    message timing, or anything on the car. A clean report means the definitions
    agree, not that the bus works.

Rules (R1-R9), each a Finding with level "mismatch", "check" or "info":
  R1  a firmware ID with no DBC message at that ID
  R2  a DBC message named M<digits>_... whose digits (decimal) differ from its ID
  R3  one ID used by differently named messages in two DBC files
  R4  a signal past the end of its frame, or two signals on the same bits
  R5  a firmware ID above 0x7FF that is not an extended DBC ID, or the reverse
  R6  a firmware ..._START/..._END range with IDs the DBC does not define
  R7  firmware projects that disagree on an ID's value or name (information)
  R8  a signal whose declared [min|max] its bits, factor and offset cannot reach
  R9  a 1-bit signal marked signed (it decodes as 0 or -1, not 0 or 1)

The first real run (a team's public repository, 2026-12) led to two changes made after it and not re-scored on it:
the CAN_ID name match became a whole-word match, after two message periods (`..._CAN_IDS_PERIOD_MS`) were read as
IDs, and R9 was added for a 1-bit signed flag that a hand review found and no rule did.
"""
from __future__ import annotations

import io
import json
import re
import sys
import zipfile
import zlib
from collections.abc import Iterable
from dataclasses import asdict, dataclass, field
from pathlib import Path

STANDARD_MAX = 0x7FF
EXTENDED_FLAG = 0x80000000
VENDOR_DIRS = {"drivers", "cmsis", "middlewares"}
SOURCE_SUFFIXES = {".h", ".c", ".hpp", ".cpp"}
MAX_FILE_BYTES = 5_000_000          # one uploaded DBC or source file
MAX_TOTAL_BYTES = 50_000_000        # everything read out of one upload


@dataclass
class DbcSignal:
    name: str
    start: int
    length: int
    little_endian: bool
    signed: bool
    factor: float
    offset: float
    minimum: float
    maximum: float
    mux: str | None = None          # None, "M" (the multiplexer) or "m<n>"
    is_float: bool = False


@dataclass
class DbcMessage:
    file: str
    id: int
    extended: bool
    name: str
    dlc: int
    sender: str
    signals: list[DbcSignal] = field(default_factory=list)


@dataclass
class FirmwareId:
    file: str
    line: int
    name: str
    value: int
    text: str                       # the value as written, e.g. "10" or "0x18FF50E7"


@dataclass
class Finding:
    rule: str
    level: str                      # "mismatch", "check" or "info"
    message: str
    where: list[str] = field(default_factory=list)


_BO = re.compile(r"^BO_\s+(\d+)\s+(\w+)\s*:\s*(\d+)\s+(\w+)")
_SG = re.compile(
    r"^\s*SG_\s+(\w+)\s*(M|m\d+)?\s*:\s*(\d+)\|(\d+)@([01])([+-])\s*"
    r"\(\s*([^,\s]+)\s*,\s*([^)\s]+)\s*\)\s*\[\s*([^|\s]+)\s*\|\s*([^\]\s]+)\s*\]")
_VALTYPE = re.compile(r"^SIG_VALTYPE_\s+(\d+)\s+(\w+)\s*:\s*([12])\s*;")
_DEFINE = re.compile(r"^\s*#\s*define\s+(\w+)\s+\(?\s*(0[xX][0-9A-Fa-f]+|\d+)[uUlL]*\s*\)?\s*(?://.*|/\*.*)?$")
_NAMED_ID = re.compile(r"^M(\d+)_")
# CAN_ID as a whole word: CAN_ID_ERRORS yes, BMS_CAN_IDS_PERIOD_MS (a period) no.
_ID_WORD = re.compile(r"(?:^|_)CAN_ID(?:_|$)")


def parse_dbc(text: str, file: str = "") -> list[DbcMessage]:
    """Messages and signals of a DBC file; IDs as integers with the extended flag split off (unitless)."""
    messages: list[DbcMessage] = []
    floats: set[tuple[int, str]] = set()
    current: DbcMessage | None = None
    for raw in text.splitlines():
        m = _BO.match(raw)
        if m:
            rid = int(m.group(1))
            ext = bool(rid & EXTENDED_FLAG)
            current = DbcMessage(file, rid & ~EXTENDED_FLAG if ext else rid, ext, m.group(2),
                                 int(m.group(3)), m.group(4))
            messages.append(current)
            continue
        s = _SG.match(raw)
        if s and current is not None:
            current.signals.append(DbcSignal(
                s.group(1), int(s.group(3)), int(s.group(4)), s.group(5) == "1", s.group(6) == "-",
                float(s.group(7)), float(s.group(8)), float(s.group(9)), float(s.group(10)), s.group(2)))
            continue
        v = _VALTYPE.match(raw)
        if v:
            floats.add((int(v.group(1)), v.group(2)))
        if raw.strip() and not raw.startswith((" ", "\t")):
            current = None      # any other top-level line ends the message's signal list
    for msg in messages:
        rid = msg.id | (EXTENDED_FLAG if msg.extended else 0)
        for sig in msg.signals:
            sig.is_float = (rid, sig.name) in floats
    return messages


def is_id_name(name: str) -> bool:
    """True for a #define name the check treats as a CAN ID: the word CAN_ID, or CAN_..._TO_... (unitless)."""
    return bool(_ID_WORD.search(name)) or (name.startswith("CAN_") and "_TO_" in name)


def read_defines(text: str, file: str = "") -> list[FirmwareId]:
    """Integer #defines whose names mark them as CAN IDs, with file and line (unitless)."""
    out = []
    for i, raw in enumerate(text.splitlines(), 1):
        m = _DEFINE.match(raw)
        if m and is_id_name(m.group(1)):
            out.append(FirmwareId(file, i, m.group(1), int(m.group(2), 0), m.group(2)))
    return out


def signal_bits(sig: DbcSignal) -> list[int]:
    """Bit positions a signal occupies, numbered byte*8 + bit-in-byte (unitless bit indices)."""
    if sig.little_endian:
        return list(range(sig.start, sig.start + sig.length))
    bits, b = [], sig.start
    for _ in range(sig.length):
        bits.append(b)
        b = b + 15 if b % 8 == 0 else b - 1
    return bits


def reachable_range(sig: DbcSignal) -> tuple[float, float]:
    """Lowest and highest physical value the raw bits can encode, in the signal's own DBC unit (unitless here)."""
    if sig.signed:
        lo_raw, hi_raw = -(2 ** (sig.length - 1)), 2 ** (sig.length - 1) - 1
    else:
        lo_raw, hi_raw = 0, 2 ** sig.length - 1
    a, b = lo_raw * sig.factor + sig.offset, hi_raw * sig.factor + sig.offset
    return (min(a, b), max(a, b))


def _ref(m: DbcMessage) -> str:
    return f"{m.file}: {m.name} (ID {m.id}{', extended' if m.extended else ''})"


def _fw_ref(f: FirmwareId) -> str:
    return f"{f.file}:{f.line} {f.name} = {f.text}"


def _layout(msg: DbcMessage) -> list[Finding]:
    out, frame = [], msg.dlc * 8
    groups: dict[str, list[tuple[DbcSignal, set[int]]]] = {}
    for sig in msg.signals:
        bits = signal_bits(sig)
        if not bits:
            out.append(Finding("R4", "mismatch", f"{sig.name} in {msg.name} has zero length", [_ref(msg)]))
            continue
        if sig.length == 1 and sig.signed:
            out.append(Finding("R9", "mismatch",
                               f"{sig.name} in {msg.name} is a 1-bit signed signal, so it decodes as 0 or -1",
                               [_ref(msg)]))
        if min(bits) < 0 or max(bits) >= frame:
            out.append(Finding("R4", "mismatch",
                               f"{sig.name} uses bits outside the {msg.dlc}-byte frame of {msg.name}",
                               [_ref(msg)]))
        key = sig.mux[1:] if sig.mux and sig.mux.startswith("m") else ""
        groups.setdefault(key, []).append((sig, set(bits)))
    base = groups.get("", [])
    base_ids = {id(s) for s, _ in base}
    for key, members in groups.items():
        pool = members if key == "" else members + base
        for i, (a, abits) in enumerate(pool):
            for b, bbits in pool[i + 1:]:
                if key != "" and id(a) in base_ids and id(b) in base_ids:
                    continue            # base pairs are checked once, in the "" group
                if abits & bbits:
                    out.append(Finding("R4", "mismatch",
                                       f"{a.name} and {b.name} share bits in {msg.name}", [_ref(msg)]))
    return out


def _ranges(msg: DbcMessage) -> list[Finding]:
    out = []
    for sig in msg.signals:
        if sig.is_float or sig.length == 0:
            continue
        if sig.minimum == 0 and sig.maximum == 0:
            out.append(Finding("R8", "info", f"{sig.name} in {msg.name} has no range set ([0|0])", [_ref(msg)]))
            continue
        lo, hi = reachable_range(sig)
        tol = abs(sig.factor) * 0.5 + 1e-9 * max(1.0, abs(lo), abs(hi))
        if sig.minimum < lo - tol or sig.maximum > hi + tol:
            out.append(Finding(
                "R8", "mismatch",
                f"{sig.name} in {msg.name} declares [{sig.minimum:g}|{sig.maximum:g}] but its "
                f"{sig.length} bits with factor {sig.factor:g} and offset {sig.offset:g} reach "
                f"[{lo:g}|{hi:g}]", [_ref(msg)]))
    return out


def _project(path: str) -> str:
    parts = Path(path).parts
    return "/".join(parts[:2]) if len(parts) > 2 else (parts[0] if parts else "")


def check(messages: list[DbcMessage], ids: list[FirmwareId]) -> list[Finding]:
    """Every finding of rules R1-R8 for these DBC messages and firmware IDs (unitless)."""
    out: list[Finding] = []
    by_key: dict[tuple[int, bool], list[DbcMessage]] = {}
    for m in messages:
        by_key.setdefault((m.id, m.extended), []).append(m)

    # R2: the files' own naming convention.
    for m in messages:
        n = _NAMED_ID.match(m.name)
        if n and int(n.group(1)) != m.id:
            out.append(Finding("R2", "mismatch",
                               f"{m.name} is named for ID {int(n.group(1))} but sits at ID {m.id} "
                               f"(0x{m.id:X})", [_ref(m)]))
    # R3: one ID, two names, two files.
    for (mid, ext), group in sorted(by_key.items()):
        names = {g.name for g in group}
        files = {g.file for g in group}
        if len(names) > 1 and len(files) > 1:
            out.append(Finding("R3", "check",
                               f"ID {mid} is {' and '.join(sorted(names))} in different DBC files: "
                               "a conflict if both are on the same bus", [_ref(g) for g in group]))
    # R4, R8 per message.
    for m in messages:
        out += _layout(m)
        out += _ranges(m)

    # Firmware side.
    ranges: dict[str, dict[str, FirmwareId]] = {}
    for f in ids:
        for end in ("_START", "_END"):
            if f.name.endswith(end):
                ranges.setdefault(f.file + "|" + f.name[: -len(end)], {})[end] = f
    in_range = {id(v) for d in ranges.values() if len(d) == 2 for v in d.values()}
    for f in ids:
        if id(f) in in_range:
            continue
        ext = f.value > STANDARD_MAX
        if (f.value, ext) in by_key:
            continue
        other = by_key.get((f.value, not ext))
        if other:   # R5
            fw_kind = "an extended" if ext else "a standard"
            dbc_kind = "an extended" if other[0].extended else "a standard"
            out.append(Finding("R5", "mismatch",
                               f"{f.name} = {f.text} is {fw_kind} ID in the firmware but {dbc_kind} ID "
                               "in the DBC", [_fw_ref(f)] + [_ref(o) for o in other]))
            continue
        named = [m for m in messages if (n := _NAMED_ID.match(m.name)) and int(n.group(1)) == f.value]
        if named:   # R1 with the DBC's own name pointing at it
            out.append(Finding("R1", "mismatch",
                               f"{f.name} = {f.text}: no DBC message at ID {f.value}, but "
                               + ", ".join(f"{m.name} (named for {f.value}) is at ID {m.id}" for m in named),
                               [_fw_ref(f)] + [_ref(m) for m in named]))
        else:
            out.append(Finding("R1", "check", f"{f.name} = {f.text}: no DBC message at ID {f.value}",
                               [_fw_ref(f)]))
    # R6
    for key, d in sorted(ranges.items()):
        if len(d) != 2:
            continue
        a, b = d["_START"], d["_END"]
        missing = [i for i in range(a.value, b.value + 1) if (i, i > STANDARD_MAX) not in by_key]
        if missing:
            shown = ", ".join(str(i) for i in missing[:12]) + (" ..." if len(missing) > 12 else "")
            out.append(Finding("R6", "check",
                               f"{a.name}..{b.name} ({a.value}-{b.value}): {len(missing)} ID(s) with no DBC "
                               f"message: {shown}", [_fw_ref(a), _fw_ref(b)]))
    # R7 (information): across firmware projects.
    by_value: dict[int, list[FirmwareId]] = {}
    by_name: dict[str, list[FirmwareId]] = {}
    for f in ids:
        by_value.setdefault(f.value, []).append(f)
        by_name.setdefault(f.name, []).append(f)
    for v, group in sorted(by_value.items()):
        if len({_project(g.file) for g in group}) > 1 and len({g.name for g in group}) > 1:
            out.append(Finding("R7", "info", f"ID {v} has different names in different firmware projects",
                               [_fw_ref(g) for g in group]))
    for n, group in sorted(by_name.items()):
        if len({g.value for g in group}) > 1:
            out.append(Finding("R7", "info", f"{n} has different values in different files",
                               [_fw_ref(g) for g in group]))
    return out


def _is_vendor(rel: Path) -> bool:
    return any(p.lower() in VENDOR_DIRS for p in rel.parts[:-1])


def _wanted(rel: Path) -> bool:
    ext = rel.suffix.lower()
    return ext == ".dbc" or (ext in SOURCE_SUFFIXES and not _is_vendor(rel))


def read_texts(files: Iterable[tuple[str, str]]) -> tuple[list[DbcMessage], list[FirmwareId], list[str]]:
    """Every DBC message and firmware CAN ID in (path, text) pairs, and the paths that held any (unitless)."""
    messages, ids, used = [], [], []
    for path, text in files:
        rel = Path(path)
        if not _wanted(rel):
            continue
        if rel.suffix.lower() == ".dbc":
            messages += parse_dbc(text, path)
            used.append(path)
        elif found := read_defines(text, path):
            ids += found
            used.append(path)
    return messages, ids, used


def scan(root: Path) -> tuple[list[DbcMessage], list[FirmwareId], list[str]]:
    """Every DBC message and firmware CAN ID under a folder, and the files read (unitless)."""
    paths = (p for p in sorted(root.rglob("*")) if p.is_file() and ".git" not in p.parts)
    wanted = ((p, p.relative_to(root)) for p in paths)
    return read_texts((rel.as_posix(), p.read_text(errors="replace")) for p, rel in wanted if _wanted(rel))


def unpack(uploads: Iterable[tuple[str, bytes]]) -> tuple[list[tuple[str, str]], list[str]]:
    """(path, text) pairs from uploaded files, zips opened in memory, and a note for each file left out (unitless).

    Only .dbc files and team-written C files are read. A folder every file in a zip sits in (GitHub's download adds
    one) is dropped from the paths. Files over MAX_FILE_BYTES, and anything past MAX_TOTAL_BYTES, are left out."""
    out: list[tuple[str, str]] = []
    skipped: list[str] = []
    total = 0
    for name, data in uploads:
        if not name.lower().endswith(".zip"):
            if len(data) > MAX_FILE_BYTES:
                skipped.append(f"{name}: over {MAX_FILE_BYTES // 1_000_000} MB")
            else:
                out.append((name, data.decode(errors="replace")))
            continue
        try:
            with zipfile.ZipFile(io.BytesIO(data)) as zf:
                members = [m for m in zf.infolist() if not m.is_dir()]
                tops = {m.filename.split("/", 1)[0] if "/" in m.filename else "" for m in members}
                cut = len(next(iter(tops))) + 1 if len(tops) == 1 and "" not in tops else 0
                for m in sorted(members, key=lambda m: m.filename):
                    path = m.filename[cut:]
                    if not _wanted(Path(path)) or ".git" in Path(path).parts:
                        continue
                    if m.file_size > MAX_FILE_BYTES:
                        skipped.append(f"{path}: over {MAX_FILE_BYTES // 1_000_000} MB")
                        continue
                    if total + m.file_size > MAX_TOTAL_BYTES:
                        skipped.append(f"{name}: stopped at {path}, over {MAX_TOTAL_BYTES // 1_000_000} MB of source")
                        break
                    total += m.file_size
                    out.append((path, zf.read(m).decode(errors="replace")))
        except (zipfile.BadZipFile, NotImplementedError, RuntimeError, OSError, ValueError, zlib.error) as e:
            skipped.append(f"{name}: could not be opened ({e})")
    return out, skipped


def format_report(findings: list[Finding], messages: list[DbcMessage], ids: list[FirmwareId]) -> str:
    """Plain-text report, mismatches first (unitless)."""
    order = {"mismatch": 0, "check": 1, "info": 2}
    lines = [f"CAN definition check: {len(messages)} DBC messages, "
             f"{sum(len(m.signals) for m in messages)} signals, {len(ids)} firmware IDs.", ""]
    counts = {lvl: sum(f.level == lvl for f in findings) for lvl in order}
    lines.append(", ".join(f"{n} {lvl}" for lvl, n in counts.items()))
    for f in sorted(findings, key=lambda f: (order[f.level], f.rule)):
        lines.append(f"\n[{f.level}] {f.rule}: {f.message}")
        lines += [f"    {w}" for w in f.where]
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    """Command line: check a folder; --json for machine output. Exit 1 when a mismatch is found (unitless)."""
    args = sys.argv[1:] if argv is None else argv
    as_json = "--json" in args
    rest = [a for a in args if a != "--json"]
    if len(rest) != 1:
        print("usage: python -m suspension.can_check FOLDER [--json]")
        return 2
    messages, ids, files = scan(Path(rest[0]))
    findings = check(messages, ids)
    if as_json:
        print(json.dumps({"files": files, "findings": [asdict(f) for f in findings]}, indent=2))
    else:
        print(format_report(findings, messages, ids))
    return 1 if any(f.level == "mismatch" for f in findings) else 0


if __name__ == "__main__":
    raise SystemExit(main())
