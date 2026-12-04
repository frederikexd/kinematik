# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""Word-for-word golden for the native binary .PcbDoc reader (suspension/pcb_altium_binary.py).

No binary board ships with the repo, so the boards are written here: a minimal OLE compound-file writer (version 3,
every stream in the mini stream) and record builders that follow the layouts the reader documents (track, arc, via
and pad records; the |KEY=VALUE| property blocks of Nets6, Components6, Polygons6 and Board6). Each board is parsed
and everything the reader produced (or the error it refused the file with) is pinned, as are the cursor, record and
property-block walkers on hand-made byte strings.

Regenerate after a deliberate change: KINEMATIK_REGOLD=1 pytest tests/test_mutation_pcb_altium_binary.py
"""
from __future__ import annotations

import json
import math
import os
import struct
from pathlib import Path

import pytest

from tests._golden import _same

from suspension import pcb_altium_binary as pb
from suspension.pcb_doctor import PcbBoard, PcbSegment, PcbVia, PcbFootprint

GOLD = Path(__file__).parent / "golden" / "pcb_altium_binary.json"
U = 2.54e-6                                     # mm per internal unit
END, FREE, NOSTREAM, FATSECT = 0xFFFFFFFE, 0xFFFFFFFF, 0xFFFFFFFF, 0xFFFFFFFD


# --------------------------------------------------------------------------- OLE writer
def ole(streams: dict) -> bytes:
    """A version-3 compound file holding `<storage>/Data` for each name -> bytes (every stream under 4096 bytes)."""
    names = list(streams)
    mini, mfat, starts = b"", [], []
    for nm in names:
        data = streams[nm]
        assert len(data) < 4096
        k = (len(data) + 63) // 64
        first = len(mfat)
        starts.append(first if data else END)
        mfat += [first + j + 1 for j in range(k - 1)] + ([END] if k else [])
        mini += data + b"\0" * (k * 64 - len(data))
    # directory: root, then each storage followed by its Data stream
    ents = []

    def ent(name, typ, left=NOSTREAM, right=NOSTREAM, child=NOSTREAM, start=END, size=0):
        nb = name.encode("utf-16-le") + b"\0\0"
        return (nb.ljust(64, b"\0") + struct.pack("<HBB3I", len(nb), typ, 1, left, right, child) + b"\0" * 16
                + b"\0" * 4 + b"\0" * 16 + struct.pack("<IQ", start, size))
    n_dir = 1 + 2 * len(names)
    mini_secs = (len(mini) + 511) // 512
    mfat_secs = (len(mfat) * 4 + 511) // 512
    dir_secs = (n_dir * 128 + 511) // 512
    fat_secs = 1
    while (fat_secs + dir_secs + mfat_secs + mini_secs) * 4 > fat_secs * 512:
        fat_secs += 1
    s_dir, s_mfat = fat_secs, fat_secs + dir_secs
    s_mini = s_mfat + mfat_secs
    ents.append(ent("Root Entry", 5, child=1 if names else NOSTREAM, start=s_mini if mini else END,
                    size=len(mini)))
    for i, nm in enumerate(names):
        sid = 1 + 2 * i
        ents.append(ent(nm, 1, right=sid + 2 if i + 1 < len(names) else NOSTREAM, child=sid + 1))
        ents.append(ent("Data", 2, start=starts[i], size=len(streams[nm])))
    fat = [FATSECT] * fat_secs

    def chain(first, n):
        return [first + j + 1 for j in range(n - 1)] + [END]
    fat += chain(s_dir, dir_secs)
    fat += chain(s_mfat, mfat_secs) if mfat_secs else []
    fat += chain(s_mini, mini_secs) if mini_secs else []
    fat += [FREE] * (fat_secs * 128 - len(fat))
    hdr = (b"\xd0\xcf\x11\xe0\xa1\xb1\x1a\xe1" + b"\0" * 16
           + struct.pack("<HHHHH", 0x3E, 3, 0xFFFE, 9, 6) + b"\0" * 6
           + struct.pack("<IIIIIIIII", 0, fat_secs, s_dir, 0, 0x1000, s_mfat if mfat_secs else END, mfat_secs,
                         END, 0))
    difat = list(range(fat_secs)) + [FREE] * (109 - fat_secs)
    hdr += struct.pack("<109I", *difat)
    body = struct.pack(f"<{len(fat)}I", *fat)
    d = b"".join(ents)
    body += d + b"\0" * (dir_secs * 512 - len(d))
    m = struct.pack(f"<{len(mfat)}I", *mfat) if mfat else b""
    body += m + (b"\xff" * (mfat_secs * 512 - len(m)) if mfat_secs else b"")
    body += mini + b"\0" * (mini_secs * 512 - len(mini))
    return hdr + body


# --------------------------------------------------------------------------- record builders
def iu(mm: float) -> int:
    return int(round(mm / U))


def rec(rtype: int, body: bytes) -> bytes:
    return bytes([rtype]) + struct.pack("<I", len(body)) + body


def track(code, net, x1, y1, x2, y2, w, pad=0):
    b = bytes([code]) + b"\0\0" + struct.pack("<H", net) + b"\0" * 8
    b += struct.pack("<5i", iu(x1), iu(y1), iu(x2), iu(y2), iu(w))
    return rec(4, b + b"\0" * pad)


def arc(code, net, cx, cy, r, a0, a1, w, pad=0):
    b = bytes([code]) + b"\0\0" + struct.pack("<H", net) + b"\0" * 8
    b += struct.pack("<3i", iu(cx), iu(cy), iu(r)) + struct.pack("<2d", a0, a1) + struct.pack("<i", iu(w))
    return rec(1, b + b"\0" * pad)


def via(net, x, y, dia, hole, top=1, bot=32, pad=0):
    b = b"\0\0\0" + struct.pack("<H", net) + b"\0" * 8
    b += struct.pack("<4i", iu(x), iu(y), iu(dia), iu(hole)) + bytes([top, bot])
    return rec(3, b + b"\0" * pad)


def pad(name, code, net, comp, x, y, sx, sy, hole=0.0, shape=None, angle=None, mode=None, extra5=0,
        name_len=None, prefix=None):
    """A pad record: subrecord 1 (the name), 2..4 (empty), 5 (geometry) and an optional pad-mode subrecord."""
    nm = name.encode("latin-1")
    L = len(nm) + 1 if name_len is None else name_len
    out = bytes([2]) + struct.pack("<I", L) + bytes([len(nm) if prefix is None else prefix]) + nm
    for k in (3, 0, 1):                         # subrecords 2..4: contents the reader steps over
        out += struct.pack("<I", k) + b"\x07" * k
    g = bytes([code]) + b"\0\0" + struct.pack("<H", net) + b"\0\0" + struct.pack("<H", comp) + b"\0" * 4
    g += struct.pack("<9i", iu(x), iu(y), iu(sx), iu(sy), 0, 0, 0, 0, iu(hole))
    if shape is not None:
        g += bytes([shape]) + b"\0\0" + struct.pack("<d", angle or 0.0)
    g += b"\0" * extra5
    out += struct.pack("<I", len(g)) + g
    if mode is not None:
        out += struct.pack("<I", len(mode)) + mode
    return out


def short(record: bytes) -> bytes:
    """The same record one body byte short of its fixed layout, so reading the full layout would run into the next."""
    return rec(record[0], record[5:-1])


def mode_block(alt=9, radius=50, size=600):
    b = bytearray(size)
    if size > 564:
        b[532], b[564] = alt, radius
    return bytes(b)


def props(*texts, binary=None) -> bytes:
    out = b""
    for t in texts:
        raw = t.encode("latin-1") + b"\0"
        out += struct.pack("<I", len(raw)) + raw
    if binary is not None:
        out = struct.pack("<I", 0x01000000 | len(binary)) + binary + out
    return out


NETS = props("|NAME=GND|", "|NAME=VBAT|", "|NETNAME=FAN|", "|NAME= SIG |", "|OTHER=1|")
COMPS = props("|SOURCEDESIGNATOR=U1|COMMENT=MCU|X=1000mil|Y=2000mil|LAYER=TOP|",
              "|DESIGNATOR=J1|SOURCECOMMENT=Header|X=500|Y=-300|LAYER=BOTTOM|",
              "|NAME=LOGO|VALUE=art|LAYER=MECHANICAL1|", "|X=10|Y=10|")
POLYS = props("|NET=1|LAYER=TOP|KIND0=0|VX0=0mil|VY0=0mil|KIND1=0|VX1=1000mil|VY1=0mil|KIND2=0|VX2=1000mil"
              "|VY2=1000mil|KIND3=0|VX3=0mil|VY3=1000mil|",
              "|NET=0|LAYER=INTERNALPLANE1|", "|NET=2|LAYER=INTERNALPLANE2|", "|NET=65535|LAYER=BOTTOM|",
              "|LAYER=MID1|", "|NET=3|LAYER=MULTILAYER|", "|NET=2|LAYER=BOTTOM|VX0=0|VY0=0|", "|NET=1|",
              "|NET=2|LAYER=TOP|VX0=0|VY0=0|VX1=100|VY1=0|VX2=100|VY2=100|", "|NET=1|LAYER=TOPOVERLAY|", "|NET=word|LAYER=MID2|")
BOARD = props("|BOARDTHICKNESS=62mil|")


def _base() -> dict:
    tracks = (rec(4, b"\x01" * 20) + track(1, 0, 0, 0, 20, 0, 0.5) + track(11, 1, 0, 2, 4, 2, 0.2) + track(32, 1, 0, 5, 20, 5, 1.0) + track(2, 2, 0, 10, 10, 10, 0.25)
              + track(74, 0, 0, 0, 1, 1, 0.3) + track(33, 0, 0, 0, 1, 1, 0.3) + track(1, 0, 0, 0, 1, 1, 0.0)
              + track(39, 3, 1, 1, 9, 9, 0.4, pad=6) + track(1, 9, 2, 2, 3, 3, 0.2))
    tracks += short(track(1, 0, 2, 4, 6, 4, 0.3)) + track(1, 0, 2, 4, 6, 4, 0.3)   # a short record late in the stream
    tail = track(1, 2, 1, 3, 6, 3, 0.35)        # a length field past the end of the stream: read to the end
    tracks += tail[:1] + struct.pack("<I", 0xFFFFFFFF) + tail[5:]
    arcs = (rec(1, b"\x00" * 30) + arc(1, 1, 10, 10, 5, 0.0, 90.0, 0.3) + arc(32, 0, 5, 5, 2, 180.0, 270.0, 0.2, pad=3)
            + arc(74, 0, 0, 0, 1, 0, 90, 0.2) + arc(1, 0, 0, 0, 0, 0, 90, 0.2) + arc(1, 0, 3, 3, 0.5, 0, 90, 0.2)
            + arc(1, 0, 0, 0, 1, 0, 90, 0.0) + arc(60, 0, 0, 0, 1, 0, 90, 0.2) + arc(1, 2, 4, 4, 1.5, 90, 180, 0.25)
            + short(arc(1, 1, 6, 6, 1.0, 0, 45, 0.2)) + arc(1, 1, 6, 6, 1.0, 0, 45, 0.2))
    vias = (rec(3, b"\x00" * 10) + via(1, 5, 5, 0.6, 0.3) + via(2, 6, 6, 0, 0, top=74, bot=74) + via(65535, 7, 7, 0.8, 0.4, top=0, bot=60)
            + via(0, 8, 8, 0.5, 0.25, top=3, bot=4, pad=2) + short(via(1, 9, 9, 0.6, 0.3)) + via(1, 9, 9, 0.6, 0.3))
    pads = (pad("1", 1, 0, 0, 1, 1, 1.5, 1.0) + pad("2", 74, 1, 0, 3, 1, 1.6, 1.6, hole=0.8, shape=1, angle=90.0)
            + pad("3", 32, 2, 1, 5, 1, 1.2, 0.8, shape=2, angle=-45.0, mode=mode_block())
            + pad("4", 1, 3, 1, 7, 1, 1.2, 0.8, shape=3, angle=1e9, mode=mode_block(alt=1))
            + pad("5", 1, 0, 9, 9, 1, 1.0, 1.0, shape=4, angle=10.0, mode=mode_block(size=500))
            + pad("6", 1, 0, 0, 11, 1, 1.0, 1.0, shape=1, angle=float("nan"), mode=mode_block(radius=250))
            + pad("big", 1, 0, 0, 13, 1, 150, 1.0) + pad("neg", 1, 0, 0, 13, 1, -1, 1.0)
            + pad("far", 1, 0, 0, 3000, 1, 1, 1) + pad("holey", 1, 0, 0, 13, 1, 1, 1, hole=25)
            + pad("", 3, 1, 0, 15, 1, 0.6, 0.6, shape=2, angle=720.0)
            + pad("7", 1, 0, 0, 17, 1, 1, 1, shape=1, angle=-720.0, mode=b"\0" * 8 + b"\x07")
            + pad("8", 1, 0, 0, 19, 1, 1, 1, shape=1, angle=0.0))
    return {"Board6": BOARD, "Nets6": NETS, "Components6": COMPS, "Polygons6": POLYS, "Tracks6": tracks,
            "Arcs6": arcs, "Vias6": vias, "Pads6": pads}


def _edge_pads() -> bytes:
    """Pads on and just past each screen's bounds, at an odd offset, with long names and a 596-byte mode stack."""
    return (b"\x09" + pad("odd", 1, 0, 65535, 21, 1, 1, 1)               # one stray byte: an odd offset
            + pad("n" * 63, 1, 0, 0, 23, 1, 1, 1) + pad("m" * 64, 1, 0, 0, 25, 1, 1, 1)
            + pad("zx", 1, 0, 0, 27, 1, 0, 1) + pad("zy", 1, 0, 0, 27, 1, 1, 0) + pad("wx", 1, 0, 0, 27, 1, 100.5, 1)
            + pad("wy", 1, 0, 0, 27, 1, 1, 100.5) + pad("h20", 1, 0, 0, 27, 1, 1, 1, hole=20.5)
            + pad("edge", 1, 0, 0, 2540, 1, 1, 1) + pad("edgey", 1, 0, 0, 1, -2540, 1, 1)
            + pad("past", 1, 0, 0, 2540.5, 1, 1, 1)
            + pad("m596", 32, 1, 0, 29, 1, 1, 1, shape=1, angle=0.0, mode=mode_block(size=596))
            + pad("thru", 74, 1, 0, 31, 1, 1, 1) + pad("drill", 1, 1, 0, 33, 1, 1, 1, hole=0.5))


def _boards() -> dict:
    b = _base()
    out = {"base": b}
    out["no_board6"] = {k: v for k, v in b.items() if k != "Board6"}
    out["thin_board"] = {**b, "Board6": props("|THICKNESS=2mil|")}
    out["alt_key"] = {**b, "Board6": props("|THICKNESS=40mil|")}
    out["bare_mils"] = {**b, "Board6": props("|BOARDTHICKNESS=62|")}
    out["ten_mm"] = {**b, "Board6": props("|BOARDTHICKNESS=10mm|")}
    out["tenth_mm"] = {**b, "Board6": props("|BOARDTHICKNESS=0.1mm|")}
    out["thick_board"] = {**b, "Board6": props("|BOARDTHICKNESS=400mil|")}
    out["board_two_blocks"] = {**b, "Board6": props("|NOTHING=1|", "|BOARDTHICKNESS=40mil|")}
    out["tracks_only"] = {"Tracks6": track(1, 0, 0, 0, 30, 0, 0.3), "Nets6": NETS}
    out["vias_only"] = {"Vias6": via(0, 0, 0, 0.6, 0.3) + via(0, 10, 0, 0.6, 0.3)}
    out["comps_only"] = {"Components6": COMPS}
    out["pads_tail"] = {"Pads6": pad("1", 1, 0, 0, 1, 1, 1, 1, shape=1, angle=0.0, mode=mode_block()),
                        "Tracks6": track(1, 0, 0, 0, 5, 0, 0.3)}
    out["pads_bad_mode"] = {"Pads6": pad("1", 1, 0, 0, 1, 1, 1, 1, mode=b"\x01\x02\x03") + b"\x05\x00",
                            "Tracks6": track(1, 0, 0, 0, 5, 0, 0.3)}
    out["pads_short5"] = {"Pads6": pad("1", 1, 0, 0, 1, 1, 1, 1)[:-10], "Tracks6": track(1, 0, 0, 0, 5, 0, 0.3)}
    out["pads_short4"] = {"Pads6": pad("1", 1, 0, 0, 1, 1, 1, 1)[:-4], "Tracks6": track(1, 0, 0, 0, 5, 0, 0.3)}
    out["pads_cut_header"] = {"Pads6": pad("1", 1, 0, 0, 1, 1, 1, 1)[:9] + b"\0" * 6,
                              "Tracks6": track(1, 0, 0, 0, 5, 0, 0.3)}
    out["pads_mode_overflow"] = {"Pads6": pad("1", 1, 0, 0, 1, 1, 1, 1) + struct.pack("<I", 10) + b"\0" * 8,
                                 "Tracks6": track(1, 0, 0, 0, 5, 0, 0.3)}
    out["pads_edges"] = {"Components6": COMPS, "Nets6": NETS, "Pads6": _edge_pads(),
                         "Tracks6": track(1, 0, 0, 0, 5, 0, 0.3)}
    out["pads_only"] = {"Components6": COMPS, "Nets6": NETS,
                        "Pads6": pad("1", 32, 0, 1, 1, 1, 1, 1) + pad("2", 1, 1, 0, 3, 1, 1, 1)
                        + pad("3", 74, 2, 0, 5, 1, 1, 1, hole=0.6) + pad("4", 3, 2, 0, 7, 1, 1, 1)}
    out["pads_sig"] = {"Pads6": pad("1", 1, 0, 0, 1, 1, 1, 1, prefix=5) + pad("2", 1, 0, 0, 2, 1, 1, 1, name_len=70)
                       + pad("3", 1, 0, 0, 3, 1, 1, 1, name_len=0) + pad("4", 1, 0, 0, 4, 1, 1, 1, extra5=4100 - 49)[:200],
                       "Tracks6": track(1, 0, 0, 0, 5, 0, 0.3)}
    out["huge"] = {"Tracks6": track(1, 0, 0, 0, 2500, 0, 0.3)}
    out["tiny"] = {"Tracks6": track(1, 0, 0, 0, 0.2, 0, 0.3)}
    out["wide"] = {"Tracks6": track(1, 0, 0, 0, 10, 0, 150)}
    out["empty"] = {"Nets6": NETS}
    out["nothing"] = {}
    out["bad_streams"] = {"Tracks6": b"\x04\xff\xff\xff\xff" + b"\0" * 40, "Vias6": b"\x03\x00\x00\x00\x00",
                          "Arcs6": b"\x09" + b"\0" * 50, "Nets6": struct.pack("<I", 500) + b"|NAME=X|",
                          "Components6": struct.pack("<I", 0)}
    out["nets_binary_block"] = {"Nets6": props("|NAME=A|", binary=b"\x01\x02\x03"),
                                "Tracks6": track(1, 0, 0, 0, 5, 0, 0.3) + track(1, 1, 0, 1, 5, 1, 0.3)}
    return out


# --------------------------------------------------------------------------- what is pinned
def _r(v, nd=6):
    return round(v, nd) if isinstance(v, float) else v


def _board_dict(bd: PcbBoard) -> dict:
    return {
        "nets": {str(k): v for k, v in bd.nets.items()},
        "segments": [[s.net, s.layer, _r(s.width_mm), [_r(v) for v in s.start], [_r(v) for v in s.end],
                      getattr(s, "arc_id", None)] for s in bd.segments],
        "vias": [[v.net, [_r(x) for x in v.at], _r(v.size_mm), _r(v.drill_mm), list(v.layers)] for v in bd.vias],
        "footprints": [[f.ref, f.value, f.layer, [_r(x) for x in f.at],
                        [[p.number, p.net, p.net_name, [_r(x) for x in p.at], [_r(x) for x in p.size], p.through,
                          p.layer, p.shape, _r(p.angle_deg), _r(p.rratio)] for p in f.pads]] for f in bd.footprints],
        "zones": [[z.net, z.layer, [[_r(x) for x in p] for p in z.outline]] for z in bd.zones],
        "zone_nets": sorted(bd.zone_nets),
        "copper_layers": list(bd.copper_layers), "native_layers": dict(bd.native_layers),
        "thickness": _r(bd.board_thickness_mm), "notes": list(bd.notes), "patchable": bd.patchable,
        "fmt": bd.fmt, "unit": bd.length_unit, "text": bd.text,
    }


def _parse(streams: dict):
    try:
        return _board_dict(pb.parse_altium_binary(ole(streams)))
    except Exception as e:
        return ["raised", type(e).__name__, str(e)]


def _walkers() -> dict:
    c = pb._Cursor(struct.pack("<BHIid", 7, 513, 70000, -12345, 2.5) + struct.pack("<4i", 100, -200, 300, 400))
    cur = [c.remaining(), c.u8(), c.u16(), c.u32(), c.i32(), c.f64(), c.remaining()]
    c2 = pb._Cursor(struct.pack("<4i", 1000000, 2000000, -3000000, 4000000) + struct.pack("<I", 7) + b"x" * 3)
    cur += [[_r(v) for v in c2.pos_xy()], [_r(v) for v in c2.size_xy()], list(c2.subrecord()), c2.pos]
    c2.skip(2)
    cur.append(c2.pos)
    recs = {}
    for name, buf, t in (("two", rec(4, b"ab") + rec(4, b"cde"), 4), ("wrong_type", rec(3, b"ab"), 4),
                         ("zero_len", rec(4, b""), 4), ("too_long", b"\x04" + struct.pack("<I", 99) + b"abc", 4),
                         ("short", b"\x04\x01\x00\x00", 4), ("tail", rec(4, b"ab") + b"\x04\x00", 4),
                         ("exact", rec(4, b"a"), 4)):
        recs[name] = [[s, e] for _, s, e in pb._iter_records(buf, t)]
    blocks = {}
    for name, buf in (("plain", props("|A=1|", "|B=2|")), ("binary", props("|C=3|", binary=b"zz")),
                      ("zero", struct.pack("<I", 0) + props("|D=4|")), ("over", struct.pack("<I", 9) + b"|E=5|"),
                      ("short", b"\x01\x00"), ("nul", struct.pack("<I", 6) + b"|F=6|\0"),
                      ("latin", props("|N=\xe9|")), ("exact", struct.pack("<I", 4) + b"|G|")):
        blocks[name] = list(pb._iter_property_blocks(buf))
    return {"cursor": cur, "records": recs, "blocks": blocks,
            "layers": [pb.layer_from_code(k) for k in range(0, 80)],
            "planes": [pb._is_plane_code(k) for k in range(36, 58)],
            "available": pb.is_available(), "streams": list(pb.STREAMS), "unit": pb.INTERNAL_MM}


def _sanity() -> dict:
    out = {}

    def run(name, bd):
        try:
            pb._sanity_check(bd)
            out[name] = "ok"
        except ValueError as e:
            out[name] = str(e)
    run("empty", PcbBoard())
    b = PcbBoard()
    b.footprints.append(PcbFootprint(ref="U1", value="", layer="F.Cu", at=(0, 0)))
    run("footprint_only", b)
    for nm, (x2, w) in {"ok": (10.0, 0.3), "span_big": (2000.5, 0.3), "span_edge": (2000.0, 0.3),
                        "span_small": (0.4, 0.3), "span_half": (0.5, 0.3), "w_zero": (10, 0.0), "w_neg": (10, -1.0),
                        "w_big": (10, 100.5), "w_edge": (10, 100.0)}.items():
        b = PcbBoard()
        b.segments.append(PcbSegment(net=1, layer="F.Cu", width_mm=w, start=(0.0, 0.0), end=(x2, 0.0)))
        run(nm, b)
    b = PcbBoard()
    b.vias.append(PcbVia(net=1, at=(0.0, 0.0), size_mm=0.6, drill_mm=0.3))
    run("one_via", b)
    for nm, end in {"offset_x": (100.2, 100.0), "offset_y": (100.0, 100.2)}.items():
        b = PcbBoard()
        b.segments.append(PcbSegment(net=1, layer="F.Cu", width_mm=0.3, start=(100.0, 100.0), end=end))
        run(nm, b)
    b = PcbBoard()
    b.vias += [PcbVia(net=1, at=(0.0, 0.0), size_mm=0.6, drill_mm=0.3),
               PcbVia(net=1, at=(0.0, 3000.0), size_mm=0.6, drill_mm=0.3)]
    run("vias_far", b)
    return out


def _cases() -> dict:
    out = {"walkers": _walkers, "sanity": _sanity, "not_ole": lambda: _parse_raw(b"PK\x03\x04 not ole")}
    for name, streams in _boards().items():
        out[f"board_{name}"] = (lambda s=streams: _parse(s))
    return out


def _parse_raw(data: bytes):
    try:
        return _board_dict(pb.parse_altium_binary(data))
    except Exception as e:
        return ["raised", type(e).__name__, str(e)]


def _want() -> dict:
    return json.loads(GOLD.read_text(encoding="utf-8"))


_CASES = _cases()
if os.environ.get("KINEMATIK_REGOLD"):
    GOLD.write_text(json.dumps({k: json.loads(json.dumps(f(), ensure_ascii=False)) for k, f in _CASES.items()},
                               ensure_ascii=False, indent=0) + "\n", encoding="utf-8")


def test_the_golden_names_every_case():
    assert set(_CASES) == set(_want())


@pytest.mark.parametrize("case", sorted(_CASES))
def test_every_board_word_for_word(case):
    want = _want()[case]
    got = json.loads(json.dumps(_CASES[case](), ensure_ascii=False))
    _same(got, want, case, rel=1e-9, abs_=2e-8)


def test_the_writer_round_trips():
    """The OLE writer is test scaffolding, so check it on its own: olefile reads back what was written."""
    import io
    import olefile
    blob = ole({"Tracks6": b"abc" * 30, "Nets6": b"", "Vias6": b"x" * 64})
    f = olefile.OleFileIO(io.BytesIO(blob))
    assert f.openstream("Tracks6/Data").read() == b"abc" * 30
    assert f.openstream("Vias6/Data").read() == b"x" * 64
    assert f.openstream("Nets6/Data").read() == b""
    assert math.isclose(U, pb.INTERNAL_MM)
