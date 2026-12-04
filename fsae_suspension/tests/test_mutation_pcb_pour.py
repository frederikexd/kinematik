"""Characterization suite for suspension/pcb_pour.py (mutation gate); see tests/_golden.py. The KiCad and Altium demo
boards and a hand-built board with pours, round, rectangular and rounded pads, through pads, vias, tracks and arcs:
every net's grid and worst pad-to-pad resistance (with and without a named pair, few and many pads, a cell budget
that forces the refinement to stop), plus each cell rasterizer on its own."""
import numpy as np

from suspension import pcb_doctor as pd
from suspension import pcb_pour as P
from suspension.pcb_altium import demo_altium_pcb, parse_altium_ascii
from tests._golden import plain
from tests._golden_lazy import check_lazy

HAND = """|RECORD=Board|THICKNESS=1.6mm|
|RECORD=Net|ID=1|NAME=VBAT|
|RECORD=Net|ID=2|NAME=GND|
|RECORD=Component|DESIGNATOR=J1|LAYER=TOP|X=0mm|Y=0mm|
|RECORD=Pad|NAME=1|COMPONENT=0|LAYER=TOP|NET=1|X=1mm|Y=1mm|XSIZE=2mm|YSIZE=1.2mm|SHAPE=RECTANGLE|
|RECORD=Pad|NAME=2|COMPONENT=0|LAYER=MULTILAYER|NET=1|X=19mm|Y=1mm|XSIZE=1.8mm|YSIZE=1.8mm|HOLESIZE=1mm|SHAPE=ROUND|
|RECORD=Pad|NAME=3|COMPONENT=0|LAYER=TOP|NET=1|X=10mm|Y=9mm|XSIZE=1.5mm|YSIZE=0.8mm|SHAPE=ROUNDEDRECTANGLE|ROTATION=90|
|RECORD=Pad|NAME=4|COMPONENT=0|LAYER=BOTTOM|NET=2|X=2mm|Y=12mm|XSIZE=1mm|YSIZE=1mm|SHAPE=ROUND|
|RECORD=Pad|NAME=5|COMPONENT=0|LAYER=BOTTOM|NET=2|X=18mm|Y=12mm|XSIZE=1mm|YSIZE=1mm|SHAPE=ROUND|
|RECORD=Track|LAYER=TOP|NET=1|X1=1mm|Y1=1mm|X2=10mm|Y2=9mm|WIDTH=0.5mm|
|RECORD=Arc|LAYER=TOP|NET=1|X=15mm|Y=5mm|RADIUS=3mm|WIDTH=0.4mm|STARTANGLE=0|ENDANGLE=180|
|RECORD=Via|X=12mm|Y=4mm|DIAMETER=0.8mm|HOLESIZE=0.4mm|NET=1|
|RECORD=Polygon|LAYER=TOP|NET=1|VX0=0mm|VY0=0mm|VX1=20mm|VY1=0mm|VX2=20mm|VY2=3mm|VX3=0mm|VY3=3mm|
|RECORD=Polygon|LAYER=BOTTOM|NET=2|VX0=0mm|VY0=10mm|VX1=20mm|VY1=10mm|VX2=20mm|VY2=14mm|VX3=0mm|VY3=14mm|
|RECORD=Track|LAYER=BOTTOM|NET=2|X1=2mm|Y1=12mm|X2=18mm|Y2=12mm|WIDTH=0.2mm|
"""
HAND2 = """
|RECORD=Net|ID=3|NAME=SPLIT|
|RECORD=Pad|NAME=6|COMPONENT=0|LAYER=TOP|NET=3|X=1mm|Y=20mm|XSIZE=1mm|YSIZE=1mm|SHAPE=ROUND|
|RECORD=Pad|NAME=6|COMPONENT=0|LAYER=MULTILAYER|NET=3|X=19mm|Y=20mm|XSIZE=1.2mm|YSIZE=1.2mm|HOLESIZE=0.6mm|SHAPE=ROUND|
|RECORD=Net|ID=4|NAME=APART|
|RECORD=Pad|NAME=8|COMPONENT=0|LAYER=TOP|NET=4|X=1mm|Y=30mm|XSIZE=1mm|YSIZE=1mm|SHAPE=ROUND|
|RECORD=Pad|NAME=9|COMPONENT=0|LAYER=TOP|NET=4|X=9mm|Y=30mm|XSIZE=1mm|YSIZE=1mm|SHAPE=ROUND|
|RECORD=Track|LAYER=TOP|NET=4|X1=9mm|Y1=30mm|X2=15mm|Y2=30mm|WIDTH=0.3mm|
|RECORD=Pad|NAME=10|COMPONENT=0|LAYER=TOP|NET=4|X=15mm|Y=30mm|XSIZE=1mm|YSIZE=1mm|SHAPE=ROUND|
|RECORD=Net|ID=5|NAME=BARE|
|RECORD=Track|LAYER=TOP|NET=5|X1=1mm|Y1=35mm|X2=9mm|Y2=35mm|WIDTH=0.3mm|
|RECORD=Track|LAYER=TOP|NET=3|X1=1mm|Y1=20mm|X2=10mm|Y2=20mm|WIDTH=0.5mm|
|RECORD=Via|X=10mm|Y=20mm|DIAMETER=0.8mm|HOLESIZE=0.4mm|NET=3|
|RECORD=Track|LAYER=BOTTOM|NET=3|X1=10mm|Y1=20mm|X2=19mm|Y2=20mm|WIDTH=0.5mm|
|RECORD=Polygon|LAYER=TOP|NET=3|VX0=0mm|VY0=19mm|VX1=4mm|VY1=19mm|VX2=0mm|VY2=23mm|
"""


def _variants():
    """The hand board (plus a net split across both layers by a via, and a triangular pour) and copies that move
    what the parser never sets: bottom pads that inherit the footprint's side, a pad's copper offset, a custom pad's
    primitives, a KiCad 5 stroked fill, and a board that names no copper layers. Net 3 ends on a through pad that
    shares its name with the other end; net 4 has a pad off on its own; net 5 has copper but no pads."""
    import copy
    base = parse_altium_ascii(HAND + HAND2.lstrip("\n"))
    out = {"split": base}
    b = copy.deepcopy(base)
    b.footprints[0].layer = "B.Cu"
    for p in b.footprints[0].pads:
        if p.layer == "B.Cu":
            p.layer = ""
    out["inherit"] = b
    b = copy.deepcopy(base)
    b.footprints[0].pads[0].copper_offset = (0.3, -0.2)
    b.footprints[0].pads[2].primitives = [("poly", [(10.0, -9.0), (12.0, -9.0), (12.0, -8.0)]),
                                          ("seg", (10.0, -9.0, 8.0, -7.0, 0.2))]
    out["custom"] = b
    b = copy.deepcopy(base)
    b.zones[0].stroke_mm = 0.3
    out["stroked"] = b
    b = copy.deepcopy(base)
    b.copper_layers = []
    out["no_layers"] = b
    return out


def _boards():
    return {"kicad": pd.parse_board(pd.demo_kicad_pcb(), "d.kicad_pcb") if hasattr(pd, "parse_board")
            else pd.parse_kicad_pcb(pd.demo_kicad_pcb()),
            "altium": parse_altium_ascii(demo_altium_pcb()), "hand": parse_altium_ascii(HAND)}


def _pr(d):
    """A solve's result; its grid change is a difference of two near-equal resistances, so it is kept to 0.01 %: at 1e-4 % its
    last digit flipped between CI runners (0.0001 against 0.0002)."""
    d = plain(d)
    if isinstance(d, dict) and isinstance(d.get("grid_change_pct"), float):
        d["grid_change_pct"] = round(d["grid_change_pct"], 2)
    return d


def _cases():
    for name, b in _boards().items():
        cap = 400_000 if name == "hand" else 60_000
        nets = sorted(n for n in b.nets if n)
        for nid in nets[:6]:
            yield f"{name}.{nid}.grid", P.pour_grid_mm(b, nid)
            yield f"{name}.{nid}.r", _pr(P.pour_resistance(b, nid, max_cells=cap))
            yield f"{name}.{nid}.r2", _pr(P.pour_resistance(b, nid, max_pads=2, max_cells=cap))
            yield f"{name}.{nid}.tiny", _pr(P.pour_resistance(b, nid, max_cells=200))
            yield f"{name}.{nid}.at", plain(P._pour_at(b, nid, 0.5, max_cells=cap))
        yield f"{name}.none", _pr(P.pour_resistance(b, 999, max_cells=60_000))
    hand = _boards()["hand"]
    pads = [p for fp in hand.footprints for p in fp.pads]
    names = [p.number for p in pads]
    yield "hand.pair", _pr(P.pour_resistance(hand, 1, pair=(names[0], names[1]), max_cells=400_000))
    yield "hand.pair_bad", _pr(P.pour_resistance(hand, 1, pair=("1", "nope"), max_cells=60_000))
    h = 0.25
    yield "samples", plain(P._samples(0, 3, 1, 2, h))
    inside = np.zeros((8, 8), bool)
    inside[2:6, 1:5] = True
    yield "reduce", plain(P._reduce(inside, 0, 0))
    for seg in hand.segments[:3]:
        yield f"cells.track.{seg.start}.{seg.end}", plain(P._cells_track(seg, h))
    yield "cells.capsule", [plain(P._cells_capsule(0.0, 0.0, 2.0, 1.0, 0.3, h)),
                            plain(P._cells_capsule(1.0, 1.0, 1.0, 1.0, 0.5, h))]
    yield "cells.disc", [plain(P._cells_disc(1.0, 1.0, 0.6, h)), plain(P._cells_disc(0.0, 0.0, 0.01, h))]
    for p in pads:
        yield f"cells.pad.{p.number}", plain(P._cells_pad(p, h))
    yield "cells.polygon", [plain(P._cells_polygon([(0, 0), (2, 0), (2, 1), (0, 1)], h)),
                            plain(P._cells_polygon([(0, 0), (2, 0), (1, 2)], h)),
                            plain(P._cells_polygon([(0, 0), (1, 1)], h))]
    yield "consts", [P.POUR_TEMP_C, P.MAX_CELLS_PER_LAYER, P.GRID_TOL_PCT, P.K_TERM]
    for name, b in _variants().items():
        yield f"variant.{name}", [plain(P._pour_at(b, nid, 0.25, max_cells=400_000)) for nid in (1, 2, 3, 4, 5)]
    yield "default_cap", _default_cap(_boards()["hand"])
    four = _variants()["split"]
    four.copper_layers = ["F.Cu", "In1.Cu", "In2.Cu", "B.Cu"]   # the split net's via now crosses three barrel segments
    yield "four_layers", plain(P._pour_at(four, 3, 0.25, max_cells=400_000))
    many = _many()
    yield "many.r", _pr(P.pour_resistance(many, 3, max_cells=60_000))
    yield "many.at", plain(P._pour_at(many, 3, 0.5, max_cells=60_000))
    keep = P.GRID_TOL_PCT, P.pour_grid_mm
    P.GRID_TOL_PCT, P.pour_grid_mm = -1.0, (lambda b, nid: 1.0)   # never converged, from a coarse start: every pass runs
    try:
        yield "unconverged", _pr(P.pour_resistance(_boards()["hand"], 1, max_cells=400_000))
    finally:
        P.GRID_TOL_PCT, P.pour_grid_mm = keep


def _many():
    """A 24 mm strip pour with twelve pads in a row, more than the default ten the solve takes, and a thirteenth pad
    on a copper layer the board does not have, so it never reaches the sheet."""
    pads = "".join(f"|RECORD=Pad|NAME={i + 1}|COMPONENT=0|LAYER=TOP|NET=3|X={1 + 2 * i}mm|Y=41.5mm|XSIZE=1mm|YSIZE=1mm|"
                   f"SHAPE=ROUND|\n" for i in range(13))
    b = parse_altium_ascii(HAND + "|RECORD=Net|ID=3|NAME=MANY|\n" + pads
                           + "|RECORD=Polygon|LAYER=TOP|NET=3|VX0=0mm|VY0=40mm|VX1=24mm|VY1=40mm|VX2=24mm|VY2=43mm|"
                             "VX3=0mm|VY3=43mm|\n")
    b.footprints[0].pads[-1].layer = "In9.Cu"
    return b


def _default_cap(b):
    """Without max_cells the cap is MAX_CELLS_PER_LAYER on each copper layer: swept across the hand board's size, the
    two-layer board must be refused below one layer's worth of cells and solved above it."""
    row, keep = [], P.MAX_CELLS_PER_LAYER
    for m in range(150, 1301, 50):
        P.MAX_CELLS_PER_LAYER = m
        try:
            row.append(P._pour_at(b, 1, 0.5).get("why"))
        finally:
            P.MAX_CELLS_PER_LAYER = keep
    return row


def test_every_net_through_the_sheet_solve():
    check_lazy("pcb_pour", _cases(), rel=1e-6)   # the sheet solve is iterative: repeatable to ~1e-9


def _cells(res):
    I, J, c = res
    order = np.lexsort((J, I))
    return {"n": int(len(I)), "cov": round(float(c.sum()), 9), "i": [int(I.min()), int(I.max())] if len(I) else [],
            "j": [int(J.min()), int(J.max())] if len(J) else [],
            "sha": __import__("hashlib").sha256(np.round(np.stack([I[order], J[order], c[order]]), 9).tobytes()).hexdigest()[:16]}


def _shapes():
    from types import SimpleNamespace as NS
    for shape, size, extra in (("round", (1.6, 1.6), {}), ("round", (2.4, 1.2), {}), ("round", (1.0, 2.2), {}),
                               ("roundrect", (2.0, 1.2), {}), ("roundrect", (2.0, 1.2), {"rratio": 0.5}),
                               ("roundrect", (1.5, 1.5), {"rratio": 0.1}), ("rect", (2.0, 1.0), {}),
                               ("oval", (2.0, 1.0), {})):
        for ang, off in ((0.0, (0.0, 0.0)), (30.0, (0.3, -0.2)), (90.0, (0.0, 0.0))):
            pad = NS(size=size, at=(1.3, -0.7), copper_offset=off, angle_deg=ang, shape=shape, **extra)
            for h in (0.1, 0.25):
                yield f"pad.{shape}.{size}.{extra}.{ang}.{h}", _cells(P._cells_pad(pad, h))
    yield "disc", [_cells(P._cells_disc(0.4, -0.2, r, 0.1)) for r in (0.05, 0.5, 1.3)]
    yield "capsule", [_cells(P._cells_capsule(0.0, 0.0, bx, by, 0.3, 0.1)) for bx, by in ((2.0, 0.5), (0.0, 0.0), (-1.0, 1.5))]
    yield "polygon", [_cells(P._cells_polygon([(0, 0), (2, 0), (2, 1), (0, 1.5)], 0.1)),
                      _cells(P._cells_polygon([(0, 0), (1, 1), (2, 0), (1, 0.4)], 0.2))]
    import scipy.sparse as sp
    n = 60
    A = (sp.diags([4.0] * n) + sp.diags([-1.0] * (n - 1), 1) + sp.diags([-1.0] * (n - 1), -1)).tocsr()
    B = np.stack([np.linspace(0, 1, n), np.cos(np.arange(n))], axis=1)
    yield "solve.direct", np.round(P._solve(A, B), 9).tolist()
    yield "solve.iterative", np.round(P._solve(A, B, direct_max=0), 7).tolist()
    import sys
    saved = sys.modules.get("pyamg")
    sys.modules["pyamg"] = None
    try:
        yield "solve.fallback", np.round(P._solve(A, B, direct_max=0), 9).tolist()
    finally:
        if saved is None:
            sys.modules.pop("pyamg", None)
        else:
            sys.modules["pyamg"] = saved


def test_every_pad_shape_and_solver_path():
    check_lazy("pcb_pour_shapes", _shapes())


def test_the_grid_follows_the_narrowest_current_path():
    """Only this net's positive track widths and spokes count, then the 0.0125–0.05 mm clamp."""
    from types import SimpleNamespace as NS

    def board(widths, zones):
        return NS(segments_of=lambda nid: [NS(width_mm=w) for w in widths],
                  zones=[NS(net=n, spoke_mm=s) for n, s in zones])
    assert P.pour_grid_mm(board([0.6, 0.0], [(1, 0.5), (2, 0.1), (1, 0.0)]), 1) == 0.5 / 12.0
    assert P.pour_grid_mm(board([2.0], []), 1) == 0.05
    assert P.pour_grid_mm(board([], []), 1) == 0.5 / 12.0
    assert P.pour_grid_mm(board([0.06], []), 1) == 0.0125
