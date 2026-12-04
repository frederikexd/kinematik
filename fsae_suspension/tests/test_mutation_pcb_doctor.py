"""suspension/pcb_doctor.py end to end against tests/golden: the KiCad and Altium demo boards, each with a light and a
heavy fan load and two sets of diagnosis limits, through parsing, current assignment, every check, the automatic
fixes and their re-check, the bridge screen, the bring-up sheet, the hand-off report and the board picture (by
SHA-256), plus the sizing formulas over a grid. Regenerate with KINEMATIK_REGOLD=1 only after reading the diff."""
import dataclasses
import enum
import hashlib
import json
import math
import os
from pathlib import Path

import numpy as np
import pytest

from tests._golden import _same

from suspension import pcb_doctor as pd
from suspension.pcb_altium import demo_altium_pcb

GOLD = Path(__file__).parent / "golden" / "pcb_doctor.json"


def _plain(x, depth=0):
    if depth > 12:
        return repr(type(x))
    if dataclasses.is_dataclass(x) and not isinstance(x, type):
        return {f.name: _plain(getattr(x, f.name), depth + 1) for f in dataclasses.fields(x)
                if f.name not in ("text", "raw")}
    if isinstance(x, enum.Enum):
        return x.value
    if isinstance(x, dict):
        return {str(k): _plain(v, depth + 1) for k, v in x.items()}
    if isinstance(x, (list, tuple, set, frozenset)):
        items = sorted(x, key=repr) if isinstance(x, (set, frozenset)) else x
        return [_plain(v, depth + 1) for v in items]
    if isinstance(x, np.ndarray):
        return _plain(x.tolist(), depth + 1)
    if isinstance(x, (np.floating, np.integer, np.bool_)):
        return _plain(x.item(), depth + 1)
    if isinstance(x, float):
        return None if math.isnan(x) else ("inf" if math.isinf(x) else float(f"{x:.9g}"))
    if isinstance(x, bytes):
        return hashlib.sha256(x).hexdigest()
    return x


def _sha(s):
    return hashlib.sha256(s.encode()).hexdigest()


# A fine-pitch board: a QFN with an exposed (and split) thermal pad, an inductor and a ferrite across rails, an
# auto-named decoupled supply, a through-hole header over bottom-side pads, an unconnected pin, and a custom pad
# carrying every primitive KiCad writes (filled and outline polygons, rects, circles, lines, 3-point and 2-point arcs,
# a malformed one and an unknown node).
FINE = """(kicad_pcb (version 20240108) (generator "kinematik-test")
  (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (31 "B.Cu" signal))
  (net 0 "") (net 1 "GND") (net 2 "+12V") (net 3 "+5V") (net 4 "SDA") (net 5 "SCL") (net 6 "Net-(C5-Pad1)")
  (net 7 "unconnected-(U3-Pad10)") (net 8 "SW") (net 9 "+3V3") (net 10 "MISO")
  (footprint "Package_DFN_QFN:U3" (layer "F.Cu") (at 10 10)
    (property "Reference" "U3") (property "Value" "QFN-8")
    (pad "1" smd rect (at -1.75 -0.75) (size 0.8 0.3) (layers "F.Cu") (net 2 "+12V"))
    (pad "2" smd rect (at -1.75 -0.25) (size 0.8 0.3) (layers "F.Cu") (net 1 "GND"))
    (pad "3" smd rect (at -1.75 0.25) (size 0.8 0.3) (layers "F.Cu") (net 3 "+5V"))
    (pad "4" smd rect (at -1.75 0.75) (size 0.8 0.3) (layers "F.Cu") (net 4 "SDA"))
    (pad "5" smd rect (at 1.75 0.75) (size 0.8 0.3) (layers "F.Cu") (net 5 "SCL"))
    (pad "6" smd rect (at 1.75 0.25) (size 0.8 0.3) (layers "F.Cu") (net 4 "SDA"))
    (pad "7" smd rect (at 1.75 -0.25) (size 0.8 0.3) (layers "F.Cu") (net 6 "Net-(C5-Pad1)"))
    (pad "8" smd rect (at 1.75 -0.75) (size 0.8 0.3) (layers "F.Cu") (net 3 "+5V"))
    (pad "9" smd rect (at 0 0) (size 2.4 1.6) (layers "F.Cu") (net 1 "GND"))
    (pad "9" smd rect (at 0 1.05) (size 1.0 0.3) (layers "F.Cu") (net 1 "GND"))
    (pad "10" smd rect (at 0 -1.2) (size 0.3 0.3) (layers "F.Cu") (net 7 "unconnected-(U3-Pad10)")))
  (footprint "Inductor:L1" (layer "F.Cu") (at 20 10)
    (property "Reference" "L1") (property "Value" "10uH")
    (pad "1" smd rect (at -0.6 0) (size 1.0 1.2) (layers "F.Cu") (net 8 "SW"))
    (pad "2" smd rect (at 0.6 0) (size 1.0 1.2) (layers "F.Cu") (net 3 "+5V")))
  (footprint "Inductor:FB1" (layer "F.Cu") (at 20 14)
    (property "Reference" "FB1") (property "Value" "600R")
    (pad "1" smd rect (at -0.45 0) (size 0.6 0.8) (layers "F.Cu") (net 2 "+12V"))
    (pad "2" smd rect (at 0.45 0) (size 0.6 0.8) (layers "F.Cu") (net 6 "Net-(C5-Pad1)")))
  (footprint "Capacitor:C5" (layer "F.Cu") (at 25 10)
    (property "Reference" "C5") (property "Value" "100nF")
    (pad "1" smd rect (at -0.5 0) (size 0.6 0.6) (layers "F.Cu") (net 6 "Net-(C5-Pad1)"))
    (pad "2" smd rect (at 0.5 0) (size 0.6 0.6) (layers "F.Cu") (net 1 "GND")))
  (footprint "Capacitor:C6" (layer "F.Cu") (at 25 14)
    (property "Reference" "C6") (property "Value" "1uF")
    (pad "1" smd rect (at -0.5 0) (size 0.6 0.6) (layers "F.Cu") (net 1 "GND"))
    (pad "2" smd rect (at 0.5 0) (size 0.6 0.6) (layers "F.Cu") (net 6 "Net-(C5-Pad1)")))
  (footprint "Capacitor:C7" (layer "F.Cu") (at 25 18)
    (property "Reference" "C7") (property "Value" "10pF")
    (pad "1" smd rect (at -0.5 0) (size 0.6 0.6) (layers "F.Cu") (net 4 "SDA"))
    (pad "2" smd rect (at 0.5 0) (size 0.6 0.6) (layers "F.Cu") (net 5 "SCL")))
  (footprint "Resistor:R9" (layer "F.Cu") (at 25 22)
    (property "Reference" "R9") (property "Value" "10k")
    (pad "1" smd rect (at -0.5 0) (size 0.6 0.6) (layers "F.Cu") (net 5 "SCL"))
    (pad "2" smd rect (at 0.5 0) (size 0.6 0.6) (layers "F.Cu") (net 1 "GND")))
  (footprint "Connector:J3" (layer "F.Cu") (at 30 10)
    (property "Reference" "J3") (property "Value" "Header")
    (pad "1" thru_hole circle (at 0 0) (size 1.7 1.7) (drill 1.0) (layers "*.Cu") (net 4 "SDA"))
    (pad "2" thru_hole circle (at 0 1.9) (size 1.7 1.7) (drill 1.0) (layers "*.Cu") (net 5 "SCL")))
  (footprint "Package_SO:U4" (layer "B.Cu") (at 30 13)
    (property "Reference" "U4") (property "Value" "SOIC")
    (pad "1" smd rect (at 0 0) (size 0.6 1.5) (layers "B.Cu") (net 5 "SCL"))
    (pad "2" smd rect (at 0.9 0) (size 0.6 1.5) (layers "B.Cu") (net 1 "GND"))
    (pad "3" smd rect (at 1.8 0) (size 0.6 1.5) (layers "B.Cu") (net 2 "+12V")))
  (footprint "Resistor:R10" (layer "F.Cu") (at 60 30)
    (property "Reference" "R10") (property "Value" "0R")
    (pad "1" smd rect (at -0.5 0) (size 0.6 0.6) (layers "F.Cu") (net 9 "+3V3"))
    (pad "2" smd rect (at 0.5 0) (size 0.6 0.6) (layers "F.Cu") (net 10 "MISO")))
  (footprint "Resistor:R11" (layer "F.Cu") (at 62.5 31)
    (property "Reference" "R11") (property "Value" "0R")
    (pad "1" smd rect (at -0.5 0) (size 0.6 0.6) (layers "F.Cu") (net 9 "+3V3"))
    (pad "2" smd rect (at 0.5 0) (size 0.6 0.6) (layers "F.Cu") (net 10 "MISO")))
  (footprint "Test:U6" (layer "B.Cu") (at 50 20)
    (property "Reference" "U6") (property "Value" "NoLayers")
    (pad "1" smd rect (at 0 0) (size 0.6 0.6) (net 4 "SDA"))
    (pad "2" smd rect (at 0.8 0) (size 0.6 0.6) (net 5 "SCL")))
  (footprint "Custom:U5" (layer "F.Cu") (at 40 10 45)
    (property "Reference" "U5") (property "Value" "Custom")
    (pad "1" smd custom (at 0 0 45) (size 0.5 0.5) (layers "F.Cu") (net 2 "+12V")
      (primitives
        stray
        (gr_rect (start 0 0))
        (gr_poly (pts (xy 0 0) (xy 1 0) (xy 1 1)) (width 0.1) (fill yes))
        (gr_poly (pts (xy 0 0) (xy 1 0) (xy 1 -1)) (width 0) (fill none))
        (gr_poly (pts (xy 0 0) (xy 1.5 0.2) (xy 0.4 -1.2)) (fill none))
        (gr_poly (pts (xy 0 0) (xy 1 0)) (width 0))
        (gr_poly (pts (xy 0 0) (xy 0.6 0) (xy 0.6 0.3)) (width 0.001) (fill none))
        (gr_rect (start -1 -0.8) (end -0.4 -0.55) (stroke (width 0.2)) (fill none))
        (gr_rect (start -2 -1.7) (end -1.4 -1.5) (width 0) (fill solid))
        (gr_rect (start -2.5 -2.2) (end -2.1 -2.05) (width 0.001) (fill none))
        (gr_circle (center 0 2) (end 0.3 2.4) (width 0.1) (fill none))
        (gr_circle (center 2 2) (end 2.2 2) (width 0.5) (fill none))
        (gr_circle (center 3 3) (end 3.2 3) (width 0.4) (fill none))
        (gr_circle (center -2 2) (end -1.8 2) (width 0.05) (fill yes))
        (gr_line (start 0 0) (end 2 0) (width 0))
        (gr_line (start 0 0) (end 0 -2) (width 0.3))
        (gr_arc (start 0 0) (mid 0.5 0.5) (end 1 0) (width 0.1))
        (gr_arc (start 0 0) (mid 1 0) (end 2 0) (width 0))
        (gr_arc (start 0 0) (end 1 0) (width 0.1))
        (junk 1 2)))
    (pad "2" smd rect (at 0 3.2) (size 0.6 0.6) (layers "F.Cu") (net 1 "GND")))
  (footprint "Mech:NOREF" (layer "F.Cu") (at 80 40))
  (segment (start 8.25 9.25) (end 5 9.25) (width 0.25) (layer "F.Cu") (net 2))
  (segment (start 18.4 10) (end 12 10) (width 0.4) (layer "F.Cu") (net 8))
  (segment (start 59.5 30) (end 62 31) (width 0.25) (layer "F.Cu") (net 9))
  (segment (start 60.5 30) (end 63 31) (width 0.15) (layer "F.Cu") (net 10))
  (segment (start 8.25 9.25) (end 19.55 14) (width 0.3) (layer "F.Cu") (net 2))
  (segment (start 8.25 10.75) (end 30 10) (width 0.2) (layer "F.Cu") (net 4))
  (via (at 30 15) (size 0.8) (drill 0.4) (layers "F.Cu" "B.Cu") (net 2))
  (via (at 70 45) (size 1.0) (drill 0.5) (layers "F.Cu" "B.Cu") (net 1))
  (arc (start 40 20) (mid 42 22) (end 44 20) (width 0.3) (layer "F.Cu") (net 2))
)
"""


BOARDS = {"kicad": (pd.demo_kicad_pcb, "d.kicad_pcb"), "altium": (demo_altium_pcb, "demo_ecu_board.PcbDoc"),
          "fine": (lambda: FINE, "fine.kicad_pcb")}
LIMITS = {"default": {}, "hot": dict(rail_v=12.0, brownout_v=11.0, ambient_c=65.0, max_temp_c=95.0, fuse_sf=1.5,
                                     dT_budget_c=10.0)}


def _case(board_name, fan_a, limits):
    make, fname = BOARDS[board_name]
    board = pd.parse_board(make(), fname)
    parsed = {f.name: _sha(json.dumps(_plain(getattr(board, f.name)), sort_keys=True))
              for f in dataclasses.fields(board) if f.name != "text"}
    assignments = pd.auto_assign_net_currents(board, ledger=None)
    auto = _plain(assignments)
    pd.apply_demo_declarations(board, assignments, overrides={"FAN_PWR": {"current_a": fan_a}})
    rep = pd.diagnose(board, assignments, **LIMITS[limits])
    fixed = pd.fix_board(board, assignments, rep, **LIMITS[limits])
    rows = pd.bridge_risk_pairs(board)
    out = {"format": pd.sniff_format(make(), fname), "parsed": parsed,
           "nets": _plain(board.nets), "layers": _plain(board.copper_layers), "thickness": board.board_thickness_mm,
           "n": [len(board.segments), len(board.vias), len(board.footprints), len(board.zones)],
           "auto_assignments": auto, "assignments": _plain(assignments),
           "summary": rep.summary(), "counts": rep.counts(),
           "findings": _plain(rep.findings), "fixes": _plain(rep.fixes), "vias": _plain(rep.via_recommendations),
           "net_reports": _plain(rep.net_reports),
           "fixed": {k: (_sha(v) if isinstance(v, str) and len(v) > 2000 else _plain(v)) for k, v in fixed.items()},
           "diff_pairs": _plain(pd.find_diff_pairs(board)),
           "bridge_rows": _plain(rows), "hitlist": _plain(pd.bridge_hitlist(rows)),
           "bridge_md": pd.bridge_check_md(board, rows), "symptom_md": pd.bridge_symptom_md(rows),
           "bringup": _plain(pd.bringup_measurements(board)), "bringup_md": pd.bringup_sheet_md(board).split("\n"),
           "svg": _sha(pd.board_svg(board, rep)), "svg_plain": _sha(pd.board_svg(board)),
           "svg_applied": _sha(pd.board_svg(board, rep, show_layers=["F.Cu"], width_px=500, height_px=300,
                                            applied=[a.seg_index for a in fixed.get("applied") or []]))}
    if fan_a == 20.0:               # the picked stitching vias written in (KiCad) or listed by hand (Altium), one round
        def digest(fx):
            return {k: (_sha(v) if isinstance(v, str) and len(v) > 2000 else _plain(v)) for k, v in fx.items()}
        picked = list(rep.via_recommendations)[:2]
        try:
            out["fixed_vias"] = digest(pd.fix_board(board, assignments, rep, vias=picked, **LIMITS[limits]))
        except ValueError as e:
            out["fixed_vias"] = str(e)
        out["fixed_one_round"] = digest(pd.fix_board(board, assignments, None, max_rounds=1, **LIMITS[limits]))
    applied = fixed.get("applied", [])
    out["report_md"] = pd.fix_report_md(board, rep, applied, assignments).split("\n")
    if board_name == "fine":
        named = {board.net_name(k): v for k, v in assignments.items() if k}
        out["report_md_named"] = _sha(pd.fix_report_md(board, rep, applied, named))
    return out


def _formulas():
    rows = []
    for i_a in (0.5, 3.0, 12.0):
        for dt in (10.0, 20.0):
            for oz in (0.5, 1.0, 2.0):
                for ext in (True, False):
                    rows.append([i_a, dt, oz, ext, pd.required_area_mil2(i_a, dt, ext),
                                 pd.required_width_mm(i_a, dt, oz, ext), pd.trace_ampacity_a(1.0, dt, oz, ext)])
    vias = [[d, dt, pd.via_ampacity_a(d, dt), pd.vias_needed(5.0, d, dt), pd.via_resistance_ohm(d, 1.6)]
            for d in (0.2, 0.3, 0.6) for dt in (10.0, 20.0)]
    presc = [_plain(pd.prescribe_trace(i_a, dt)) for i_a in (0.2, 2.0, 15.0, 60.0) for dt in (10.0, 20.0)]
    clear = [pd.clearance_required_mm(v) for v in (0.0, 5.0, 15.0, 30.0, 50.0, 100.0, 150.0, 300.0, 500.0, 1000.0)]
    return {"traces": _plain(rows), "vias": _plain(vias), "prescribe": presc, "clearance": _plain(clear)}


def _on_circle(*degs, c=(3.0, 4.0), r=2.0):
    return tuple((c[0] + r * math.cos(math.radians(a)), c[1] + r * math.sin(math.radians(a))) for a in degs)


def _bridges():
    """The bridge screen on the fine-pitch board with tight caps, the custom pad's primitives at three angles, the
    arc and outline helpers on their edge cases, and the ledger load helpers."""
    from types import SimpleNamespace as NS
    board = pd.parse_board(FINE, "fine.kicad_pcb")
    rows = pd.bridge_risk_pairs(board)
    node = [n for n in pd.parse_sexpr(FINE) if isinstance(n, list) and pd._name(n) == "footprint"
            and n[1].value == "Custom:U5"][0]
    pad = [n for n in node if isinstance(n, list) and pd._name(n) == "pad"][0]
    ledger = {"interfaces": {"electrics": {"name": "electrics", "peak_current_a": 12.0, "voltage_v": 12.0,
                                           "notes": "old [electrics: x]"},
                             "cooling": {"name": "cooling", "power_draw_w": 40.0}}}
    rows_in = [{"subsystem": "electrics", "peak_current_a": 10.0, "voltage_v": 12.0, "power_draw_w": ""},
               {"subsystem": "cooling", "peak_current_a": "3", "voltage_v": 12.0, "power_draw_w": 30.0},
               {"subsystem": "aero", "peak_current_a": None, "voltage_v": None, "power_draw_w": float("nan")},
               {"subsystem": " ", "peak_current_a": 1.0}]
    changed = pd.write_loads_to_ledger(ledger, rows_in)
    errors = []
    for bad in ({"subsystem": "x", "peak_current_a": "lots"}, {"subsystem": "x", "voltage_v": -1.0},
                {"subsystem": "x", "power_draw_w": float("inf")}):
        try:
            pd.write_loads_to_ledger({}, [bad])
        except ValueError as e:
            errors.append(str(e))
    fp_ledger = NS(interfaces={"b": NS(peak_current_a=3, voltage_v=None), "a": NS(peak_current_a=None, voltage_v=12),
                               "c": NS(peak_current_a=None, voltage_v=None)})
    return {"rows": _plain(rows), "hitlist": _plain(pd.bridge_hitlist(rows, limit=2, probe=1)),
            "hitlist_all": _plain(pd.bridge_hitlist(rows, limit=50, probe=50)),
            "symptoms": pd.bridge_symptom_md(rows, cap=2), "symptoms_none": pd.bridge_symptom_md([]),
            "check_md": pd.bridge_check_md(board, rows), "check_none": pd.bridge_check_md(board, []),
            "gap": _plain(pd.bridge_risk_pairs(board, max_gap_mm=0.05)),
            "primitives": [_plain(pd._pad_primitives(pad, (1.0, 2.0), a)) for a in (0.0, 30.0, 90.0)],
            "no_primitives": pd._pad_primitives(["pad", "1"], (0.0, 0.0), 0.0),
            "arcs3": [_plain(pd._arc_points_3pt(*p)) for p in (((0, 0), (1, 1), (2, 0)), ((0, 0), (1, -1), (2, 0)),
                                                               ((0, 0), (1, 0), (2, 0)), ((0, 0), (0.001, 0.001), (0, 0.002)),
                                                               ((5, 3), (6, 4.5), (7, 3)), ((7, 3), (6, 4.5), (5, 3)),
                                                               _on_circle(0.0, -9.8, -9.5), _on_circle(0.0, -9.0, -9.5),
                                                               ((-1, 0), (0, 4.999999e-7), (1, 0)))],
            "chord_apart": _plain(pd._chord_segments([(0.0, 1.0), (0.0, -1.0)], width_mm=0.2, layer="F.Cu", net=1)),
            "arcs_c": [_plain(pd._arc_points_center(0.0, 0.0, 2.0, a0, a1)) for a0, a1 in ((0, 90), (90, 0), (0, 360),
                                                                                          (10, 10.5), (-45, 45), (30, 30), (0, -90),
                                                                                          (0, 400), (-30, 700))],
            "capsule": [_plain(pd._capsule_outline(*c)) for c in ((0, 0, 2, 0, 0.5), (0, 0, 0, 0, 0.3), (0, 0, 1, 1, 0.2, 3))],
            "poly_area": [pd._poly_area(p) for p in ([(0, 0), (2, 0), (2, 1)], [(0, 0), (1, 0)], [])],
            "ledger": [changed, _plain(ledger), errors, pd.subsystem_loads(ledger), pd.subsystem_loads({}),
                       pd.subsystem_loads(None), list(pd.ledger_fingerprint(fp_ledger)), list(pd.ledger_fingerprint())]}


def _geometry():
    """Pad outlines of every shape (case, orientation, round-rect ratio, angle, copper offset), a zone's point test
    inside, outside, on and near its edge and on a degenerate outline, the net classes of the fine-pitch board, and
    the trace prescription with every option moved off its default."""
    from types import SimpleNamespace as NS

    def pad(shape, size=(1.2, 0.6), angle=0.0, off=None, rr=None):
        return NS(size=size, shape=shape, rratio=rr, angle_deg=angle, copper_offset=off, at=(1.0, 2.0))
    pads = [pad("circle", (0.8, 0.8)), pad("ROUND"), pad("oval", (0.6, 1.2)), pad("rect", angle=30.0, off=(0.2, -0.1)),
            pad("roundrect"), pad("roundrect", rr=0.1), pad(None), pad("trapezoid", angle=90.0)]
    square = pd.PcbZone(net=1, layer="F.Cu", outline=[(0.0, 0.0), (4.0, 0.0), (4.0, 4.0), (0.0, 4.0)])
    tri = pd.PcbZone(net=1, layer="F.Cu", outline=[(0.0, 0.0), (4.0, 0.0), (0.0, 4.0)])
    flat = pd.PcbZone(net=1, layer="F.Cu", outline=[(0.0, 0.0), (4.0, 0.0)])
    pts = [(2.0, 2.0), (5.0, 2.0), (4.0, 2.0), (2.0, 0.0), (0.0, 0.0), (4.05, 2.0), (2.0, 4.1), (-0.2, -0.2), (3.0, 3.0)]
    board = pd.parse_board(FINE, "fine.kicad_pcb")
    return {"outlines": [_plain(pd._pad_outline(p)) for p in pads] + [_plain(pd._pad_outline(pads[1], n_arc=2))],
            "contains": [[z.contains(p, tol) for p in pts for tol in (0.0, 0.1)] for z in (square, tri, flat)],
            "classes": _plain(pd._net_classes(board)),
            "prescribe": [_plain(pd.prescribe_trace(3.0, 15.0, length_mm=250.0, rail_v=12.0, via_drill_mm=0.5,
                                                    board_thickness_mm=2.4)),
                          _plain(pd.prescribe_trace(0.05)), _plain(pd.prescribe_trace(80.0, 40.0))]}


def _formats():
    """Format sniffing from content (bytes and text, upper and lower case markers) and from the name alone (every
    extension, any case), then parsing from bytes, from undecodable bytes, and refusals for unknown and broken
    native Altium files."""
    from suspension import pcb_altium as alt
    kic, alt_txt = pd.demo_kicad_pcb(), demo_altium_pcb()
    sniff = [pd.sniff_format(d, n) for d, n in (
        (kic, ""), (kic.encode(), "x.bin"), (alt_txt, ""), (alt_txt.encode(), ""), ("|record=Board|", ""),
        ("  ( pcb (version 1))", ""), ("hello", "B.KICAD_PCB"), ("hello", "b.PcbDoc"), (b"hello", "OLD.PCB"),
        ("hello", "notes.txt"), ("hello", None), (alt.OLE_MAGIC + b"\0" * 64, "x"), (alt.OLE_MAGIC.decode("latin-1"), "x"),
        (" " * 19992 + "kicad_pcb", ""), ((" " * 19992 + "kicad_pcb").encode(), ""), ("hello kicad_pcb", ""),
        (b"\xff\xfe kicad_pcb", ""), (b"\xff|Record=Board", ""))]
    parsed = []
    for data, name in ((kic.encode(), "a.kicad_pcb"), (alt_txt.encode("utf-8"), "b.PcbDoc"),
                       (kic.encode().replace(b"kinematik-demo", b"kinematik-\xff-demo"), "c.kicad_pcb"), (memoryview(kic.encode()), "d")):
        b = pd.parse_board(data, name)
        parsed.append([sorted(b.nets.items()), len(b.segments), len(b.footprints)])
    errors = []
    for data, name in (("hello", "x.txt"), (b"\x00\x01", "x.bin"), (alt.OLE_MAGIC + b"\0" * 600, "x.PcbDoc"),
                       (alt.OLE_MAGIC.decode("latin-1") + "\0" * 600, "x.PcbDoc")):
        try:
            pd.parse_board(data, name)
            errors.append(None)
        except ValueError as e:
            errors.append([str(e).count("\n\n"), str(e).split("\n\n")[-1]])   # our own text, not the OLE layer's
    from suspension import pcb_altium_binary as abin
    real = abin.parse_altium_binary
    seen = []

    def fake(exc):
        def f(data):
            seen.append([type(data).__name__, len(data)])
            raise exc
        return f
    try:
        for exc in (abin.AltiumBinaryUnavailable("no olefile"), ValueError("re-save it as ASCII"), ValueError("short read"),
                    KeyError("Board6")):
            abin.parse_altium_binary = fake(exc)
            try:
                pd.parse_board(alt.OLE_MAGIC + b"\0" * 8, "x.PcbDoc")
            except ValueError as e:
                errors.append([str(e).count("\n\n"), str(e).split("\n\n")[0], type(e.__cause__).__name__])
    finally:
        abin.parse_altium_binary = real
    errors.append(seen)
    return {"sniff": sniff, "parsed": parsed, "errors": errors}


def _small():
    """The small helpers on the inputs that tell their variants apart: zone edges at and past the tolerance, polyline
    chords with repeated points, pin sorting across digit runs, refs with dots, pads with no size, the ledger reader
    and writer on partial rows, zero and sub-unit values, and assignment updates by keyword."""
    from types import SimpleNamespace as NS
    square = pd.PcbZone(net=1, layer="F.Cu", outline=[(0.0, 0.0), (4.0, 0.0), (4.0, 4.0), (0.0, 4.0)])
    pts = [(4.25, 2.0), (-0.05, 2.0), (1.0, 4.0), (4.0, 4.0), (2.0, -0.25), (0.0, 2.0)]
    chords = pd._chord_segments([(0.0, 0.0), (0.0, 0.0), (1.0, 0.0), (1.0, 0.0), (1.0, 2.0), (3.0, 2.0)],
                                width_mm=0.2, layer="F.Cu", net=1)
    pins = ["U10.2", "U9.10", "U9.2", "J1.A3", "J1.A10", "R.1.2"]
    na = pd.NetAssignment()
    na.update({2: {"net": "A", "current_a": 1.0}}, x={"net": "B", "current_a": 2.0})
    sd = pd.NetAssignment(net="S", voltage_v=5.0).assume(1.0, "guess")
    sd_out = [sd.setdefault("current_a", 7.0), sd.setdefault("note", "n"), sd.setdefault("note", "m")]
    sd2 = pd.NetAssignment(net="T")
    sd_out += [sd2.setdefault("current_a", 3.0), _plain(dict(sd)), _plain(dict(sd2))]
    ledger = {"interfaces": {"x": None, "y": {"voltage_v": 5.0}, "z": {"name": "z"}}}
    wl = {}
    changed = pd.write_loads_to_ledger(wl, [{"subsystem": ""}, {"subsystem": "a", "peak_current_a": 0.0, "voltage_v": 0.5},
                                             {"subsystem": "b", "power_draw_w": 0.0}])
    try:
        pd.write_loads_to_ledger({}, [{"subsystem": "c", "power_draw_w": -2.0}])
        werr = None
    except ValueError as e:
        werr = str(e)
    fp = pd.ledger_fingerprint(NS(interfaces={"c": NS(), "a": NS(peak_current_a=1.0), "b": NS(voltage_v=3.0)}))
    return {"zone": [square.contains(p, tol) for p in pts for tol in (0.0, 0.25)],
            "chords": _plain(chords), "natural": [pd._natural(p) for p in pins],
            "pairs": [pd._pair_text(("U9.10", "U9.2")), pd._pair_text(("U10.2", "U9.2"))],
            "refs": [pd._ref_of(p) for p in pins], "extent": pd._pad_extent(NS(size=None, shape="rect")),
            "assign": _plain(dict(na)), "loads": [pd.subsystem_loads(ledger), pd.subsystem_loads({"interfaces": None})],
            "write": [changed, _plain(wl), werr], "fingerprint": list(fp),
            "fingerprint_bare": list(pd.ledger_fingerprint(NS())), "setdefault": sd_out}


def _bringup():
    """The bring-up sheet of the fine-pitch board for its supply rails (the default), for named nets and for none."""
    board = pd.parse_board(FINE, "fine.kicad_pcb")
    return {"default": pd.bringup_sheet_md(board).split("\n"), "named": pd.bringup_sheet_md(board, nets=[10]).split("\n"),
            "all": _plain(pd.bringup_measurements(board)), "supply": _plain(pd.bringup_measurements(board, [9]))}


def _patches():
    """apply_fixes on the edges the demo fixes never reach: a fix on a synthetic (arc) segment ahead of real ones, two
    fixes on one span (wider, equal), a widening that would clash with another net, picked vias with and without
    their layers, vias on an Altium board, a board read for diagnosis only, and a file with trailing whitespace. And
    the board picture with pads that have no size, no shape, no net and a layer the palette lacks."""
    import copy
    import dataclasses as dc
    kic = pd.parse_board(pd.demo_kicad_pcb(), "d.kicad_pcb")
    a = pd.auto_assign_net_currents(kic)
    pd.apply_demo_declarations(kic, a, overrides={"FAN_PWR": {"current_a": 20.0}})
    rep = pd.diagnose(kic, a, **LIMITS["hot"])
    fine = pd.parse_board(FINE, "fine.kicad_pcb")
    fine.segments += pd._chord_segments([(0.0, 0.0), (1.0, 0.0)], width_mm=0.2, layer="F.Cu", net=1)
    arc_i = len(fine.segments) - 1                  # a synthetic segment: no width token in the file
    real = [i for i, s in enumerate(fine.segments) if tuple(s.width_span) != (0, 0)]

    def fix(board, i, w, auto=True):
        s = board.segments[i]
        return pd.TraceFix(net=board.net_name(s.net), nid=s.net, seg_index=i, old_width_mm=s.width_mm,
                           new_width_mm=w, layer=s.layer, auto=auto, note="")
    fixes = [fix(fine, arc_i, 0.5), fix(fine, real[0], 0.4), fix(fine, real[0], 0.6), fix(fine, real[1], 0.4),
             fix(fine, real[1], 0.4), fix(fine, real[2], 9.0), fix(fine, real[3], 0.5, auto=False)]
    text, applied = pd.apply_fixes(fine, fixes)
    kfixes = [fix(kic, 0, 0.35), fix(kic, 0, 0.45), fix(kic, 1, 0.4), fix(kic, 1, 0.4), fix(kic, 2, 0.32)]
    ktext, kapplied = pd.apply_fixes(kic, kfixes)
    out_k = [_sha(ktext), _plain(kapplied), [s.width_mm for s in kic.segments[:3]]]
    vias = list(rep.via_recommendations)[:2]
    bare = [dc.replace(v, layers=()) for v in vias[:1]]
    kic.text = kic.text + "\n\n   "
    vtext, vapplied = pd.apply_fixes(kic, [], vias + bare)
    out = {"fine": [_sha(text), _plain(applied), _plain(fixes)], "vias": [_sha(vtext), len(vapplied)], "kicad": out_k}
    alt = pd.parse_board(demo_altium_pcb(), "demo_ecu_board.PcbDoc")
    locked = copy.copy(kic)
    locked.patchable = False
    for board, vs in ((alt, vias), (locked, ())):
        try:
            pd.apply_fixes(board, [], vs)
            out.setdefault("errors", []).append(None)
        except ValueError as e:
            out.setdefault("errors", []).append(str(e))
    odd = pd.parse_board(FINE, "fine.kicad_pcb")
    pads = [p for fp in odd.footprints for p in fp.pads]
    pads[0].size, pads[1].shape, pads[2].net_name, pads[3].layer = None, None, "", "In1.Cu"
    pads[4].shape, pads[4].through = None, True
    out["svg_odd"] = [_sha(pd.board_svg(odd)), _sha(pd.board_svg(odd, show_layers=["In1.Cu", "F.Cu"]))]
    return out


def _crowd():
    """A board drawn small enough that part labels collide: a tight cluster of two-pad parts, a part with no pads, a
    pad-less part off the drawn layer, parts hard against every edge of the frame, and long and one-letter refs."""
    fps = []
    k = 0
    for i in range(4):
        for j in range(3):
            k += 1
            ref = ("C" if (i + j) % 2 else "R") + str(100 + k) if k % 5 else "X"
            fps.append(f'''  (footprint "P:{ref}" (layer "F.Cu") (at {10 + i * 0.9} {10 + j * 0.9})
    (property "Reference" "{ref}")
    (pad "1" smd rect (at -0.2 0) (size 0.3 0.3) (layers "F.Cu") (net 1 "GND"))
    (pad "2" smd rect (at 0.2 0) (size 0.3 0.3) (layers "F.Cu") (net 2 "VCC")))''')
    for ref, x, y in (("EDGE_LEFT_LONG", 0.0, 12.0), ("ER", 30.0, 12.0), ("ET", 15.0, 0.0), ("EB", 15.0, 20.0)):
        fps.append(f'''  (footprint "P:{ref}" (layer "F.Cu") (at {x} {y})
    (property "Reference" "{ref}")
    (pad "1" smd rect (at 0 0) (size 0.5 0.5) (layers "F.Cu") (net 1 "GND")))''')
    fps.append('''  (footprint "P:MH1" (layer "F.Cu") (at 20 10) (property "Reference" "MH1"))''')
    fps.append('''  (footprint "P:MH2" (layer "B.Cu") (at 22 10) (property "Reference" "MH2"))''')
    text = ("(kicad_pcb (version 20240108) (generator \"t\")\n  (general (thickness 1.6))\n"
            "  (layers (0 \"F.Cu\" signal) (31 \"B.Cu\" signal))\n  (net 0 \"\") (net 1 \"GND\") (net 2 \"VCC\")\n"
            + "\n".join(fps) + "\n)\n")
    board = pd.parse_board(text, "crowd.kicad_pcb")
    return {"svg": [_sha(pd.board_svg(board, width_px=w, height_px=h, show_layers=ly))
                    for w, h, ly in ((760, 440, None), (300, 200, None), (200, 400, ["F.Cu"]), (500, 120, ["B.Cu"]))],
            "bbox": _plain(board.bbox())}


# A KiCad 5 board: an atom and a setup block first, net-class via drills and clearances (one class with neither), a net
# with no name and one with a word for an id, tracks missing a layer or with no usable width, vias with no drill, size
# or layers, a legacy pour stroked back to its minimum width, an unfilled pour, and a `module` with KiCad 5 fp_text.
LEGACY = """(kicad_pcb stray (setup (via_drill 0.4)) (version 20171130) (host pcbnew 5.1)
  (general (thickness 1.2))
  (layers (0 F.Cu signal) (31 B.Cu signal) (44 Edge.Cuts user))
  (net 0 "") (net 1 GND) (net 2 VBAT) (net 3) (net x "BAD") (net 4 "SIG") (net 5 XQ)
  (net_class Default "" (clearance 0.2) (via_drill 0.5) (add_net VBAT) (add_net "SIG"))
  (net_class Wide "" (clearance 0.45) (add_net GND))
  (net_class Bare "" (add_net SIG))
  (net_class Odd "" (clearance 0.6) (via_drill 0.7) (add_net "\\"XQ\\"") (add_net " SIG "))
  (segment (start 0 0) (end 5 0) (width 0.25) (layer B.Cu) (net 2))
  (segment (start 0 1) (end 5 1) (width 0.25) (net 1))
  (segment (start 0 2) (end 5 2) (width 0) (layer F.Cu) (net 1))
  (segment (start 0 3) (end 5 3) (width nan) (layer F.Cu) (net 1))
  (segment (start 0 4) (end 5 4) (layer F.Cu) (net 1))
  (segment (start 0 5) (end 5 5) (width 0.3) (layer F.Cu) (net 4))
  (segment (start 0 6 7) (end 5 6 8) (width 0.3) (layer F.Cu) (net 4))
  (segment (start 0 7) (end 5 7) (width) (layer F.Cu) (net 4))
  (segment (start 0 8) (end 5 8) (width 0.2) (layer F.Cu) (net 9))
  (arc (start 10 0) (mid 11 1) (end 12 0) (width 0.2) (layer B.Cu) (net 1))
  (arc (start 10 2) (mid 11 3) (end 12 2) (width 0.2) (net 1))
  (arc (start 10 4) (end 12 4) (width 0.2) (layer F.Cu) (net 1))
  (arc (mid 11 5) (end 12 4) (width 0.2) (layer F.Cu) (net 1))
  (arc (start 10 4) (mid 11 5) (width 0.2) (layer F.Cu) (net 1))
  (arc (start 10 4) (mid 11 5) (end 12 4) (layer F.Cu) (net 1))
  (arc (start 10 4) (mid 11 5) (end 12 4) (width 0.2) (layer F.Cu))
  (arc (start 10 6) (mid 11 7) (end 12 6) (width 0) (layer F.Cu) (net 1))
  (arc (start 10 8) (mid 11 9) (end 12 8) (width) (layer F.Cu) (net 1))
  (arc (start 10 10 1) (mid 11 11 2) (end 12 10 3) (width 0.2) (layer F.Cu) (net 1))
  (via (at 1 1) (size 0.8) (layers F.Cu B.Cu) (net 2))
  (via (at 2 1) (size 0.8) (drill 0.35) (layers F.Cu B.Cu) (net 1))
  (via (at 3 1) (layers F.Cu B.Cu) (net 1))
  (via (at 4 1) (size 0.7) (net 4))
  (via (at 5 1) (size 0.7))
  (via (at 6 1) (size 0.7) (net 5))
  (module R7 (layer F.Cu) (at 10 10 90)
    (fp_text reference R7 (at 0 0)) (fp_text value 4k7 (at 0 1)) (fp_text user note (at 0 2)) (fp_text reference)
    (pad 1 smd rect (at -1 0) (size 1 1) (layers F.Cu) (net 2 VBAT))
    (pad 2 smd rect (at 1 0) (size 1 1) (layers F.Cu) (net 1 GND)))
  (zone (net 1) (net_name GND) (layer F.Cu) (min_thickness 0.3)
    (polygon (pts (xy 0 10) (xy 8 10) (xy 8 18) (xy 0 18)))
    (filled_polygon (pts (xy 1 11) (xy 7 11) (xy 7 17) (xy 1 17))))
  (zone (net 2) (net_name VBAT) (layer B.Cu)
    (filled_polygon (pts (xy 1 21) (xy 7 21) (xy 7 27))))
  (zone (net 4) (net_name SIG) (layer F.Cu) (polygon (pts (xy 20 0) (xy 25 0) (xy 25 5))))
  (zone (net 77) (net_name X) (layer F.Cu) (polygon (pts (xy 30 0) (xy 35 0) (xy 35 5))))
)
"""

# A KiCad 6 board whose first child is a net (the reader must not skip it), with a filled pour that states its stroke.
MODERN = """(kicad_pcb (net 1 "GND") (version 20211014) (generator pcbnew) (setup (pad_to_mask_clearance 0))
  (via (size 0.6) (net 2))
  (zone (net) (layer "F.Cu") (polygon (pts (xy 0 70) (xy 4 70) (xy 4 74))))
  (zone (layers "\\"X3.Cu\\"" " F.Cu " "\\"In2.Cu\\"") (net 1) (filled_polygon (pts (xy 0 80 1) (xy 4 80 2) (xy 4 84 3))))
  (net 2 "VCC")
  (segment (start 0 0) (end 5 0) (width 0.25) (layer "F.Cu") (net 2))
  (via (at 1 1) (size 0.6) (net 2))
  (via (at 2 1 0) (size 0.6) (layers) (net 2))
  (via (at 3 1) (size 0.6) (net 9))
  (zone (net 2) (net_name "VCC") (layers "F.Cu" "B.Cu" "F.SilkS") (fill yes (thermal_bridge_width 0.3))
    (filled_polygon (layer "B.Cu") (pts (xy 20 0) (xy 24 0) (xy 24 4)))
    (filled_polygon (layer "F.Mask") (pts (xy 30 0) (xy 34 0) (xy 34 4)))
    (filled_polygon (layer "\\"XIn1.Cu\\"") (pts (xy 40 0) (xy 44 0) (xy 44 4)))
    (filled_polygon (pts (xy 50 0) (xy 54 0)))
    (filled_polygon (layer "F.Cu"))
    (filled_polygon (pts (xy 60 0) (xy 64 0) (xy 64 4))))
  (zone (net 2) (net_name "VCC") (layer "F.SilkS") (fill yes (thermal_bridge_width 0))
    (filled_polygon (pts (xy 70 0) (xy 74 0) (xy 74 4))))
  (zone (net 2) (net_name "VCC") (layer "F.Cu") (fill yes (thermal_bridge_width))
    (filled_polygon (pts (xy 80 0) (xy 84 0) (xy 84 4))))
  (zone (net 0) (net_name "") (layer "F.Cu") (polygon (pts (xy 90 0) (xy 94 0) (xy 94 4))))
  (zone (net 1) (net_name "GND") (layer "F.Cu") (keepout (tracks not_allowed)) (polygon (pts (xy 0 50) (xy 4 50) (xy 4 54))))
  (zone (net) (layer "F.Cu") (polygon (pts (xy 0 60) (xy 4 60) (xy 4 64))))
  (zone (net 1) (net_name "GND") (layer "F.Cu") (filled_areas_thickness yes) (min_thickness 0.25)
    (polygon (pts (xy 0 10) (xy 8 10) (xy 8 18)))
    (filled_polygon (layer "F.Cu") (pts (xy 1 11) (xy 7 11) (xy 7 17))))
  (zone (net 1) (net_name "GND") (layer "B.Cu") (filled_areas_thickness no)
    (filled_polygon (pts (xy 1 11) (xy 7 11) (xy 7 17))))
  (zone (net 1) (net_name "GND") (layer "B.Cu") (filled_areas_thickness yes)
    (filled_polygon (pts (xy 1 31) (xy 7 31) (xy 7 37))))
)
"""

# The last KiCad 5 file version, whose filled pours are already true to size.
EDGE = """(kicad_pcb (setup (via_drill 0.45)) (version 20200811) (net 1 "GND")
  (via (at 1 1) (size 0.6) (net 1))
  (segment (start 0 0) (end 1 0) (width 0.2) (layer "F.Cu") (net "\\"XQX\\""))
  (segment (start 0 1) (end 1 1) (width 0.2) (layer "F.Cu") (net "  \\"Q\\"  "))
  (segment (start 0 2) (end 1 2) (width 0.2) (layer "F.Cu") (net ""))
  (segment (start 0 3) (end 1 3) (width 0.2) (layer "F.Cu") (net))
  (zone (net 1) (layer "F.Cu") (min_thickness 0.3) (filled_polygon (pts (xy 0 0) (xy 4 0) (xy 4 4))))
  (zone (net 1) (layer "B.Cu") (polygon (pts (xy 0 0) (xy 4 0) (xy 4 4)))))"""


UNFILLED = "(kicad_pcb (version 20211014) " + " ".join(f'(net {i} "N{i}")' for i in range(1, 9)) + " " + " ".join(
    f'(zone (net {i}) (layer "F.Cu") (polygon (pts (xy {i * 10} 0) (xy {i * 10 + 4} 0) (xy {i * 10 + 4} 4))))' for i in range(1, 9)) + ")"
MANY_EMPTY = UNFILLED[:-1] + ' (zone (net 1) (layer "B.Cu") (filled_polygon (pts (xy 0 0) (xy 4 0) (xy 4 4)))))'
EMPTY6 = MANY_EMPTY.replace('(zone (net 7)', '(zone (net 1)').replace('(zone (net 8)', '(zone (net 1)')
EMPTY7 = MANY_EMPTY.replace('(zone (net 8)', '(zone (net 1)')
NOLAYER = '(kicad_pcb (version 20211014) (net 1 "A") (zone (net 1) (filled_polygon (pts (xy 0 0) (xy 4 0) (xy 4 4)))))'


V10 = """(kicad_pcb (version 20250101)
  (segment (start 0 0) (end 1 0) (width 0.2) (layer "F.Cu") (net "VCC"))
  (segment (start 0 1) (end 1 1) (width 0.2) (layer "F.Cu") (net "GND"))
  (segment (start 0 2) (end 1 2) (width 0.2) (layer "F.Cu") (net "VCC"))
  (footprint "R:R1" (layer "F.Cu") (at 5 5) (property "Reference" "R1")
    (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net "GND"))
    (pad "2" smd rect (at 1 0) (size 1 1) (layers "F.Cu") (net "NEW"))))"""


# Footprints read on their own: KiCad 5 text, odd pad words and orders, offsets, ratios, nets in both dialects.
FOOTPRINTS = ["""(footprint "A" (layer) (at 10 20 30)
  (fp_text reference R7 (at 0 0)) (fp_text value 4k7 (at 0 1)) (fp_text user note) (fp_text reference) (property "Reference")
  (pad "1" smd roundrect (at 1 2 90) (size 1 0.5) (roundrect_rratio 0.7) (layers "F.Cu" "F.Mask") (net 5 "VCC"))
  (pad smd trapezoid (at -1 0.5) (layers "B.Cu") (net "SIG"))
  (pad "3" thru_hole oval (at 0 3 30) (size 2 1) (drill 1 (offset 0.3 0.1)) (layers "F.Cu" "B.Cu") (net x))
  (pad "4" np_thru_hole circle (at 2 0) (size 1 1) (layers "*.Cu" "*.Mask"))
  (pad "5" smd custom (at 0 0) (size 0.5 0.5) (layers B.Cu) (net 7 "-12")
    (primitives (gr_line (start 0 0) (end 1 0) (width 0.2))))
  (pad "6" smd rect (at 1 1) (size 1 1) (layers "F.Cu") (net "  QUOTED  "))
  (pad "7" smd oval (at 2 2) (roundrect_rratio -1) (layers "F.SilkS"))
  (pad "8" smd x circle (at 3 3) (size 1 2) (roundrect_rratio) (layers F.Cu) (net 3))
  (pad "9" rect smd (at 4 4 45) (size 1 2) (drill 0.5 (offset 1)) (layers F.Cu) (net "12"))
  (pad "10" thru_hole rect (at 5 5 90) (size 1 2) (drill 0.5 (offset 0.2 0.4)) (layers *.Cu) (net)))""",
              """(footprint "B" (layer "B.Cu") (property "Reference" "U1") (property "Value" "MCU") (property "Datasheet" "x")
  (property "value" "low") (property "Footprint") (pad "1" smd rect (layers B.Cu) (net 2 "B")))""",
              """(footprint "C" (pad "1" smd circle (at 1 1) (size 0.5 0.5))
  (pad (at 2 2))
  (pad "2" np_thru_hole circle (at 3 3) (size 1 1) (layers "F.Cu" "F.CuX"))
  (pad "3" smd rect (at 4 4) (size 1 2 3) (layers " B.Cu " "\\"X1.Cu\\"") (net "\\"XQX\\""))
  (pad "4" thru_hole rect (at 5 5) (size 1 1) (drill 0.5 (offset 0.25 0.1)) (layers "*.Cu") (net "\\"Q\\""))
  (pad "5" smd rect (at 6 6) (size 1 1) (layers "F.Cu") (net "X12"))
  (pad "7" smd rect (at 8 8) (size 1 1) (layers F.Cu) (primitives (gr_line (start 0 0) (end 1 0) (width 0.2))))
  (pad "6" thru_hole custom (at 7 7 30) (size 1 1) (drill 0.5 (offset 0.3 -0.2)) (layers "*.Cu") (net 2 "B")
    (primitives (gr_poly (pts (xy 0 0) (xy 1 0) (xy 0 1))))))"""]


def _parsers():
    """The KiCad reader on a KiCad 5 and a KiCad 6 board (every parsed field, the net-class clearances and the notes),
    footprints read on their own with and without a net resolver, the s-expression reader's refusals, and the small
    helpers the reader leans on."""
    out = {}
    for name, text in (("legacy", LEGACY), ("modern", MODERN), ("edge", EDGE), ("v10", V10), ("unfilled", UNFILLED),
                       ("many_empty", MANY_EMPTY), ("empty6", EMPTY6), ("empty7", EMPTY7), ("nolayer", NOLAYER)):
        b = pd.parse_kicad_pcb(text)
        out[name] = {"board": _plain(b), "clearance": _plain(getattr(b, "clearance_mm", None)),
                     "routed": b.routed_net_ids(), "names": [b.net_name(i) for i in (0, 1, 2, 99)]}
    nodes = [pd.parse_sexpr(f) for f in FOOTPRINTS]
    out["footprints"] = [_plain(pd._parse_footprint(n)) for n in nodes]
    ring = pd.parse_sexpr("""(pad "1" smd custom (primitives (gr_circle (center 0 2) (end 1 2) (width 2) (fill none))
        (gr_circle (center 0 5) (end 1 5) (width 1.9) (fill none))))""")
    out["ring"] = _plain(pd._pad_primitives(ring, (0.0, 0.0), 0.0))
    out["footprints_ref"] = [_plain(pd._parse_footprint(n, lambda nt: len(nt))) for n in nodes]
    errs = []
    for text in ("(a (b)", "(a))", "x", "(a) (b)", r'(net 1 "A\"B")', '(a "unterminated', "(a\t(b\r\n c))"):
        try:
            errs.append(_plain(pd.parse_sexpr(text)))
        except ValueError as e:
            errs.append(str(e))
    out["sexpr"] = errs
    out["tokens"] = [_plain(list(pd._tokenize(s))) for s in ('(a "b\\\\"c" d)', 'x"y"(z)', '"a\\\\', "a b\tc\rd\ne", '"a\\')]
    out["floats"] = [pd._floats(pd.parse_sexpr(s), c) for s in ("(at 1 nan 2 inf x 1e999 3)", "(at)") for c in (None, 2, 5)]
    out["names"] = [pd._name(n) for n in ([], [[pd.Atom("a", 0, 1)]], pd.parse_sexpr("((a) b)"), pd.parse_sexpr("(b c)"))]
    for bad in ("(pcb_thing)", "(kicad_pcb)", "(pcb (version 1))"):
        try:
            out.setdefault("not_kicad", []).append(len(pd.parse_kicad_pcb(bad).copper_layers))
        except ValueError as e:
            out.setdefault("not_kicad", []).append(str(e))
    return out


def _conflict():
    """copper_conflict probed at three distances beside every track, pad, via and pour corner and edge of the
    fine-pitch board (plus pours, an unnetted pad and a blind via), on three layers, for several nets; then again with
    high-voltage nets (one at exactly 60 V) and net-class clearances on every net, and with each track skipped."""
    board = pd.parse_board(FINE, "fine.kicad_pcb")
    board.zones += [pd.PcbZone(net=3, layer="F.Cu", outline=[(80.0, 0.0), (90.0, 0.0), (90.0, 10.0), (80.0, 10.0)]),
                    pd.PcbZone(net=5, layer="F.Cu", outline=[(95.0, 0.0), (99.0, 0.0)]),
                    pd.PcbZone(net=1, layer="B.Cu", outline=[(80.0, 0.0), (90.0, 0.0), (90.0, 10.0)])]
    board.vias.append(pd.PcbVia(net=3, at=(75.0, 20.0), size_mm=0.6, drill_mm=0.3, layers=("F.Cu", "In1.Cu")))
    board.footprints.append(pd.PcbFootprint(ref="MH1", value="", layer="F.Cu", at=(75.0, 30.0),
                                            pads=[pd.PcbPad(number="1", net=0, net_name="", at=(75.0, 30.0), size=(1.0, 1.0))]))
    objs = ([((s.start[0] + s.end[0]) / 2, (s.start[1] + s.end[1]) / 2) for s in board.segments]
            + [p.at for fp in board.footprints for p in fp.pads] + [v.at for v in board.vias]
            + [q for z in board.zones for a, b in zip(z.outline, z.outline[1:] + z.outline[:1])
               for q in (a, ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2))])

    def sweep(**kw):
        return [pd.copper_conflict(board, nid, (x + d, y), (x + d, y + 0.1), 0.1, ly, **kw)
                for (x, y) in objs for d in (0.25, 0.6, 1.2) for nid in (0, 1, 2, 4) for ly in ("F.Cu", "B.Cu", "In1.Cu")]
    plain = sweep()
    board.net_voltage_v = {2: 400.0, 5: -500.0, 3: 60.0, 1: 60.5}
    board.clearance_mm = {1: 0.3, 2: 0.9, 4: 0.9, 5: 0.6, 9: 0.5}
    rules = sweep(min_clear_mm=0.1)
    alone = {}
    full = (board.segments, board.footprints, board.vias, board.zones)
    for kind in ("segments", "footprints", "vias", "zones"):
        board.segments, board.footprints, board.vias, board.zones = (x if k == kind else []
                                                                       for k, x in zip(("segments", "footprints", "vias", "zones"), full))
        alone[kind] = _sha(json.dumps(_plain(sweep(min_clear_mm=0.1))))
    board.segments, board.footprints, board.vias, board.zones = full
    skip = [pd.copper_conflict(board, 0, board.segments[i].start, board.segments[i].end, 0.1, board.segments[i].layer,
                               skip_segment=j) for i in range(len(board.segments)) for j in (-1, i)]
    return {"plain": [sum(r is not None for r in plain), _sha(json.dumps(_plain(plain)))],
            "rules": [sum(r is not None for r in rules), _sha(json.dumps(_plain(rules)))], "skip": _plain(skip),
            "alone": alone}


def _units():
    """Small public helpers on the inputs that tell their variants apart: a net declared from nothing, findings made
    worse, a point inside polygons (on vertices, edges and a horizontal edge), and the demo declarations on a board
    that has some of the demo's nets, with overrides that add, change and add only a voltage."""
    from types import SimpleNamespace as NS
    a = {}
    decl = [_plain(pd.declare_net_current(a, 7, 2)), _plain(pd.declare_net_current(a, 7, 3.5, voltage_v=12)),
            _plain(pd.declare_net_current(a, 8, 1, source="x"))]

    def rep(*fs):
        return NS(findings=[NS(check=c, severity=pd.Severity(s), tag=i) for i, (c, s) in enumerate(fs)])
    before = rep(("a", "warning"), ("a", "info"), ("b", "fail"), ("c", "missing"), ("d", "ok"))
    after = rep(("a", "warning"), ("a", "fail"), ("b", "fail"), ("c", "warning"), ("e", "warning"), ("f", "missing"),
                ("d", "warning"), ("g", "info"), ("h", "fail"))
    worse = [f.tag for f in pd._worse_findings(before, after)]
    worse_empty = [f.tag for f in pd._worse_findings(rep(), after)]
    sq = [(0.0, 0.0), (4.0, 0.0), (4.0, 4.0), (0.0, 4.0)]
    zig = [(0.0, 0.0), (6.0, 0.0), (6.0, 2.0), (3.0, 1.0), (0.0, 2.0)]
    probes = [(2.0, 2.0), (4.0, 2.0), (0.0, 2.0), (2.0, 0.0), (2.0, 4.0), (5.0, 1.0), (3.0, 1.5), (3.0, 0.5),
              (1.0, 1.0), (-1.0, 1.0), (3.0, 1.0), (6.0, 1.0)]
    inside = [[pd._inside(p, poly) for p in probes] for poly in (sq, zig, sq[::-1], zig[1:] + zig[:1])]
    board = pd.parse_board(pd.demo_kicad_pcb(), "d.kicad_pcb")
    names = sorted(board.nets.values())
    asg = pd.auto_assign_net_currents(board)
    keep = {nid: v for nid, v in list(asg.items())[:3]}
    fan = board.net_id("FAN_PWR")
    keep[fan] = {**asg.get(fan, {}), "net": "Fan (hand-named)"}
    demo = []
    for ov in (None, {"FAN_PWR": {"current_a": 3.0, "voltage_v": 24.0}, "NOT_A_NET": {"current_a": 1.0},
                      names[1]: {"voltage_v": 9.0}, names[2]: {"current_a": 0.5}}):
        demo.append(_plain(pd.apply_demo_declarations(board, {k: pd.NetAssignment(v) for k, v in keep.items()}, ov)))
    hv = board.net_id("HV_INV_SENSE")
    only = {hv: pd.NetAssignment(net="", voltage_v=1.0)} if hv is not None else {}
    demo.append(_plain(pd.apply_demo_declarations(board, only)))
    seg = pd.PcbSegment(net=1, layer="F.Cu", width_mm=0.2, start=(1.0, 2.0), end=(3.0, -4.0))
    via = pd.PcbVia(net=1, at=(10.0, -5.0), size_mm=0.6, drill_mm=0.3)
    fp = pd.PcbFootprint(ref="R1", value="", layer="F.Cu", at=(-7.0, 20.0))
    boxes = [pd.PcbBoard(text="", segments=s_, vias=v_, footprints=f_).bbox()
             for s_, v_, f_ in (([], [], []), ([seg], [], []), ([], [via], []), ([], [], [fp]), ([seg], [via], [fp]),
                                ([seg, pd.PcbSegment(net=1, layer="F.Cu", width_mm=0.2, start=(-2.0, 9.0), end=(0.0, 0.0))],
                                 [], []))]
    tokens = [pd.PcbSegment(net=1, layer="F.Cu", width_mm=0.2, start=(0, 0), end=(1, 1), width_scale_mm=sc,
                            width_unit=u).width_token(0.254) for sc, u in ((1.0, ""), (0.0254, "mil"), (0.0, "x"), (None, ""))]
    pos = []
    for raw in ("0.25", "0", "-1", "nan", "inf", "abc", 3):
        try:
            pos.append(pd._positive(raw))
        except ValueError as e:
            pos.append(str(e))
    return {"node_keys": [pd._node_key("F.Cu", p) for p in ((1.234, 5.678), (-0.005, 2.0), (10.0, 10.004))],
            "declare": decl, "worse": worse, "worse_empty": worse_empty, "inside": inside, "demo": demo,
            "bbox": _plain(boxes), "tokens": tokens, "positive": pos,
            "area": [pd.required_area_mil2(i, dt, True) for i, dt in ((1.0, 0.0), (0.0, 10.0), (-1.0, 10.0), (1.0, -5.0), (1.0, 10.0))]}


def _many_pads(n=70):
    """A GND pour with more pads than the Doctor searches (the last one far in the corner)."""
    pads = []
    for i in range(n):
        x, y = {29: (9.5, 9.5), n - 1: (0.4, 9.6)}.get(i, (1.0 + (i % 10) * 0.8, 1.0 + (i // 10) * 0.8))
        pads.append(f'(pad "{i + 1}" smd rect (at {x:.2f} {y:.2f}) (size 0.3 0.3) (layers "F.Cu") (net 1 "GND"))')
    return ('(kicad_pcb (version 20240108) (net 0 "") (net 1 "GND")\n (footprint "X:U1" (layer "F.Cu") (at 0 0) '
            '(property "Reference" "U1")\n  ' + "\n  ".join(pads) + ')\n (zone (net 1) (net_name "GND") (layer "F.Cu") '
            '(filled_polygon (layer "F.Cu") (pts (xy 0 0) (xy 10 0) (xy 10 10) (xy 0 10)))))')


def _sizing():
    """The sizing formulas at and around zero, the segment distance over a spread of pairs (short, long, crossing,
    degenerate), a declared current on a net that already has an assignment, the ledger load reader and writer on the
    rows that tell their branches apart, and the pour resistance of a net with more pads than the search takes."""
    rs = np.random.RandomState(7)
    quads = [tuple(tuple(map(float, rs.uniform(-1.0, 3.0, 2))) for _ in range(4)) for _ in range(60)]
    quads += [((0.0, 0.0), (0.0, 0.0), (2.0, 1.0), (3.0, 1.0)), ((5.0, 5.0), (5.0, 5.0), (6.0, 7.0), (6.0, 7.0)),
              ((0.0, 0.0), (4.0, 0.0), (1.0, -1.0), (1.0, 1.0)), ((10.0, 10.0), (10.5, 10.2), (9.0, 11.0), (12.0, 11.0))]
    a = {9: pd.NetAssignment(net="FAN", voltage_v=12.0, current_a=1.0, extra="keep")}
    pd.declare_net_current(a, 9, 2.0)
    led = {"interfaces": {"x": {"notes": "old  [electrics: x]", "peak_current_a": 1.0}}}
    changed = pd.write_loads_to_ledger(led, [{"subsystem": None, "peak_current_a": 2.0},
                                             {"subsystem": "x", "peak_current_a": 3.0}])
    errs = []
    for bad in ({"subsystem": "y", "peak_current_a": -2.0}, {"subsystem": "y", "voltage_v": float("inf")}):
        try:
            pd.write_loads_to_ledger({}, [bad])
        except ValueError as e:
            errs.append(str(e))
    loads = pd.subsystem_loads({"interfaces": {"za": {"peak_current_a": 1.0}, "zb": {"voltage_v": 5.0},
                                               "zc": {"power_draw_w": 3.0}, "zd": {"notes": "x"}, "ze": None}})
    many = pd.parse_board(_many_pads(), "m.kicad_pcb")
    pour = pd.pour_net_resistance(many, 1)
    return {"area": [pd.required_area_mil2(i, dt, True) for i in (-1.0, 0.0, 2.0) for dt in (-1.0, 0.0, 0.5, 1.0, 10.0)],
            "width": [pd.required_width_mm(2.0, 10.0, oz, True) for oz in (0.0, 1.0)],
            "ampacity": [pd.trace_ampacity_a(w, dt, oz, True) for w in (-0.2, 0.0, 0.01, 0.3) for dt in (-1.0, 0.0, 0.5, 10.0)
                         for oz in (-1.0, 0.0, 0.5)],
            "vias": [pd.vias_needed(5.0, 0.0, 10.0), pd.vias_needed(5.0, 0.3, 0.0), pd.vias_needed(5.0, 0.3, 10.0, plating_mm=0.05),
                     pd.vias_needed(0.0, 0.3, 10.0)],
            "segdist": [pd._seg_seg_dist_2d(*q) for q in quads],
            "declared": _plain(dict(a[9])), "write": [changed, _plain(led), errs], "loads": loads,
            "pour": _plain({k: pour[k] for k in ("r_ohm", "pair")}) if pour else None}


# Vias to stitch beside: a free one, one hemmed in by another net's tracks on either side at several distances, one
# listing no layers and one blind to an inner layer, and a pad of a third net in the ring.
VIAS = """(kicad_pcb (version 20240108) (net 0 "") (net 1 "PWR") (net 2 "SIG") (net 3 "AUX")
  (via (at 10 10) (size 0.8) (drill 0.4) (layers "F.Cu" "B.Cu") (net 1))
  (via (at 20 10) (size 0.8) (drill 0.4) (layers "F.Cu" "B.Cu") (net 1))
  (segment (start 21.3 5) (end 21.3 15) (width 0.2) (layer "F.Cu") (net 2))
  (segment (start 15 8.95) (end 25 8.95) (width 0.2) (layer "B.Cu") (net 2))
  (segment (start 18.3 5) (end 18.3 15) (width 0.2) (layer "F.Cu") (net 2))
  (via (at 30 10) (size 0.6) (drill 0.3) (layers "F.Cu" "In1.Cu") (net 1))
  (segment (start 30 11.6) (end 31.5 11.6) (width 0.2) (layer "B.Cu") (net 2))
  (segment (start 28.4 9) (end 28.4 11) (width 0.2) (layer "In1.Cu") (net 2))
  (via (at 40 10) (size 1.0) (drill 0.5) (net 1))
  (segment (start 41.5 8) (end 41.5 12) (width 0.25) (layer "F.Cu") (net 2))
  (segment (start 10 0) (end 10.9 0) (width 0.2) (layer "F.Cu") (net 3))
  (footprint "P:R1" (layer "F.Cu") (at 9 11) (property "Reference" "R1")
    (pad "1" smd rect (at 0 0) (size 0.3 0.3) (layers "F.Cu") (net 3 "AUX")))
)"""


def _vias():
    """Stitching vias asked for in every number, on the board above (with its blind via, its via of no layers and
    tracks at the edge of each clearance) and with stubs of two widths; and apply_fixes keeping the widest of several
    fixes on one span whichever order they come in."""
    board = pd.parse_board(VIAS, "v.kicad_pcb")
    board.vias[3].layers = ()
    picks = {f"{n}_{sw:g}": _plain(pd.recommend_stitching_vias(board, 1, n, sw)) for n in (-1, 0, 1, 3, 9, 40)
             for sw in (0.2, 0.9)}
    none = pd.recommend_stitching_vias(board, 2, 4, 0.2)
    fine = pd.parse_board(FINE, "fine.kicad_pcb")
    arc = [i for i, s in enumerate(fine.segments) if s.from_arc and tuple(s.width_span) != (0, 0)]   # one span

    def fix(i, w):
        s = fine.segments[i]
        return pd.TraceFix(net=fine.net_name(s.net), nid=s.net, seg_index=i, old_width_mm=s.width_mm, new_width_mm=w,
                           layer=s.layer, auto=True, note="")
    orders = []
    for ws in ((0.6, 0.4), (0.4, 0.6), (0.5, 0.5, 0.3)):
        text, applied = pd.apply_fixes(fine, [fix(i, w) for i, w in zip(arc, ws)])
        orders.append([text[fine.segments[arc[0]].width_span[0] - 8:fine.segments[arc[0]].width_span[1] + 2], len(applied)])
    vfs = [pd.ViaFix(net="PWR", nid=1, at=(12.0, 12.0), size_mm=0.6, drill_mm=0.3, layers=ls, joins=(10.0, 10.0),
                     stub_width_mm=0.3, note="") for ls in ((), ("F.Cu",), ("F.Cu", "In1.Cu"), ("F.Cu", "In1.Cu", "B.Cu"))]
    board.text = "\n\n  " + board.text
    vtext, vapplied = pd.apply_fixes(board, [], vfs)
    return {"picks": picks, "none": none, "orders": orders, "written": vtext[len(VIAS) + 3:].split("\n"),
            "n_written": len(vapplied)}


# Three long thin feeds, two carrying declared amps, and a via to stitch beside.
FEEDS = """(kicad_pcb (version 20221018) (layers (0 "F.Cu" signal) (31 "B.Cu" signal))
  (net 0 "") (net 1 "PWR") (net 2 "SIG") (net 3 "AUX")
  (segment (start 0 0) (end 30 0) (width 0.2) (layer "F.Cu") (net 1))
  (segment (start 0 10) (end 30 10) (width 0.2) (layer "F.Cu") (net 3))
  (segment (start 0 20) (end 30 20) (width 0.2) (layer "F.Cu") (net 2))
  (via (at 30 0) (size 0.8) (drill 0.4) (layers "F.Cu" "B.Cu") (net 1))
  (segment (start 30 0) (end 40 0) (width 0.2) (layer "B.Cu") (net 1))
)"""


def _fixflow():
    """fix_board's verification loop with the re-diagnosis stood in for: a later round that finds one more fix, a
    widening that makes a finding worse (named by check, by message, or by nothing), picked vias that make the board
    worse or not, vias on an Altium board, no rounds at all; every fix's verdict and note recorded."""
    import copy
    from suspension import pcb_altium

    def fresh():
        b = pd.parse_board(FEEDS, "f.kicad_pcb")
        a = pd.auto_assign_net_currents(b, ledger=None)
        pd.declare_net_current(a, 1, 6.0, voltage_v=12.0)
        pd.declare_net_current(a, 3, 4.0, voltage_v=12.0)
        return b, a

    real = pd.diagnose

    def run(extra=None, more=None, **kw):
        b, a = fresh()
        rep0 = real(b, a)
        seen = {"n": 0}

        def fake(b2, a2, **k2):
            r = real(b2, a2, **k2)
            seen["n"] += 1
            if more and seen["n"] == 1:
                w = 30.0 if more == "stuck" else 0.5
                r.fixes.append(pd.TraceFix(net="SIG", nid=2, seg_index=2, old_width_mm=0.2, new_width_mm=w,
                                           layer="F.Cu", auto=True, note="round two"))
            wide = {b2.net_name(s.net) for s in b2.segments if s.width_mm > 0.2}
            if extra and (extra[2] in wide if extra[2] else wide) and (len(extra) < 4 or seen["n"] == 1):
                r.findings.append(pd.Finding(check=extra[0], severity=pd.Severity.FAIL, subsystems=["electrics"],
                                             message=extra[1]))
            return r
        pd.diagnose = fake
        try:
            out = pd.fix_board(b, a, report=rep0, **kw)
        finally:
            pd.diagnose = real
        return {"text": _sha(out["text"]) if out["text"] else None, "rounds": out["rounds"],
                "applied": [[type(x).__name__, x.net, getattr(x, "new_width_mm", None)] for x in out["applied"]],
                "manual": [[type(x).__name__, x.net, x.auto if hasattr(x, "auto") else None, x.note] for x in out["manual"]],
                "remaining": len(out["remaining"]), "fixes": [[f.net, f.auto, f.note] for f in rep0.fixes]}
    b, a = fresh()
    vias = pd.recommend_stitching_vias(b, 1, 2, 0.3)
    out = {"plain": run(), "more": run(more=True), "none": run(max_rounds=0),
           "by_check": run(extra=("invented - PWR", "x", "PWR")),
           "by_message": run(extra=("invented", "'AUX' got worse", "AUX")),
           "by_nothing": run(extra=("invented", "no net named", None)),
           "once": run(extra=("invented - PWR", "x", "PWR", "once")), "stuck": run(more="stuck"),
           "vias_ok": run(vias=copy.deepcopy(vias)), "vias_worse": run(vias=copy.deepcopy(vias)[:1], extra=None)}
    bw, aw = fresh()
    rep0 = real(bw, aw)
    calls = {"n": 0}

    def late(b2, a2, **k2):                 # worse only once the vias are in
        r = real(b2, a2, **k2)
        calls["n"] += 1
        if any(len(v.at) and v.size_mm == vias[0].size_mm and v.at == vias[0].at for v in b2.vias):
            r.findings.append(pd.Finding(check="invented", severity=pd.Severity.WARN, subsystems=["electrics"],
                                         message="vias"))
        return r
    pd.diagnose = late
    try:
        o = pd.fix_board(bw, aw, report=rep0, vias=copy.deepcopy(vias))
    finally:
        pd.diagnose = real
    out["vias_late"] = [[x.net, x.note] for x in o["manual"]] + [o["text"] is not None]
    alt = pd.parse_board(pcb_altium.demo_altium_pcb(), "d.PcbDoc")
    aa = pd.apply_demo_declarations(alt, pd.auto_assign_net_currents(alt, ledger=None))
    o = pd.fix_board(alt, aa, vias=copy.deepcopy(vias))
    out["altium_vias"] = [[type(x).__name__, x.net] for x in o["manual"]]
    return out


def _refined():
    """The refined resistance of every routed net of the fine-pitch board, with and without the 1-D result handed in,
    and of a net that has a pour (which stays 1-D)."""
    b = pd.parse_board(FINE, "fine.kicad_pcb")
    ids = sorted(b.routed_net_ids())
    out = {"own": [_plain(pd.refined_net_resistance(b, i)) for i in ids],
           "given": [_plain(pd.refined_net_resistance(b, i, pd.analyze_net(b, i))) for i in ids]}
    out["no_pair"] = [_plain(pd.refined_net_resistance(b, 9, {"worst_r_ohm": 0.01, "worst_pair": p}))
                      for p in (None, (), ("R10.1", "R10.1"))]
    b.zone_nets.add(9)
    out["poured"] = _plain(pd.refined_net_resistance(b, 9))
    return out


# Pads for the solder-bridge screen: an inductor, an LED and a three-pad ferrite across nets, a connector with more
# close pairs than the sheet probes and a part with one, parts of five and more pads with and without an exposed pad
# (one at exactly four times the median, one with pads of no size, one of four pads ahead of them), a pad on a net
# with no name and one never connected ahead of real pads, two grounds, a net no header declares, a through-hole
# pin by a bottom pad, and an auto-named net decoupled to a supply (not to ground).
BRIDGE = """(kicad_pcb (version 20240108) (layers (0 "F.Cu" signal) (31 "B.Cu" signal)) (net 0 "") (net 1 "GND") (net 2 "AGND") (net 3 "+5V") (net 4 "SIG1") (net 5 "SIG2") (net 6 "") (net 7 "unconnected-(R21-Pad1)") (net 8 "Net-(C1-Pad1)") (net 9 "+3V3") (net 10 "SIG3")
  (footprint "P:L1" (layer "F.Cu") (at 10 10) (property "Reference" "L1")
    (pad "1" smd rect (at -0.45 0) (size 0.6 0.6) (layers "F.Cu") (net 3 "+5V"))
    (pad "2" smd rect (at 0.45 0) (size 0.6 0.6) (layers "F.Cu") (net 4 "SIG1")))
  (footprint "P:LED1" (layer "F.Cu") (at 10 14) (property "Reference" "LED1")
    (pad "1" smd rect (at -0.45 0) (size 0.6 0.6) (layers "F.Cu") (net 3 "+5V"))
    (pad "2" smd rect (at 0.45 0) (size 0.6 0.6) (layers "F.Cu") (net 4 "SIG1")))
  (footprint "P:FB2" (layer "F.Cu") (at 10 18) (property "Reference" "FB2")
    (pad "1" smd rect (at -0.9 0) (size 0.6 0.6) (layers "F.Cu") (net 3 "+5V"))
    (pad "2" smd rect (at 0 0) (size 0.6 0.6) (layers "F.Cu") (net 4 "SIG1"))
    (pad "3" smd rect (at 0.9 0) (size 0.6 0.6) (layers "F.Cu") (net 5 "SIG2")))
  (footprint "P:J5" (layer "F.Cu") (at 20 10) (property "Reference" "J5")
    (pad "1" smd rect (at 0.0 0) (size 0.6 0.6) (layers "F.Cu") (net 4 "SIG1"))
    (pad "2" smd rect (at 0.9 0) (size 0.6 0.6) (layers "F.Cu") (net 1 "GND"))
    (pad "3" smd rect (at 1.8 0) (size 0.6 0.6) (layers "F.Cu") (net 5 "SIG2"))
    (pad "4" smd rect (at 2.7 0) (size 0.6 0.6) (layers "F.Cu") (net 1 "GND"))
    (pad "5" smd rect (at 3.6 0) (size 0.6 0.6) (layers "F.Cu") (net 10 "SIG3"))
    (pad "6" smd rect (at 4.5 0) (size 0.6 0.6) (layers "F.Cu") (net 1 "GND")))
  (footprint "P:K6" (layer "F.Cu") (at 20 14) (property "Reference" "K6")
    (pad "1" smd rect (at 0 0) (size 0.6 0.6) (layers "F.Cu") (net 4 "SIG1"))
    (pad "2" smd rect (at 0.9 0) (size 0.6 0.6) (layers "F.Cu") (net 1 "GND")))
  (footprint "P:U9" (layer "F.Cu") (at 30 20) (property "Reference" "U9")
    (pad "1" smd rect (at 0.0 0) (size 1 1) (layers "F.Cu") (net 4 "SIG1"))
    (pad "2" smd rect (at 1.5 0) (size 1 1) (layers "F.Cu") (net 4 "SIG1"))
    (pad "3" smd rect (at 3.0 0) (size 1 1) (layers "F.Cu") (net 4 "SIG1"))
    (pad "4" smd rect (at 6 0) (size 3 3) (layers "F.Cu") (net 4 "SIG1")))
  (footprint "P:U8" (layer "F.Cu") (at 30 10) (property "Reference" "U8")
    (pad "1" smd rect (at 0.0 0) (size 1 1) (layers "F.Cu") (net 5 "SIG2"))
    (pad "2" smd rect (at 1.5 0) (size 1 1) (layers "F.Cu") (net 5 "SIG2"))
    (pad "3" smd rect (at 3.0 0) (size 1 1) (layers "F.Cu") (net 5 "SIG2"))
    (pad "4" smd rect (at 4.5 0) (size 1 1) (layers "F.Cu") (net 5 "SIG2"))
    (pad "5" smd rect (at 7 0) (size 2 2) (layers "F.Cu") (net 5 "SIG2")))
  (footprint "P:U10" (layer "F.Cu") (at 30 30) (property "Reference" "U10")
    (pad "1" smd rect (at 0.0 0) (size 1 1) (layers "F.Cu") (net 10 "SIG3"))
    (pad "2" smd rect (at 1.5 0) (size 1 1) (layers "F.Cu") (net 10 "SIG3"))
    (pad "3" smd rect (at 3.0 0) (size 1 1) (layers "F.Cu") (net 10 "SIG3"))
    (pad "4" smd rect (at 4.5 0) (size 1 1) (layers "F.Cu") (net 10 "SIG3"))
    (pad "5" smd rect (at 7 0) (size 3 3) (layers "F.Cu") (net 10 "SIG3")))
  (footprint "P:U7" (layer "F.Cu") (at 30 40) (property "Reference" "U7")
    (pad "1" smd rect (at 0.0 0) (size 0.5 1) (layers "F.Cu") (net 9 "+3V3"))
    (pad "2" smd rect (at 2.0 0) (size 0.8 1) (layers "F.Cu") (net 9 "+3V3"))
    (pad "3" smd rect (at 4.0 0) (size 1.0 1) (layers "F.Cu") (net 9 "+3V3"))
    (pad "4" smd rect (at 6.0 0) (size 1.2 1) (layers "F.Cu") (net 9 "+3V3"))
    (pad "5" smd rect (at 8.0 0) (size 1.5 1) (layers "F.Cu") (net 9 "+3V3"))
    (pad "6" smd rect (at 12 0) (size 1.5 3) (layers "F.Cu") (net 9 "+3V3")))
  (footprint "P:U11" (layer "F.Cu") (at 30 50) (property "Reference" "U11")
    (pad "1" smd rect (at 0.0 0) (size 0 0) (layers "F.Cu") (net 9 "+3V3"))
    (pad "2" smd rect (at 1.5 0) (size 0 0) (layers "F.Cu") (net 9 "+3V3"))
    (pad "3" smd rect (at 3.0 0) (size 0 0) (layers "F.Cu") (net 9 "+3V3"))
    (pad "4" smd rect (at 4.5 0) (size 0 0) (layers "F.Cu") (net 9 "+3V3"))
    (pad "5" smd rect (at 6.0 0) (size 0 0) (layers "F.Cu") (net 9 "+3V3")))
  (footprint "P:R20" (layer "F.Cu") (at 40 10) (property "Reference" "R20")
    (pad "1" smd rect (at -0.45 0) (size 0.6 0.6) (layers "F.Cu") (net 6 ""))
    (pad "2" smd rect (at 0.45 0) (size 0.6 0.6) (layers "F.Cu") (net 4 "SIG1")))
  (footprint "P:R21" (layer "F.Cu") (at 40 14) (property "Reference" "R21")
    (pad "1" smd rect (at -0.9 0) (size 0.6 0.6) (layers "F.Cu") (net 7 "unconnected-(R21-Pad1)"))
    (pad "2" smd rect (at 0 0) (size 0.6 0.6) (layers "F.Cu") (net 4 "SIG1"))
    (pad "3" smd rect (at 0.9 0) (size 0.6 0.6) (layers "F.Cu") (net 1 "GND")))
  (footprint "P:R22" (layer "F.Cu") (at 40 18) (property "Reference" "R22")
    (pad "1" smd rect (at -0.45 0) (size 0.6 0.6) (layers "F.Cu") (net 1 "GND"))
    (pad "2" smd rect (at 0.45 0) (size 0.6 0.6) (layers "F.Cu") (net 2 "AGND")))
  (footprint "P:R23" (layer "F.Cu") (at 40 22) (property "Reference" "R23")
    (pad "1" smd rect (at -0.45 0) (size 0.6 0.6) (layers "F.Cu") (net 42 "X"))
    (pad "2" smd rect (at 0.45 0) (size 0.6 0.6) (layers "F.Cu") (net 4 "SIG1")))
  (footprint "P:R27" (layer "F.Cu") (at 40 26) (property "Reference" "R27")
    (pad "1" smd rect (at -0.45 0) (size 0.6 0.6) (layers "F.Cu") (net 4 "SIG1"))
    (pad "2" smd rect (at 0.45 0) (size 0.6 0.6) (layers "F.Cu") (net 42 "X")))
  (footprint "P:A1" (layer "B.Cu") (at 50 10) (property "Reference" "A1")
    (pad "1" smd rect (at 0 0) (size 0.6 0.6) (layers "B.Cu") (net 4 "SIG1")))
  (footprint "P:J9" (layer "F.Cu") (at 50.95 10) (property "Reference" "J9")
    (pad "1" thru_hole circle (at 0 0) (size 1.0 1.0) (layers "*.Cu") (net 1 "GND")))
  (footprint "P:R24" (layer "F.Cu") (at 50 20) (property "Reference" "R24")
    (pad "1" smd rect (at -0.45 0) (size 0.6 0.6) (layers "F.Cu") (net 4 "SIG1"))
    (pad "2" smd rect (at 0.45 0) (size 0.6 0.6) (layers "F.Cu") (net 5 "SIG2")))
  (footprint "P:C1" (layer "F.Cu") (at 60 10) (property "Reference" "C1")
    (pad "1" smd rect (at -0.45 0) (size 0.6 0.6) (layers "F.Cu") (net 8 "Net-(C1-Pad1)"))
    (pad "2" smd rect (at 0.45 0) (size 0.6 0.6) (layers "F.Cu") (net 3 "+5V")))
  (footprint "P:C2" (layer "F.Cu") (at 60 14) (property "Reference" "C2")
    (pad "1" smd rect (at -0.45 0) (size 0.6 0.6) (layers "F.Cu") (net 8 "Net-(C1-Pad1)"))
    (pad "2" smd rect (at 0.45 0) (size 0.6 0.6) (layers "F.Cu") (net 3 "+5V")))
  (footprint "P:R26" (layer "F.Cu") (at 60 18) (property "Reference" "R26")
    (pad "1" smd rect (at -0.45 0) (size 0.6 0.6) (layers "F.Cu") (net 8 "Net-(C1-Pad1)"))
    (pad "2" smd rect (at 0.45 0) (size 0.6 0.6) (layers "F.Cu") (net 4 "SIG1")))
)"""


def _bridges2():
    """The bridge screen, its hit-list and its sheet on the board above (one part with no layer at all), the exposed
    pads and net classes it reads, the outline gap on nested, crossing and apart outlines, and a custom pad's
    copper."""
    board = pd.parse_board(BRIDGE, "b.kicad_pcb")
    r24 = next(f for f in board.footprints if f.ref == "R24")
    r24.layer = ""
    for p in r24.pads:
        p.layer = ""
    rows = pd.bridge_risk_pairs(board)
    sq = lambda x, y, s: [(x, y), (x + s, y), (x + s, y + s), (x, y + s)]
    outl = [(sq(0, 0, 4), sq(1, 1, 1)), (sq(1, 1, 1), sq(0, 0, 4)), (sq(0, 0, 2), sq(1, 1, 2)), (sq(0, 0, 1), sq(3, 0, 1)),
            (sq(0, 0, 1), sq(1, 0, 1)), ([(5, 5), (0, 0), (10, 0), (10, 10)], sq(4, 1, 2)),
            (sq(4, 1, 2), [(5, 5), (0, 0), (10, 0), (10, 10)])]
    fine = pd.parse_board(FINE, "fine.kicad_pcb")
    custom = [p for f in fine.footprints for p in f.pads if p.primitives]
    tri = pd.PcbPad(number="1", net=1, net_name="", at=(0.0, 0.0), primitives=[("poly", [(0, 0), (1, 0), (0, 1)]),
                                                                                ("poly", [(0, 0), (1, 1)])])
    return {"rows": _plain(rows), "hitlist": _plain(pd.bridge_hitlist(rows)),
            "sheet": pd.bridge_check_md(board, rows), "sheet_one": pd.bridge_check_md(board, rows, limit=1),
            "sheet_single": pd.bridge_check_md(board, rows[:1]),
            "exposed": sorted(pd._exposed_pins(board)), "classes": _plain(pd._net_classes(board)),
            "gaps": [pd._outline_gap_mm(a, b) for a, b in outl],
            "copper": [_plain(pd._pad_copper(p)) for p in custom + [tri]],
            "symptoms": [pd.bridge_symptom_md(rows, cap=c) for c in (1, 2, 3, 5)],
            "class": [pd._net_class(n) for n in ("/GND/", "/GND/XX/", "/pwr/+5V", "/a/b", "", None, "AGND")]}


def _dense(seed, n_fp=28, n_seg=45, span=(30.0, 18.0)):
    """A random, crowded board: parts of one to four pads (some with no layer at all, some with no pads), tracks on
    the outer layers and one the palette does not know, and vias, one of them the leftmost copper."""
    rs = np.random.RandomState(seed)
    b = pd.PcbBoard(text="", nets={0: "", 1: "GND", 2: "VCC", 3: "SIG"}, copper_layers=["F.Cu", "B.Cu", "In7.Cu"])
    for i in range(n_fp):
        x, y = rs.uniform(0, span[0]), rs.uniform(0, span[1])
        layer = ["F.Cu", "B.Cu", ""][i % 3]
        ref = ["R", "C", "U", "LONGREF", "J"][i % 5] + str(i)
        fp = pd.PcbFootprint(ref=ref, value="", layer=layer, at=(x, y))
        for k in range(i % 5):
            fp.pads.append(pd.PcbPad(number=str(k + 1), net=1 + (i + k) % 3, net_name="", at=(x + 0.8 * k, y),
                                     size=(float(rs.uniform(0.3, 1.5)), float(rs.uniform(0.3, 1.5))),
                                     through=(k == 3), layer="" if layer == "" else layer,
                                     shape=["rect", "circle", "roundrect", "oval", None][(i + k) % 5],
                                     angle_deg=[0.0, 30.0, 90.0][k % 3]))
        b.footprints.append(fp)
    for i in range(n_seg):
        a = (rs.uniform(0, span[0]), rs.uniform(0, span[1]))
        c = (a[0] + rs.uniform(-6, 6), a[1] + rs.uniform(-4, 4))
        b.segments.append(pd.PcbSegment(net=1 + i % 3, layer=["F.Cu", "B.Cu", "In7.Cu"][i % 3],
                                        width_mm=float(rs.uniform(0.1, 1.2)), start=a, end=c))
    b.vias += [pd.PcbVia(net=1, at=(-1.0, 5.0), size_mm=0.8, drill_mm=0.4),
               pd.PcbVia(net=2, at=(12.0, 9.0), size_mm=0.6, drill_mm=0.3)]
    return b


def _crowd2():
    """Label placement and drawing on crowded random boards at several sizes and layer choices, with fixes to glow
    (with and without notes, automatic or not, written or not), and the scale bar on boards a few millimetres
    across."""
    from types import SimpleNamespace as NS
    out = {}
    for seed in (1, 2):
        b = _dense(seed)
        fixes = [pd.TraceFix(net="GND", nid=1, seg_index=i, old_width_mm=0.2, new_width_mm=0.6, layer=b.segments[i].layer,
                             auto=bool(i % 2), note=("" if i % 3 else "why")) for i in range(0, 12, 2)]
        rep = NS(fixes=fixes)
        out[f"s{seed}"] = [_sha(pd.board_svg(b, *a, **k)) for a, k in (
            ((), {}), ((), dict(width_px=300, height_px=200)), ((), dict(width_px=1200, height_px=300)),
            ((None, ["In7.Cu"]), {}), ((None, ["B.Cu", "In7.Cu"]), dict(width_px=500, height_px=500)),
            ((rep,), {}), ((rep,), dict(applied=[0, 4, 99])), ((rep,), dict(applied=[])))]
    bars = []
    for w in (7.0, 2.0, 0.8, 0.2):
        b = pd.PcbBoard(text="", nets={1: "A"}, copper_layers=["F.Cu"],
                        segments=[pd.PcbSegment(net=1, layer="F.Cu", width_mm=0.1, start=(0.0, 0.0), end=(w, w / 3))])
        bars.append(_sha(pd.board_svg(b)))
    flat = pd.PcbBoard(text="", nets={1: "A"}, copper_layers=["F.Cu"],
                       segments=[pd.PcbSegment(net=1, layer="F.Cu", width_mm=0.1, start=(0.0, 0.0), end=(5.0, 0.0))])
    out["bars"] = bars
    out["flat"] = _sha(pd.board_svg(flat))
    return out


def _fuzz_board(seed):
    """A small random board whose nets are chains of pads joined by tracks, some through a via (blind, through, or
    listing no layers), with ends a hair apart or overlapping, a thin track inside a wide one, a pad on the far side
    of its part, through-hole and custom pads, and pours over some pads."""
    rs = np.random.RandomState(seed)
    b = pd.PcbBoard(text="", nets={0: "", 1: "GND", 2: "+5V", 3: "SIG", 4: "FAN_PWR", 5: "HV_INV_SENSE",
                                   6: "CAN_H", 7: "CAN_L", 8: "USB_P", 9: "USB_N", 10: "SPARE_H", 11: "DIFFH", 12: "DIFFL"},
                    copper_layers=["F.Cu", "In1.Cu", "B.Cu"], board_thickness_mm=1.6, copper_oz=[1.0, 2.0, 0.5][seed % 3])
    k = 0
    for nid in (1, 2, 3, 4, 5, 6, 7) + ((8, 9, 10, 11, 12) if seed % 4 == 0 else ()):
        n_pads = 2 + rs.randint(0, 11 if nid == 3 else 3)
        base = np.array([rs.uniform(0, 40), rs.uniform(0, 30)])
        spread = 4.0
        pts = [base + rs.uniform(-spread, spread, 2) for _ in range(n_pads)]
        pads = []
        for i, q in enumerate(pts):
            k += 1
            fl = ["F.Cu", "B.Cu"][(k + nid) % 2]
            kind = (k * 7 + nid) % 6
            p = pd.PcbPad(number="1", net=nid, net_name=b.nets[nid], at=(float(q[0]), float(q[1])),
                          size=(lambda d: (d, d * (1.3 if k % 4 == 0 else 1.0)) if kind == 0 else (d, float(rs.uniform(0.5, 1.8))))(float(rs.uniform(0.5, 1.8))),
                          through=(kind == 0),
                          layer="" if kind == 1 else fl, shape=["circle", "rect", "roundrect", "oval", "round", "custom"][kind],
                          angle_deg=[0.0, 45.0, 90.0][k % 3], copper_offset=(0.1, 0.0) if kind == 4 else (0.0, 0.0),
                          primitives=[("capsule", (float(q[0]), float(q[1]), float(q[0]) + 1.0, float(q[1]), 0.2))]
                          if kind == 5 else [])
            b.footprints.append(pd.PcbFootprint(ref=f"U{k}", value="", layer=fl, at=p.at, pads=[p]))
            pads.append(p)
        for i in range(n_pads - 1):
            a, c = pads[i], pads[i + 1]
            ly = a.layer or "F.Cu"
            w = float(rs.choice([0.15, 0.25, 0.4, 1.0]))
            gap = float(rs.choice([0.0, 0.0, 0.0, 0.004, 0.03]))
            mode = (seed + nid + i) % 4
            end = (c.at[0] + gap, c.at[1])
            if mode == 0:                           # straight, ends a hair off, and a track of no length at its start
                b.segments.append(pd.PcbSegment(net=nid, layer=ly, width_mm=w, start=a.at, end=end))
                b.segments.append(pd.PcbSegment(net=nid, layer=ly, width_mm=w, start=a.at, end=a.at))
            elif mode == 1:                         # through a via to the other side
                mid = ((a.at[0] + c.at[0]) / 2, (a.at[1] + c.at[1]) / 2)
                lys = [(), ("F.Cu", "B.Cu"), ("F.Cu", "In1.Cu")][(seed + i) % 3]
                b.vias.append(pd.PcbVia(net=nid, at=mid, size_mm=0.6, drill_mm=0.3, layers=lys))
                off = float(rs.choice([0.0, 0.2, 0.33, 0.4]))              # on the ring, inside its reach, or just past
                b.segments.append(pd.PcbSegment(net=nid, layer=ly, width_mm=w, start=a.at, end=(mid[0] + off, mid[1])))
                other = ("In1.Cu" if lys == ("F.Cu", "In1.Cu") else "B.Cu") if ly == "F.Cu" else "F.Cu"
                b.segments.append(pd.PcbSegment(net=nid, layer=other, width_mm=w, start=(mid[0], mid[1] - off), end=end))
                if lys == ("F.Cu", "In1.Cu"):           # a bottom stub on a blind via: not joined by it
                    b.segments.append(pd.PcbSegment(net=nid, layer="B.Cu", width_mm=w, start=mid, end=(mid[0], mid[1] + 2)))
            elif mode == 2:                         # two overlapping halves
                mid = ((a.at[0] + c.at[0]) / 2 + 0.05, (a.at[1] + c.at[1]) / 2)
                b.segments.append(pd.PcbSegment(net=nid, layer=ly, width_mm=w, start=a.at, end=mid))
                b.segments.append(pd.PcbSegment(net=nid, layer=ly, width_mm=w, start=(mid[0] - 0.1, mid[1]), end=end))
            else:                                   # a wide track with a thin one inside it
                b.segments.append(pd.PcbSegment(net=nid, layer=ly, width_mm=1.2, start=a.at, end=end))
                b.segments.append(pd.PcbSegment(net=nid, layer=ly, width_mm=0.2, start=a.at,
                                                end=((a.at[0] + end[0]) / 2, (a.at[1] + end[1]) / 2)))
                b.segments.append(pd.PcbSegment(net=nid, layer=ly, width_mm=0.3, start=a.at, end=end))   # end to end inside
        if nid == 2 and seed % 3 == 1:              # an arc's worth of chords far shorter than the weld distance
            x0_, y0_ = pads[-1].at
            k += 1
            q = pd.PcbPad(number="1", net=nid, net_name=b.nets[nid], at=(x0_ + 1.8, y0_), size=(0.3, 0.3), layer="F.Cu", shape="rect")
            b.footprints.append(pd.PcbFootprint(ref=f"U{k}", value="", layer="F.Cu", at=q.at, pads=[q]))
            b.segments += [pd.PcbSegment(net=nid, layer=pads[-1].layer or "F.Cu", width_mm=0.15, start=(x0_ + 0.03 * j, y0_),
                                         end=(x0_ + 0.03 * (j + 1), y0_)) for j in range(60)]
        if (seed + nid) % 3 == 0:                   # a pour over the first pad, or the last, on either side
            x, y = pads[(seed // 3) % 2 * -1].at
            zl = ["F.Cu", "B.Cu"][(seed + nid) % 2]
            b.zones.append(pd.PcbZone(net=nid, layer=zl, outline=[(x - 1, y - 1), (x + 1.5, y - 1), (x + 1.5, y + 1.5), (x - 1, y + 1.5)][:3 + seed % 2]))
            if seed % 4 == 0:                       # and one too thin to be a pour
                b.zones.append(pd.PcbZone(net=nid, layer=zl, outline=[(x, y), (x + 1, y)]))
            b.zone_nets.add(nid)
        if (seed + nid) % 4 == 1 and nid == 1:      # a pour with no outline worth the name
            b.zone_nets.add(nid)
    return b


def _fuzz():
    """The net analysis of every net, and the full diagnosis, of a dozen random boards (see _fuzz_board), with
    currents and voltages declared on some nets and the limits moved."""
    out = []
    for seed in range(48):
        b = _fuzz_board(seed)
        nets = [_plain(pd.analyze_net(b, nid, ambient_c=[25.0, 60.0][seed % 2])) for nid in sorted(b.nets) if nid]
        a = pd.auto_assign_net_currents(b, ledger=None)
        pd.declare_net_current(a, 4, [0.5, 6.0, 15.0][seed % 3], voltage_v=12.0)
        pd.declare_net_current(a, 2, 2.0)
        if seed % 2:
            a[5] = pd.NetAssignment(net="HV_INV_SENSE", voltage_v=400.0)
        real = pd.refined_net_resistance, pd.pour_net_resistance       # the sheet solves are tested elsewhere
        pd.refined_net_resistance = lambda b_, n_, nr=None: {"r_ohm": nr["worst_r_ohm"], "pair": nr["worst_pair"],
                                                             "source": "1-D", "r_1d_ohm": nr["worst_r_ohm"],
                                                             "grid_change_pct": None}
        pd.pour_net_resistance = lambda *a_, **k_: None
        try:
            rep = pd.diagnose(b, a, **([{}, LIMITS["hot"]][seed % 2]))
        finally:
            pd.refined_net_resistance, pd.pour_net_resistance = real
        out.append({"pairs": _plain(pd.find_diff_pairs(b)), "nets": nets, "findings": _plain(rep.findings), "fixes": _plain(rep.fixes),
                    "reports": _plain(rep.net_reports), "vias": _plain(rep.via_recommendations)})
    return {"boards": [_sha(json.dumps(o, sort_keys=True)) for o in out], "first": out[0]}


def _welds():
    """Track ends that overlap without meeting: a dead end beside a junction of two tracks, on either side of a cell
    boundary in each direction; two junctions (no dead end) close together; and ends just past the overlap."""
    def board(segs, pads):
        b = pd.PcbBoard(text="", nets={0: "", 1: "N"}, copper_layers=["F.Cu", "B.Cu"])
        for i, (x, y) in enumerate(pads):
            b.footprints.append(pd.PcbFootprint(ref=f"P{i}", value="", layer="F.Cu", at=(x, y), pads=[
                pd.PcbPad(number="1", net=1, net_name="N", at=(x, y), size=(0.4, 0.4), layer="F.Cu", shape="rect")]))
        b.segments += [pd.PcbSegment(net=1, layer="F.Cu", width_mm=w, start=a, end=c) for a, c, w in segs]
        return b
    out = []
    for d, (ux, uy) in (("+x", (1, 0)), ("-x", (-1, 0)), ("+y", (0, 1)), ("-y", (0, -1))):
        jx, jy = 3.0 - 0.05 * ux, 3.0 - 0.05 * uy           # the junction, just before the cell boundary at 3.0 (cell 0.5)
        ex, ey = 3.0 + 0.2 * ux, 3.0 + 0.2 * uy             # the dead end, just past it: 0.25 mm off, under the 0.5 mm half-width
        segs = [((jx - 2 * uy, jy - 2 * ux), (jx, jy), 1.0), ((jx, jy), (jx + 2 * uy, jy + 2 * ux), 1.0),
                ((ex + 2 * ux, ey + 2 * uy), (ex, ey), 1.0)]
        pads = [(jx - 2 * uy, jy - 2 * ux), (ex + 2 * ux, ey + 2 * uy)]
        r = pd.analyze_net(board(segs, pads), 1)
        out.append([d, r["open_groups"], r["worst_r_ohm"]])
    two = board([((0, 0), (2, 0), 0.6), ((2, 0), (4, -2), 0.6), ((0, 2), (2, 0.1), 0.6), ((2, 0.1), (4, 2), 0.6)],
                [(0, 0), (0, 2)])
    apart = board([((0, 0), (2, 0), 0.4), ((2.25, 0), (4, 0), 0.4)], [(0, 0), (4, 0)])
    diag = board([((0, 5), (5, 5), 0.1), ((5.04, 5.04), (10, 5.04), 0.1)], [(0, 5), (10, 5.04)])
    # a junction ahead of a dead end in one coarse cell (a 4 mm track sets the cell), the dead end just off another
    # junction, and an end 0.3 mm off in both directions
    jd = board([((10.0, 0.0), (10.0, 10.0), 0.2), ((10.0, 10.0), (10.0, 14.0), 0.2), ((0.0, 10.0), (11.0, 10.0), 0.5),
                ((11.15, 9.0), (11.15, 10.0), 0.5), ((11.15, 10.0), (11.15, 13.0), 0.5), ((30.0, 0.0), (34.0, 0.0), 4.0),
                ((20.0, 20.0), (22.0, 20.0), 0.7), ((22.3, 20.3), (25.0, 20.3), 0.7)],
               [(10.0, 0.0), (0.0, 10.0), (11.15, 13.0), (20.0, 20.0), (25.0, 20.3)])
    jd.segments += [pd.PcbSegment(net=1, layer="F.Cu", width_mm=0.5, start=(5.0, 30.0), end=(5.6, 30.0)),
                    pd.PcbSegment(net=1, layer="F.Cu", width_mm=0.5, start=(5.75, 30.0), end=(5.75, 33.0)),
                    pd.PcbSegment(net=1, layer="F.Cu", width_mm=0.5, start=(5.75, 30.0), end=(5.75, 27.0))]
    chain = board([((0.03 * j, 0.0), (0.03 * (j + 1), 0.0), 0.15) for j in range(60)], [(0.0, 0.0), (1.8, 0.0)])
    line = board([((0.0, 0.0), (12.0, 0.0), 0.2)], [(float(i), 0.0) for i in range(13)])
    bare = board([((0.0, 0.0), (5.0, 0.0), 0.3)], [(0.0, 0.0), (5.0, 0.0)])
    for f in bare.footprints:
        f.pads[0].layer = ""
    bare_b = board([((0.0, 0.0), (5.0, 0.0), 0.3)], [(0.0, 0.0), (5.0, 0.0)])
    bare_b.segments[0].layer = "B.Cu"
    for f in bare_b.footprints:
        f.layer, f.pads[0].layer = "B.Cu", ""
    zone_sets = {}
    for thru in (False, True):
        poured = board([((0.0, 0.0), (5.0, 0.0), 0.3)], [(0.0, 0.0), (5.0, 0.0), (0.5, 1.5)])
        poured.footprints[2].pads[0].through = thru
        poured.vias.append(pd.PcbVia(net=1, at=(1.2, 1.5), size_mm=0.6, drill_mm=0.3))
        for name, outline in (("tri", [(-1.0, -1.0), (3.0, -1.0), (-1.0, 3.0)]), ("quad", [(-1.0, -1.0), (2.0, -1.0), (2.0, 2.5), (-1.0, 2.5)]),
                              ("line", [(-1.0, -1.0), (2.0, 2.5)])):
            for zl in ("F.Cu", "B.Cu"):
                poured.zones = [pd.PcbZone(net=2, layer=zl, outline=outline), pd.PcbZone(net=1, layer=zl, outline=outline)]
                poured.zone_nets = {1}
                zone_sets[f"{name}_{zl}_{thru}"] = _plain(pd.analyze_net(poured, 1))
    return {"sides": _plain(out), "junctions": _plain(pd.analyze_net(two, 1)), "apart": _plain(pd.analyze_net(apart, 1)),
            "chain": _plain(pd.analyze_net(chain, 1)), "line": _plain(pd.analyze_net(line, 1)),
            "bare": [_plain(pd.analyze_net(bare, 1)), _plain(pd.analyze_net(bare_b, 1))], "zones": zone_sets,
            "diag": _plain(pd.analyze_net(diag, 1)), "jd": _plain(pd.analyze_net(jd, 1))}


def _ledgered():
    """Net currents guessed from an integration ledger: subsystems with a peak and a voltage, a peak alone, a voltage
    alone, zero entries; nets named for each subsystem, for high voltage, for signals (one of them high voltage),
    and nets that are skipped."""
    from types import SimpleNamespace as NS
    names = ["FAN_PWR", "PUMP", "BRAKE_LT", "INV_DC", "TS+", "DAQ_5V", "ECU_12V", "+3V3", "VCC_IO", "MISC",
             "CAN_H", "HV_SENSE", "GND", "unconnected-(U1-1)", "ACCU_400", "MOTOR_A"]
    b = pd.PcbBoard(text="", nets={i + 1: n for i, n in enumerate(names)}, copper_layers=["F.Cu"])
    b.segments = [pd.PcbSegment(net=i + 1, layer="F.Cu", width_mm=0.3, start=(0.0, float(i)), end=(5.0, float(i)))
                  for i in range(len(names))]
    ledgers = [NS(interfaces={"cooling": NS(peak_current_a=12.0, voltage_v=24.0), "brakes": NS(peak_current_a=0.0, voltage_v=12.0),
                              "powertrain": NS(peak_current_a=150.0, voltage_v=0), "data-acquisition": NS(voltage_v=5.0),
                              "electrics": NS(peak_current_a=8.0)}),
               NS(interfaces={}), NS(), None]
    out = []
    for lg in ledgers:
        a = pd.auto_assign_net_currents(b, ledger=lg)
        out.append({b.net_name(k): _plain(dict(v)) for k, v in a.items()})
    return {"assign": out}


# Supply nets for the brown-out check: a long thin 5 V feed, a 12 V feed, and a 3V3 net whose far pad is reached
# only through a small pour (and one also by a thin track).
DROPS = """(kicad_pcb (version 20221018) (layers (0 "F.Cu" signal) (31 "B.Cu" signal))
  (net 0 "") (net 1 "VCC_MAIN") (net 2 "PWR_12V") (net 3 "VDD_3V3") (net 4 "VSYS")
  (footprint "R:A1" (layer "F.Cu") (at 0 0) (property "Reference" "A1") (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net 1 "VCC_MAIN")))
  (footprint "R:A2" (layer "F.Cu") (at 6 0) (property "Reference" "A2") (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net 1 "VCC_MAIN")))
  (segment (start 0 0) (end 6 0) (width 0.4) (layer "F.Cu") (net 1))
  (footprint "R:B1" (layer "F.Cu") (at 0 10) (property "Reference" "B1") (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net 2 "PWR_12V")))
  (footprint "R:B2" (layer "F.Cu") (at 4 10) (property "Reference" "B2") (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net 2 "PWR_12V")))
  (segment (start 0 10) (end 4 10) (width 0.5) (layer "F.Cu") (net 2))
  (footprint "R:C1" (layer "F.Cu") (at 0 20) (property "Reference" "C1") (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net 3 "VDD_3V3")))
  (footprint "R:C2" (layer "F.Cu") (at 2 20) (property "Reference" "C2") (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net 3 "VDD_3V3")))
  (footprint "R:C3" (layer "F.Cu") (at 8 20) (property "Reference" "C3") (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net 3 "VDD_3V3")))
  (segment (start 0 20) (end 2 20) (width 0.5) (layer "F.Cu") (net 3))
  (zone (net 3) (net_name "VDD_3V3") (layer "F.Cu") (filled_polygon (pts (xy 1.5 19) (xy 8.6 19) (xy 8.6 21) (xy 1.5 21))))
  (footprint "R:D1" (layer "F.Cu") (at 0 30) (property "Reference" "D1") (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net 4 "VSYS")))
  (footprint "R:D2" (layer "F.Cu") (at 6 30) (property "Reference" "D2") (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net 4 "VSYS")))
  (segment (start 0 30) (end 6 30) (width 0.4) (layer "F.Cu") (net 4))
  (zone (net 4) (net_name "VSYS") (layer "F.Cu") (filled_polygon (pts (xy -0.6 29.4) (xy 6.6 29.4) (xy 6.6 30.6) (xy -0.6 30.6))))
)"""


def _drops():
    """The brown-out check on supply nets: tracks alone, a pad reached only through a pour, a pour beside a thin
    track, at several currents, net voltages, rails, copper finishes and pour cell limits."""
    out = {}
    k12, pour, k33 = dict(rail_v=12.0, brownout_v=10.0, copper_finish=0.8), dict(pour_max_cells=50), dict(rail_v=3.3, brownout_v=3.0)
    for amps, kw in ((1.0, {}), (30.0, k12), (30.0, pour), (90.0, {}), (90.0, pour), (90.0, k33)):
        b = pd.parse_board(DROPS, "d.kicad_pcb")
        a = pd.auto_assign_net_currents(b, ledger=None)
        for nid, v in ((1, None), (2, 12.0), (3, 3.3), (4, 0.0)):
            pd.declare_net_current(a, nid, amps, voltage_v=v)
        rep = pd.diagnose(b, a, **kw)
        key = f"{amps:g}_" + "_".join(f"{k}{v:g}" for k, v in kw.items())
        out[key] = [[f.check, f.severity.value, f.message, _plain(f.detail)] for f in rep.findings
                    if f.check.startswith(("IR drop", "brown", "pour"))] + [_plain(rep.net_reports)]
    return out


ZONED = """(kicad_pcb (version 20221018) (layers (0 "F.Cu" signal) (31 "B.Cu" signal))
  (net 0 "") (net 1 "LINK") (net 2 "TOPZ") (net 3 "BOTZ") (net 4 "ALIEN") (net 5 "OTHER")
  (footprint "SW:S1" (layer "F.Cu") (at 0 0) (property "Reference" "S1") (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net 1 "LINK")) (pad "1" smd rect (at 5 0) (size 1 1) (layers "F.Cu") (net 1 "LINK")))
  (footprint "R:R1" (layer "F.Cu") (at 0 10) (property "Reference" "R1") (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net 1 "LINK")))
  (footprint "R:R2" (layer "F.Cu") (at 5 10) (property "Reference" "R2") (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net 1 "LINK")))
  (segment (start 0 10) (end 0 0) (width 0.3) (layer "F.Cu") (net 1))
  (segment (start 5 10) (end 5 0) (width 0.3) (layer "F.Cu") (net 1))
  (footprint "R:R3" (layer "F.Cu") (at 20 0) (property "Reference" "R3") (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net 2 "TOPZ")))
  (footprint "R:R4" (layer "F.Cu") (at 30 0) (property "Reference" "R4") (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net 2 "TOPZ")))
  (zone (net 2) (net_name "TOPZ") (layer "F.Cu") (filled_polygon (pts (xy 19 -1) (xy 31 -1) (xy 31 1) (xy 19 1))))
  (footprint "R:R5" (layer "B.Cu") (at 20 20) (property "Reference" "R5") (pad "1" smd rect (at 0 0) (size 1 1) (layers "B.Cu") (net 3 "BOTZ")))
  (footprint "R:R6" (layer "B.Cu") (at 30 20) (property "Reference" "R6") (pad "1" smd rect (at 0 0) (size 1 1) (layers "B.Cu") (net 3 "BOTZ")))
  (zone (net 3) (net_name "BOTZ") (layer "B.Cu") (filled_polygon (pts (xy 19 19) (xy 31 19) (xy 31 21) (xy 19 21))))
  (footprint "R:R7" (layer "F.Cu") (at 50 0) (property "Reference" "R7") (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net 4 "ALIEN")))
  (footprint "R:R8" (layer "F.Cu") (at 60 0) (property "Reference" "R8") (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net 4 "ALIEN")))
  (footprint "R:R9" (layer "F.Cu") (at 55 5) (property "Reference" "R9") (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net 5 "OTHER")))
  (zone (net 5) (net_name "OTHER") (layer "F.Cu") (filled_polygon (pts (xy 49 -1) (xy 61 -1) (xy 61 6) (xy 49 6))))
)"""


_HD = '(kicad_pcb (version 20221018) (layers (0 "F.Cu" signal) (31 "B.Cu" signal)) (net 0 "") (net 1 "N")\n'
_FP = ('  (footprint "R:{0}" (layer "F.Cu") (at {1} {2}) (property "Reference" "{0}") '
       '(pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net 1 "N")))\n')
_SG = '  (segment (start {0} 0) (end {1} 0) (width 0.2) (layer "F.Cu") (net 1))\n'
#  twelve pads along one chain of tracks (the far pads past the tenth), and two trace pieces joined only by a pour
CHAIN = (_HD + "".join(_FP.format(f"R{i + 1}", 2 * i, 0) for i in range(12))
         + "".join(_SG.format(2 * i, 2 * i + 2) for i in range(11)) + ")")
PIECES = (_HD + _FP.format("A", 0, 0) + _FP.format("C", 20, 0) + _FP.format("B", 5, 0) + _SG.format(0, 5) + _SG.format(20, 22)
          + '  (zone (net 1) (net_name "N") (layer "F.Cu") (filled_polygon (pts (xy -1 -1) (xy 23 -1) (xy 23 1) (xy -1 1))))\n)')


def _odds():
    """The small geometry helpers on their edges: a point exactly on a pad's rim, a track exactly a wider track's
    half-width off, a width a hair above another's, pads with their copper shifted, and diff-pair names."""
    S, V = pd.PcbSegment, pd.PcbVia
    out = {"pt_seg": [pd._pt_seg_dist((1.0, 2.0), (3.0, 5.0), (3.0, 5.0))]}
    P = lambda **k: pd.PcbPad("1", 1, "N", k.pop("at", (0.0, 0.0)), **k)
    pts = [(1.0, 0.0), (0.0, 1.0), (2.0, 0.0), (0.0, 2.0), (1.5, 0.0), (1.0, 1.0), (3.0, 0.5), (0.5, 3.0)]
    pads = {"circle": P(size=(2.0, 2.0), shape="circle"), "wide": P(size=(4.0, 2.0), shape="oval"),
            "tall": P(size=(2.0, 4.0), shape="oval"), "none_off": P(size=(2.0, 2.0), shape="circle", copper_offset=None),
            "shift": P(size=(2.0, 2.0), shape="rect", copper_offset=(0.5, 0.75)),
            "rr": P(size=(2.0, 2.0), shape="roundrect", copper_offset=(0.0, 1.0))}
    out["pads"] = {k: [pd._pad_overlaps(p, q, m) for q in pts for m in (0.0, 0.25)] for k, p in pads.items()}
    th = S(1, "F.Cu", 0.2, (0.0, 0.0), (10.0, 0.0))
    hair = S(1, "F.Cu", 0.2 + 1e-6, (0.0, 0.0), (10.0, 0.0))
    ww = {"par": S(1, "F.Cu", 2.0, (5.0, 1.0), (15.0, 1.0)), "start": S(1, "F.Cu", 2.0, (5.0, 0.5), (5.0, 10.0)),
          "sstart": S(1, "F.Cu", 2.0, (0.5, -10.0), (0.5, 10.0)), "send": S(1, "F.Cu", 2.0, (9.5, -10.0), (9.5, 10.0)),
          "hair": hair}
    out["cover"] = {k: round(pd._covered_fraction(th, [], [], segs=[th, w]), 6) for k, w in ww.items()}
    far = [(P(size=(1.0, 1.0), at=(5.0, 1.1)), "F.Cu")]
    big = S(1, "F.Cu", 4.0, (0.0, 0.0), (10.0, 0.0)); bigger = S(1, "F.Cu", 6.0, (0.0, 0.0), (10.0, 0.0))
    out["near"] = [round(pd._covered_fraction(big, far, []), 6),
                   round(pd._covered_fraction(bigger, [(P(size=(1.0, 1.0), at=(5.0, 2.0)), "F.Cu")], []), 6)]
    base = S(1, "F.Cu", 2.0, (0.0, 0.0), (10.0, 0.0))
    inner = {"edge": S(1, "F.Cu", 0.5, (1.0, 1.0), (9.0, 1.0)), "out": S(1, "F.Cu", 0.5, (1.0, 0.0), (9.0, 1.05)),
             "hair": S(1, "F.Cu", 2.0 - 1e-6, (1.0, 0.0), (9.0, 0.0))}
    out["wider"] = {k: [pd._within_wider(s_, [base, s_]), pd._within_wider(s_, [base, s_], samples=10)] for k, s_ in inner.items()}
    out["wider"]["eq"] = pd._within_wider(th, [th, S(1, "F.Cu", 0.2 + 1e-6, (0.0, 0.0), (10.0, 0.0))])
    class B:
        def __init__(self, names): self.names = names
        def routed_net_ids(self): return list(self.names)
        def net_name(self, n): return self.names[n]
    nets = (["H", "L"], ["BOX_+", "BOX_-"], ["_X_P", "_X_N"], ["A_H", "a_h", "A_L"], ["CAN_H", "CAN_L", "USB_P", "USB_N"])
    out["pairs"] = [pd.find_diff_pairs(B(dict(enumerate(n, 1)))) for n in nets]
    rep = pd.DoctorReport(findings=[pd.Finding(check="x", severity=pd.Severity.FAIL, message="m"), pd.Finding(check="y", severity=pd.Severity.OK, message="m")])
    out["counts"] = rep.counts()
    z = pd.parse_board(ZONED, "z.kicad_pcb")
    out["worst"] = [[_plain(pd.analyze_net(pd.parse_board(src, "w.kicad_pcb"), 1)[k]) for k in ("worst_r_ohm", "worst_pair", "open_groups")]
                    for src in (CHAIN, PIECES)]
    out["zoned"] = {n: _plain(pd.analyze_net(z, n)["open_groups"]) for n in (1, 2, 3, 4)}
    return out


PARTS = """(kicad_pcb (version 20221018) (layers (0 "F.Cu" signal) (31 "B.Cu" signal))
  (net 0 "") (net 1 "PWR") (net 2 "GND") (net 3 "SIG") (net 4 "HV60") (net 5 "HV605") (net 6 "OTHA") (net 7 "OTHB") (net 8 "CANV_H") (net 9 "CANV_L") (net 10 "CANA_H") (net 11 "CANA_L") (net 12 "LONG_H") (net 13 "LONG_L") (net 14 "NOSEG") (net 15 "THREE")
  (segment (start 0 0) (end 20 0) (width 0.15) (layer "F.Cu") (net 1))
  (footprint "X:F1" (layer "F.Cu") (at 0 -5) (property "Reference" "F1") (property "Value" "2a") (pad "1" smd rect (at 0 1) (size 0.5 0.5) (layers "F.Cu") (net 1 "PWR")) (pad "2" smd rect (at 0 2) (size 0.5 0.5) (layers "F.Cu") (net 3 "SIG")))
  (footprint "X:F2" (layer "F.Cu") (at 2 -5) (property "Reference" "F2") (property "Value" "0.5A"))
  (footprint "X:F3" (layer "F.Cu") (at 4 -5) (property "Reference" "F3") (property "Value" "8A") (pad "1" smd rect (at 0 1) (size 0.5 0.5) (layers "F.Cu") (net 1 "PWR")))
  (footprint "X:C1" (layer "F.Cu") (at 5 1) (property "Reference" "C1") (property "Value" "") (pad "1" smd rect (at 0 1) (size 0.5 0.5) (layers "F.Cu") (net 2 "GND")))
  (footprint "X:q2" (layer "F.Cu") (at 7 -1) (property "Reference" "q2") (property "Value" "IRF") (pad "1" smd rect (at 0 1) (size 0.5 0.5) (layers "F.Cu") (net 2 "GND")))
  (footprint "X:D1" (layer "F.Cu") (at 9 1) (property "Reference" "D1") (property "Value" "") (pad "1" smd rect (at 0 1) (size 0.5 0.5) (layers "F.Cu") (net 2 "GND")))
  (footprint "X:U1" (layer "F.Cu") (at 11 -1) (property "Reference" "U1") (property "Value" "LM") (pad "1" smd rect (at 0 1) (size 0.5 0.5) (layers "F.Cu") (net 2 "GND")))
  (footprint "X:C2" (layer "F.Cu") (at 13 3) (property "Reference" "C2") (property "Value" "10u") (pad "1" smd rect (at 0 1) (size 0.5 0.5) (layers "F.Cu") (net 2 "GND")))
  (footprint "X:J1" (layer "F.Cu") (at 0 10) (property "Reference" "J1") (property "Value" "") (pad "1" smd rect (at 0 1) (size 0.5 0.5) (layers "F.Cu") (net 1 "PWR")))
  (footprint "X:p1" (layer "F.Cu") (at 2 10) (property "Reference" "p1") (property "Value" "") (pad "1" smd rect (at 0 1) (size 0.5 0.5) (layers "F.Cu") (net 1 "PWR")))
  (footprint "X:CN1" (layer "F.Cu") (at 4 10) (property "Reference" "CN1") (property "Value" "") (pad "1" smd rect (at 0 1) (size 0.5 0.5) (layers "F.Cu") (net 1 "PWR")))
  (footprint "X:cn2" (layer "F.Cu") (at 6 10) (property "Reference" "cn2") (property "Value" "") (pad "1" smd rect (at 0 1) (size 0.5 0.5) (layers "F.Cu") (net 1 "PWR")))
  (footprint "X:J2" (layer "F.Cu") (at 8 10) (property "Reference" "J2") (property "Value" "") (pad "1" smd rect (at 0 1) (size 0.5 0.5) (layers "F.Cu") (net 15 "THREE")))
  (footprint "X:J3" (layer "F.Cu") (at 10 10) (property "Reference" "J3") (property "Value" ""))
  (footprint "X:R1" (layer "F.Cu") (at 30 10) (property "Reference" "R1") (property "Value" "") (pad "1" smd rect (at 0 1) (size 0.5 0.5) (layers "F.Cu") (net 15 "THREE")))
  (segment (start 8 10) (end 30 10) (width 2.0) (layer "F.Cu") (net 15))
  (segment (start 0 30) (end 10 30) (width 0.2) (layer "F.Cu") (net 4))
  (segment (start 0 30.7) (end 10 30.7) (width 0.2) (layer "F.Cu") (net 6))
  (segment (start 0 40) (end 10 40) (width 0.2) (layer "F.Cu") (net 5))
  (segment (start 0 40.7) (end 10 40.7) (width 0.2) (layer "F.Cu") (net 6))
  (segment (start 0 39.3) (end 10 39.3) (width 0.2) (layer "F.Cu") (net 7))
  (via (at 50 80) (size 0.6) (drill 0.3) (layers "F.Cu" "B.Cu") (net 8))
  (segment (start 0 80) (end 30 80) (width 0.2) (layer "F.Cu") (net 9))
  (segment (start 0 42) (end 10 42) (width 0.2) (layer "F.Cu") (net 10))
  (segment (start 0 44) (end 12 44) (width 0.2004) (layer "F.Cu") (net 11))
  (segment (start 0 60) (end 100 60) (width 0.2) (layer "F.Cu") (net 12))
  (segment (start 0 62) (end 104 62) (width 0.2) (layer "F.Cu") (net 13))
)"""

CLEAN = """(kicad_pcb (version 20221018) (layers (0 "F.Cu" signal) (31 "B.Cu" signal))
  (net 0 "") (net 1 "OK")
  (footprint "R:R1" (layer "F.Cu") (at 0 0) (property "Reference" "R1") (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net 1 "OK")))
  (footprint "R:R2" (layer "F.Cu") (at 3 0) (property "Reference" "R2") (pad "1" smd rect (at 0 0) (size 1 1) (layers "F.Cu") (net 1 "OK")))
  (segment (start 0 0) (end 3 0) (width 1) (layer "F.Cu") (net 1))
)"""


def _parts():
    """Parts beside the copper: fuses against their net's current, capacitors and semiconductors by hot copper,
    connector pins at 3 A, HV clearance at and just over 60 V, diff pairs (a via-only member, a 2 mm skew, a width
    a hair apart, a long pair), a table entry with no copper, and a board that passes everything."""
    b = pd.parse_board(PARTS, "parts.kicad_pcb")
    table = {14: {"current_a": 1.0}, 1: {"current_a": 8.0}, 15: {"current_a": 3.0}, 4: {"voltage_v": 60},
             5: {"voltage_v": 60.5}, 2: {"current_a": 0.5, "net": "GROUND"}}
    rep = pd.diagnose(b, table)
    out = {"parts": [[f.check, f.severity.value, f.message] for f in rep.findings]}
    c = pd.parse_board(CLEAN, "clean.kicad_pcb")
    out["clean"] = [[f.check, f.severity.value, f.message, f.subsystems] for f in pd.diagnose(c, {1: {"current_a": 0.1}}).findings]
    return out


def _irs_board():
    """The IR-drop board: one net per corner of the brown-out and ampacity checks (see _irs)."""
    def fp(ref, x, y, net, name, size=0.5, value=""):
        return (f'  (footprint "X:{ref}" (layer "F.Cu") (at {x} {y}) (property "Reference" "{ref}") (property "Value" '
                f'"{value}") (pad "1" smd rect (at 0 0) (size {size} {size}) (layers "F.Cu") (net {net} "{name}")))\n')

    def sg(x0, y0, x1, y1, w, net, layer="F.Cu"):
        return f'  (segment (start {x0} {y0}) (end {x1} {y1}) (width {w}) (layer "{layer}") (net {net}))\n'

    def zn(net, name, x0, y0, x1, y1):
        return (f'  (zone (net {net}) (net_name "{name}") (layer "F.Cu") (filled_polygon (pts (xy {x0} {y0}) '
                f'(xy {x1} {y0}) (xy {x1} {y1}) (xy {x0} {y1}))))\n')
    names = ["AA_P", "AA_N", "AMP", "WRN", "PP_P", "PP_N", "NODES", "V60", "V605", "HALF", "POURONLY", "BLOCK", "QQ_H",
             "QQ_L", "LINKED", "FREE", "SHA", "SHB", "SHC", "SHD", "SHE"]
    s = ('(kicad_pcb (version 20221018) (layers (0 "F.Cu" signal) (31 "B.Cu" signal))\n  (net 0 "")'
         + "".join(f' (net {i} "{n}")' for i, n in enumerate(names, 1)) + "\n")
    s += '  (via (at 200 100) (size 0.6) (drill 0.3) (layers "F.Cu" "B.Cu") (net 1))\n' + sg(200, 102, 210, 102, 0.2, 2)
    s += fp("R1", 0, 0, 3, "AMP") + fp("R2", 300, 0, 3, "AMP") + sg(0, 0, 300, 0, 0.1, 3)
    s += fp("R3", 0, 10, 4, "WRN") + fp("R4", 300, 10, 4, "WRN") + sg(0, 10, 300, 10, 0.1, 4)
    s += fp("R5", 0, 20, 5, "PP_P") + fp("R6", 20, 20, 5, "PP_P") + sg(0, 20, 20, 20, 0.1, 5)
    s += fp("R7", 0, 21, 6, "PP_N") + fp("R8", 30, 21, 6, "PP_N") + sg(0, 21, 30, 21, 0.1, 6)
    s += (fp("R9", 0, 30, 7, "NODES") + fp("R10", 10, 30, 7, "NODES") + fp("R11", 20, 30, 7, "NODES")
          + sg(0, 30, 10, 30, 0.3, 7) + sg(10, 30, 20, 30, 0.3, 7))
    s += fp("R12", 0, 40, 8, "V60") + fp("R13", 10, 40, 8, "V60") + sg(0, 40, 10, 40, 0.1, 8) + zn(8, "V60", -1, 38, 11, 42)
    s += fp("R14", 0, 50, 9, "V605") + fp("R15", 10, 50, 9, "V605") + sg(0, 50, 10, 50, 0.1, 9) + zn(9, "V605", -1, 48, 11, 52)
    s += fp("R16", 0, 60, 10, "HALF") + fp("R17", 20, 60, 10, "HALF") + sg(0, 60, 20, 60, 0.2, 10)
    s += (fp("R18", 0, 70, 11, "POURONLY") + fp("R19", 10, 70, 11, "POURONLY") + sg(0, 70, -3, 70, 0.5, 11)
          + zn(11, "POURONLY", -1, 68, 11, 72))
    s += fp("R20", 0, 80, 12, "BLOCK", 0.3) + fp("R21", 4, 80, 12, "BLOCK", 0.3) + sg(0, 80, 4, 80, 4.0, 12)
    s += sg(0, 120, 10, 120, 0.2004, 13) + sg(0, 122, 10, 122, 0.2, 14)
    s += ('  (footprint "X:U9" (layer "F.Cu") (at 0 90) (property "Reference" "U9") (property "Value" "")'
          ' (pad "1" smd rect (at 0 0) (size 0.5 0.5) (layers "F.Cu") (net 15 "LINKED"))'
          ' (pad "1" smd rect (at 10 0) (size 0.5 0.5) (layers "F.Cu") (net 15 "LINKED")))\n')
    s += fp("R22", -5, 90, 15, "LINKED") + fp("R23", 15, 90, 15, "LINKED") + sg(-5, 90, 0, 90, 0.5, 15) + sg(10, 90, 15, 90, 0.5, 15)
    s += fp("F9", 30, 90, 16, "FREE", value="0.5A")
    s += ('  (via (at 50 100) (size 0.6) (drill 0.3) (net 17))\n' + sg(49, 100, 51, 100, 0.2, 18)
          + sg(50, 99, 50, 101, 0.2, 19, "B.Cu"))
    s += sg(0, 130, 10, 130, 0.25, 20) + sg(0, 130.25, 10, 130.25, 0.25, 21)
    return s + ")"


def _irs():
    """The brown-out and ampacity checks at their corners: a long thin track failing and one only warned, a
    diff pair that may not be widened, a net too big to mesh, a pour at exactly 60 V and one just over, a 0.5 V
    net, a pour that joins pads no track does (converged or not), a block whose sheet solve beats the 1-D model,
    a pair skipped before one that is flagged, a part's two same-numbered pins, an unfed fuse, overlapping and
    exactly touching copper, a widening at a wider clearance and a report of every severity."""
    b = pd.parse_board(_irs_board(), "irs.kicad_pcb")
    table = {3: {"current_a": 1.0, "net": "ALIAS"}, 4: {"current_a": 0.1}, 5: {"current_a": 2.0}, 6: {"current_a": 2.0},
             7: {"current_a": 0.5}, 8: {"current_a": 30.0, "voltage_v": 60}, 9: {"current_a": 30.0, "voltage_v": 60.5},
             10: {"current_a": 0.1, "voltage_v": 0.5}, 11: {"current_a": 100.0}, 12: {"current_a": 300.0},
             15: {"current_a": 0.1}}
    out = {}
    for key, kw in (("default", {}), ("thin", dict(pour_max_cells=32000, copper_finish=0.2))):
        rep = pd.diagnose(b, table, **kw)
        out[key] = [[f.check, f.severity.value, f.message, f.subsystems] for f in rep.findings]
        out[key + "_fixes"] = [[fx.net, fx.seg_index, fx.new_width_mm, fx.auto, fx.note] for fx in rep.fixes]
    cap = pd._MAX_NODAL_NODES
    pd._MAX_NODAL_NODES = 2
    try:
        rep = pd.diagnose(b, table)
    finally:
        pd._MAX_NODAL_NODES = cap
    out["skipped"] = [[f.check, f.severity.value, f.message, f.subsystems] for f in rep.findings if "IR" in f.check]
    i = next(k for k, sg in enumerate(b.segments) if sg.net == 5)
    out["wider"] = [_plain(pd.widening_conflict(b, i, 0.3, min_clear_mm=m)) for m in (0.2, 5.0)]
    sev = pd.Severity
    rep = pd.DoctorReport(findings=[pd.Finding(check=f"ord-{v.value}", severity=v, message="m")
                                    for v in (sev.OK, sev.INFO, sev.MISSING, sev.WARN, sev.FAIL)])
    out["order"] = [ln for ln in pd.fix_report_md(b, rep, [], {}).splitlines() if "ord-" in ln]
    return out


def _cases():
    """case name -> a function computing it (computed one at a time, so a broken case fails before the rest)."""
    out = {"formulas": _formulas, "bridges": _bridges, "geometry": _geometry, "formats": _formats, "small": _small,
           "bringup": _bringup, "patches": _patches, "crowd": _crowd,
           "parsers": _parsers, "conflict": _conflict, "units": _units, "sizing": _sizing,
           "vias": _vias, "fixflow": _fixflow,
           "refined": _refined, "bridges2": _bridges2,
           "crowd2": _crowd2, "fuzz": _fuzz, "welds": _welds,
           "ledgered": _ledgered, "drops": _drops, "odds": _odds, "parts": _parts, "irs": _irs}
    for b in BOARDS:          # a light fan on the default limits and a heavy one on the hot limits: both corners
        for fan, lim in ((2.0, "default"), (20.0, "hot")):
            out[f"{b}_{fan:g}_{lim}"] = (lambda b=b, fan=fan, lim=lim: _case(b, fan, lim))
    return out


def _gc(x):
    """The sheet solve's resistances match across CPUs to about 1e-9, so they compare at rel 1e-7; a grid change is
    the difference of two near-equal resistances, which multiplies that by a few hundred, so it is kept to 0.01 %
    (as in test_mutation_pcb_pour)."""
    if isinstance(x, dict):
        return {k: round(v, 2) if k == "grid_change_pct" and isinstance(v, float) else _gc(v) for k, v in x.items()}
    if isinstance(x, list):
        return [_gc(v) for v in x]
    return x


def _want():
    return json.loads(GOLD.read_text(encoding="utf-8"))


def test_the_golden_names_every_case():
    if os.environ.get("KINEMATIK_REGOLD"):
        got = json.loads(json.dumps({k: f() for k, f in _cases().items()}, ensure_ascii=False))
        GOLD.write_text(json.dumps(got, indent=0, ensure_ascii=False) + "\n", encoding="utf-8")
    assert set(_cases()) == set(_want())


# One test per case, so a change reaches only the cases that call it (the mutation gate runs the tests that cover
# each function, and a single test covering everything made every mutant pay for every board).
@pytest.mark.parametrize("case", sorted(_cases()))
def test_every_board_word_for_word(case):
    want = _want()[case]
    got = json.loads(json.dumps(_cases()[case](), ensure_ascii=False))
    for part in want:
        _same(_gc(got[part]), _gc(want[part]), f"{case}.{part}", rel=1e-7, abs_=2e-8)
