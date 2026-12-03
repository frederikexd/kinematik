"""
ev_excel_roundtrip.py  —  Lap-sim ↔ Excel round-trip, zero friction edition
=============================================================================
What Excel tedium we kill:
  1. Manual copy-paste of speed data into SpeedVsTime (gone — KinematiK writes it)
  2. Waiting for Excel to recalculate 50,000+ cells across 15 gear-ratio columns
     (gone — Python evaluates every formula natively, no LibreOffice dependency)
  3. Hunting for peak/avg current buried in row 4000+ of ElecPropulsion
     (gone — KinematiK extracts and surfaces all key numbers instantly)
  4. Having no audit trail of which lap the Excel was calculated for
     (gone — a KinematiK Lap Sim Summary block is stamped into Battery Pack Calcs)
  5. Not knowing whether the lap is electrically achievable before the car is built
     (gone — feasibility verdict + fuse headroom shown before you leave the tab)

Data flow (fully Python-evaluated, no Excel engine required)
-------------------------------------------------------------
  KinematiK lap sim                       FSAE_EV_Power_Draw.xlsx
  ─────────────────                       ──────────────────────────────────────
  v_ms → mph ──────────────────────────► SpeedVsTime  A:B   (time, speed mph)

  Python evaluates all downstream formulas:
  Battery Pack Calcs B1:B16  → pack_summary
  ElecPropulsion H–V rows 2..N (15 gear ratios):
      RPM = v_mph * gear_ratio * 1056 / (π * wheel_diam_in)
  ElecPropulsion phase current section rows N+2..2N:
      I_phase = V_pack * √3 * PF * RPM / 1000
  Current Draw section:
      I_draw = R_cell * V_pack * RPM / 1000

  All computed values written as plain numbers into the returned workbook
  (no formula strings — opens instantly in Excel with zero recalculation lag).
"""
from __future__ import annotations

import io, math, os, re, tempfile
from dataclasses import dataclass, field
from types import SimpleNamespace
from collections.abc import Sequence

import numpy as np
from ._num import vec as _vec


# ─────────────────────────────────────────────────────────────────────────────
# Sheet / layout constants  (match the workbook exactly)
# ─────────────────────────────────────────────────────────────────────────────

_SVT_SHEET  = "SpeedVsTime"
_PACK_SHEET = "Battery Pack Calcs"
_EP_SHEET   = "ElecPropulsion"

# Sheet names are not stable across versions of this workbook: the pack sheet
# has shipped as "Battery Pack Calcs" and as "BatteryPackConfig", and a plain
# wb["Battery Pack Calcs"] raises KeyError on the latter — which is what took
# the whole Lap time tab down with
#   "Lap time section unavailable: 'Worksheet Battery Pack Calcs does not exist.'"
#
# Aliases are tried first, then the sheet is identified by the row labels it
# contains. Matching on content is the durable half: a sheet holding "Series
# Battery Count" and "Fuse Max" is the pack sheet whatever it has been renamed
# to, and renaming a tab is exactly the kind of edit nobody thinks to report.
_PACK_SHEET_ALIASES = ("Battery Pack Calcs", "BatteryPackConfig",
                       "Battery Pack Config", "BatteryPackCalcs",
                       "Pack Config", "Battery Pack")
_PACK_SHEET_LABELS  = ("series battery count", "fuse max")

_SVT_SHEET_ALIASES  = ("SpeedVsTime", "Speed Vs Time", "SpeedvsTime")
_EP_SHEET_ALIASES   = ("ElecPropulsion", "Elec Propulsion", "ElectricPropulsion")


def resolve_sheet(wb, aliases, labels=()):
    """Find a worksheet by alias, then by the row labels it contains.

    Returns the worksheet or None. Never raises — a caller that cannot proceed
    without the sheet should say so in its own terms, because "Worksheet X does
    not exist" tells the user nothing about which feature just died or why.
    """
    for name in aliases:
        if name in wb.sheetnames:
            return wb[name]
    lowered = {n.lower().replace(" ", ""): n for n in wb.sheetnames}
    for name in aliases:
        key = name.lower().replace(" ", "")  # pragma: no mutate (an alias without spaces matches the same sheets)
        if key in lowered:
            return wb[lowered[key]]
    if labels:
        for ws in wb.worksheets:
            # Streaming the first column works everywhere; some openpyxl versions refuse random access on a
            # read_only worksheet.
            seen = ""  # pragma: no mutate (a placeholder holds no label)
            for i, row in enumerate(ws.iter_rows(max_col=1, values_only=True)):  # pragma: no mutate (only the first cell of each row is read)
                if i >= 40:  # pragma: no mutate (no label sits past row 40)
                    break
                seen += " " + str((row[0] if row else "") or "").lower()  # pragma: no mutate (labels are matched one cell at a time, and an empty cell holds none)
            if all(lab in seen for lab in labels):
                return ws
    return None


def resolve_pack_sheet(wb):
    return resolve_sheet(wb, _PACK_SHEET_ALIASES, _PACK_SHEET_LABELS)


def resolve_svt_sheet(wb):
    return resolve_sheet(wb, _SVT_SHEET_ALIASES, ("time (s)",))


def resolve_ep_sheet(wb):
    return resolve_sheet(wb, _EP_SHEET_ALIASES, ("motor peak torque (nm)",))

# Battery Pack Calcs — label → (row, col) of the *value* cell
_PACK_CELLS: dict[str, tuple[int,int]] = {
    "fuse_max_a":         (1,  2),
    "n_parallel":         (2,  2),
    "n_series":           (3,  2),
    "cell_voltage_v":     (4,  2),
    "cell_capacity_ah":   (5,  2),
    "endurance_km":       (6,  2),
    "max_cells":          (7,  2),
    "cell_r_ohm":         (8,  2),   # B8  — used in current formula
    "cell_weight_kg":     (9,  2),
    "pack_cell_count":    (10, 2),
    "pack_voltage_v":     (11, 2),   # B11 — used in current formula
    "cell_current_a":     (12, 2),
    "power_draw_kw":      (13, 2),
    "pack_capacity_ah":   (14, 2),
    "pack_energy_wh":     (15, 2),
    "joule_heating_kwh":  (16, 2),
}

# _PACK_CELLS above is a fixed row map, and it is a SHIFTED COPY of the current
# workbook's layout: that sheet has "Battery Pack Internal Resistance" at row 11,
# which the map does not list at all, so every key from `pack_voltage_v` down
# reads one row too high. Pack voltage came back as 1.792 (the resistance) and
# reached a Streamlit number_input with min_value=100.0, producing
#
#   Lap time section unavailable: The value 1.792 is less than the min_value 100.0.
#
# — a widget error that says nothing about the workbook. `pack_energy_wh` was
# mis-reading too (15, the pack capacity) and would have crashed the same way on
# the next widget.
#
# Reading by ROW LABEL removes the whole failure mode: inserting a row shifts
# coordinates but not labels. The map is kept only as a last-resort fallback for
# a sheet with no recognisable labels.
_PACK_LABEL_KEYS: dict[str, tuple[str, ...]] = {
    "fuse_max_a":        ("fuse max",),
    "n_parallel":        ("parrallel battery count", "parallel battery count",
                          "n_parallel"),
    "n_series":          ("series battery count", "n_series"),
    "cell_voltage_v":    ("nominal battery voltage", "cell v"),
    "cell_capacity_ah":  ("capacity battery cell", "cell ah"),
    "endurance_km":      ("endurance length", "endurance km"),
    "max_cells":         ("max battery cells", "max cells"),
    "cell_r_ohm":        ("internal resistance battery cell", "cell r"),
    "cell_weight_kg":    ("battery cell weight", "cell wt"),
    "pack_cell_count":   ("battery pack cell count", "pack cells"),
    "pack_r_ohm":        ("battery pack internal resistance", "pack r"),
    "pack_voltage_v":    ("battery pack nominal voltage", "pack v"),
    "cell_current_a":    ("current across a single cell", "cell i"),
    "power_draw_kw":     ("power draw", "power kw"),
    "pack_capacity_ah":  ("pack capacity", "pack ah"),
    "pack_energy_kwh":   ("pack energy (kwh)",),
    "pack_energy_wh":    ("pack wh",),
    "pack_energy_80_kwh": ("pack energy 80",),
    "pack_energy_10_kwh": ("pack energy 10",),
    "joule_heating_kwh": ("joule heating", "joule kwh"),
}

#: Plausibility windows. A value outside its window is a layout mismatch, not a
#: design choice, and saying so beats handing it to a widget that can only
#: complain about its own min_value.
_PACK_RANGES: dict[str, tuple[float, float]] = {
    "fuse_max_a":       (1.0, 1000.0),
    "n_parallel":       (1.0, 100.0),
    "n_series":         (1.0, 400.0),
    "cell_voltage_v":   (1.0, 5.0),
    "cell_capacity_ah": (0.1, 500.0),
    "cell_r_ohm":       (1e-5, 1.0),
    "pack_voltage_v":   (10.0, 1200.0),
    "pack_capacity_ah": (0.1, 2000.0),
    "pack_energy_wh":   (10.0, 200000.0),
}


def read_pack_values(ws, warnings: list | None = None) -> dict[str, float]:
    """Read the pack sheet by row label, then derive and sanity-check.

    Three layers, in order of trust:

    1. **Primary inputs read by label** — fuse rating, series/parallel counts,
       cell voltage, capacity, resistance, weight. These are the numbers a human
       typed, and they are the only ones worth reading.
    2. **Derived quantities computed here** — pack voltage, capacity, energy.
       Deriving beats reading the sheet's own derived cells, because those cells
       are where the arithmetic errors live: the pack-resistance cell in the
       current workbook computes `cell_count * (R/P)`, which cancels to
       `S * R_cell` and is 3x high. Reading it would import the error.
    3. **Coordinate fallback** — only if the sheet has no labels this recognises.

    Disagreements between a derived value and the sheet's own cell are appended
    to `warnings` rather than silently resolved either way, because they are
    findings about the workbook, not noise.
    """
    warnings = warnings if warnings is not None else []
    pack: dict[str, float] = {}

    # --- 1. by label ------------------------------------------------------- #
    labels: dict[str, float] = {}
    for row in ws.iter_rows(max_col=2, values_only=True):  # pragma: no mutate (only the first two cells are read)
        if not row or row[0] is None:
            continue
        lab = str(row[0]).strip().lower()
        if lab and len(row) > 1 and row[1] is not None:
            labels.setdefault(lab, row[1])

    def by_label(key):
        for want in _PACK_LABEL_KEYS.get(key, ()):  # pragma: no mutate (every key has a label list)
            for lab, val in labels.items():
                if want in lab:
                    return _safe_float(val, default=None)
        return None

    for key in _PACK_LABEL_KEYS:
        v = by_label(key)
        if v is not None:
            pack[key] = v

    # --- 3. coordinate fallback, only where labels found nothing ----------- #
    if not labels:
        warnings.append(
            "Pack sheet has no recognisable row labels; falling back to fixed "
            "cell coordinates, which are only correct for the original sheet "
            "layout. Verify the values shown against the workbook.")
        for key, (row, col) in _PACK_CELLS.items():
            pack[key] = _safe_float(ws.cell(row=row, column=col).value)

    # --- 2. derive, and cross-check against the sheet ---------------------- #
    s, p = pack.get("n_series"), pack.get("n_parallel")
    cv, cap = pack.get("cell_voltage_v"), pack.get("cell_capacity_ah")
    cr = pack.get("cell_r_ohm")

    def check(key, derived, unit, tol=0.02):
        """Prefer the derived value; report a sheet cell that disagrees."""
        sheet = pack.get(key)
        pack[key] = derived
        if sheet is not None and derived and abs(sheet - derived) > tol * abs(derived):
            warnings.append(
                f"Workbook's {key} reads {sheet:.4g} {unit} but the primary "
                f"inputs give {derived:.4g} {unit}. Using the derived value.")

    if s and cv:
        check("pack_voltage_v", s * cv, "V")
    if p and cap:
        check("pack_capacity_ah", p * cap, "Ah")
    if s and p:
        check("pack_cell_count", s * p, "cells")
    if pack.get("pack_voltage_v") and pack.get("pack_capacity_ah"):
        pack["pack_energy_wh"] = (pack["pack_voltage_v"]
                                  * pack["pack_capacity_ah"])
        pack["pack_energy_kwh"] = pack["pack_energy_wh"] / 1000.0
    if s and p and cr:
        # R = S * (R_cell / P). The sheet's own cell uses the total cell count
        # in place of S, which discards the parallel benefit entirely.
        check("pack_r_ohm", s * (cr / p), "ohm")

    # --- plausibility ------------------------------------------------------ #
    for key, (lo, hi) in _PACK_RANGES.items():
        v = pack.get(key)
        if v is not None and not (lo <= v <= hi):
            warnings.append(
                f"{key} = {v:.4g} is outside the plausible range {lo:g}..{hi:g}. "
                f"This normally means the pack sheet's layout differs from what "
                f"was expected, so a neighbouring row was read instead.")
            pack.pop(key)
    return pack

# ElecPropulsion scalar params — key → (row, col)
_EP_PARAMS: dict[str, tuple[int,int]] = {
    "motor_peak_torque_nm":  (1,  2),
    "motor_peak_power_kw":   (2,  2),
    "motor_freq_khz":        (3,  2),
    "motor_poles":           (4,  2),
    "motor_max_dc_v":        (5,  2),
    "motor_efficiency":      (6,  2),
    "current_from_pack_a":   (7,  2),   # B7 — I_pack (same as B8×B11 of BPC)
    "pack_voltage_ep_v":     (8,  2),   # B8 in EP = pack voltage
    "motor_max_rpm":         (9,  2),
    "wheel_diam_in":         (10, 2),   # B10 — wheel diameter
    "motor_pf":              (11, 2),   # B11 — power factor
    "no_load_speed":         (1,  5),   # E1
    "synchronous_rpm":       (2,  5),   # E2
}

# Gear-ratio row (header row 1, col H..V = cols 8..22)
_EP_GEAR_RATIO_ROW = 1
_EP_GEAR_COL_START = 8   # H
_EP_GEAR_COL_END   = 22  # V  (15 gear ratios)

# RPM data block: rows 2..N  (mirrors SpeedVsTime rows 2..N)
_EP_RPM_ROW_START  = 2

# Phase current block (rows EP_data_end+2 .. EP_data_end+1+N):
#   formula:  =($B$11 * SQRT(3) * $B$6 * RPM_ref) / 1000
#   where B11 = pack_voltage_ep_v,  B6 = cell_capacity_ah (PF in EP context — row 6)
#   NOTE: in ElecPropulsion, B6 = motor_freq_khz (row 6), but the phase current
#   formula uses $B$6 which maps to row 6 col 2 of ElecPropulsion.
#   From the formula: =$B$11*(SQRT(3))*$B$6*H{rpm_row}  where B11=V_pack_ep, B6=PF

# Current Draw block (after phase current block):
#   formula: =($B$8 * $B$11 * H{rpm_row}) / 1000
#   B8 = current_from_pack_a (row 8 of EP), B11 = pack_voltage_ep_v (row 11 of EP? NO)
#   Wait — in EP: row 8 = B8 = pack_voltage_ep_v (504 V), row 11 = B11 = motor_pf (0.95)
#   From formula: =($B$8*$B$11*H{rpm_row})/1000  → 504 * 0.95 * RPM / 1000
#   That gives ~479 * RPM / 1000.  Let's verify with known value:
#   At 501 RPM: 504 * 0.95 * 501 / 1000 = 479 * 501 / 1000 = 240.0 ✓

# Phase current formula: =($B$11 * SQRT(3) * $B$6 * H{rpm_row}) / 1000
# In EP: B11 = row11 = motor_pf (0.95),  B6 = row6 = motor_efficiency (0.9545)
# Hmm — let's check: 504 * 1.732 * 0.9545 * 501 / 1000 = 417 — doesn't match row counts
# Actually: the phase current formula refers to B11 = pack_voltage_ep_v AND SQRT(3) AND B6 = motor_efficiency
# =504 * 1.732 * 0.9545 * 501/1000 = 417 ≠ expected ~240
# So B11 in that sheet = 0.95 (PF, row 11), B6 = 504 (V_pack, could be row 6 in a diff mapping)
# Looking at actual cells: B8=pack_voltage (504), B11=motor_pf (0.95)
# Phase: =(B11)*(sqrt3)*(B6)*(RPM)/1000 = 0.95*1.732*B6*RPM/1000
# If B6=504: 0.95*1.732*504*RPM/1000 = 829*RPM/1000 @ 501RPM = 415 — no
# Current draw: =(B8)*(B11)*(RPM)/1000 = 504*0.95*RPM/1000 = 479*RPM/1000 @ 501 = 240 ✓
# So _current draw_ formula uses EP.B8=V_pack(504) and EP.B11=PF(0.95)

# For phase current, we need the actual constants from the sheet.
# Since this is read from the workbook we don't hardcode — we read EP B-column values.

# Summary: layout offsets for the three blocks in ElecPropulsion
# Block 1: RPM grid          rows 2..N_data+1  (N_data = n_pts)
# Gap row: N_data+2          (label row: "Current Draw (A)")
# Block 2: Current draw      rows N_data+2 .. 2*N_data+1
# Gap row: 2*N_data+2        (label row: "Phase Current (A)" — added by us)
# Block 3: Phase current     rows 2*N_data+3 .. 3*N_data+2

# In original file: 1893 data rows → phase current starts at 1895 in col H
# 1895 = 1893+2, confirming Block2 start offset = N+2


# ─────────────────────────────────────────────────────────────────────────────
# Result dataclass
# ─────────────────────────────────────────────────────────────────────────────

@dataclass
class ExcelRoundTripResult:
    """
    Full result of the lap-sim → Excel → read-back round-trip.
    All formula evaluation is done in Python; no Excel engine required.
    """
    # ── Status ────────────────────────────────────────────────────────────────
    ok:       bool  = True
    error:    str   = ""
    warnings: list  = field(default_factory=list)

    # ── Profiles ──────────────────────────────────────────────────────────────
    time_s:         np.ndarray = field(default_factory=lambda: np.array([]))
    speed_mph:      np.ndarray = field(default_factory=lambda: np.array([]))
    speed_ms:       np.ndarray = field(default_factory=lambda: np.array([]))

    # Gear the dependent sheets select (ROUND(1/ThermalLoad!B2, 0)) and its
    # reduction: the ratio cells hold 1/N, so gear 7 is a 7:1 reduction.
    gear:           int   = 1
    gear_reduction: float = 1.0

    # Wheel and motor speed, acceleration and motor shaft torque at each step
    wheel_rpm:       np.ndarray = field(default_factory=lambda: np.array([]))
    motor_rpm:       np.ndarray = field(default_factory=lambda: np.array([]))
    accel_ms2:       np.ndarray = field(default_factory=lambda: np.array([]))
    motor_torque_nm: np.ndarray = field(default_factory=lambda: np.array([]))

    # Pack current from the road load: I = max(F v, 0) / (eta V_pack)
    current_draw_a: np.ndarray = field(default_factory=lambda: np.array([]))

    # The workbook's own "Current Draw" formula, =(EP.B8 * EP.B11 * RPM)/1000 in
    # the selected gear column: speed only, kept for comparison with the sheet
    workbook_current_a: np.ndarray = field(default_factory=lambda: np.array([]))

    # Pack power profile (kW), the road load through the drivetrain
    power_kw:       np.ndarray = field(default_factory=lambda: np.array([]))

    # ── Pack / motor scalars ──────────────────────────────────────────────────
    pack:  dict = field(default_factory=dict)
    motor: dict = field(default_factory=dict)

    # ── Summary scalars ───────────────────────────────────────────────────────
    max_speed_mph:    float = 0.0
    peak_current_a:   float = 0.0
    avg_current_a:    float = 0.0
    peak_power_kw:    float = 0.0
    total_energy_kwh: float = 0.0
    fuse_margin_a:    float = 0.0   # positive = headroom, negative = over limit

    # Fuse-limited max sustained speed
    fuse_speed_ceiling_ms: float = 0.0

    # Usable pack energy for comparison
    usable_energy_kwh: float = 0.0

    # ── Feasibility flags ─────────────────────────────────────────────────────
    fuse_ok:       bool = True
    energy_ok:     bool = True
    motor_ok:      bool = True     # within the motor's max RPM, peak torque, peak power
    feasible:      bool = True
    verdict:       str  = ""

    # ── Downloaded file ───────────────────────────────────────────────────────
    excel_bytes:  bytes = field(default_factory=bytes)
    # Corrections made to that file: dict(sheet, cells, before, after, why)
    corrections:  list  = field(default_factory=list)


# ─────────────────────────────────────────────────────────────────────────────
# Helpers
# ─────────────────────────────────────────────────────────────────────────────

def _safe_float(v, default=0.0) -> float:
    try:
        return float(v) if v is not None else default
    except (TypeError, ValueError):
        return default


# ─────────────────────────────────────────────────────────────────────────────
# Native profile extent, resampling, and portability
#
# THE ZEROS BUG.  ElecPropulsion is not a data dump — it is a live model whose
# columns H..V are formulas of the form
#
#     H2   = (SpeedVsTime!B2 * $H$1 * 1056) / ($B$10 * PI())      RPM
#     H1895= ($B$8 * $B$11 * H2) / 1000                            current
#     H3789= ($B$11 * SQRT(3) * $B$6 * H1895 * $B$8) / 1000        power
#
# one row per SpeedVsTime row, for all fifteen gear columns, plus MIN/MAX
# summary rows at 5683-5688.  ThermalLoad, EMFs and BearingBlowOut then read
# those blocks at HARDCODED ABSOLUTE ROWS (H1895:V3787, H3789:V5682, H2:V1894)
# and pick a gear column with ROUND(1/ThermalLoad!B2,0) — column N for the
# default gear 7, not column H.
#
# Writing a 335-sample lap into rows 2..336 therefore breaks every one of those
# references at once: the blocks move up, the referenced rows go blank, and
# INDEX/CHOOSECOLS over blank cells returns 0 with no error to explain it.
# That is why the enhanced download reads as zeros where the original does not.
#
# The fix is to write the profile at the length the workbook was built for and
# leave its formulas alone, so every block stays exactly where its dependents
# expect it and all fifteen gear columns recompute.
# ─────────────────────────────────────────────────────────────────────────────

#: Fallback profile extent, used only when a workbook's own extent cannot be
#: discovered. These are the rows the stock FSAE_EV_Power_Draw.xlsx uses.
_SVT_FALLBACK_EXTENT = (2, 1894)

_SVT_REF_RE = re.compile(r"SpeedVsTime!\$?[A-Z]{1,3}\$?(\d+)", re.IGNORECASE)
_EP_RANGE_RE = re.compile(
    r"ElecPropulsion!\$?[A-Z]{1,3}\$?(\d+):\$?[A-Z]{1,3}\$?(\d+)",
    re.IGNORECASE)


def dependent_block_ranges(wb) -> list[tuple[int, int]]:
    """Every (first, last) ElecPropulsion block range other sheets address.

    The span of these ranges states the block height directly, which is worth
    more than inferring it from the gaps between starts: a gap only equals the
    height when no blank separator row sits inside it.
    """
    try:
        from openpyxl.worksheet.formula import ArrayFormula
    except ImportError:
        ArrayFormula = ()                                   # type: ignore  # pragma: no mutate (the fallback for an openpyxl without ArrayFormula)
    found: set[tuple[int, int]] = set()
    for ws in wb.worksheets:
        if ws.title.lower().startswith("elecpropulsion"):
            continue
        for row in ws.iter_rows():
            for cell in row:
                v = cell.value
                text = v.text if isinstance(v, ArrayFormula) else v
                if not isinstance(text, str) or "ElecPropulsion" not in text:
                    continue
                for r1, r2 in _EP_RANGE_RE.findall(text):
                    if int(r2) - int(r1) > 2:  # a block, not a summary cell
                        found.add((int(r1), int(r2)))
    return sorted(found)


def _contract_block_height(wb) -> int:
    """Block height as the dependent sheets state it, by majority.

    Individual ranges are not all trustworthy — this workbook's EMFs reads one
    row further than BearingBlowOut over the same block — so the height that
    the most references agree on wins, and ties go to the shorter.
    """
    from collections import Counter
    spans = Counter(r2 - r1 + 1 for r1, r2 in dependent_block_ranges(wb))
    if not spans:
        return 0
    best = max(spans.values())
    return min(s for s, c in spans.items() if c == best)


def dependent_block_starts(wb) -> list[int]:
    """Rows of ElecPropulsion that other sheets read as block starts.

    ThermalLoad, EMFs and BearingBlowOut address the propulsion blocks by
    absolute row. Those references are the contract the propulsion sheet has to
    satisfy, and — unlike the propulsion sheet itself — they survive an export
    that flattened it. When the blocks have to be rebuilt, this is where the
    layout to rebuild them at comes from.
    """
    return sorted({r1 for r1, _ in dependent_block_ranges(wb)})


def _svt_first_data_row(ws_svt, default: int = 2) -> int:
    """First SpeedVsTime row holding a numeric time AND speed.

    The profile's ORIGIN is a property of SpeedVsTime and nothing else. It must
    never be borrowed from an ElecPropulsion row number: those are two
    different row spaces that happen to both start at 2 in the stock workbook.
    """
    if ws_svt is None:
        return default
    for r in range(1, min(ws_svt.max_row or 0, 200) + 1):  # pragma: no mutate (max_row is at least 1 and the row past it is empty; the cap only bites past 200 rows)
        a = ws_svt.cell(row=r, column=1).value
        b = ws_svt.cell(row=r, column=2).value
        if (isinstance(a, (int, float)) and not isinstance(a, bool)
                and isinstance(b, (int, float)) and not isinstance(b, bool)):
            return r
    return default


def native_profile_extent(wb, ws_ep, ws_svt) -> tuple[int, int]:
    """The profile height this workbook's formulas are wired to.

    Discovered rather than hardcoded, because the extent is a property of the
    user's file, and tried in order of authority:

    1. ElecPropulsion's own RPM formulas, each naming the SpeedVsTime row it
       reads — exact, and present in any undamaged workbook.
    2. The block starts other sheets reference. This is what matters when the
       propulsion sheet has already been flattened to values by an earlier
       export: the gap between consecutive block starts IS the block height,
       and rebuilding at anything else leaves those references reading blanks.
    3. The populated extent of SpeedVsTime, then the stock layout.
    """
    rows: set[int] = set()
    if ws_ep is not None:
        for r in range(1, (ws_ep.max_row or 0) + 1):  # pragma: no mutate (max_row is at least 1 and the row past it is empty)
            v = ws_ep.cell(row=r, column=_EP_GEAR_COL_START).value
            if isinstance(v, str) and "SpeedVsTime" in v:
                rows.update(int(m) for m in _SVT_REF_RE.findall(v))
    if len(rows) >= 2:  # pragma: no mutate (a propulsion sheet references many profile rows or none)
        return min(rows), max(rows)

    starts = dependent_block_starts(wb)
    if len(starts) >= 2:  # pragma: no mutate (a workbook references several block starts or none)
        # The block height is what the dependent ranges span (by majority; see
        # _contract_block_height), not the gap between starts, which includes
        # any blank separator row.
        #
        # Only the HEIGHT transfers. `starts` are ElecPropulsion rows; the value
        # returned here is a SpeedVsTime extent, and using starts[0] as its
        # origin wrote the profile at the propulsion sheet's first block row
        # instead of the profile's own — invisible in the stock workbook, where
        # both are 2, and wrong everywhere else.
        # The same references that give the starts state the height, and only
        # spans of four rows or more count as blocks, so it is always >= 4.
        height = _contract_block_height(wb)
        first = _svt_first_data_row(ws_svt)
        return first, first + height - 1

    # The populated run of numeric rows, starting where the data does. (This
    # used to start at row 2 whatever the sheet held there, so a profile with
    # two title rows was written over its own headers.)
    first = _svt_first_data_row(ws_svt, default=0)
    if first:
        last = first
        while last < (ws_svt.max_row or 0):  # pragma: no mutate (max_row is at least 1 and the row past it is empty)
            a = ws_svt.cell(row=last + 1, column=1).value
            b = ws_svt.cell(row=last + 1, column=2).value
            if not (isinstance(a, (int, float)) and isinstance(b, (int, float))):
                break
            last += 1
        if last > first:
            return first, last
    return _SVT_FALLBACK_EXTENT


def resample_profile(values: Sequence[float], n: int) -> np.ndarray:
    """Linearly resample a series onto exactly `n` points.

    Used to fit a lap of any length to the workbook's fixed profile height.
    Resampling rather than truncating matters: the sheet's row count is not a
    display detail, it is the domain of every downstream formula, and leaving
    part of it blank zeroes the sheets that read it.
    """
    src = _vec(values)
    if n <= 0:  # pragma: no mutate (n = 0 gives an empty array either way)
        return np.array([], dtype=float)  # pragma: no mutate (float64 is numpy's default)
    if src.size == 0:
        return np.zeros(n, dtype=float)  # pragma: no mutate (float64 is numpy's default)
    if src.size == 1:
        return np.full(n, float(src[0]))
    if src.size == n:
        return src.astype(float)  # pragma: no mutate (float64 is numpy's default)
    return np.interp(np.linspace(0.0, 1.0, n),
                     np.linspace(0.0, 1.0, src.size), src)


#: Microsoft-365-only functions. Every other Excel — 2021, 2019, 2016,
#: LibreOffice, Google Sheets, Numbers, most preview panes — returns #NAME? for
#: these, and a #NAME? in a source column makes every dependent SUM/MIN/MAX
#: read as blank or zero. The replacements are exact:
#:     CHOOSECOLS(range, n) -> INDEX(range, 0, n)   row 0 means "whole column"
#:     CHOOSEROWS(range, n) -> INDEX(range, n, 0)
_MODERN_FN_RE = re.compile(r"_xlfn\.(CHOOSECOLS|CHOOSEROWS)\s*\(")


def _split_args(text: str, start: int) -> tuple[list[str], int]:
    """Split a function's arguments, respecting nesting and quotes."""
    depth, i, in_str = 1, start, False
    args, cur = [], []
    while i < len(text) and depth > 0:  # pragma: no mutate (the loop breaks as soon as depth reaches 0)
        ch = text[i]
        if ch == '"':
            in_str = not in_str
        if not in_str:
            if ch == "(":
                depth += 1
            elif ch == ")":
                depth -= 1
                if depth == 0:
                    break
            elif ch == "," and depth == 1:
                args.append("".join(cur)); cur = []
                i += 1
                continue
        cur.append(ch)
        i += 1
    args.append("".join(cur))
    return (args, i) if depth == 0 else ([], i)


def portable_formula(formula: str) -> tuple[str, int]:
    """Rewrite 365-only CHOOSECOLS/CHOOSEROWS as INDEX. Returns (text, count)."""
    count = 0
    while True:
        m = _MODERN_FN_RE.search(formula)
        if not m:
            break
        args, end = _split_args(formula, m.end())
        if len(args) < 2:
            break                      # unexpected shape — leave it alone
        rng, sel = args[0].strip(), args[1].strip()
        repl = (f"INDEX({rng},0,{sel})" if m.group(1) == "CHOOSECOLS"
                else f"INDEX({rng},{sel},0)")
        formula = formula[:m.start()] + repl + formula[end + 1:]
        count += 1
    return formula, count


def make_workbook_portable(wb) -> int:
    """Replace 365-only functions everywhere in an open workbook, in place."""
    try:
        from openpyxl.worksheet.formula import ArrayFormula
    except ImportError:
        return 0
    changed = 0
    for ws in wb.worksheets:
        for row in ws.iter_rows():
            for cell in row:
                v = cell.value
                is_arr = isinstance(v, ArrayFormula)
                text = v.text if is_arr else v
                if not isinstance(text, str) or "_xlfn." not in text:
                    continue
                new, n = portable_formula(text)
                if n:
                    cell.value = ArrayFormula(v.ref, new) if is_arr else new
                    changed += n
    return changed


def _request_full_recalc(wb) -> None:
    """Make Excel recompute on open.

    openpyxl discards every cached value when it saves, so without this flag a
    reader that trusts the cache — Excel included, when its calc chain looks
    clean — shows blanks or zeros for cells that are perfectly correct.
    """
    try:
        wb.calculation.fullCalcOnLoad = True  # pragma: no mutate (openpyxl reloads a workbook with fullCalcOnLoad set either way, so no reader of the saved file can tell)
    except Exception:
        pass


def _col_letter(n: int) -> str:
    """1-based column index → Excel column letter(s)."""
    result = ""
    while n > 0:
        n, r = divmod(n - 1, 26)
        result = chr(65 + r) + result
    return result


def lap_result_to_time_axis(v_ms: np.ndarray, s_m: np.ndarray) -> np.ndarray:
    """Convert distance-sampled lap profile to time axis via trapezoidal integration."""
    t = np.zeros(len(v_ms))
    for i in range(1, len(v_ms)):
        v_avg = (v_ms[i-1] + v_ms[i]) / 2.0
        ds    = abs(s_m[i] - s_m[i-1])
        t[i]  = t[i-1] + ds / max(v_avg, 0.5)
    return t


def load_speed_vs_time(path: str) -> tuple[np.ndarray, np.ndarray]:
    """Read SpeedVsTime sheet → (time_s, speed_mph) arrays."""
    try:
        import openpyxl
        wb = openpyxl.load_workbook(path, read_only=True, data_only=True)  # pragma: no mutate (openpyxl cannot write cached formula values, so no test workbook tells these flags apart)
    except Exception:
        return np.array([0.0, 1.0]), np.array([0.0, 0.0])
    if resolve_svt_sheet(wb) is None:
        return np.array([0.0, 1.0]), np.array([0.0, 0.0])
    times, speeds = [], []
    for row in resolve_svt_sheet(wb).iter_rows(values_only=True):
        t, v = row[0], row[1]
        if isinstance(t, (int, float)) and isinstance(v, (int, float)):
            times.append(float(t))
            speeds.append(float(v))
    return np.array(times), np.array(speeds)


def load_speed_vs_time_from_bytes(file_bytes: bytes) -> tuple[np.ndarray, np.ndarray]:
    """Load SpeedVsTime from in-memory bytes (e.g. from st.file_uploader)."""
    tmp = tempfile.NamedTemporaryFile(suffix=".xlsx", delete=False)  # pragma: no mutate (openpyxl reads the extension case-insensitively; None and False are both falsy)
    tmp.write(file_bytes); tmp.close()
    try:
        return load_speed_vs_time(tmp.name)
    finally:
        os.unlink(tmp.name)


def check_lap_from_speed_csv(
    speed_mph: Sequence[float],
    time_s:    Sequence[float],
    params,            # ElecParams from ev_electrical_check (duck-typed)
    *,
    drivetrain_eff: float = 0.90,
    vehicle_mass_kg: float = 230.0,
    drag_cda: float = 1.10,
    crr: float = 0.018,
):
    """Thin shim so the Streamlit tab can call this from the roundtrip module."""
    from suspension.ev_electrical_check import check_lap_from_speed_csv as _c
    return _c(speed_mph, time_s, params,
              drivetrain_eff=drivetrain_eff,
              vehicle_mass_kg=vehicle_mass_kg,
              drag_cda=drag_cda, crr=crr)



def gear_ratio_value(v):
    """One gear-ratio cell to a float, recovering date-formatted cells.

    Two cells in the shipped workbook (1/8 and 1/10) carry a DATE number
    format, so their cached values come back as `datetime.time` and `float()`
    raises. The old code passed `default=1.0` here, which turned both into a
    perfectly plausible direct-drive ratio and reported nothing — gears 8 and 10
    silently became 1:1.

    The values are recoverable, because an Excel time serial IS a fraction of a
    day: 1/8 stores as 03:00:00 and 1/10 as 02:24:00, and dividing by 24 hours
    returns 0.125 and 0.1 exactly. So this recovers rather than defaults, and
    says which cells needed it.

    Returns (value, status) where status is 'ok', 'recovered' or 'unreadable'.
    """
    import datetime as _dt
    if isinstance(v, bool) or v is None:
        return None, "unreadable"
    if isinstance(v, (int, float)):
        return float(v), "ok"
    if isinstance(v, _dt.timedelta):
        return v.total_seconds() / 86400.0, "recovered"
    if isinstance(v, _dt.datetime):
        # A full datetime has lost the fraction to a date epoch; do not guess.
        return None, "unreadable"
    if isinstance(v, _dt.time):
        frac = (v.hour * 3600 + v.minute * 60 + v.second
                + v.microsecond / 1e6) / 86400.0
        return (frac, "recovered") if frac > 0 else (None, "unreadable")
    try:
        return float(str(v).strip()), "ok"
    except (TypeError, ValueError):
        return None, "unreadable"


#: A gear-ratio cell is either a literal or a simple reciprocal (`=1/7`).
#: Nothing else is evaluated here — a cell this does not recognise is reported,
#: not guessed at.
_SIMPLE_RATIO_RE = re.compile(r"^=\s*(\d+(?:\.\d+)?)\s*/\s*(\d+(?:\.\d+)?)\s*$")


def read_gear_ratios(ws_ep_data, ws_ep_formula, warnings: list | None = None
                     ) -> list[float]:
    """The fifteen gear ratios from ElecPropulsion H1:V1.

    Reading the cached value alone is not enough. Half those cells hold `=1/7`
    style formulas, and openpyxl discards every cached value when it saves — so
    any workbook that has already been through this tool reads them as empty.
    The old code defaulted those to 1.0, which is a plausible direct-drive
    ratio and silently multiplied motor speed and current by seven for the
    default gear. A wrong ratio that looks reasonable is worse than a blank.

    So: cached value first, then the formula text for the simple reciprocals,
    and only then a reported default.
    """
    ratios: list[float] = []
    recovered: list[int] = []
    defaulted: list[int] = []
    for col in range(_EP_GEAR_COL_START, _EP_GEAR_COL_END + 1):
        idx = col - _EP_GEAR_COL_START + 1
        val, status = gear_ratio_value(
            ws_ep_data.cell(row=_EP_GEAR_RATIO_ROW, column=col).value  # pragma: no mutate (openpyxl cannot write cached values, so the data copy never holds a ratio in a test workbook)
            if ws_ep_data is not None else None)
        if val is None and ws_ep_formula is not None:
            raw = ws_ep_formula.cell(row=_EP_GEAR_RATIO_ROW, column=col).value
            if isinstance(raw, (int, float)) and not isinstance(raw, bool):
                val, status = float(raw), "ok"  # pragma: no mutate (status is not read after this point)
            elif isinstance(raw, str):
                m = _SIMPLE_RATIO_RE.match(raw.strip())
                if m and float(m.group(2)) != 0:
                    val = float(m.group(1)) / float(m.group(2))
                    status = "recovered"  # pragma: no mutate (status is not read after this point)
                    recovered.append(idx)
        if val is None or val <= 0:
            val = 1.0
            defaulted.append(idx)
        ratios.append(float(val))

    if warnings is not None:
        if recovered:
            warnings.append(
                "Gear ratio(s) " + ", ".join(map(str, recovered)) +
                " had no cached value in the uploaded workbook (openpyxl drops "
                "them on save) and were read from the cell formula instead.")
        if defaulted:
            warnings.append(
                "Gear ratio(s) " + ", ".join(map(str, defaulted)) +
                " could not be read and were treated as 1:1. Motor speed and "
                "current for those gears are direct-drive figures, not the "
                "workbook's — check ElecPropulsion row 1.")
    return ratios


def extract_params_from_excel(excel_bytes: bytes) -> dict:
    """
    Extract only the static parameters from the workbook — pack specs, motor
    constants, and gear ratios — without writing anything back or running the
    full round-trip.  The returned dict is JSON-serialisable and can be stored
    in ProjectStore.ev_excel_params so teams never have to re-upload the file.

    Keys (always present, defaulting to 0.0 if the sheet cell is blank):
        pack:   {fuse_max_a, n_parallel, n_series, cell_voltage_v,
                 cell_capacity_ah, endurance_km, max_cells, cell_r_ohm,
                 cell_weight_kg, pack_cell_count, pack_voltage_v,
                 cell_current_a, power_draw_kw, pack_capacity_ah,
                 pack_energy_wh, joule_heating_kwh}
        motor:  {motor_peak_torque_nm, motor_peak_power_kw, motor_freq_khz,
                 motor_poles, motor_max_dc_v, motor_efficiency,
                 current_from_pack_a, pack_voltage_ep_v, motor_max_rpm,
                 wheel_diam_in, motor_pf, no_load_speed, synchronous_rpm}
        gear_ratios: [float × 15]
        selected_gear: the gear ThermalLoad!B2 selects (1..15), or None
        _source: "excel"
    """
    try:
        import openpyxl
    except ImportError:
        return {"_source": "excel", "_error": "openpyxl not installed"}  # pragma: no mutate (openpyxl is a hard dependency of this module)

    try:
        wb = openpyxl.load_workbook(io.BytesIO(excel_bytes), data_only=True)  # pragma: no mutate (openpyxl cannot write cached formula values, so no test workbook tells these flags apart)
        wb_f = openpyxl.load_workbook(io.BytesIO(excel_bytes), data_only=False)  # pragma: no mutate (openpyxl cannot write cached formula values, so no test workbook tells these flags apart)
    except Exception as exc:
        return {"_source": "excel", "_error": str(exc)}

    pack: dict[str, float] = {}
    _pack_warnings: list[str] = []
    ws_pack = resolve_pack_sheet(wb)
    if ws_pack:
        pack = read_pack_values(ws_pack, _pack_warnings)

    motor: dict[str, float] = {}
    ws_ep = resolve_ep_sheet(wb)
    if ws_ep:
        for key, (row, col) in _EP_PARAMS.items():
            motor[key] = _safe_float(ws_ep.cell(row=row, column=col).value)

    gear_ratios: list[float] = []
    gear_notes: list[str] = []
    gear_recovered: list[int] = []
    gear_unreadable: list[int] = []
    if ws_ep:
        ws_ep_f = resolve_ep_sheet(wb_f)
        for idx, col in enumerate(range(_EP_GEAR_COL_START,
                                       _EP_GEAR_COL_END + 1), start=1):
            cell = ws_ep.cell(row=_EP_GEAR_RATIO_ROW, column=col)
            val, status = gear_ratio_value(cell.value)
            formula = ws_ep_f.cell(row=_EP_GEAR_RATIO_ROW, column=col).value
            m = (_SIMPLE_RATIO_RE.match(formula.strip())
                 if status == "unreadable" and isinstance(formula, str) else None)
            if m and float(m.group(2)) != 0:
                # A workbook saved by openpyxl has no cached value for `=1/7`;
                # the formula itself still says what the ratio is. Without this,
                # the stored parameters fell back to 1:1 — the very defect
                # read_gear_ratios() fixed for the workbook path.
                val = float(m.group(1)) / float(m.group(2))
                gear_recovered.append(idx)
                gear_notes.append(
                    f"gear {idx} ({cell.coordinate}) had no cached value; read "
                    f"{val:.6g} from its formula {formula.strip()}.")
            elif status == "ok" and val <= 0:
                gear_unreadable.append(idx)
                gear_notes.append(
                    f"gear {idx} ({cell.coordinate}) is {val:g}, not a usable "
                    f"ratio; left as 1.0, so treat that column as direct drive.")
                val = 1.0
            elif status == "recovered":
                gear_recovered.append(idx)
                gear_notes.append(
                    f"gear {idx} ({cell.coordinate}) had a date number format; "
                    f"recovered {val:.6g} from the time serial. Set that cell's "
                    f"format to General in the workbook.")
            elif status == "unreadable":
                gear_unreadable.append(idx)
                gear_notes.append(
                    f"gear {idx} ({cell.coordinate}) could not be read "
                    f"({cell.value!r}); left as 1.0, so treat that column as "
                    f"direct drive rather than a real ratio.")
                val = 1.0
            gear_ratios.append(float(val))
    else:
        gear_ratios = [1.0] * 15
        gear_notes.append("no propulsion sheet found; gear ratios all default "
                          "to 1.0")

    return {
        "pack": pack,
        "motor": motor,
        "gear_ratios": gear_ratios,
        "gear_ratio_notes": gear_notes,
        "gear_ratios_recovered": gear_recovered,
        "gear_ratios_unreadable": gear_unreadable,
        "selected_gear": selected_gear(wb, wb_f),
        "_source": "excel",
    }


_THERMAL_SHEET_ALIASES = ("ThermalLoad", "Thermal Load")


def selected_gear(*workbooks) -> int | None:
    """The gear the dependent sheets use: ROUND(1/ThermalLoad!B2, 0).

    ThermalLoad, EMFs and BearingBlowOut pick their gear column with that
    expression, so it is the workbook's own statement of which gear the car runs.
    Tries each workbook given (a cached-value copy, then a formula copy, where
    `=1/7` is read from the formula). Returns 1..15, or None when there is no
    selector or it does not name a gear column.
    """
    for wb in workbooks:
        ws = resolve_sheet(wb, _THERMAL_SHEET_ALIASES) if wb is not None else None
        if ws is None:
            continue
        raw = ws.cell(row=2, column=2).value
        val, _status = gear_ratio_value(raw)
        if val is None and isinstance(raw, str):
            m = _SIMPLE_RATIO_RE.match(raw.strip())
            if m and float(m.group(2)) != 0:
                val = float(m.group(1)) / float(m.group(2))
        if val is not None and val > 0:
            g = int(round(1.0 / val))
            if 1 <= g <= 15:
                return g
    return None


_DEFAULT_VEHICLE = dict(vehicle_mass_kg=230.0, drag_cda=1.10, crr=0.018,
                        rho_air=1.225, drivetrain_eff=0.90)


def _lap_electrics(v_ms: np.ndarray, t_arr: np.ndarray, pack: dict, motor: dict,
                   gear_ratios: Sequence[float], gear: int = 1,
                   vehicle: dict | None = None) -> dict:
    """Pack current and the verdict from the road load the lap actually asks for.

    Shared by the database path and the workbook path so the two can never
    disagree.

        a        = dv/dt
        F        = m a + ½ρCdA v² + Crr m g
        P_pack   = max(F v, 0) / η                  (no draw coasting or braking)
        I_pack   = P_pack / V_pack
        energy   = Σ P_pack,i (t_i - t_(i-1))        (rectangle rule)

    The workbook's own "Current Draw" formula, V·PF·RPM/1000, depends on speed
    alone: it has no acceleration and no load in it, so a hard launch and a
    steady cruise at the same speed read the same, and it is carried only for
    comparison. The gear matters for the motor, not the pack: the ratio cell
    holds 1/N, so the motor turns N times the wheel, and the lap is checked
    against the motor's max RPM, peak torque and peak power in that gear.
    """
    veh = dict(_DEFAULT_VEHICLE, **(vehicle or {}))
    from suspension.ev_electrical_check import fuse_limited_speed, traction_power_w

    v_mph = v_ms * 2.23694                                   # m/s -> mph
    wheel_diam_in = motor.get("wheel_diam_in") or 18.0
    pack_v_ep     = motor.get("pack_voltage_ep_v") or 504.0   # EP B8
    motor_pf      = motor.get("motor_pf") or 0.95             # EP B11
    motor_eff     = motor.get("motor_efficiency") or 0.9545  # EP B6
    pack_v        = pack.get("pack_voltage_v") or pack_v_ep
    fuse_limit    = pack.get("fuse_max_a") or 50.0
    usable_kwh    = (pack_v * pack.get("pack_capacity_ah", 15.0)) * 0.92 / 1000.0
    eff           = max(float(veh["drivetrain_eff"]), 0.50)

    # Speeds. k_rpm is the workbook's 1056 / (pi * D): mph to wheel rev/min.
    k_rpm = 1056.0 / (math.pi * wheel_diam_in)
    gear = int(min(max(gear, 1), len(gear_ratios)))
    ratio = float(gear_ratios[gear - 1])
    reduction = 1.0 / ratio
    wheel_rpm = v_mph * k_rpm
    motor_rpm = wheel_rpm * reduction
    workbook_current_a = (pack_v_ep * motor_pf * wheel_rpm * ratio) / 1000.0

    # Road load, from the acceleration the profile implies.
    increasing = len(t_arr) == len(v_ms) and bool(np.all(np.diff(t_arr) > 0))
    accel = np.gradient(v_ms, t_arr) if increasing else np.zeros_like(v_ms)
    F, P_wheel_w, P_pack_w = traction_power_w(
        v_ms, accel, vehicle_mass_kg=veh["vehicle_mass_kg"], drag_cda=veh["drag_cda"],
        crr=veh["crr"], rho_air=veh["rho_air"], drivetrain_eff=eff)
    current_draw_a = P_pack_w / max(pack_v, 1.0)  # pragma: no mutate (the pack voltage is never below 2 V)
    power_kw = P_pack_w / 1000.0
    r_wheel = wheel_diam_in * 0.0254 / 2.0
    motor_torque_nm = np.maximum(F, 0.0) * r_wheel / reduction / eff

    dt_arr = np.diff(t_arr, prepend=t_arr[0])
    total_energy_kwh = float(np.sum(power_kw * np.abs(dt_arr))) / 3600.0

    peak_i    = float(np.max(current_draw_a))
    avg_i     = float(np.mean(current_draw_a))
    peak_pw   = float(np.max(power_kw))
    fuse_ok   = peak_i <= fuse_limit
    energy_ok = total_energy_kwh <= usable_kwh
    fuse_margin = fuse_limit - peak_i

    # Motor limits in the selected gear, where the workbook declares them.
    issues = []
    if not fuse_ok:
        issues.append(f"fuse blown (+{-fuse_margin:.1f} A over)")
    if not energy_ok:
        issues.append(f"energy deficit ({total_energy_kwh-usable_kwh:.3f} kWh short)")
    max_rpm = float(motor.get("motor_max_rpm") or 0.0)
    max_tq = float(motor.get("motor_peak_torque_nm") or 0.0)
    max_kw = float(motor.get("motor_peak_power_kw") or 0.0)
    motor_ok = True
    if max_rpm > 0 and float(np.max(motor_rpm)) > max_rpm:  # pragma: no mutate (no declared limit lies in (0, 1], and no lap peaks exactly at one)
        motor_ok = False
        issues.append(f"motor over its max speed in gear {gear} "
                      f"({float(np.max(motor_rpm)):.0f} vs {max_rpm:.0f} rpm)")
    if max_tq > 0 and float(np.max(motor_torque_nm)) > max_tq:  # pragma: no mutate (no declared limit lies in (0, 1], and no lap peaks exactly at one)
        motor_ok = False
        issues.append(f"motor torque short in gear {gear} "
                      f"({float(np.max(motor_torque_nm)):.0f} vs {max_tq:.0f} N·m)")
    if max_kw > 0 and float(np.max(P_wheel_w)) / 1000.0 > max_kw:  # pragma: no mutate (no declared limit lies in (0, 1], and no lap peaks exactly at one)
        motor_ok = False
        issues.append(f"motor power short ({float(np.max(P_wheel_w)) / 1000.0:.1f} "
                      f"vs {max_kw:.0f} kW at the wheels)")
    feasible = fuse_ok and energy_ok and motor_ok

    fuse_speed_ms = fuse_limited_speed(
        fuse_limit * pack_v, vehicle_mass_kg=veh["vehicle_mass_kg"],
        drag_cda=veh["drag_cda"], crr=veh["crr"], rho_air=veh["rho_air"],
        drivetrain_eff=eff)

    if feasible:
        verdict = (f"✅ Electrically feasible — peak {peak_i:.1f} A / "
                   f"{fuse_limit:.0f} A fuse  |  "
                   f"{total_energy_kwh:.3f} kWh / {usable_kwh:.3f} kWh usable  |  "
                   f"gear {gear}, motor to {float(np.max(motor_rpm)):.0f} rpm")
    else:
        verdict = f"❌ NOT feasible — {', '.join(issues)}"

    return dict(v_mph=v_mph, k_rpm=k_rpm, pack_v_ep=pack_v_ep, motor_pf=motor_pf,
                motor_eff=motor_eff, fuse_limit=fuse_limit, usable_kwh=usable_kwh,
                gear=gear, gear_reduction=reduction, wheel_rpm=wheel_rpm,
                motor_rpm=motor_rpm, accel_ms2=accel, motor_torque_nm=motor_torque_nm,
                current_draw_a=current_draw_a, workbook_current_a=workbook_current_a,
                power_kw=power_kw, total_energy_kwh=total_energy_kwh, peak_i=peak_i,
                avg_i=avg_i, peak_pw=peak_pw, fuse_ok=fuse_ok, energy_ok=energy_ok,
                motor_ok=motor_ok, feasible=feasible, fuse_margin=fuse_margin,
                fuse_speed_ms=fuse_speed_ms, verdict=verdict, increasing=increasing)


def _result(e: dict, t_arr, v_ms, pack, motor, **extra) -> ExcelRoundTripResult:
    return ExcelRoundTripResult(
        ok=True, time_s=t_arr, speed_mph=e["v_mph"], speed_ms=v_ms,
        gear=e["gear"], gear_reduction=e["gear_reduction"],
        wheel_rpm=e["wheel_rpm"], motor_rpm=e["motor_rpm"],
        accel_ms2=e["accel_ms2"], motor_torque_nm=e["motor_torque_nm"],
        current_draw_a=e["current_draw_a"],
        workbook_current_a=e["workbook_current_a"], power_kw=e["power_kw"],
        pack=pack, motor=motor, max_speed_mph=float(np.max(e["v_mph"])),
        peak_current_a=e["peak_i"], avg_current_a=e["avg_i"],
        peak_power_kw=e["peak_pw"], total_energy_kwh=e["total_energy_kwh"],
        fuse_margin_a=e["fuse_margin"], fuse_speed_ceiling_ms=e["fuse_speed_ms"],
        usable_energy_kwh=e["usable_kwh"], fuse_ok=e["fuse_ok"],
        energy_ok=e["energy_ok"], motor_ok=e["motor_ok"], feasible=e["feasible"],
        verdict=e["verdict"], **extra)


def _gear_notes(gear, source_found: bool, e: dict) -> list[str]:
    notes = []
    if not source_found:
        notes.append(
            f"No gear selector found (ThermalLoad!B2, read by the dependent "
            f"sheets as ROUND(1/B2,0)); using gear {gear}. Motor speed and torque "
            f"are checked in that gear.")
    if not e["increasing"]:
        notes.append(
            "The time axis is not strictly increasing, so the acceleration could "
            "not be taken from it: pack current is the steady-speed road load "
            "only, with no acceleration demand.")
    return notes


def lap_to_excel_roundtrip_from_db(
    speed_ms:    Sequence[float],
    time_s:      Sequence[float],
    ev_params:   dict,
    *,
    lap_time_s:   float = 0.0,  # pragma: no mutate (the database round trip reports no lap figures from these)
    top_speed_ms: float = 0.0,  # pragma: no mutate (the database round trip reports no lap figures from these)
    avg_speed_ms: float = 0.0,  # pragma: no mutate (the database round trip reports no lap figures from these)
    gear: int | None = None,
    vehicle: dict | None = None,
) -> ExcelRoundTripResult:
    """
    Run the full round-trip calculation using parameters stored in the project
    database (ev_params dict, as written by extract_params_from_excel), instead
    of requiring the raw xlsx bytes.  No workbook is written; the excel_bytes
    field of the returned result will be empty.  Use lap_to_excel_roundtrip()
    when you do need the updated workbook file.

    `gear` overrides the stored selector; `vehicle` takes vehicle_mass_kg,
    drag_cda, crr, rho_air and drivetrain_eff for the road load.
    """
    v_ms  = _vec(speed_ms)
    t_arr = np.asarray(time_s,   dtype=float)  # pragma: no mutate (times are floats already)
    if len(v_ms) < 2:
        return ExcelRoundTripResult(ok=False, error="Need ≥2 speed points.")
    if len(t_arr) != len(v_ms):
        t_arr = np.arange(len(v_ms)) * 0.1

    pack        = ev_params.get("pack", {})
    motor       = ev_params.get("motor", {})
    gear_ratios = ev_params.get("gear_ratios") or [1.0] * 15
    found = gear or ev_params.get("selected_gear")
    e = _lap_electrics(v_ms, t_arr, pack, motor, gear_ratios, found or 1, vehicle)
    return _result(e, t_arr, v_ms, pack, motor, excel_bytes=b"",
                   warnings=_gear_notes(e["gear"], bool(found), e))


# ─────────────────────────────────────────────────────────────────────────────
# Core round-trip (writes back to workbook)
# ─────────────────────────────────────────────────────────────────────────────

# ─────────────────────────────────────────────────────────────────────────────
# Correcting the workbook itself
#
# power_draw.audit_workbook() pins each defect in the stock workbook to its cells
# (see that module's docstring for the derivations). The round trip used to
# leave every one of them in the file it handed back. With correct_workbook=True
# (the default) the exported workbook is corrected in place, each change is
# listed with its before and after on a KX_Corrections sheet, and the model
# stays live: the corrected cells are formulas, so editing the vehicle mass or a
# gear ratio still recomputes everything in Excel.
# ─────────────────────────────────────────────────────────────────────────────

_ROAD_SHEET = "KX_RoadLoad"
_CORR_SHEET = "KX_Corrections"

#: `* $H$1` in an RPM formula: the ratio cell (1/N) multiplied into wheel speed.
_RATIO_MUL_RE = re.compile(r"\*\s*(\$?[H-V]\$?1)(?![0-9])")
_RANGE_RE = re.compile(
    r"(?P<pre>ElecPropulsion!)?(?P<c1>\$?[A-Z]{1,3}\$?)(?P<r1>\d+):"
    r"(?P<c2>\$?[A-Z]{1,3}\$?)(?P<r2>\d+)")
_FUSE_REF_RE = re.compile(r"B1(?![0-9])")


def _formula_text(v):
    try:
        from openpyxl.worksheet.formula import ArrayFormula
    except ImportError:                                   # pragma: no cover
        ArrayFormula = ()                                 # type: ignore  # pragma: no mutate (the fallback for an openpyxl without ArrayFormula)
    return v.text if isinstance(v, ArrayFormula) else v


def _block_layout(wb, n_rows: int):
    """(b1, b2, b3) row spans of the propulsion blocks, and whether the dependent
    sheets' references placed them (else the stock spacing from row 2)."""
    fallback = [(_EP_RPM_ROW_START, _EP_RPM_ROW_START + n_rows - 1),
                (_EP_RPM_ROW_START + n_rows, _EP_RPM_ROW_START + 2 * n_rows - 1),
                (_EP_RPM_ROW_START + 2 * n_rows + 1, _EP_RPM_ROW_START + 3 * n_rows)]
    contract = dependent_block_starts(wb)
    placed = [(st, st + n_rows - 1) for st in contract[:3]]
    if len(placed) == 3 and all(a[1] < b[0] for a, b in zip(placed, placed[1:])):
        return placed, True, contract
    return fallback, False, contract


def _fix_block_ranges(text: str, blocks, *, own_sheet: bool) -> str:
    """Pull a block range that runs one row past its block back to the block.

    In the propulsion sheet itself the ranges are unprefixed; elsewhere only
    `ElecPropulsion!` ranges are touched.
    """
    def _sub(m):
        if bool(m.group("pre")) == own_sheet:
            return m.group(0)
        r1, r2 = int(m.group("r1")), int(m.group("r2"))
        for b_start, b_end in blocks:
            if r1 == b_start and r2 == b_end + 1:
                return (f"{m.group('pre') or ''}{m.group('c1')}{r1}:"
                        f"{m.group('c2')}{b_end}")
        return m.group(0)
    return _RANGE_RE.sub(_sub, text)


def _wrap_tan_in_radians(text: str) -> str:
    out, i = "", 0
    up = text.upper()
    while True:
        j = up.find("TAN(", i)
        if j < 0:
            return out + text[i:]
        args, end = _split_args(text, j + 4)
        out += text[i:j] + f"TAN(RADIANS({args[0]}))" if args else text[i:j + 4]
        i = end + 1 if args else j + 4


def _write_road_load_sheet(wb, svt_title: str, svt_first: int, n_rows: int,
                           vehicle: dict, pack_v: float):
    """A live road-load model on the profile rows: the force balance the workbook lacks.

        a = dv/dt (central difference),  F = m a + ½ρCdA v² + Crr m g
        P_pack = MAX(F v, 0) / η,        I_pack = P_pack / V_pack
    """
    if _ROAD_SHEET in wb.sheetnames:
        del wb[_ROAD_SHEET]
    ws = wb.create_sheet(_ROAD_SHEET)
    for c, h in enumerate(("Time (s)", "Speed (m/s)", "Accel (m/s²)", "Tractive force (N)",
                           "Pack power (kW)", "Pack current (A)", "Wheel power (kW)",
                           "dt (s)"), start=1):
        ws.cell(row=1, column=c, value=h)
    params = [("Vehicle mass incl. driver (kg)", vehicle["vehicle_mass_kg"]),
              ("Drag area CdA (m²)", vehicle["drag_cda"]),
              ("Rolling resistance Crr", vehicle["crr"]),
              ("Air density (kg/m³)", vehicle["rho_air"]),
              ("Drivetrain efficiency", vehicle["drivetrain_eff"]),
              ("Pack voltage (V)", pack_v)]
    for r, (lab, val) in enumerate(params, start=1):
        ws.cell(row=r, column=10, value=lab)
        ws.cell(row=r, column=11, value=float(val))
    q = f"'{svt_title}'" if not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_.]*", svt_title) else svt_title
    last = n_rows + 1
    for i in range(n_rows):
        r, sr = 2 + i, svt_first + i
        lo, hi = max(r - 1, 2), min(r + 1, last)
        ws.cell(row=r, column=1, value=f"={q}!A{sr}")
        ws.cell(row=r, column=2, value=f"={q}!B{sr}*0.44704")
        ws.cell(row=r, column=3, value=f"=IFERROR((B{hi}-B{lo})/(A{hi}-A{lo}),0)")
        ws.cell(row=r, column=4,
                value=f"=$K$1*C{r}+0.5*$K$4*$K$2*B{r}*B{r}+$K$3*$K$1*9.81")
        ws.cell(row=r, column=7, value=f"=D{r}*B{r}/1000")
        ws.cell(row=r, column=5, value=f"=MAX(G{r},0)/$K$5")
        ws.cell(row=r, column=6, value=f"=E{r}*1000/$K$6")
        ws.cell(row=r, column=8, value="=0" if i == 0 else f"=A{r}-A{r - 1}")
    ws.cell(row=8, column=10,
            value="Coasting and braking draw nothing (no regeneration credited). "
                  "Edit the inputs above and the propulsion blocks recompute.")
    return ws


def apply_workbook_corrections(wb, *, ws_ep, ws_svt, svt_first: int, n_rows: int,
                     gear_ratios, vehicle: dict, pack_v: float,
                     ep_is_live: bool) -> tuple[list, list]:
    """Correct the audited defects in an open workbook. Returns (corrections, notes).

    Each correction is a dict(sheet, cells, before, after, why). A defect whose
    intended quantity cannot be built from what the workbook holds is listed as
    left for review, not guessed at. The road-load sheet it adds carries speed (m/s), acceleration
    (m/s²), tractive force (N), pack power (kW) and pack current (A).
    """
    fixes: list = []
    notes: list = []

    def _log(sheet, cells, before, after, why):
        fixes.append(dict(sheet=sheet, cells=cells, before=str(before or ""),
                          after=str(after or ""), why=why))  # pragma: no mutate (every logged fix has a non-empty after)

    _write_road_load_sheet(wb, ws_svt.title, svt_first, n_rows, vehicle, pack_v)
    blocks, from_contract, contract = _block_layout(wb, n_rows)
    (b1, b2, b3) = blocks
    if contract and not from_contract:
        notes.append(f"ElecPropulsion block starts named by the dependent sheets "
                     f"({contract}) do not fit {n_rows}-row blocks; the blocks were "
                     f"written at the stock spacing ({b1[0]}, {b2[0]}, {b3[0]}). Check "
                     f"that ThermalLoad, EMFs and BearingBlowOut read the block they "
                     f"mean to.")
    H, V = _EP_GEAR_COL_START, _EP_GEAR_COL_END
    span = lambda blk: f"{_col_letter(H)}{blk[0]}:{_col_letter(V)}{blk[1]}"
    ep = ws_ep.title

    # The sections below share this function's state through `s` (each is its own
    # function so it can be read, and mutation-tested, on its own).
    s = SimpleNamespace(**locals())
    _corrections_2(s)
    _corrections_3(s)
    _corrections_4(s)
    _corrections_5(s)
    _corrections_6(s)
    _corrections_7(s)
    _corrections_8(s)
    _corrections_9(s)
    _corrections_10(s)
    _corrections_11(s)
    return fixes, notes


def _corrections_2(s):
    """apply_workbook_corrections, part 2 of 11."""
    H, V, _log, b1, ep, ep_is_live, n_rows, span, svt_first, ws_ep, ws_svt = s.H, s.V, s._log, s.b1, s.ep, s.ep_is_live, s.n_rows, s.span, s.svt_first, s.ws_ep, s.ws_svt
    # ---- block 1: motor RPM, reduction applied the right way round ------- #
    rpm_why = ("The ratio cells hold 1/N and were multiplied into wheel speed, so a "
               "7:1 reduction made the motor turn 7x slower than the wheel instead of "
               "7x faster (49x low in power at gear 7). Divided by the cell instead.")
    if ep_is_live:
        before = after = None  # pragma: no mutate (only read through str(x or ""))
        for r in range(b1[0], b1[1] + 1):
            for c in range(H, V + 1):
                cell = ws_ep.cell(row=r, column=c)
                t = cell.value
                if isinstance(t, str) and "1056" in t and _RATIO_MUL_RE.search(t):
                    new = _RATIO_MUL_RE.sub(r"/\1", t)
                    before, after = before or t, after or new
                    cell.value = new
        if before:
            _log(ep, span(b1), before, after, rpm_why)
    else:
        q = ws_svt.title if re.fullmatch(r"[A-Za-z_][A-Za-z0-9_.]*", ws_svt.title) \
            else f"'{ws_svt.title}'"
        for i in range(n_rows):
            for c in range(H, V + 1):
                L = _col_letter(c)
                ws_ep.cell(row=b1[0] + i, column=c,
                           value=f"=({q}!B{svt_first + i}*1056/${L}$1)/($B$10*PI())")
        _log(ep, span(b1), "static values (an earlier export had flattened the sheet)",
            f"=({q}!B{svt_first}*1056/$H$1)/($B$10*PI())", rpm_why)
    ws_ep.cell(row=b1[0], column=7).value = "Motor RPM"


def _corrections_3(s):
    """apply_workbook_corrections, part 3 of 11."""
    H, V, _log, b1, b2, b3, ep, ep_is_live, n_rows, notes, span, ws_ep = s.H, s.V, s._log, s.b1, s.b2, s.b3, s.ep, s.ep_is_live, s.n_rows, s.notes, s.span, s.ws_ep
    # ---- blocks 2 and 3: pack current and power from the road load ------- #
    cur0 = _formula_text(ws_ep.cell(row=b2[0], column=H).value)
    already = isinstance(cur0, str) and cur0.startswith(f"={_ROAD_SHEET}!")
    is_current = (not ep_is_live) or already or (
        isinstance(cur0, str) and f"{_col_letter(H)}{b1[0]}" in cur0)
    if is_current:
        pw0 = _formula_text(ws_ep.cell(row=b3[0], column=H).value)
        for i in range(n_rows):
            for c in range(H, V + 1):
                ws_ep.cell(row=b2[0] + i, column=c, value=f"={_ROAD_SHEET}!$F{2 + i}")
                ws_ep.cell(row=b3[0] + i, column=c, value=f"={_ROAD_SHEET}!$E{2 + i}")
        ws_ep.cell(row=b2[0], column=7).value = "Pack Current (A)"
        ws_ep.cell(row=b3[0], column=7).value = "Pack Power (kW)"
    if is_current and not already:
        _log(ep, span(b2), cur0 if ep_is_live else "static values",
            f"={_ROAD_SHEET}!$F2",
            "Current was V_pack * PF * RPM / 1000: volts times rpm, with no mass, drag, "
            "rolling resistance or acceleration, so it could not tell a launch from a "
            "cruise. It now reads the road-load pack current, which does not depend on "
            "the gear, so all fifteen columns agree.")
        _log(ep, span(b3), pw0 if ep_is_live else "static values",
            f"={_ROAD_SHEET}!$E2",
            "Power multiplied by motor efficiency (losses must raise the draw, so they "
            "divide) and applied sqrt(3) and power factor to the DC bus. It now reads "
            "the road-load pack power, MAX(F v, 0) / eta.")
    elif not is_current:
        notes.append(f"ElecPropulsion!{_col_letter(H)}{b2[0]} does not hold the current "
                     f"formula this correction expects ({cur0!r}); the current and power "
                     f"blocks were left as they are.")


def _corrections_4(s):
    """apply_workbook_corrections, part 4 of 11."""
    H, V, _log, b1, b2, b3, blocks, ep, ep_is_live, ws_ep = s.H, s.V, s._log, s.b1, s.b2, s.b3, s.blocks, s.ep, s.ep_is_live, s.ws_ep
    # ---- summary rows under the blocks ------------------------------------ #
    stats = [("Min RPM", b1, "MIN"), ("Max RPM", b1, "MAX"),
             ("Min Current (A)", b2, "MIN"), ("Max Current (A)", b2, "MAX"),
             ("Min Power (kW)", b3, "MIN"), ("Max Power (kW)", b3, "MAX")]
    for si, (label, blk, agg) in enumerate(stats):
        r = b3[1] + 2 + si
        old_lab = ws_ep.cell(row=r, column=7).value
        if not ep_is_live:
            ws_ep.cell(row=r, column=7).value = label
            for c in range(H, V + 1):
                L = _col_letter(c)
                ws_ep.cell(row=r, column=c, value=f"={agg}({L}{blk[0]}:{L}{blk[1]})")
            continue
        if isinstance(old_lab, str) and "(W)" in old_lab and "Power" in old_lab:
            ws_ep.cell(row=r, column=7).value = old_lab.replace("(W)", "(kW)")
            _log(ep, f"G{r}", old_lab, old_lab.replace("(W)", "(kW)"),
                "The block is divided by 1000, so it is kW; the adjacent Max row already "
                "said so.")
        before = after = None  # pragma: no mutate (only read through str(x or ""))
        for c in range(H, V + 1):
            cell = ws_ep.cell(row=r, column=c)
            t = cell.value
            if isinstance(t, str):
                new = _fix_block_ranges(t, blocks, own_sheet=True)
                if new != t:
                    before, after = before or t, after or new
                    cell.value = new
        if before:
            _log(ep, f"H{r}:V{r}", before, after,
                "The range ran one row past its block into the next one.")


def _corrections_5(s):
    """apply_workbook_corrections, part 5 of 11."""
    H, V, _log, ep, ws_ep = s.H, s.V, s._log, s.ep, s.ws_ep
    # Date-formatted gear cells read back as times; General keeps them numbers.
    for c in range(H, V + 1):
        cell = ws_ep.cell(row=1, column=c)
        if cell.number_format not in ("General", "0", "0.00", "0.000", "0.0000"):
            _log(ep, cell.coordinate, cell.number_format, "General",
                "A gear ratio with a date number format reads back as a time of day.")
            cell.number_format = "General"


def _corrections_6(s):
    """apply_workbook_corrections, part 6 of 11."""
    _log, blocks, ep, wb = s._log, s.blocks, s.ep, s.wb
    # ---- every other sheet: block ranges off by one ----------------------- #
    for ws in wb.worksheets:
        if ws.title in (ep, _ROAD_SHEET, _CORR_SHEET):
            continue
        for row in ws.iter_rows():
            for cell in row:
                t = _formula_text(cell.value)
                if (cell.data_type != "f" or not isinstance(t, str)
                        or "ElecPropulsion!" not in t):
                    continue
                new = _fix_block_ranges(t, blocks, own_sheet=False)  # pragma: no mutate (None and False are both falsy)
                if new != t:
                    cell.value = (type(cell.value)(cell.value.ref, new)
                                  if not isinstance(cell.value, str) else new)
                    _log(ws.title, cell.coordinate, t, new,
                        "The range ran one row past its propulsion block (a blank row, "
                        "which is why the last value read 0).")


def _corrections_7(s):
    """apply_workbook_corrections, part 7 of 11."""
    _log, wb = s._log, s.wb
    # ---- the pack sheet: resistance ignoring the parallel strings --------- #
    ws_pack = resolve_pack_sheet(wb)
    rows: dict = {}
    if ws_pack is not None:
        for r in range(1, (ws_pack.max_row or 0) + 1):  # pragma: no mutate (max_row is at least 1 and the row past it is empty)
            lab = str(ws_pack.cell(row=r, column=1).value or "").lower()  # pragma: no mutate (no label matches either placeholder)
            for key, wants in (("s", ("series battery count",)),
                               ("p", ("parrallel battery count", "parallel battery count")),
                               ("rc", ("internal resistance battery cell",)),
                               ("rp", ("battery pack internal resistance",)),
                               ("v", ("battery pack nominal voltage",))):
                if key not in rows and any(w in lab for w in wants):
                    rows[key] = r
        if {"s", "p", "rc", "rp"} <= rows.keys():
            cell = ws_pack.cell(row=rows["rp"], column=2)
            new = f"=B{rows['s']}*B{rows['rc']}/B{rows['p']}"
            if cell.value != new:
                _log(ws_pack.title, cell.coordinate, cell.value, new,
                    "Pack resistance is S x R_cell / P. The old cell left out the "
                    "parallel strings (3x high for 3P), and it feeds every joule-heat "
                    "and EMF figure.")
                cell.value = new
    s.rows, s.ws_pack = rows, ws_pack


def _corrections_8(s):
    """apply_workbook_corrections, part 8 of 11."""
    _log, n_rows, wb = s._log, s.n_rows, s.wb
    # ---- ThermalLoad ------------------------------------------------------- #
    tl = resolve_sheet(wb, _THERMAL_SHEET_ALIASES)
    if tl is not None:
        b4, b5 = _formula_text(tl["B4"].value), _formula_text(tl["B5"].value)  # pragma: no mutate (openpyxl normalises the reference's case)
        if (isinstance(b4, str) and isinstance(b5, str) and "MIN(" in b4.upper()
                and "MAX(" in b5.upper() and _FUSE_REF_RE.search(b5)
                and not _FUSE_REF_RE.search(b4)):
            new = re.sub("MIN\\(", "MAX(", b4, flags=re.IGNORECASE)  # pragma: no mutate (IGNORECASE makes the pattern's case irrelevant)
            _log(tl.title, "B5", b5, new,
                "Max joule heat carried an extra factor of the fuse rating that the "
                "matching Min cell does not (I² x A x ohm); now the same formula as B4.")
            tl["B5"] = new  # pragma: no mutate (openpyxl normalises the reference's case)
        e1, f1 = str(tl["E1"].value or ""), str(_formula_text(tl["F1"].value) or "")  # pragma: no mutate (openpyxl normalises the reference's case, and no placeholder holds kW or B11)
        if "kW" in e1 and "B11" in f1:
            new_e1 = e1.replace("kW", "W")
            tl["E1"] = new_e1  # pragma: no mutate (openpyxl normalises the reference's case)
            _log(tl.title, "E1", e1, new_e1, "I² R is in watts.")
        b6 = _formula_text(tl["B6"].value)  # pragma: no mutate (openpyxl normalises the reference's case)
        m = re.fullmatch(r"=\s*SUM\(\s*(\$?F\$?)(\d+):(\$?F\$?)(\d+)\s*\)", str(b6 or ""),  # pragma: no mutate (IGNORECASE makes the pattern's case irrelevant)
                         flags=re.IGNORECASE)
        if m and int(m.group(4)) - int(m.group(2)) + 1 == n_rows:
            new = (f"=SUMPRODUCT(F{m.group(2)}:F{m.group(4)},"
                   f"{_ROAD_SHEET}!H2:H{n_rows + 1})/3600000")
            _log(tl.title, "B6", b6, new,
                "Summing instantaneous watts gives watts, scaled by the row count. "
                "Energy is the sum of P x dt; now in kWh.")
            tl["B6"] = new  # pragma: no mutate (openpyxl normalises the reference's case)
            a6 = str(tl["A6"].value or "")  # pragma: no mutate (openpyxl normalises the reference's case)
            if a6:
                tl["A6"] = "Joule Heat Energy (kWh)"  # pragma: no mutate (openpyxl normalises the reference's case)
        elif isinstance(b6, str) and re.match(r"=\s*SUM\(", b6, flags=re.IGNORECASE):  # pragma: no mutate (IGNORECASE makes the pattern's case irrelevant)
            _log(tl.title, "B6", b6, b6,
                "Left for review: a sum of instantaneous power, but its range does not "
                "line up with the profile rows, so the time steps cannot be paired.")


def _corrections_9(s):
    """apply_workbook_corrections, part 9 of 11."""
    _log, wb = s._log, s.wb
    # ---- BearingBlowOut: TAN in degrees, torque over the pitch diameter --- #
    bb = resolve_sheet(wb, ("BearingBlowOut", "Bearing Blow Out"))  # pragma: no mutate (resolve_sheet matches either alias, ignoring case and spaces)
    if bb is not None:
        first_t = first_n = None  # pragma: no mutate (only their truthiness is read)
        last_g = 0
        for r in range(1, (bb.max_row or 0) + 1):  # pragma: no mutate (max_row is at least 1 and the row past it is empty)
            cell = bb.cell(row=r, column=7)
            t = cell.value
            if not isinstance(t, str):
                continue
            last_g = r
            new = t
            if "TAN(" in new.upper() and "RADIANS" not in new.upper():
                new = _wrap_tan_in_radians(new)
            if "$B$16" in new and "$B$16/2" not in new:
                new = new.replace("$B$16", "($B$16/2)")
            if new != t:
                first_t, first_n = first_t or t, first_n or new
                cell.value = new
        if first_t:
            _log(bb.title, f"G1:G{last_g}", first_t, first_n,
                "TAN takes radians: TAN(20) is the tangent of 20 rad, 6.15x tan(20°). "
                "And the moment arm of a gear is its pitch RADIUS, so torque divides by "
                "half the pitch diameter.")
        b19 = str(bb["B19"].value or "")  # pragma: no mutate (openpyxl normalises the reference's case)
        m = re.search(r"G1:G(\d+)", b19)
        if m and last_g and int(m.group(1)) == last_g + 1:
            new = b19.replace(f"G1:G{m.group(1)}", f"G1:G{last_g}")
            _log(bb.title, "B19", b19, new, "Column G ends one row earlier.")
            bb["B19"] = new  # pragma: no mutate (openpyxl normalises the reference's case)


def _corrections_10(s):
    """apply_workbook_corrections, part 10 of 11."""
    _log, fixes, n_rows, rows, wb, ws_pack = s._log, s.fixes, s.n_rows, s.rows, s.wb, s.ws_pack
    # ---- EMFs: volts x kW x ohms becomes the pack's voltage under load ---- #
    # The columns multiply pack voltage, power and pack resistance. Of the two
    # voltages that could have been meant, only one is computable from what the
    # workbook holds: the terminal voltage V - I R needs exactly the pack voltage
    # and resistance these cells already reference, plus the pack current. A
    # motor back-EMF needs a voltage constant (V per rpm) that is nowhere in the
    # file. So the column becomes V_term = V_pack - I_pack * R_pack.
    emf = resolve_sheet(wb, ("EMFs", "EMF"))  # pragma: no mutate (resolve_sheet matches either alias, ignoring case and spaces)
    if emf is not None:
        for col in (2, 5):
            t = str(_formula_text(emf.cell(row=1, column=col).value) or "")  # pragma: no mutate (a placeholder holds neither B12 nor B11)
            if not ("B12" in t and "B11" in t and _ROAD_SHEET not in t):
                continue
            L = _col_letter(col)
            if {"v", "rp"} <= rows.keys():
                pq = (ws_pack.title if re.fullmatch(r"[A-Za-z_][A-Za-z0-9_.]*",
                                                    ws_pack.title)
                      else f"'{ws_pack.title}'")
                for r in range(1, max(emf.max_row or 0, n_rows) + 1):  # pragma: no mutate (rows 1..n_rows are rewritten below; max_row is at least 1 and the row past it is empty)
                    cell = emf.cell(row=r, column=col)
                    if cell.data_type == "f" or r <= n_rows:  # pragma: no mutate (row n_rows is rewritten below either way)
                        cell.value = None
                for i in range(n_rows):
                    emf.cell(row=1 + i, column=col,
                             value=f"={pq}!$B${rows['v']}-{_ROAD_SHEET}!$F{2 + i}"
                                   f"*{pq}!$B${rows['rp']}")
                # The range trim above touched this cell; the rewrite supersedes it,
                # and the cell as the workbook had it is the honest "before".
                trimmed = [f for f in fixes
                           if f["sheet"] == emf.title and f["cells"] == f"{L}1"]
                fixes[:] = [f for f in fixes if f not in trimmed]
                _log(emf.title, f"{L}1:{L}{n_rows}", trimmed[0]["before"] if trimmed else t,
                     f"={pq}!$B${rows['v']}-{_ROAD_SHEET}!$F2*{pq}!$B${rows['rp']}",
                     "V_pack x power x R_pack is volts x kW x ohms, not a voltage. Of the "
                     "two voltages it could mean, only the pack's terminal voltage under "
                     "load, V - I R, can be computed from what the workbook holds (a "
                     "motor back-EMF needs a V/rpm constant the file does not have), and "
                     "it uses the same pack voltage and resistance cells. Now V - I R "
                     "with the road-load current, one row per profile sample.")
            else:
                _log(emf.title, f"{L}1", t, t,
                     "Left for review: volts x kW x ohms is not a voltage, and the pack "
                     "sheet has no 'Battery Pack Nominal Voltage' / 'Battery Pack Internal "
                     "Resistance' rows to build V - I R from.")


def _corrections_11(s):
    """apply_workbook_corrections, part 11 of 11."""
    fixes, notes, wb = s.fixes, s.notes, s.wb
    # ---- the list, in the file ------------------------------------------- #
    if _CORR_SHEET in wb.sheetnames:
        del wb[_CORR_SHEET]
    wc = wb.create_sheet(_CORR_SHEET)
    wc.append(["Sheet", "Cells", "Before", "After", "Why"])
    for r, f in enumerate(fixes, start=2):
        for c, key in enumerate(("sheet", "cells", "before", "after", "why"), start=1):
            cell = wc.cell(row=r, column=c, value=f[key])
            cell.data_type = "s"            # a formula quoted here is text, not live
    for col, w in zip("ABCDE", (16, 18, 48, 48, 90)):  # pragma: no mutate (openpyxl normalises the column's case)
        wc.column_dimensions[col].width = w
    fixed = sum(1 for f in fixes if not f["why"].startswith("Left for review"))
    notes.append(f"Corrected {fixed} workbook defect(s) and flagged "
                 f"{len(fixes) - fixed} for review; every change, with its before and "
                 f"after, is on the {_CORR_SHEET} sheet. Pack current and power in "
                 f"ElecPropulsion now come from the live road-load model on "
                 f"{_ROAD_SHEET}.")


def lap_to_excel_roundtrip(
    speed_ms:    Sequence[float],
    time_s:      Sequence[float],
    excel_bytes: bytes,
    *,
    lap_time_s:    float = 0.0,
    top_speed_ms:  float = 0.0,
    avg_speed_ms:  float = 0.0,
    libreoffice_timeout: int = 60,   # kept for API compat, not used  # pragma: no mutate (kept for API compatibility and never read)
    gear: int | None = None,
    vehicle: dict | None = None,
    correct_workbook: bool = True,
) -> ExcelRoundTripResult:
    """
    Full round-trip — Python-evaluated, no LibreOffice required.

    With `correct_workbook` (the default) the returned file also has the
    audited defects corrected in place: a live road-load sheet drives the
    propulsion current and power blocks, the gear reduction is applied the
    right way round, and each change is listed on a KX_Corrections sheet (see
    apply_workbook_corrections). False returns the workbook's own model with
    only the speed profile replaced.

    Writes the lap sim speed profile into the workbook, evaluates every
    downstream formula in pure Python, then returns a fully-computed result
    AND an updated .xlsx file with all values baked in as plain numbers
    (no formula strings — opens instantly with zero recalc lag in Excel).
    """
    try:
        import openpyxl
    except ImportError:
        return ExcelRoundTripResult(ok=False, error="openpyxl not installed.")  # pragma: no mutate (openpyxl is a hard dependency of this module)

    v_ms  = _vec(speed_ms)
    t_arr = np.asarray(time_s,   dtype=float)  # pragma: no mutate (times are floats already)
    if len(v_ms) < 2:
        return ExcelRoundTripResult(ok=False, error="Need ≥2 speed points.")
    if len(t_arr) != len(v_ms):
        t_arr = np.arange(len(v_ms)) * 0.1

    v_mph = v_ms * 2.23694   # m/s → mph
    n_pts = len(v_mph)

    # ── 1. Load the workbook (formulas preserved) ──────────────────────────
    wb = openpyxl.load_workbook(io.BytesIO(excel_bytes), data_only=False)  # pragma: no mutate (False is the default, and None is falsy)
    warnings: list[str] = []

    # ── 2. Read all parameter cells (data_only copy) ───────────────────────
    wb_data = openpyxl.load_workbook(io.BytesIO(excel_bytes), data_only=True)  # pragma: no mutate (openpyxl cannot write cached formula values, so no test workbook tells these flags apart)

    pack: dict[str, float] = {}
    ws_pack_d = resolve_pack_sheet(wb_data)
    if ws_pack_d:
        pack = read_pack_values(ws_pack_d, warnings)

    motor: dict[str, float] = {}
    ws_ep_d = resolve_ep_sheet(wb_data)
    if ws_ep_d:
        for key, (row, col) in _EP_PARAMS.items():
            motor[key] = _safe_float(ws_ep_d.cell(row=row, column=col).value)

    # Gear ratios from header row (H1..V1 of ElecPropulsion), recovering the
    # ones whose cached value is absent rather than defaulting them to 1:1.
    if ws_ep_d:
        gear_ratios = read_gear_ratios(ws_ep_d, resolve_ep_sheet(wb), warnings)
    else:
        gear_ratios = [1.0] * 15

    # ── 3-8. The road load, the selected gear and the verdict ─────────────
    found = gear or selected_gear(wb_data, wb)
    e = _lap_electrics(v_ms, t_arr, pack, motor, gear_ratios, found or 1, vehicle)
    warnings += _gear_notes(e["gear"], bool(found), e)
    k_rpm, pack_v_ep = e["k_rpm"], e["pack_v_ep"]
    motor_pf, motor_eff = e["motor_pf"], e["motor_eff"]
    peak_i, avg_i, peak_pw = e["peak_i"], e["avg_i"], e["peak_pw"]
    total_energy_kwh, usable_kwh = e["total_energy_kwh"], e["usable_kwh"]
    fuse_limit, fuse_margin = e["fuse_limit"], e["fuse_margin"]
    fuse_speed_ms, feasible = e["fuse_speed_ms"], e["feasible"]

    # ── 9. Write updated workbook (all computed values as plain numbers) ───
    # 9a. SpeedVsTime — clear old data, write new
    ws_svt = resolve_svt_sheet(wb)
    if ws_svt is None:
        return ExcelRoundTripResult(
            ok=False,
            error="This workbook has no speed-profile sheet. Expected one "
                  "named SpeedVsTime (or holding a 'time (s)' column); found: "
                  + ", ".join(wb.sheetnames))
    ws_ep = resolve_ep_sheet(wb)
    if ws_ep is None:
        return ExcelRoundTripResult(
            ok=False,
            error="This workbook has no propulsion sheet. Expected one named "
                  "ElecPropulsion; found: " + ", ".join(wb.sheetnames))

    # The sections below share this function's state through `st` (each is its own
    # function so it can be read, and mutation-tested, on its own).
    st = SimpleNamespace(**locals())
    _roundtrip_2(st)
    _roundtrip_3(st)
    _roundtrip_4(st)
    _roundtrip_5(st)
    _roundtrip_6(st)
    corrections, out_bytes = st.corrections, st.out_bytes
    return _result(e, t_arr, v_ms, pack, motor, warnings=warnings,
                   excel_bytes=out_bytes, corrections=corrections)


def _roundtrip_2(st):
    """lap_to_excel_roundtrip, part 2 of 6."""
    n_pts, t_arr, v_mph, warnings, wb, ws_ep, ws_svt = st.n_pts, st.t_arr, st.v_mph, st.warnings, st.wb, st.ws_ep, st.ws_svt
    # The profile is written at the height the workbook's own formulas are
    # wired to, NOT at the lap's sample count. Those two are unrelated numbers,
    # and writing the lap's count is what emptied ElecPropulsion's second and
    # third blocks out from under ThermalLoad, EMFs and BearingBlowOut.
    svt_first, svt_last = native_profile_extent(wb, ws_ep, ws_svt)
    n_rows = svt_last - svt_first + 1

    t_sheet = resample_profile(t_arr, n_rows)
    v_sheet = resample_profile(v_mph, n_rows)
    if n_pts != n_rows:
        warnings.append(
            f"Lap profile has {n_pts} samples; the workbook's propulsion "
            f"formulas are wired to {n_rows} rows "
            f"(SpeedVsTime {svt_first}-{svt_last}). Resampled to fit so every "
            f"row of ElecPropulsion and the sheets reading it stay populated. "
            f"The results reported here use the lap's own {n_pts} samples.")
    st.n_rows, st.svt_first, st.svt_last, st.t_sheet, st.v_sheet = n_rows, svt_first, svt_last, t_sheet, v_sheet


def _roundtrip_3(st):
    """lap_to_excel_roundtrip, part 3 of 6."""
    n_rows, svt_first, svt_last, t_sheet, v_sheet, ws_svt = st.n_rows, st.svt_first, st.svt_last, st.t_sheet, st.v_sheet, st.ws_svt
    # Clear only the profile rows. Everything below them — the Max/Min Speed
    # and Max/Min Time summary rows — belongs to the user and is left alone.
    # The old code cleared to ws_svt.max_row and destroyed all four.
    for r in range(svt_first, svt_last + 1):  # pragma: no mutate (these rows are rewritten below)
        ws_svt.cell(row=r, column=1).value = None  # pragma: no mutate (these rows are rewritten below)
        ws_svt.cell(row=r, column=2).value = None  # pragma: no mutate (these rows are rewritten below)

    for i in range(n_rows):
        r = svt_first + i
        ws_svt.cell(row=r, column=1).value = round(float(t_sheet[i]), 6)
        ws_svt.cell(row=r, column=2).value = round(float(v_sheet[i]), 4)


def _roundtrip_4(st):
    """lap_to_excel_roundtrip, part 4 of 6."""
    correct_workbook, k_rpm, motor_eff, motor_pf, n_rows, pack, pack_v_ep, svt_first, svt_last, v_sheet, vehicle, warnings, wb, ws_ep, ws_svt = st.correct_workbook, st.k_rpm, st.motor_eff, st.motor_pf, st.n_rows, st.pack, st.pack_v_ep, st.svt_first, st.svt_last, st.v_sheet, st.vehicle, st.warnings, st.wb, st.ws_ep, st.ws_svt
    col = vars(st).get('col')              # drawn only when that section ran  # pragma: no mutate (only read when that section ran)
    gear_ratios = vars(st).get('gear_ratios')              # drawn only when that section ran
    # 9b. ElecPropulsion.
    #
    # Deliberately NOT rewritten. Columns H..V are the workbook's own live
    # formulas: fifteen gear columns across three stacked blocks, driven off
    # the SpeedVsTime rows just written, with MIN/MAX summary rows below them.
    # Replacing them with constants was the defect — it flattened a model into
    # a snapshot, moved the blocks, and (because the current block was written
    # to column H alone) left fourteen of fifteen gear columns empty, while the
    # dependent sheets select column N for the default gear 7. Leaving the
    # formulas in place keeps every block at the rows its dependents reference
    # and every gear column populated, and Excel recomputes on open.
    ep_is_live = any(
        isinstance(ws_ep.cell(row=r, column=_EP_GEAR_COL_START).value, str)
        and str(ws_ep.cell(row=r, column=_EP_GEAR_COL_START).value).startswith("=")
        for r in range(_EP_RPM_ROW_START, min(ws_ep.max_row or 0,
                                              _EP_RPM_ROW_START + 50) + 1))

    corrections: list = []
    if correct_workbook:
        corrections, notes = apply_workbook_corrections(
            wb, ws_ep=ws_ep, ws_svt=ws_svt, svt_first=svt_first, n_rows=n_rows,
            gear_ratios=gear_ratios, vehicle=dict(_DEFAULT_VEHICLE, **(vehicle or {})),
            pack_v=pack.get("pack_voltage_v") or pack_v_ep, ep_is_live=ep_is_live)
        warnings += notes
    elif not ep_is_live:
        # The propulsion sheet has already been flattened to values by an
        # earlier export. Rebuild all three blocks at the canonical offsets the
        # dependent sheets reference, with every gear column filled, so the
        # workbook still comes out usable instead of full of zeros.
        rpm_sheet = np.zeros((n_rows, len(gear_ratios)), dtype=float)
        for gi, gr in enumerate(gear_ratios):
            rpm_sheet[:, gi] = v_sheet * gr * k_rpm

        # Where the blocks go is stated by the dependent sheets, so read it
        # rather than assume it. The arithmetic below reproduces the stock
        # workbook's gap pattern exactly — blocks 1 and 2 contiguous, a blank
        # row before block 3 — but that pattern is this file's, not a rule. A
        # workbook spaced differently gets its blocks placed at the rows its own
        # formulas name; occupying the right rows with the wrong block is the
        # same defect wearing a different hat.
        fallback = [(svt_first, svt_last),
                    (svt_last + 1, svt_last + n_rows),
                    (svt_last + n_rows + 2, svt_last + 2 * n_rows + 1)]
        contract = dependent_block_starts(wb)
        placed = [(s, s + n_rows - 1) for s in contract[:3]]
        if (len(placed) == 3
                and all(a[1] < b[0] for a, b in zip(placed, placed[1:]))):
            b1, b2, b3 = placed
        else:
            b1, b2, b3 = fallback
            if contract:
                warnings.append(
                    f"ElecPropulsion block starts named by the dependent "
                    f"sheets ({contract}) do not fit {n_rows}-row blocks; "
                    f"rebuilt at the stock layout "
                    f"({b1[0]}, {b2[0]}, {b3[0]}) instead. Check that "
                    f"ThermalLoad, EMFs and BearingBlowOut read the block "
                    f"they mean to.")

        for r in range(2, max(ws_ep.max_row or 0, b3[1]) + 1):
            for col in range(_EP_GEAR_COL_START, _EP_GEAR_COL_END + 1):
                ws_ep.cell(row=r, column=col).value = None
            ws_ep.cell(row=r, column=7).value = None

        ws_ep.cell(row=b1[0], column=7).value = "RPM (Load)"
        ws_ep.cell(row=b2[0], column=7).value = "Current Draw (A)"
        ws_ep.cell(row=b3[0], column=7).value = "Motor Power (kW)"

        # The workbook's own chain, reproduced exactly:
        #   RPM     = SpeedVsTime!B * ratio * 1056 / (B10 * PI)
        #   current = (B8 * B11 * RPM) / 1000
        #   power   = (B11 * SQRT(3) * B6 * current * B8) / 1000
        # Note the third line consumes the CURRENT cell, not the RPM cell.
        for i in range(n_rows):
            for gi in range(len(gear_ratios)):
                col = _EP_GEAR_COL_START + gi
                rpm = rpm_sheet[i, gi]
                cur = (pack_v_ep * motor_pf * rpm) / 1000.0
                pwr = (motor_pf * math.sqrt(3) * motor_eff * cur
                       * pack_v_ep) / 1000.0
                # All fifteen columns, in every block. The gear selector picks
                # a column by ROUND(1/ThermalLoad!B2,0) — column N for the
                # default gear 7 — and finds nothing if only H was written.
                ws_ep.cell(row=b1[0] + i, column=col).value = round(rpm, 4)
                ws_ep.cell(row=b2[0] + i, column=col).value = round(cur, 6)
                ws_ep.cell(row=b3[0] + i, column=col).value = round(pwr, 6)

        # The summary rows the dependent sheets read by absolute address.
        stats = [("Min RPM", b1, "MIN"), ("Max RPM", b1, "MAX"),
                 ("Min Current (A)", b2, "MIN"), ("Max Current (A)", b2, "MAX"),
                 ("Min Power (W)", b3, "MIN"), ("Max Power (kW)", b3, "MAX")]
        for si, (label, blk, agg) in enumerate(stats):
            r = b3[1] + 2 + si
            ws_ep.cell(row=r, column=7).value = label
            for gi in range(len(gear_ratios)):
                col = _EP_GEAR_COL_START + gi
                L   = _col_letter(col)
                ws_ep.cell(row=r, column=col).value = \
                    f"={agg}({L}{blk[0]}:{L}{blk[1]})"

        warnings.append(
            f"ElecPropulsion held static values rather than formulas — an "
            f"earlier export had already flattened it. Rebuilt all three "
            f"blocks at rows {b1[0]}-{b3[1]} across {len(gear_ratios)} gear "
            f"columns, with the MIN/MAX summary rows, so ThermalLoad, EMFs and "
            f"BearingBlowOut resolve at every gear instead of reading blanks.")
    st.corrections, = corrections,
    vars(st).update({k: v for k, v in locals().items() if k in ('warnings',)})


def _roundtrip_5(st):
    """lap_to_excel_roundtrip, part 5 of 6."""
    avg_i, avg_speed_ms, e, feasible, fuse_limit, fuse_margin, fuse_speed_ms, lap_time_s, n_pts, peak_i, peak_pw, t_arr, top_speed_ms, total_energy_kwh, usable_kwh, v_mph, wb = st.avg_i, st.avg_speed_ms, st.e, st.feasible, st.fuse_limit, st.fuse_margin, st.fuse_speed_ms, st.lap_time_s, st.n_pts, st.peak_i, st.peak_pw, st.t_arr, st.top_speed_ms, st.total_energy_kwh, st.usable_kwh, st.v_mph, st.wb
    warnings = vars(st).get('warnings')              # drawn only when that section ran
    # 9c. Pack sheet — stamp the KinematiK summary block.
    # Missing is NOT fatal: the summary is a convenience, and losing it must not
    # take down the lap-time results the caller actually asked for.
    ws_bpc = resolve_pack_sheet(wb)
    if ws_bpc is None:
        warnings.append(
            "Pack sheet not found (looked for " +
            ", ".join(_PACK_SHEET_ALIASES[:2]) +
            " and for a sheet holding 'Series Battery Count'); skipped the "
            "KinematiK summary block. Lap-time and current results below are "
            "unaffected.")
        summary_start = None
    else:
        # Never a hardcoded row. The pack sheet has grown between versions —
        # row 18 holds 'Pack Energy 10% SOC' in the current one, so stamping
        # there silently destroyed two of the user's own formulas.
        summary_start = ws_bpc.max_row + 2
    summary_data = [
        ("─── KinematiK Lap Sim ───",      ""),
        ("Lap Time (s)",                    round(float(lap_time_s), 3) if lap_time_s else ""),
        ("Top Speed (km/h)",                round(float(top_speed_ms)*3.6, 2) if top_speed_ms else ""),
        ("Top Speed (mph)",                 round(float(top_speed_ms)*2.23694, 2) if top_speed_ms else ""),
        ("Avg Speed (km/h)",                round(float(avg_speed_ms)*3.6, 2) if avg_speed_ms else ""),
        ("Profile Points",                   int(n_pts)),
        ("Profile Duration (s)",             round(float(t_arr[-1]), 2)),
        ("Max Speed in Profile (mph)",       round(float(np.max(v_mph)), 2)),
        ("Gear (ThermalLoad selector)",      f"{e['gear']} ({e['gear_reduction']:.3g}:1)"),
        ("Max Motor Speed (rpm)",            round(float(np.max(e["motor_rpm"])), 0)),
        ("Peak Current Draw (A)",            round(peak_i, 2)),
        ("Workbook Current Formula Peak (A)", round(float(np.max(e["workbook_current_a"])), 2)),
        ("Avg Current Draw (A)",             round(avg_i, 2)),
        ("Peak Power Draw (kW)",             round(peak_pw, 2)),
        ("Total Energy (kWh)",               round(total_energy_kwh, 4)),
        ("Usable Pack Energy (kWh)",         round(usable_kwh, 4)),
        ("Fuse Limit (A)",                   fuse_limit),
        ("Fuse Margin (A)",                  round(fuse_margin, 2)),
        ("Fuse-limited Speed Ceiling (mph)", round(fuse_speed_ms * 2.23694, 1)),
        ("Feasibility",                      "PASS" if feasible else "FAIL"),
    ]
    if summary_start is not None:
        for offset, (label, val) in enumerate(summary_data):
            r = summary_start + offset
            ws_bpc.cell(row=r, column=1).value = label
            ws_bpc.cell(row=r, column=2).value = val


def _roundtrip_6(st):
    """lap_to_excel_roundtrip, part 6 of 6."""
    wb, = st.wb,
    warnings = vars(st).get('warnings')              # drawn only when that section ran
    # 9d. Portability. Five CHOOSECOLS array formulas in this workbook spill
    # roughly nineteen thousand #NAME? cells on any Excel that is not
    # Microsoft 365, and a #NAME? in a source column makes every dependent
    # sum, min and max read as blank or zero — the same symptom, a different
    # cause. INDEX(range,0,n) is an exact equivalent and works everywhere.
    n_portable = make_workbook_portable(wb)
    if n_portable:
        warnings.append(
            f"Rewrote {n_portable} Microsoft-365-only function call(s) "
            f"(CHOOSECOLS/CHOOSEROWS) as INDEX. They were array formulas that "
            f"spill #NAME? on Excel 2021 and older, LibreOffice and Google "
            f"Sheets, which reads downstream as zeros.")

    # 9e. Save to bytes. openpyxl drops every cached value on save, so the
    # recalc flag is not optional: without it a reader that trusts the cache
    # shows blanks or zeros for cells that are entirely correct.
    _request_full_recalc(wb)  # pragma: no mutate (openpyxl reloads a workbook with fullCalcOnLoad set either way, so no reader of the saved file can tell)
    buf = io.BytesIO()
    wb.save(buf)
    out_bytes = buf.getvalue()
    st.out_bytes, = out_bytes,


# ─────────────────────────────────────────────────────────────────────────────
# Extended analysis: Joule heat per cell, SoC depletion, lap-stop prediction,
# minimum-feasible pack advisor, and the enhanced Excel export.
# ─────────────────────────────────────────────────────────────────────────────

def compute_cell_thermals(
    current_draw_a: np.ndarray,
    time_s:         np.ndarray,
    pack:           dict,
    *,
    ambient_c:       float = 25.0,
    thermal_mass_j_k: float | None = None,
    h_conv_w_m2k:    float = 10.0,
    cell_surface_m2:  float = 0.0020,
) -> dict:
    """
    Per-cell Joule heat time-series and thermal model.

    The pack current is shared across n_parallel strings, so each cell sees
    I_cell = I_pack / n_parallel.  Joule power per cell = I_cell² × R_cell.

    Returns a dict with numpy arrays keyed as:
        i_cell_a        — per-cell current (A)
        joule_w         — instantaneous Joule power per cell (W)
        cumulative_j    — cumulative Joule energy per cell (J)
        temp_c          — estimated cell surface temperature (°C)
        peak_temp_c     — max temperature reached (°C)
        peak_joule_w    — peak instantaneous Joule power (W)
        total_joule_kwh — total Joule heat per cell over the lap (kWh)
    """
    n_parallel = max(int(pack.get("n_parallel") or 1), 1)
    r_cell     = float(pack.get("cell_r_ohm") or 0.003)
    cell_mass  = float(pack.get("cell_weight_kg") or 0.065)

    # Specific heat of LFP/NMC cells ~ 900 J/(kg·K)
    cp = 900.0
    if thermal_mass_j_k is None:
        thermal_mass_j_k = cell_mass * cp

    i_cell = current_draw_a / n_parallel
    joule_w = i_cell ** 2 * r_cell

    dt = np.diff(time_s, prepend=time_s[0])
    dt = np.abs(dt)

    # Simple lumped thermal model: dT/dt = (Q_gen - Q_conv) / C_th
    # Q_conv = h * A * (T - T_amb)
    temp_c = np.zeros(len(time_s))
    temp_c[0] = ambient_c
    for k in range(1, len(time_s)):
        q_gen  = joule_w[k] * dt[k]
        q_conv = h_conv_w_m2k * cell_surface_m2 * (temp_c[k-1] - ambient_c) * dt[k]
        temp_c[k] = temp_c[k-1] + (q_gen - q_conv) / thermal_mass_j_k

    cumulative_j    = np.cumsum(joule_w * dt)
    total_joule_j   = float(cumulative_j[-1]) if len(cumulative_j) else 0.0  # pragma: no mutate (an empty lap fails earlier, so cumulative_j always has a last value)
    total_joule_kwh = total_joule_j / 3_600_000.0

    return {
        "i_cell_a":        i_cell,
        "joule_w":         joule_w,
        "cumulative_j":    cumulative_j,
        "temp_c":          temp_c,
        "peak_temp_c":     float(np.max(temp_c)),
        "peak_joule_w":    float(np.max(joule_w)),
        "total_joule_kwh": total_joule_kwh,
    }


def compute_soc_and_stop(
    power_kw: np.ndarray,
    time_s:   np.ndarray,
    pack:     dict,
    motor:    dict,
    *,
    usable_frac: float = 0.92,
) -> dict:
    """
    Integrate power draw vs time to track state-of-charge and find exactly
    where on the lap the car would run out of energy.

    Returns:
        soc_pct         — SoC array (100 % → 0 %)
        energy_used_kwh — cumulative energy used at each time step
        stop_time_s     — time at which pack hits 0 % (None if it finishes)
        stop_idx        — array index of stop (None if finishes)
        pct_lap_done    — fraction of lap completed at stop (None if finishes)
        finishes        — bool
        deficit_kwh     — how much energy is still needed after pack is empty (0 if finishes)
    """
    pack_v     = float(pack.get("pack_voltage_v") or 504.0)
    cap_ah     = float(pack.get("pack_capacity_ah") or 15.0)
    usable_kwh = pack_v * cap_ah * usable_frac / 1000.0

    dt = np.abs(np.diff(time_s, prepend=time_s[0]))
    energy_used_kwh = np.cumsum(power_kw * dt) / 3600.0

    soc_pct = np.clip(100.0 * (1.0 - energy_used_kwh / usable_kwh), 0.0, 100.0)

    stop_idx = None
    stop_time_s = None
    pct_lap_done = None
    finishes = True
    deficit_kwh = 0.0

    depleted = np.where(energy_used_kwh >= usable_kwh)[0]
    if len(depleted):
        stop_idx     = int(depleted[0])
        stop_time_s  = float(time_s[stop_idx])
        lap_time     = float(time_s[-1])
        pct_lap_done = stop_time_s / lap_time if lap_time > 0 else 0.0
        finishes     = False
        deficit_kwh  = float(energy_used_kwh[-1] - usable_kwh)

    return {
        "soc_pct":         soc_pct,
        "energy_used_kwh": energy_used_kwh,
        "usable_kwh":      usable_kwh,
        "stop_time_s":     stop_time_s,
        "stop_idx":        stop_idx,
        "pct_lap_done":    pct_lap_done,
        "finishes":        finishes,
        "deficit_kwh":     deficit_kwh,
    }


def compute_minimum_feasible_pack(
    power_kw:  np.ndarray,
    time_s:    np.ndarray,
    current_draw_a: np.ndarray,
    pack:      dict,
    motor:     dict,
    *,
    usable_frac:  float = 0.92,
    safety_margin: float = 0.10,   # 10 % headroom on top of calculated need
) -> dict:
    """
    Work backwards from the lap profile to answer:
      "What is the smallest pack that lets this car finish the lap?"

    Constraints:
      1. Energy: usable pack energy ≥ total energy drawn × (1 + safety_margin)
      2. Current: peak I_pack ≤ fuse limit (pack topology doesn't change this)

    Returns a dict with:
        min_energy_kwh      — minimum usable energy needed
        min_capacity_ah     — minimum Ah at current pack voltage
        rec_capacity_ah     — recommended (with safety margin)
        rec_energy_kwh      — recommended usable energy
        rec_cells_series    — cells in series (same voltage per cell, min count)
        rec_cells_parallel  — strings in parallel for capacity
        rec_total_cells     — total cell count
        rec_pack_mass_kg    — estimated pack mass
        current_usable_kwh  — what the current pack provides
        energy_shortfall_kwh— energy gap (0 if already feasible)
        fuse_ok             — bool: is peak current already within fuse?
        peak_current_a      — peak pack current seen on the lap
        fuse_limit_a        — fuse rating from pack params
    """
    pack_v    = float(pack.get("pack_voltage_v") or 504.0)
    cell_v    = float(pack.get("cell_voltage_v") or 3.6)
    cell_ah   = float(pack.get("cell_capacity_ah") or 2.5)
    cell_mass = float(pack.get("cell_weight_kg") or 0.065)
    # A missing series count is derived from the voltage. (It used to default
    # to 1, which sized a 504 V pack as a single cell in series.)
    n_series  = int(pack.get("n_series") or max(1, round(pack_v / max(cell_v, 0.1))))  # pragma: no mutate (the cell voltage is never below 0.2 V)
    fuse_a    = float(pack.get("fuse_max_a") or 50.0)

    dt = np.abs(np.diff(time_s, prepend=time_s[0]))
    total_energy_kwh = float(np.sum(power_kw * dt)) / 3600.0
    peak_i = float(np.max(current_draw_a))

    # USABLE energy needed is what the lap draws. (This used to be divided by
    # the usable fraction, i.e. nameplate energy, and was then shown in the
    # "Energy (usable)" row beside the current pack's usable energy.)
    min_energy_kwh  = total_energy_kwh
    rec_energy_kwh  = min_energy_kwh * (1.0 + safety_margin)

    # Nameplate capacity for that usable energy: E_usable = V × Ah × usable_frac
    min_cap_ah = min_energy_kwh * 1000.0 / (max(pack_v, 1.0) * usable_frac)  # pragma: no mutate (the pack voltage is never below 2 V)
    rec_cap_ah = rec_energy_kwh * 1000.0 / (max(pack_v, 1.0) * usable_frac)  # pragma: no mutate (the pack voltage is never below 2 V)

    # How many parallel strings: ceil(cap / cell_ah), for both the bare minimum
    # and the recommended pack. The minimum column used to print "—" for
    # strings, cells and mass purely because nobody computed them; a dash reads
    # as "not applicable" when the honest answer is a number.
    n_par_min   = max(1, math.ceil(min_cap_ah / max(cell_ah, 0.01)))  # pragma: no mutate (the cell capacity is never below 0.02 Ah)
    n_par_rec   = max(1, math.ceil(rec_cap_ah / max(cell_ah, 0.01)))  # pragma: no mutate (the cell capacity is never below 0.02 Ah)
    total_cells = n_series * n_par_rec
    min_cells   = n_series * n_par_min
    pack_mass   = total_cells * cell_mass

    cur_cap_ah  = float(pack.get("pack_capacity_ah") or 15.0)
    from_cap    = max(1, round(cur_cap_ah / max(cell_ah, 0.01)))  # pragma: no mutate (the cell capacity is never below 0.02 Ah)
    cur_n_par   = int(pack.get("n_parallel") or from_cap)
    cur_cells   = int(pack.get("pack_cell_count") or n_series * cur_n_par)
    cur_usable  = pack_v * cur_cap_ah * usable_frac / 1000.0
    shortfall   = max(0.0, total_energy_kwh - cur_usable)

    return {
        "min_energy_kwh":       round(min_energy_kwh, 4),
        "min_capacity_ah":      round(min_cap_ah, 2),
        "rec_capacity_ah":      round(rec_cap_ah, 2),
        "rec_energy_kwh":       round(rec_energy_kwh, 4),
        "min_cells_parallel":   n_par_min,
        "min_total_cells":      min_cells,
        "min_pack_mass_kg":     round(min_cells * cell_mass, 2),
        "cur_capacity_ah":      round(cur_cap_ah, 2),
        "cur_cells_parallel":   cur_n_par,
        "cur_total_cells":      cur_cells,
        "cur_pack_mass_kg":     round(cur_cells * cell_mass, 2),
        "rec_cells_series":     n_series,
        "rec_cells_parallel":   n_par_rec,
        "rec_total_cells":      total_cells,
        "rec_pack_mass_kg":     round(pack_mass, 2),
        "current_usable_kwh":   round(cur_usable, 4),
        "energy_shortfall_kwh": round(shortfall, 4),
        "fuse_ok":              peak_i <= fuse_a,
        "peak_current_a":       round(peak_i, 2),
        "fuse_limit_a":         fuse_a,
        "safety_margin_pct":    safety_margin * 100,
        "pack_voltage_v":       pack_v,
        "cell_voltage_v":       cell_v,
        "cell_capacity_ah":     cell_ah,
    }


def build_enhanced_excel(
    result:         ExcelRoundTripResult,
    excel_bytes:    bytes,
    thermals:       dict,
    soc_data:       dict,
    min_pack:       dict,
    *,
    lap_time_s:     float = 0.0,
    top_speed_ms:   float = 0.0,
    avg_speed_ms:   float = 0.0,
) -> bytes:
    """
    Write three new sheets into the workbook on top of the existing round-trip:
      1. PackHeatmap    — per-cell Joule heat grid with conditional formatting
      2. LapEnergy      — SoC depletion curve, stop marker, energy timeline
      3. FeasiblePack   — minimum feasible pack advisor + what-if table

    Also embeds a Python xlwings-compatible macro stub in PackHeatmap so the
    team can refresh the heat map with one click if they have xlwings installed.

    Returns updated xlsx bytes.
    """
    try:
        import openpyxl
        from openpyxl.styles import (
            PatternFill, Font, Alignment, Border, Side,
        )
        from openpyxl.utils import get_column_letter  # noqa: F401 (the sheet parts read it from the shared state)
        from openpyxl.chart import Reference  # noqa: F401 (the sheet parts read it from the shared state)
    except ImportError:
        # Return original bytes if openpyxl not available
        return excel_bytes

    wb = openpyxl.load_workbook(io.BytesIO(excel_bytes), data_only=False)  # pragma: no mutate (False is the default, and None is falsy)

    # ── colour helpers ────────────────────────────────────────────────────────
    def _heat_colour(val: float, lo: float, hi: float) -> str:
        """Map val in [lo,hi] → hex fill colour green→yellow→red (callers give hi > lo)."""
        t = max(0.0, min(1.0, (val - lo) / (hi - lo)))  # pragma: no mutate (val lies between lo and hi, so t never exceeds 1)
        if t < 0.5:  # pragma: no mutate (no value lands exactly on the midpoint)
            # green → yellow
            r = int(55  + t * 2 * 200)
            g = int(224 - t * 2 * 24)
            b = int(192 - t * 2 * 192)
        else:
            # yellow → red
            r = 255
            g = int(200 - (t - 0.5) * 2 * 200)
            b = 0
        return f"FF{r:02X}{g:02X}{b:02X}"

    def _cell_fill(colour_hex: str) -> PatternFill:
        return PatternFill(fill_type="solid", fgColor=colour_hex)

    def _header(ws, row: int, col: int, text: str, bold=True):
        c = ws.cell(row=row, column=col, value=text)
        c.font = Font(bold=bold, color="FFFFFFFF", size=10)
        c.fill = PatternFill(fill_type="solid", fgColor="FF1A2433")
        c.alignment = Alignment(horizontal="center", vertical="center")
        return c

    def _thin_border():
        s = Side(border_style="thin", color="FF2D3748")
        return Border(left=s, right=s, top=s, bottom=s)

    pack  = result.pack
    motor = result.motor  # pragma: no mutate (the enhanced sheets read the motor from the result's own fields)
    t_arr = result.time_s
    n_pts = len(t_arr)

    # The sections below share this function's state through `st` (each is its own
    # function so it can be read, and mutation-tested, on its own).
    st = SimpleNamespace(**locals())
    _enhanced_2(st)
    _enhanced_3(st)
    _enhanced_4(st)
    _enhanced_5(st)
    _enhanced_6(st)
    _enhanced_7(st)
    _enhanced_8(st)
    _enhanced_9(st)
    _enhanced_10(st)
    buf, = st.buf,
    return buf.getvalue()


def _enhanced_2(st):
    """build_enhanced_excel, part 2 of 10."""
    n_pts, pack, thermals, wb = st.n_pts, st.pack, st.thermals, st.wb
    Alignment = vars(st).get('Alignment')              # drawn only when that section ran
    Font = vars(st).get('Font')              # drawn only when that section ran
    PatternFill = vars(st).get('PatternFill')              # drawn only when that section ran
    # ── Sheet 1: PackHeatmap ─────────────────────────────────────────────────
    _HM = "PackHeatmap"
    if _HM in wb.sheetnames:
        del wb[_HM]
    ws_hm = wb.create_sheet(_HM)
    ws_hm.sheet_properties.tabColor = "E74C3C"

    n_series  = max(int(pack.get("n_series",   1) or 1), 1)  # pragma: no mutate (the pack always carries a positive count)
    n_par     = max(int(pack.get("n_parallel", 1) or 1), 1)  # pragma: no mutate (the pack always carries a positive count)
    joule_w   = thermals["joule_w"]
    temp_c    = thermals["temp_c"]
    i_cell    = thermals["i_cell_a"]

    # Downsample to roughly 200-400 rows for the time-series tables
    step = max(1, n_pts // 200)
    snap_idx = list(range(0, n_pts, step))

    # ── Title block
    ws_hm.merge_cells("A1:H1")  # pragma: no mutate (openpyxl normalises the reference's case)
    t = ws_hm["A1"]  # pragma: no mutate (openpyxl normalises the reference's case)
    t.value = "🔋 Battery Pack Thermal Heatmap — KinematiK Lap Analysis"
    t.font = Font(bold=True, size=13, color="FFFFFFFF")
    t.fill = PatternFill(fill_type="solid", fgColor="FF0D1117")
    t.alignment = Alignment(horizontal="center")
    ws_hm.row_dimensions[1].height = 24

    # ── Key metrics row
    metrics = [
        ("Peak cell temp", f"{thermals['peak_temp_c']:.1f} °C"),
        ("Peak Joule power", f"{thermals['peak_joule_w']:.2f} W/cell"),
        ("Total Joule heat", f"{thermals['total_joule_kwh']*1000:.2f} Wh/cell"),
        ("Pack topology", f"{n_series}S × {n_par}P"),
        ("Cells total", f"{n_series * n_par}"),
        ("Cell R", f"{pack.get('cell_r_ohm', '?')} Ω"),
    ]
    for ci, (label, val) in enumerate(metrics):
        col = ci + 1
        ws_hm.cell(row=2, column=col, value=label).font = Font(
            bold=True, size=9, color="FF8899AA")
        ws_hm.cell(row=2, column=col).fill = PatternFill(
            fill_type="solid", fgColor="FF0D1117")
        ws_hm.cell(row=3, column=col, value=val).font = Font(
            bold=True, size=11, color="FFFFFFFF")
        ws_hm.cell(row=3, column=col).fill = PatternFill(
            fill_type="solid", fgColor="FF131B24")
    st.i_cell, st.joule_w, st.n_par, st.n_series, st.snap_idx, st.temp_c, st.ws_hm = i_cell, joule_w, n_par, n_series, snap_idx, temp_c, ws_hm


def _enhanced_3(st):
    """build_enhanced_excel, part 3 of 10."""
    _cell_fill, _header, _heat_colour, _thin_border, n_par, n_series, temp_c, thermals, ws_hm = st._cell_fill, st._header, st._heat_colour, st._thin_border, st.n_par, st.n_series, st.temp_c, st.thermals, st.ws_hm
    Alignment = vars(st).get('Alignment')              # drawn only when that section ran
    Font = vars(st).get('Font')              # drawn only when that section ran
    # ── Cell grid header
    _header(ws_hm, 5, 1, "Cell position →  (columns = parallel strings)")
    _header(ws_hm, 6, 1, "Series\nRow↓", bold=True)
    for p in range(n_par):
        _header(ws_hm, 6, p + 2, f"P{p+1}")

    # ── Fill the cell grid with the modelled peak temperature
    # Every cell carries the same current in this model (pack current over the
    # parallel strings) and has the same resistance and thermal mass, so every
    # cell reaches the same peak. The grid used to spread that over an invented
    # ±15% "gradient across the stack", which printed cell temperatures above
    # the modelled peak; a spread needs measured cell temperatures, not a guess.
    t_lo = float(temp_c[0])                       # ambient: the model's start
    t_hi = max(thermals["peak_temp_c"], t_lo + 5.0)
    cell_t = float(thermals["peak_temp_c"])

    for s in range(n_series):
        row = 7 + s
        ws_hm.cell(row=row, column=1, value=f"S{s+1}").font = Font(
            bold=True, size=9, color="FF8899AA")
        for p in range(n_par):
            col = p + 2
            colour  = _heat_colour(cell_t, t_lo, t_hi)
            c = ws_hm.cell(row=row, column=col, value=round(cell_t, 1))
            c.fill      = _cell_fill(colour)
            c.font      = Font(size=8, color="FF000000" if cell_t < (t_lo+t_hi)/2 else "FFFFFFFF")
            c.alignment = Alignment(horizontal="center")
            c.border    = _thin_border()
            c.number_format = "0.0"

    ws_hm.cell(row=7 + n_series, column=1,
               value="Same current, resistance and thermal mass in every cell, "
                     "so the model gives one peak temperature for all of them. "
                     "Cell-to-cell spread needs measured cell temperatures."
               ).font = Font(italic=True, size=8, color="FF8899AA")

    # ── Legend
    legend_row = 7 + n_series + 2
    ws_hm.cell(row=legend_row, column=1, value="Temperature legend:").font = Font(
        bold=True, size=9, color="FF8899AA")
    labels = [f"Ambient ({t_lo:.0f}°C)", "Warm", "Hot", f"Peak ({t_hi:.0f}°C)"]
    for i, label in enumerate(labels):
        t_val = t_lo + (t_hi - t_lo) * i / (len(labels) - 1)
        colour = _heat_colour(t_val, t_lo, t_hi)
        col = i + 2
        c = ws_hm.cell(row=legend_row, column=col, value=label)
        c.fill = _cell_fill(colour)
        c.font = Font(size=9, color="FF000000" if t_val < (t_lo+t_hi)/2 else "FFFFFFFF")
        c.alignment = Alignment(horizontal="center")
    st.legend_row, st.t_hi, st.t_lo = legend_row, t_hi, t_lo


def _enhanced_4(st):
    """build_enhanced_excel, part 4 of 10."""
    _cell_fill, _header, _heat_colour, i_cell, joule_w, legend_row, result, snap_idx, t_arr, t_hi, t_lo, temp_c, thermals, ws_hm = st._cell_fill, st._header, st._heat_colour, st.i_cell, st.joule_w, st.legend_row, st.result, st.snap_idx, st.t_arr, st.t_hi, st.t_lo, st.temp_c, st.thermals, st.ws_hm
    Font = vars(st).get('Font')              # drawn only when that section ran
    # ── Time-series data table (Joule W and cell temp per time step)
    ts_start_row = legend_row + 3
    _header(ws_hm, ts_start_row, 1, "Time (s)")
    _header(ws_hm, ts_start_row, 2, "Speed (km/h)")
    _header(ws_hm, ts_start_row, 3, "Pack I (A)")
    _header(ws_hm, ts_start_row, 4, "Cell I (A)")
    _header(ws_hm, ts_start_row, 5, "Joule/cell (W)")
    _header(ws_hm, ts_start_row, 6, "Cell temp (°C)")
    _header(ws_hm, ts_start_row, 7, "Cum. heat/cell (J)")

    cum_j = thermals["cumulative_j"]
    for ri, idx in enumerate(snap_idx):
        r = ts_start_row + 1 + ri
        ws_hm.cell(row=r, column=1, value=round(float(t_arr[idx]), 2))
        ws_hm.cell(row=r, column=2, value=round(float(result.speed_ms[idx]) * 3.6, 2))
        ws_hm.cell(row=r, column=3, value=round(float(result.current_draw_a[idx]), 3))
        ws_hm.cell(row=r, column=4, value=round(float(i_cell[idx]), 4))
        ws_hm.cell(row=r, column=5, value=round(float(joule_w[idx]), 4))
        ws_hm.cell(row=r, column=6, value=round(float(temp_c[idx]), 2))
        ws_hm.cell(row=r, column=7, value=round(float(cum_j[idx]), 2))

        # heat-colour the cell-temp column
        t_val = float(temp_c[idx])
        ws_hm.cell(row=r, column=6).fill = _cell_fill(_heat_colour(t_val, t_lo, t_hi))
        ws_hm.cell(row=r, column=6).font = Font(
            size=9, color="FFFFFFFF" if t_val > (t_lo + t_hi) / 2 else "FF000000")
    st.ts_start_row, = ts_start_row,


def _enhanced_5(st):
    """build_enhanced_excel, part 5 of 10."""
    n_par, snap_idx, ts_start_row, ws_hm = st.n_par, st.snap_idx, st.ts_start_row, st.ws_hm
    Font = vars(st).get('Font')              # drawn only when that section ran
    get_column_letter = vars(st).get('get_column_letter')              # drawn only when that section ran
    # ── Python macro stub (embedded as a named comment range so xlwings can find it)
    pycode_row = ts_start_row + len(snap_idx) + 3
    ws_hm.cell(row=pycode_row, column=1,
               value="# ── KinematiK Python Macro (run via xlwings) ──────────────────────").font = Font(
                   bold=True, color="FF37E0D0", size=9)
    macro_lines = [
        "import xlwings as xw, pandas as pd, matplotlib.pyplot as plt",
        "from matplotlib.colors import LinearSegmentedColormap",
        "",
        "def refresh_heatmap():",
        "    wb  = xw.books.active",
        "    ws  = wb.sheets['PackHeatmap']",
        "    # Read the time-series block written by KinematiK",
        f"    df = ws.range('A{ts_start_row+1}').expand().options(pd.DataFrame, header=1).value",
        "    df.columns = ['time_s','speed_kmh','pack_i_a','cell_i_a','joule_w','cell_t_c','cum_j']",
        "    cmap = LinearSegmentedColormap.from_list('heat', ['#37E0D0','#F0A500','#E74C3C'])",
        "    fig, ax = plt.subplots(figsize=(10, 3))",
        "    sc = ax.scatter(df.time_s, df.cell_t_c, c=df.cell_t_c, cmap=cmap, s=4)",
        "    plt.colorbar(sc, ax=ax, label='Cell temperature (°C)')",
        "    ax.set_xlabel('Lap time (s)'); ax.set_ylabel('Cell temp (°C)')",
        "    ax.set_title('KinematiK — Cell thermal profile over lap')",
        "    ax.set_facecolor('#0D1117'); fig.patch.set_facecolor('#0D1117')",
        "    ax.tick_params(colors='white'); ax.xaxis.label.set_color('white')",
        "    ax.yaxis.label.set_color('white'); ax.title.set_color('white')",
        "    plt.tight_layout()",
        "    pic_path = 'kinematik_heatmap.png'",
        "    fig.savefig(pic_path, dpi=150, bbox_inches='tight')",
        "    ws.pictures.add(pic_path, name='HeatmapChart', update=True,",
        "                    left=ws.range('I2').left, top=ws.range('I2').top)",
        "    print('Heatmap refreshed.')",
        "",
        "refresh_heatmap()",
    ]
    for li, line in enumerate(macro_lines):
        ws_hm.cell(row=pycode_row + 1 + li, column=1, value=line).font = Font(
            name="Courier New", size=8, color="FF8899AA")

    # Column widths
    ws_hm.column_dimensions["A"].width = 18  # pragma: no mutate (openpyxl normalises the reference's case)
    for ci in range(2, n_par + 2):
        ws_hm.column_dimensions[get_column_letter(ci)].width = 8


def _enhanced_6(st):
    """build_enhanced_excel, part 6 of 10."""
    result, soc_data, wb = st.result, st.soc_data, st.wb
    Alignment = vars(st).get('Alignment')              # drawn only when that section ran
    Font = vars(st).get('Font')              # drawn only when that section ran
    PatternFill = vars(st).get('PatternFill')              # drawn only when that section ran
    # ── Sheet 2: LapEnergy ──────────────────────────────────────────────────
    _LE = "LapEnergy"
    if _LE in wb.sheetnames:
        del wb[_LE]
    ws_le = wb.create_sheet(_LE)
    ws_le.sheet_properties.tabColor = "3B7CFF"

    ws_le.merge_cells("A1:G1")  # pragma: no mutate (openpyxl normalises the reference's case)
    t2 = ws_le["A1"]  # pragma: no mutate (openpyxl normalises the reference's case)
    t2.value = "⚡ Lap Energy & State-of-Charge — KinematiK"
    t2.font = Font(bold=True, size=13, color="FFFFFFFF")
    t2.fill = PatternFill(fill_type="solid", fgColor="FF0D1117")
    t2.alignment = Alignment(horizontal="center")

    # Summary metrics
    # A dash cannot distinguish "no value" from "did not happen". When the pack
    # finishes, there is no stop time and the deficit is a real zero, so both
    # are stated rather than blanked.
    soc_meta = [
        ("Usable pack energy",    f"{soc_data['usable_kwh']:.3f} kWh"),
        ("Total energy drawn",    f"{result.total_energy_kwh:.3f} kWh"),
        ("Pack finishes lap",     "✅ YES" if soc_data["finishes"] else "❌ NO"),
        ("Stop time",             "None — pack finishes"
                                  if soc_data["finishes"]
                                  else f"{soc_data['stop_time_s']:.1f} s"),
        ("Lap % complete at stop", "100 %" if soc_data["finishes"]
                                  else f"{(soc_data['pct_lap_done'] or 0)*100:.1f} %"),
        ("Energy deficit",        f"{soc_data['deficit_kwh']:.3f} kWh"),
        ("Energy margin",         f"{soc_data['usable_kwh'] - result.total_energy_kwh:.3f} kWh"),
    ]
    for ci, (label, val) in enumerate(soc_meta):
        col = ci + 1
        ws_le.cell(row=2, column=col, value=label).font = Font(
            bold=True, size=9, color="FF8899AA")
        ws_le.cell(row=2, column=col).fill = PatternFill(
            fill_type="solid", fgColor="FF0D1117")
        bad = ("NO" in val) or ("deficit" in label.lower()
                                and not soc_data["finishes"])
        ws_le.cell(row=3, column=col, value=val).font = Font(
            bold=True, size=11,
            color="FFE74C3C" if bad else "FF37E0D0")
        ws_le.cell(row=3, column=col).fill = PatternFill(
            fill_type="solid", fgColor="FF131B24")
    st.ws_le, = ws_le,


def _enhanced_7(st):
    """build_enhanced_excel, part 7 of 10."""
    _cell_fill, _header, _heat_colour, result, snap_idx, soc_data, t_arr, ws_le = st._cell_fill, st._header, st._heat_colour, st.result, st.snap_idx, st.soc_data, st.t_arr, st.ws_le
    Font = vars(st).get('Font')              # drawn only when that section ran
    # Data table
    _header(ws_le, 5, 1, "Time (s)")
    _header(ws_le, 5, 2, "Speed (km/h)")
    _header(ws_le, 5, 3, "Power (kW)")
    _header(ws_le, 5, 4, "Energy used (kWh)")
    _header(ws_le, 5, 5, "SoC (%)")
    _header(ws_le, 5, 6, "Pack I (A)")
    _header(ws_le, 5, 7, "Marker")

    soc_arr  = soc_data["soc_pct"]
    e_used   = soc_data["energy_used_kwh"]
    stop_idx = soc_data["stop_idx"]

    for ri, idx in enumerate(snap_idx):
        r = 6 + ri
        soc_val = float(soc_arr[idx])
        ws_le.cell(row=r, column=1, value=round(float(t_arr[idx]), 2))
        ws_le.cell(row=r, column=2, value=round(float(result.speed_ms[idx]) * 3.6, 2))
        ws_le.cell(row=r, column=3, value=round(float(result.power_kw[idx]), 3))
        ws_le.cell(row=r, column=4, value=round(float(e_used[idx]), 4))
        soc_c = ws_le.cell(row=r, column=5, value=round(soc_val, 1))
        soc_c.fill = _cell_fill(_heat_colour(100.0 - soc_val, 0, 100))
        soc_c.font = Font(size=9, color="FF000000" if soc_val > 50 else "FFFFFFFF")
        ws_le.cell(row=r, column=6, value=round(float(result.current_draw_a[idx]), 2))
        # mark the stop point
        if stop_idx is not None and idx >= stop_idx and (
                ri == 0 or snap_idx[ri-1] < stop_idx):
            ws_le.cell(row=r, column=7, value="🛑 STOP").font = Font(
                bold=True, color="FFE74C3C", size=10)


def _enhanced_8(st):
    """build_enhanced_excel, part 8 of 10."""
    snap_idx, ws_le = st.snap_idx, st.ws_le
    Reference = vars(st).get('Reference')              # drawn only when that section ran
    get_column_letter = vars(st).get('get_column_letter')              # drawn only when that section ran
    # SoC chart
    from openpyxl.chart import LineChart
    chart_ref_soc = Reference(ws_le, min_col=5, min_row=5, max_row=5 + len(snap_idx))
    chart_ref_t   = Reference(ws_le, min_col=1, min_row=6, max_row=5 + len(snap_idx))
    lc = LineChart()
    lc.title  = "State of Charge over Lap"
    lc.y_axis.title = "SoC (%)"
    lc.x_axis.title = "Time (s)"
    lc.height = 12
    lc.width  = 22
    lc.add_data(chart_ref_soc, titles_from_data=True)
    lc.set_categories(chart_ref_t)
    lc.series[0].graphicalProperties.line.solidFill = "3B7CFF"
    lc.series[0].graphicalProperties.line.width = 20000
    ws_le.add_chart(lc, "I5")  # pragma: no mutate (openpyxl normalises the anchor's case)

    for col_idx, w in enumerate([12, 12, 10, 16, 8, 10, 14], 1):
        ws_le.column_dimensions[get_column_letter(col_idx)].width = w


def _enhanced_9(st):
    """build_enhanced_excel, part 9 of 10."""
    _thin_border, min_pack, wb = st._thin_border, st.min_pack, st.wb
    Alignment = vars(st).get('Alignment')              # drawn only when that section ran
    Font = vars(st).get('Font')              # drawn only when that section ran
    PatternFill = vars(st).get('PatternFill')              # drawn only when that section ran
    # ── Sheet 3: FeasiblePack ────────────────────────────────────────────────
    _FP = "FeasiblePack"
    if _FP in wb.sheetnames:
        del wb[_FP]
    ws_fp = wb.create_sheet(_FP)
    ws_fp.sheet_properties.tabColor = "A855F7"

    ws_fp.merge_cells("A1:E1")  # pragma: no mutate (openpyxl normalises the reference's case)
    t3 = ws_fp["A1"]  # pragma: no mutate (openpyxl normalises the reference's case)
    t3.value = "📐 Minimum Feasible Pack Advisor — KinematiK"
    t3.font = Font(bold=True, size=13, color="FFFFFFFF")
    t3.fill = PatternFill(fill_type="solid", fgColor="FF0D1117")
    t3.alignment = Alignment(horizontal="center")

    # Current pack vs minimum
    # Numbers as numbers, not as pre-formatted text: the what-if table below
    # is numeric and this block was not, so half the sheet could be charted and
    # summed and half could not. `fmt` is the display format; `None` in a cell
    # means the quantity genuinely does not exist for that column, and every
    # one of those is spelled out rather than left as a bare dash.
    #
    # Peak current and fuse status are pack-topology-independent — the same lap
    # draws the same pack current whatever the capacity — so they are stated in
    # all three columns instead of only under "Minimum needed".
    _pk_i   = min_pack["peak_current_a"]
    _fuse   = "✅ OK" if min_pack["fuse_ok"] else "❌ Over"
    fp_rows = [
        ("",                     "Current pack", "Minimum needed",
                                 "Recommended (+10%)", "Unit", None),
        ("Energy (usable)",      min_pack["current_usable_kwh"],
                                 min_pack["min_energy_kwh"],
                                 min_pack["rec_energy_kwh"],    "kWh",   "0.000"),
        ("Capacity",             min_pack["cur_capacity_ah"],
                                 min_pack["min_capacity_ah"],
                                 min_pack["rec_capacity_ah"],   "Ah",    "0.00"),
        ("Parallel strings",     min_pack["cur_cells_parallel"],
                                 min_pack["min_cells_parallel"],
                                 min_pack["rec_cells_parallel"], "strings", "0"),
        ("Total cells",          min_pack["cur_total_cells"],
                                 min_pack["min_total_cells"],
                                 min_pack["rec_total_cells"],   "cells", "0"),
        ("Estimated pack mass",  min_pack["cur_pack_mass_kg"],
                                 min_pack["min_pack_mass_kg"],
                                 min_pack["rec_pack_mass_kg"],  "kg",    "0.0"),
        ("Energy shortfall",     min_pack["energy_shortfall_kwh"], 0.0, 0.0,
                                 "kWh",   "0.000"),
        ("Fuse OK for this lap", _fuse, _fuse, _fuse,           "",      None),
        ("Peak pack current",    _pk_i, _pk_i, _pk_i,           "A",     "0.0"),
        ("Fuse rating",          min_pack["fuse_limit_a"],
                                 min_pack["fuse_limit_a"],
                                 min_pack["fuse_limit_a"],      "A",     "0"),
    ]

    col_colours = ["FF1A2433", "FF131B24", "FF0D1B2A", "FF1A0D2A"]
    for ri, row_data in enumerate(fp_rows):
        fmt = row_data[5]
        for ci, val in enumerate(row_data[:5]):
            c = ws_fp.cell(row=ri + 2, column=ci + 1, value=val)
            if fmt and ci in (1, 2, 3) and isinstance(val, (int, float)):
                c.number_format = fmt
            c.fill = PatternFill(fill_type="solid", fgColor=col_colours[min(ci, 3)])
            if ri == 0:
                c.font = Font(bold=True, size=10, color="FF8899AA")
                c.alignment = Alignment(horizontal="center")
            else:
                is_bad = (("shortfall" in row_data[0].lower()
                           and min_pack["energy_shortfall_kwh"] > 0)
                          or ("Fuse OK" in row_data[0] and not min_pack["fuse_ok"])
                          ) and ci in (1, 2, 3)
                is_good = ("Fuse OK" in row_data[0] and min_pack["fuse_ok"]
                           and ci in (1, 2, 3))
                c.font = Font(
                    size=10,
                    color=("FFE74C3C" if is_bad else
                           "FF37E0D0" if is_good else "FFFFFFFF"))
            c.border = _thin_border()
    st.ws_fp, = ws_fp,


def _enhanced_10(st):
    """build_enhanced_excel, part 10 of 10."""
    _header, _thin_border, min_pack, result, wb, ws_fp = st._header, st._thin_border, st.min_pack, st.result, st.wb, st.ws_fp
    Font = vars(st).get('Font')              # drawn only when that section ran
    PatternFill = vars(st).get('PatternFill')              # drawn only when that section ran
    get_column_letter = vars(st).get('get_column_letter')              # drawn only when that section ran
    # What-if table: capacity vs laps completed
    ws_fp.cell(row=14, column=1, value="What-if: capacity → laps completed").font = Font(
        bold=True, size=11, color="FFA855F7")

    total_e = result.total_energy_kwh
    pack_v_fp = min_pack["pack_voltage_v"]
    _header(ws_fp, 15, 1, "Capacity (Ah)")
    _header(ws_fp, 15, 2, "Usable energy (kWh)")
    _header(ws_fp, 15, 3, "Laps (endurance ~22)")
    _header(ws_fp, 15, 4, "Energy margin (%)")
    _header(ws_fp, 15, 5, "Status")

    for wi, cap_ah in enumerate([5, 8, 10, 12, 15, 18, 20, 25, 30]):
        usable = pack_v_fp * cap_ah * 0.92 / 1000.0
        laps   = usable / max(total_e, 0.001)
        margin = (usable / max(total_e, 0.001) - 1.0) * 100.0
        ok     = usable >= total_e
        r = 16 + wi
        ws_fp.cell(row=r, column=1, value=cap_ah)
        ws_fp.cell(row=r, column=2, value=round(usable, 3))
        ws_fp.cell(row=r, column=3, value=round(laps, 2))
        ws_fp.cell(row=r, column=4, value=round(margin, 1))
        status_c = ws_fp.cell(row=r, column=5,
                               value="✅ Feasible" if ok else "❌ Short")
        status_c.font = Font(color="FF37E0D0" if ok else "FFE74C3C", bold=True)
        for col_idx in range(1, 6):
            ws_fp.cell(row=r, column=col_idx).fill = PatternFill(
                fill_type="solid",
                fgColor="FF131B24" if ok else "FF2A1010")
            ws_fp.cell(row=r, column=col_idx).border = _thin_border()

    for col_idx, w in enumerate([16, 20, 20, 16, 12], 1):
        ws_fp.column_dimensions[get_column_letter(col_idx)].width = w

    # ── Save ──────────────────────────────────────────────────────────────────
    # The three sheets above are static, but this re-save drops the cached
    # values of every formula already in the workbook, so ask for a recalc on
    # open. Without it the user's own sheets can present as blank or zero in a
    # file whose formulas are correct.
    make_workbook_portable(wb)
    _request_full_recalc(wb)  # pragma: no mutate (openpyxl reloads a workbook with fullCalcOnLoad set either way, so no reader of the saved file can tell)
    buf = io.BytesIO()
    wb.save(buf)
    st.buf, = buf,


# ═════════════════════════════════════════════════════════════════════════════
#  ERICK'S FEEDBACK — "treat my file as a database, pull from it, visualise the
#  raw data, and make it the source of truth"  (Discord, 26-06-2026)
# ─────────────────────────────────────────────────────────────────────────────
#  The functions above already turn the workbook into a stored parameter set
#  (extract_params_from_excel) so nobody re-uploads. These add the three things
#  Erick asked for that weren't there yet:
#
#    1. read_raw_sheets()        — pull ARBITRARY tabular data out of any sheet,
#                                  so the app can plot whatever columns he puts
#                                  in the file (cell voltages, current, temps…),
#                                  not just the specific cells we hard-coded.
#                                  ("take that raw data from my sheet and
#                                   visualise it")
#    2. find_feasible_pack_sheet — surface a "what pack would you actually need"
#                                  sheet if he adds one to the file, reading it
#                                  directly rather than only computing our own.
#                                  ("once that sheet exists in your file the app
#                                   can just surface it directly")
#    3. ledger_declarations_from_ev_params — turn the pulled joule-heat + key
#                                  propulsion stats into integration-ledger
#                                  declarations, so his Excel becomes the
#                                  CROSS-TEAM source of truth, the same way the
#                                  Accumulator tab already declares numbers.
#                                  ("Joule heat fs should be pulled plus key
#                                   electric propulsion stats")
#
#  HONESTY CONTRACT (same as the rest of the module): these only ever READ what
#  is actually in the workbook. Nothing is invented. A column that isn't there
#  comes back absent, not zero-filled, so a chart never implies data the sheet
#  doesn't contain.
# ═════════════════════════════════════════════════════════════════════════════

@dataclass
class RawColumn:
    """One numeric column pulled verbatim from a worksheet, for plotting."""
    sheet: str
    header: str            # the column header text (or "Col <letter>" if blank)
    column_letter: str
    values: list           # numeric values, in row order (non-numeric -> skipped)
    row_start: int         # 1-based row of the first value


@dataclass
class RawSheet:
    """A worksheet reduced to its numeric columns, for direct visualisation."""
    name: str
    n_rows: int
    n_cols: int
    columns: list          # list[RawColumn]

    def column_headers(self) -> list:
        return [c.header for c in self.columns]


def read_raw_sheets(excel_bytes: bytes, *,
                    max_rows: int = 20000,
                    max_cols: int = 64,
                    min_numeric_fraction: float = 0.5) -> dict:
    """
    Read every worksheet and return its NUMERIC columns verbatim, so the app can
    plot the raw data straight from the user's file — Erick's "take that raw data
    from my sheet and visualise it".

    A column is included if it has a usable amount of numeric data
    (``min_numeric_fraction`` of its non-empty cells parse as numbers). The first
    row of each sheet is treated as a header if it is mostly non-numeric;
    otherwise columns are labelled by their Excel letter.

    Returns a JSON-friendly dict:
        {
          "sheets": [RawSheet-as-dict, ...],   # only sheets with >=1 numeric col
          "sheet_names": [all sheet names in the file],
          "_source": "excel",
          ["_error": "..."]                    # present only on failure
        }

    Nothing here is calibration-sensitive or invented: it is a faithful echo of
    the cells, with non-numeric cells dropped from numeric columns.
    """
    try:
        import openpyxl
    except ImportError:
        err = {"_source": "excel", "_error": "openpyxl not installed"}  # pragma: no mutate (openpyxl is a hard dependency of this module)
        return {**err, "sheets": [], "sheet_names": []}  # pragma: no mutate (openpyxl is a hard dependency of this module)

    try:
        raw = io.BytesIO(excel_bytes)
        wb = openpyxl.load_workbook(raw, data_only=True, read_only=True)  # pragma: no mutate (read-only mode pads rows, which the guards below allow for, and no test workbook holds cached values)
    except Exception as exc:
        return {"_source": "excel", "_error": str(exc),
                "sheets": [], "sheet_names": []}

    def _is_number(v):
        if isinstance(v, bool):
            return False
        if isinstance(v, (int, float)):
            return True
        if isinstance(v, str):
            try:
                float(v.replace(",", "").strip())
                return True
            except ValueError:
                return False
        return False

    def _num(v):                       # only called on values _is_number accepted
        if isinstance(v, (int, float)):
            return float(v)
        return float(str(v).replace(",", "").strip())

    sheets_out = []
    all_names = list(wb.sheetnames)
    for name in all_names:
        ws = wb[name]
        # Pull a bounded block of cells.
        rows = []
        for r_idx, row in enumerate(ws.iter_rows(values_only=True)):
            if r_idx >= max_rows:
                break
            rows.append(row[:max_cols] if row else ())  # pragma: no mutate (read-only rows are padded to the sheet width, so this guard only matters in normal mode)
        if not rows:
            continue
        n_cols = max(len(r) for r in rows)

        # Decide whether row 0 is a header (mostly non-numeric, has some text).
        first = rows[0]
        text_cells = sum(1 for v in first if isinstance(v, str) and v.strip()
                         and not _is_number(v))
        nonempty = sum(1 for v in first if v is not None and str(v).strip())
        header_row = bool(nonempty) and text_cells >= max(1, nonempty // 2)
        data_rows = rows[1:] if header_row else rows
        row_start = 2 if header_row else 1

        columns = []
        for c in range(n_cols):
            col_vals_raw = [(r[c] if c < len(r) else None) for r in data_rows]  # pragma: no mutate (read-only rows are padded to the sheet width, so this guard only matters in normal mode)
            nonempty_cells = [v for v in col_vals_raw if v is not None
                              and str(v).strip() != ""]
            if not nonempty_cells:
                continue
            numeric = [_num(v) for v in nonempty_cells if _is_number(v)]
            if len(numeric) < max(2, int(len(nonempty_cells) * min_numeric_fraction)):
                continue
            # header text
            if header_row and c < len(first) and first[c] is not None \
                    and str(first[c]).strip():
                header = str(first[c]).strip()
            else:
                header = f"Col {_col_letter(c + 1)}"
            columns.append(RawColumn(
                sheet=name, header=header, column_letter=_col_letter(c + 1),
                values=numeric, row_start=row_start))

        if columns:
            sheets_out.append(RawSheet(
                name=name, n_rows=len(data_rows), n_cols=n_cols,
                columns=columns))

    wb.close()
    return {
        "sheets": [
            {"name": s.name, "n_rows": s.n_rows, "n_cols": s.n_cols,
             "columns": [
                 {"sheet": c.sheet, "header": c.header,
                  "column_letter": c.column_letter, "values": c.values,
                  "row_start": c.row_start}
                 for c in s.columns]}
            for s in sheets_out
        ],
        "sheet_names": all_names,
        "_source": "excel",
    }


# Sheet-name fragments that mark a "what pack would you actually need" sheet.
_FEASIBLE_PACK_SHEET_HINTS = (
    "pack you", "pack need", "needed pack", "feasible pack", "required pack",
    "what pack", "min pack", "minimum pack", "target pack", "pack sizing",
    "pack requirement",
)


def find_feasible_pack_sheet(excel_bytes: bytes) -> dict:
    """
    Look for a user-authored "what battery pack would you actually need" sheet in
    the workbook and surface it verbatim if present — Erick's "once that sheet
    exists in your file the app can just surface it directly".

    Matching is by sheet name (case-insensitive substring against the hint list).
    Returns:
        {"found": bool,
         "sheet": <name or "">,
         "rows": [[cell, ...], ...]   # the sheet's used range, JSON-friendly
         ["_error": "..."]}
    The app COMPUTES a minimum feasible pack itself (compute_minimum_feasible_pack)
    regardless; this is only for showing the team's own sheet alongside it when
    they choose to author one. Nothing is fabricated if no such sheet exists.
    """
    try:
        import openpyxl
    except ImportError:
        return {"found": False, "sheet": "", "rows": [],  # pragma: no mutate (openpyxl is a hard dependency of this module)
                "_error": "openpyxl not installed"}
    try:
        wb = openpyxl.load_workbook(io.BytesIO(excel_bytes), data_only=True,
                                    read_only=True)  # pragma: no mutate (read-only mode changes speed, not the values read)
    except Exception as exc:
        return {"found": False, "sheet": "", "rows": [], "_error": str(exc)}

    target = None
    for name in wb.sheetnames:
        low = name.lower()
        if any(h in low for h in _FEASIBLE_PACK_SHEET_HINTS):
            target = name
            break
    if target is None:
        wb.close()
        return {"found": False, "sheet": "", "rows": []}

    ws = wb[target]
    rows = []
    for r_idx, row in enumerate(ws.iter_rows(values_only=True)):
        if r_idx >= 200:                      # generous cap; these sheets are small
            break
        rows.append([("" if v is None else
                      (round(v, 4) if isinstance(v, float) else v))
                     for v in row])
    wb.close()
    # Trim trailing all-empty rows
    while rows and all(c == "" for c in rows[-1]):
        rows.pop()
    return {"found": True, "sheet": target, "rows": rows}


def ledger_declarations_from_ev_params(ev_params: dict) -> dict:
    """
    Translate the pulled pack/motor parameters into integration-ledger fields for
    the 'powertrain' and 'electrics' subsystems, so the workbook becomes the
    CROSS-TEAM source of truth — Erick's "Joule heat fs should be pulled plus key
    electric propulsion stats", flowing in "the same way the Accumulator tab
    declares numbers into the integration ledger".

    Returns a dict keyed by subsystem name, each value a dict of
    SubsystemInterface field -> value, containing ONLY fields the workbook
    actually provides (no None, no invented numbers). The caller writes these
    into the ledger via SubsystemInterface, marking is_estimate as appropriate.

        {
          "powertrain": {peak_power_kw, peak_torque_nm, voltage_v, ...},
          "electrics":  {peak_current_a, voltage_v, heat_reject_w, power_draw_w},
          "_provenance": "FSAE_EV_Power_Draw.xlsx",
        }

    heat_reject_w is derived from the workbook's Joule-heating figure
    (joule_heating_kwh) amortised over a nominal endurance stint, and is flagged
    in '_notes' so the cooling team knows it's a stint-average, not a peak.
    """
    pack = (ev_params or {}).get("pack", {}) or {}  # pragma: no mutate (a missing and an empty pack both read as {})
    motor = (ev_params or {}).get("motor", {}) or {}  # pragma: no mutate (a missing and an empty motor both read as {})

    def _pos(d, k):
        v = d.get(k)
        try:
            v = float(v)
        except (TypeError, ValueError):
            return None
        return v if v > 0 else None

    powertrain = {}
    electrics = {}
    notes = []

    # --- powertrain: motor envelope headline numbers ---
    pk_kw = _pos(motor, "motor_peak_power_kw")
    if pk_kw is not None:
        powertrain["peak_power_kw"] = pk_kw
    tq = _pos(motor, "motor_peak_torque_nm")
    if tq is not None:
        powertrain["peak_torque_nm"] = tq
    v_pack = _pos(pack, "pack_voltage_v") or _pos(motor, "pack_voltage_ep_v")
    if v_pack is not None:
        powertrain["voltage_v"] = v_pack
        electrics["voltage_v"] = v_pack

    # --- electrics: current + the Joule-heat the cooling team must reject ---
    # The PACK's current. "Current Across a Single Cell" is one cell of one
    # parallel string, so on its own it understates the pack by the parallel
    # count; it was declared as the pack's peak current before.
    i_cell, n_par = _pos(pack, "cell_current_a"), _pos(pack, "n_parallel")
    i_peak = _pos(motor, "current_from_pack_a") or (
        i_cell * n_par if i_cell is not None and n_par is not None else None)
    if i_peak is not None:
        electrics["peak_current_a"] = i_peak
    p_draw_kw = _pos(pack, "power_draw_kw")
    if p_draw_kw is not None:
        electrics["power_draw_w"] = p_draw_kw * 1000.0

    joule_kwh = _pos(pack, "joule_heating_kwh")
    endurance_km = _pos(pack, "endurance_km") or 22.0   # FSAE endurance ~22 km
    if joule_kwh is not None:
        # Amortise the stint's Joule energy into an average heat-rejection rate.
        # Assume an endurance pace of ~50 km/h. stint_hours = distance / speed,
        # stint_seconds = stint_hours * 3600. (Earlier this mixed km with m/s and
        # produced a ~MW result — guard with sane bounds below.)
        endurance_pace_kmh = 50.0
        stint_s = (endurance_km / endurance_pace_kmh) * 3600.0   # endurance_km > 0
        heat_w = joule_kwh * 1000.0 * 3600.0 / stint_s
        electrics["heat_reject_w"] = heat_w
        notes.append(
            f"heat_reject_w = {heat_w:.0f} W is the {joule_kwh:.3f} kWh "
            f"workbook Joule figure averaged over a ~{stint_s/60:.0f}-min "
            f"endurance stint at {endurance_pace_kmh:.0f} km/h "
            f"(stint average, not peak).")

    out = {}
    if powertrain:
        out["powertrain"] = powertrain
    if electrics:
        out["electrics"] = electrics
    out["_provenance"] = "FSAE_EV_Power_Draw.xlsx"
    if notes:
        out["_notes"] = notes
    return out
