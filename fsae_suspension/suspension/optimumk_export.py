# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""Read an OptimumK suspension export (.xlsx or .csv): the layout OptimumK writes, not a generic point table.

OptimumK puts each block ('Double A-Arm', 'Push Pull', 'U-Bar', ...) under a row naming the point column ('Point
Name') and the two sides ('Left', 'Right'), then a row of X/Y/Z triplets, one per side. It names points its own way
(CHAS_LowFor, UPRI_UppPnt, NSMA_PPAttPnt, ...), states the length unit in a 'User Options' block, gives the wheel as
scalars (half track, offsets, tyre diameter) rather than points, sets the rocker axis by a second point, and says in
an 'Attachment' table which body the pushrod rides on. hardpoint_import calls this module first; a file without the
layout falls through to the generic reader unchanged.
"""
from __future__ import annotations

import math
import re

#: OptimumK point names (side suffix _L/_R dropped) -> KinematiK hardpoint keys.
NAMES = {
    "chas_lowfor": "lower_front_inner", "chas_lowaft": "lower_rear_inner",
    "chas_uppfor": "upper_front_inner", "chas_uppaft": "upper_rear_inner",
    "upri_lowpnt": "lower_outer", "upri_upppnt": "upper_outer",
    "chas_tiepnt": "tie_rod_inner", "upri_tiepnt": "tie_rod_outer",
    "nsma_ppattpnt": "pushrod_outer", "chas_attpnt": "spring_inner",
    "chas_rocpiv": "rocker_pivot", "chas_rocaxi": "rocker_axis_point",
    "rock_rodpnt": "rocker_pushrod", "rock_coipnt": "rocker_spring",
}
_WHEEL_FIELDS = {"half track": "half_track", "longitudinal offset": "x", "lateral offset": "y",
                 "vertical offset": "z", "tire diameter": "tire_d", "tyre diameter": "tire_d"}
_UNITS = {"inch": "in", "in": "in", "millimeter": "mm", "millimetre": "mm", "mm": "mm", "meter": "m", "metre": "m",
          "m": "m"}
_BODIES = {"upperaarm": "upper", "loweraarm": "lower", "upright": "upright"}


def _num(v):
    s = str(v).strip().replace(",", ".")
    try:
        f = float(s)
    except ValueError:
        return None
    return f if math.isfinite(f) else None


def _text(cells) -> list:
    return [str(c).strip() for c in cells]


def _sides(cells) -> list:
    """[(side, column)] when a row names both a Left and a Right column."""
    found = [(t.lower(), i) for i, t in enumerate(_text(cells)) if t.lower() in ("left", "right")]
    return found if {s for s, _ in found} == {"left", "right"} else []


def _triplets(cells) -> list:
    t = [x.upper() for x in _text(cells)]
    return [i for i in range(len(t) - 2) if t[i:i + 3] == ["X", "Y", "Z"]]


def _axle(sheet) -> str:
    s = str(sheet).lower()
    return "front " if "front" in s else "rear " if "rear" in s else ""


def is_export(rows) -> bool:
    """True when the rows hold an OptimumK side-by-side point block: a Point Name / Left / Right row above a row of
    two X/Y/Z triplets."""
    prev = None
    for _sheet, row in rows:
        cells = ["" if c is None else c for c in row]
        if prev is not None and len(_triplets(cells)) >= 2 and _sides(prev) \
                and any(t.lower() == "point name" for t in _text(prev)):
            return True
        if any(str(c).strip() for c in cells):
            prev = cells
    return False


def parse_rows(rows, make_point) -> tuple[list, str | None]:
    """Points (built by make_point(name, x, y, z, sheet, row)) and the declared length unit from OptimumK rows.
    Names carry the axle (from the sheet title) and the side, e.g. 'CHAS_LowFor front right', so the generic corner
    tagging reads them; each side's wheel centre and contact patch are added from the Wheels block."""
    points, unit = [], None
    by_sheet: dict = {}
    prev, sides, name_ix, labels = [], [], None, []
    cur = object()
    for rix, (sheet, row) in enumerate(rows):
        cells = ["" if c is None else c for c in row]
        if sheet != cur:
            cur, prev, sides, labels = sheet, [], [], []
            by_sheet.setdefault(sheet, {"wheel": {}, "pts": []})
        txt = [t.lower() for t in _text(cells)]
        if not any(txt):
            sides = []
            continue
        if "length" in txt and unit is None:
            after = [t for t in txt[txt.index("length") + 1:] if t]
            unit = _UNITS.get(after[0]) if after else None
        if _sides(cells):
            labels = _sides(cells)
        trip = _triplets(cells)
        if len(trip) >= 2 and labels and "point name" in [t.lower() for t in _text(prev)]:
            name_ix = [t.lower() for t in _text(prev)].index("point name")
            col_side = dict((c, s) for s, c in labels)
            sides = [(col_side.get(i, ""), i) for i in trip]
            prev = cells
            continue
        name = next((t for t in _text(cells) if t and _num(t) is None), "")
        field = _WHEEL_FIELDS.get(name.lower())
        if field and labels:
            for side, c in labels:
                v = _num(cells[c]) if c < len(cells) else None
                if v is not None:
                    by_sheet[sheet]["wheel"][(field, side)] = v
            prev = cells
            continue
        if sides:
            nm = str(cells[name_ix]).strip() if name_ix is not None and name_ix < len(cells) else ""
            got = False
            for side, i in sides:
                xyz = [_num(cells[j]) if j < len(cells) else None for j in (i, i + 1, i + 2)]
                if nm and side and all(v is not None for v in xyz):
                    p = make_point(f"{nm} {_axle(sheet)}{side}", *xyz, sheet, rix)
                    points.append(p)
                    by_sheet[sheet]["pts"].append((side, p))
                    got = True
            if not got:
                sides = []
        prev = cells
    for sheet, d in by_sheet.items():
        points += _wheel_points(sheet, d["wheel"], d["pts"], make_point)
    return points, unit


def _wheel_points(sheet, vals: dict, pts: list, make_point) -> list:
    """Wheel centre and contact patch per side: x the longitudinal offset, |y| the half track plus the lateral offset
    (signed like that side's points), z the tyre radius above the ground, the ground at the vertical offset."""
    out = []
    for side in ("left", "right"):
        if ("half_track", side) not in vals or ("tire_d", side) not in vals:
            continue
        ys = sorted(p.y for s, p in pts if s == side)
        sign = (1.0 if ys[len(ys) // 2] >= 0 else -1.0) if ys else (1.0 if side == "left" else -1.0)
        x = vals.get(("x", side), 0.0)
        y = sign * (vals[("half_track", side)] + vals.get(("y", side), 0.0))
        z0 = vals.get(("z", side), 0.0)
        tag = f"{_axle(sheet)}{side}"
        out.append(make_point(f"Wheel Center {tag}", x, y, z0 + vals[("tire_d", side)] / 2.0, sheet, -1))
        out.append(make_point(f"Contact Patch {tag}", x, y, z0, sheet, -1))
    return out


def key_for(name: str) -> str | None:
    """The KinematiK key for an OptimumK point name ('CHAS_LowFor front right' -> 'lower_front_inner'), or None.
    Names only, unitless."""
    base = re.sub(r"_[lr]$", "", name.strip().split(" ")[0].lower())
    return NAMES.get(base)


def set_rocker_axis(conv: dict, mapped_pts: dict, warnings: list) -> None:
    """Replace the converted rocker-axis point with the axis direction (unit vector, pivot to that point)."""
    if "rocker_axis_point" not in conv:
        return
    pt = conv.pop("rocker_axis_point")
    raw = mapped_pts.pop("rocker_axis_point")
    if "rocker_pivot" not in conv:
        warnings.append("A rocker-axis point came without the rocker pivot: the rocker axis was not set.")
        return
    d = [a - b for a, b in zip(pt, conv["rocker_pivot"])]
    n = math.sqrt(sum(c * c for c in d))
    if n < 1e-9:
        warnings.append("The rocker-axis point sits on the rocker pivot: the rocker axis was not set.")
        return
    conv["rocker_axis"] = [c / n for c in d]
    mapped_pts["rocker_axis"] = raw
    warnings.append("rocker_axis is a direction (unit vector, from the rocker pivot towards the file's second "
                    "rocker-axis point), not a position in mm.")


def settings(rows) -> dict:
    """Editor settings stated outside the point tables: the body the pushrod rides on ('Push Pull' attached to the
    upper or lower A-arm or the upright) -> {"pushrod_attach": "upper" | "lower" | "upright"}. Unitless."""
    for _sheet, row in rows:
        txt = [t.lower() for t in _text(["" if c is None else c for c in row]) if t]
        if "push pull" in txt:
            body = next((_BODIES[t] for t in txt if t in _BODIES), None)
            if body:
                return {"pushrod_attach": body}
    return {}


def settings_from_file(data: bytes, filename: str = "") -> dict:
    """settings() for a file's bytes (.xlsx or .csv); {} when the file cannot be read. Unitless."""
    from .hardpoint_import import _rows_from_csv, _rows_from_xlsx
    name = (filename or "").lower()
    try:
        rows = _rows_from_xlsx(data) if name.endswith((".xlsx", ".xlsm", ".xltx")) else _rows_from_csv(data)
    except ValueError:
        return {}
    return settings(rows)
