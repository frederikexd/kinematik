"""suspension/ev_excel_roundtrip.py end to end against tests/golden: stock-layout workbooks (live, flattened, without
dependents, without a pack sheet, an offset profile) through the round trip, the cell thermals, the state of
charge, the minimum pack, the enhanced workbook and its read-back, each workbook digested sheet by sheet (values and
formulas, rounded). Regenerate with KINEMATIK_REGOLD=1 only after reading the diff."""
import dataclasses
import hashlib
import io
import json
import math
import os
import re
import sys
from pathlib import Path

import numpy as np
import pytest

openpyxl = pytest.importorskip("openpyxl")
from suspension import ev_excel_roundtrip as rt  # noqa: E402
from tests._golden import _same  # noqa: E402

sys.path.insert(0, str(Path(__file__).parent))
from test_ev_excel_roundtrip import _stock  # noqa: E402

GOLD = Path(__file__).parent / "golden" / "ev_excel_roundtrip.json"


def _r(x):
    if dataclasses.is_dataclass(x) and not isinstance(x, type):
        return {f.name: _r(getattr(x, f.name)) for f in dataclasses.fields(x) if f.name != "excel_bytes"}
    if isinstance(x, dict):
        return {str(k): _r(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [_r(v) for v in x]
    if isinstance(x, np.ndarray):
        return _r(x.tolist())
    if isinstance(x, (np.floating, np.integer, np.bool_)):
        return _r(x.item())
    if isinstance(x, float):
        return None if math.isnan(x) else ("inf" if math.isinf(x) else float(f"{x:.9g}"))
    if isinstance(x, bytes):
        return len(x)
    if hasattr(x, "isoformat"):
        return x.isoformat()
    return x


def _book(b):
    """Each sheet's cells (values and formulas, numbers to 9 figures) as a SHA-256, plus its size."""
    if not b:
        return None
    import zipfile
    with zipfile.ZipFile(io.BytesIO(b)) as z:
        art = [[n, sorted(re.findall(r"<(?:c:f|a:t)>([^<]*)<", z.read(n).decode("utf-8", "replace")))]
               for n in sorted(z.namelist()) if n.startswith(("xl/charts/", "xl/drawings/"))]
    out = {"charts": art} if art else {}
    for data_only in (False, True):
        wb = openpyxl.load_workbook(io.BytesIO(b), data_only=data_only)
        for ws in wb.worksheets:
            cells = [[c.coordinate, _r(c.value if not hasattr(c.value, "text") else c.value.text)]
                     for row in ws.iter_rows() for c in row if c.value is not None]
            out[f"{ws.title}|{int(data_only)}"] = [ws.max_row, ws.max_column, *_digest(cells)]
            if not data_only:
                out[f"{ws.title}|style"] = _style(ws)
        if not data_only:
            out["calc"] = [wb.calculation.fullCalcOnLoad, wb.calculation.calcMode]
    return out


def _digest(cells):
    """Text, formulas and layout as a SHA-256; the numbers as their count, absolute sum and a weighted sum, which
    the test compares with a tolerance, so a last-digit round-off on another CPU cannot flip the digest."""
    shape, nums = [], []
    for coord, v in cells:
        if isinstance(v, float):
            nums.append(v)
            shape.append([coord, "#"])
        else:
            shape.append([coord, v])
    return [hashlib.sha256(json.dumps(shape, default=str).encode()).hexdigest()[:20], len(nums),
            math.fsum(abs(x) for x in nums), math.fsum(x * (1 + (i * 37) % 101 / 101) for i, x in enumerate(nums))]


def _rgb(c):
    return None if c is None else [c.type, getattr(c, c.type, None)]


def _style(ws):
    """The sheet's look as a SHA-256: every cell's font, fill, alignment, border and number format, the column
    widths, row heights, merges, panes, tab colour, conditional formats and validations."""
    cells = []
    for row in ws.iter_rows():
        for c in row:
            f, fl, a, b = c.font, c.fill, c.alignment, c.border
            cells.append([c.coordinate, [f.b, f.i, f.sz, f.u, f.name, _rgb(f.color)],
                          [fl.fill_type, _rgb(getattr(fl, "fgColor", None)), _rgb(getattr(fl, "bgColor", None))],
                          [a.horizontal, a.vertical, a.wrap_text, a.indent, a.text_rotation],
                          [[s.style, _rgb(s.color)] for s in (b.left, b.right, b.top, b.bottom)],
                          c.number_format, c.comment.text if c.comment else None, c.hyperlink.target
                          if c.hyperlink else None])
    sheet = [sorted((k, d.width, d.hidden) for k, d in ws.column_dimensions.items()),
             sorted((k, d.height) for k, d in ws.row_dimensions.items() if d.height is not None),
             sorted(str(m) for m in ws.merged_cells.ranges), ws.freeze_panes, _rgb(ws.sheet_properties.tabColor),
             [[str(rng.sqref), [[r.type, r.operator, r.formula, r.priority, repr(r.colorScale), repr(r.dataBar),
                                 repr(r.dxf)] for r in rules]] for rng, rules in ws.conditional_formatting._cf_rules.items()],
             [[str(v.sqref), v.type, v.formula1, v.formula2] for v in ws.data_validations.dataValidation],
             ws.sheet_view.showGridLines, ws.sheet_view.zoomScale, ws.auto_filter.ref, ws.print_title_rows]
    return hashlib.sha256(json.dumps([cells, sheet], default=str).encode()).hexdigest()[:20]


def _lap(n=40, kind="ramp"):
    t = np.arange(n) * 0.5
    if kind == "ramp":
        v = np.concatenate([np.linspace(2.0, 28.0, n // 2), np.linspace(28.0, 6.0, n - n // 2)])
    else:
        v = np.full(n, 18.0)
    return v, t


BOOKS = {"live": dict(), "flat": dict(live=False), "no_dependents": dict(dependents=False),
         "no_pack": dict(pack=False), "offset": dict(svt_first=4, svt_name="Speed Vs Time"),
         "numeric": dict(numeric_ratios=True, pack_name="BatteryPackConfig")}


def _case(name, kw, kind, short=False, **rkw):
    src = _stock(**kw)
    v, t = _lap(kind=kind)
    r = rt.lap_to_excel_roundtrip(v, t, src, lap_time_s=float(t[-1]), top_speed_ms=float(v.max()),
                                  avg_speed_ms=float(v.mean()), **rkw)
    out = {"result": _r(r), "book": _book(r.excel_bytes), "params": _r(rt.extract_params_from_excel(src))}
    if r.ok and len(r.current_draw_a):
        th = rt.compute_cell_thermals(r.current_draw_a, r.time_s, r.pack)
        th2 = rt.compute_cell_thermals(r.current_draw_a, r.time_s, r.pack, ambient_c=40.0, thermal_mass_j_k=60.0,
                                       h_conv_w_m2k=25.0, cell_surface_m2=0.004)
        soc = rt.compute_soc_and_stop(r.power_kw, r.time_s, r.pack, r.motor)
        soc2 = rt.compute_soc_and_stop(r.power_kw * 40.0, r.time_s, r.pack, r.motor, usable_frac=0.5)
        mp = rt.compute_minimum_feasible_pack(r.power_kw, r.time_s, r.current_draw_a, r.pack, r.motor)
        mp2 = rt.compute_minimum_feasible_pack(r.power_kw * 40.0, r.time_s, r.current_draw_a * 40.0, r.pack,
                                               r.motor, usable_frac=0.6, safety_margin=0.3)
        enh = rt.build_enhanced_excel(r, src, th, soc, mp, lap_time_s=float(t[-1]), top_speed_ms=float(v.max()),
                                      avg_speed_ms=float(v.mean()))
        out.update(thermals=_r(th), thermals2=_r(th2), soc=_r(soc), soc2=_r(soc2), minpack=_r(mp),
                   minpack2=_r(mp2), enhanced=_book(enh), raw=_r(rt.read_raw_sheets(enh)),
                   feasible=_r(rt.find_feasible_pack_sheet(enh)),
                   ledger=_r(rt.ledger_declarations_from_ev_params(rt.extract_params_from_excel(enh))))
        if short:       # a pack that runs flat mid-lap, and a lap whose energy lands exactly on a what-if capacity
            soc3 = rt.compute_soc_and_stop(r.power_kw * 300.0, r.time_s, r.pack, r.motor)
            mp3 = rt.compute_minimum_feasible_pack(r.power_kw * 300.0, r.time_s, r.current_draw_a, r.pack, r.motor)
            heavy = dataclasses.replace(r, total_energy_kwh=mp3["pack_voltage_v"] * 10 * 0.92 / 1000.0)
            out["enhanced_short"] = _book(rt.build_enhanced_excel(heavy, src, th2, soc3, mp3, lap_time_s=float(t[-1]),
                                                                  top_speed_ms=float(v.max()),
                                                                  avg_speed_ms=float(v.mean())))
    return out


def _from_db():
    params = rt.extract_params_from_excel(_stock())
    v, t = _lap()
    return _r(rt.lap_to_excel_roundtrip_from_db(v, t, params, lap_time_s=19.5, gear=2))


def _helpers():
    """The small readers and shims on odd input: no workbook, a broken one, one without the feasible-pack sheet,
    ledger declarations from empty, zeroed and partial parameters, a crawl-speed time axis, a speed sheet with a
    text cell, and the electrical-check shim with every option set."""
    from suspension.ev_electrical_check import ElecParams
    from suspension.ev_electrical_check import check_lap_from_speed_csv as direct
    params = rt.extract_params_from_excel(_stock())
    pack, motor = dict(params.get("pack") or {}), dict(params.get("motor") or {})
    led = {"none": None, "empty": {}, "nulls": {"pack": None, "motor": None}, "stock": params,
           "zero_v": {"pack": {**pack, "pack_voltage_v": 0.0}, "motor": {**motor, "pack_voltage_ep_v": 333.0}},
           "endurance": {"pack": {**pack, "endurance_km": 30.0}, "motor": motor},
           "pack_v": {"pack": {**pack, "pack_voltage_v": 410.0}, "motor": {**motor, "pack_voltage_ep_v": 333.0}}}
    wb = openpyxl.Workbook()
    ws = wb.active
    ws.title = "SpeedVsTime"
    for row in (("Time (s)", "Speed"), (0.0, 10.0), (0.5, "n/a"), ("x", 12.0), (1.0, 14.0)):
        ws.append(row)
    buf = io.BytesIO()
    wb.save(buf)
    fp = openpyxl.Workbook()
    fp.active.title = "Notes"
    fs = fp.create_sheet("Minimum Pack (team)")
    for row in (("Cells", 140), ("Ah", 1.234567), ("kWh", "=B1*B2"), (None, None)):
        fs.append(row)
    fbuf = io.BytesIO()
    fp.save(fbuf)
    kw = dict(drivetrain_eff=0.8, vehicle_mass_kg=300.0, drag_cda=1.5, crr=0.03)
    a = rt.check_lap_from_speed_csv([20.0, 40.0, 60.0, 30.0] * 3, list(range(12)), ElecParams(), **kw)
    b = direct([20.0, 40.0, 60.0, 30.0] * 3, list(range(12)), ElecParams(), **kw)
    return {"feasible": [_r(rt.find_feasible_pack_sheet(x)) for x in (b"not a workbook", _stock(), fbuf.getvalue())],
            "ledger": {k: _r(rt.ledger_declarations_from_ev_params(v)) for k, v in led.items()},
            "time_axis": _r(rt.lap_result_to_time_axis(np.array([0.2, 0.4, 1.0, 1.2]), np.array([0.0, 1.0, 2.0, 3.0]))),
            "speed_sheet": _r(rt.load_speed_vs_time_from_bytes(buf.getvalue())),
            "shim": [_r(a) == _r(b), _r(a)],
            **_helpers2(params)}


def _helpers2(params):
    """The pack maths on empty, zeroed and partial packs, the raw-sheet reader on a messy workbook, the parameter
    reader on a broken file and one with no propulsion sheet, the database round trip on short and default input,
    and the formula helpers on nested, quoted and unclosed TAN calls."""
    v, t = _lap()
    cur = v * 9.0
    pw = v * 1.7
    pack = dict(params.get("pack") or {})
    motor = dict(params.get("motor") or {})
    packs = {"empty": {}, "zeros": {k: 0 for k in ("pack_voltage_v", "cell_voltage_v", "cell_capacity_ah",
                                                   "cell_weight_kg", "fuse_max_a", "pack_capacity_ah", "n_parallel",
                                                   "pack_cell_count", "cell_r_ohm", "n_series")},
             "partial": {k: v_ for k, v_ in pack.items() if k not in ("n_series", "n_parallel", "pack_cell_count")},
             "odd": {**pack, "cell_weight_kg": 0.0473, "pack_capacity_ah": 13.337, "fuse_max_a": float(cur.max())},
             "custom": {**pack, "pack_voltage_v": 400.0, "cell_voltage_v": 3.7, "cell_capacity_ah": 3.1,
                        "cell_weight_kg": 0.0473, "fuse_max_a": 120.0, "n_series": 100, "n_parallel": 3,
                        "pack_cell_count": 330, "pack_capacity_ah": 9.3, "cell_r_ohm": 0.02},
             "custom_derived": {"pack_voltage_v": 400.0, "cell_voltage_v": 3.7, "cell_capacity_ah": 3.1,
                                "pack_capacity_ah": 9.3}}
    pm = {k: [_r(rt.compute_minimum_feasible_pack(pw, t, cur, p, motor)),
              _r(rt.compute_cell_thermals(cur, t, p)),
              _r(rt.compute_soc_and_stop(pw * 300.0, t, p, motor))] for k, p in packs.items()}
    raw = openpyxl.Workbook()
    raw.active.title = "Empty"
    d = raw.create_sheet("Data")
    for row in (("Speed", "  ", None, "Volts"), (1, "1,234", True, 400, 7), (2, "x", None, "401.5", 8),
                (), (3, " 2 ", None, 402, 9), (4,)):
        d.append(row)
    n = raw.create_sheet("Numbers")
    for row in ((1.0, 2.0), (3.0, 4.0), ("a", 5.0)):
        n.append(row)
    for title, rows in (("Blanks", ((1,), (2,), ("  ",), ("  ",), ("  ",), ("  ",))),
                        ("Mostly numbers", (("a", 1, 2, 3, 4), (5, 6, 7, 8, 9), (1, 1, 1, 1, 1))),
                        ("Spaced head", (("a", "  ", "  ", "  ", 1), (1, 2, 3, 4, 5), (6, 7, 8, 9, 10))),
                        ("Flags", ((True, 1.0), (False, 2.0), (3.0, 3.0), (4.0, 4.0)))):
        extra = raw.create_sheet(title)
        for row in rows:
            extra.append(row)
    m = raw.create_sheet("Mixed head")
    for row in (("t", 1, 2), (0.0, 3, 4), (1.0, 5, 6)):
        m.append(row)
    rb = io.BytesIO()
    raw.save(rb)
    nop = openpyxl.load_workbook(io.BytesIO(_stock()))
    for ws in list(nop.worksheets)[1:]:
        if "prop" in ws.title.lower():
            nop.remove(ws)
    nb = io.BytesIO()
    nop.save(nb)
    svt = openpyxl.Workbook().active
    for row in ((0.0, 1.0), (0.5, 2.0)):
        svt.append(row)
    svt2 = openpyxl.Workbook().active
    for row in (("t", "v"), (True, 1.0), (0.5, False), ("x", 2.0), (1.0, 3.0)):
        svt2.append(row)
    no_gears = {k: v_ for k, v_ in params.items() if k != "gear_ratios"}
    return {"packs": pm,
            "raw": [_r(rt.read_raw_sheets(rb.getvalue())), _r(rt.read_raw_sheets(rb.getvalue(), max_rows=3, max_cols=2)),
                    _r(rt.read_raw_sheets(b"not a workbook"))],
            "params_bad": _r(rt.extract_params_from_excel(b"not a workbook")),
            "params_noprop": _r(rt.extract_params_from_excel(nb.getvalue())),
            "from_db": [_r(rt.lap_to_excel_roundtrip_from_db(v[:k], t[:k], params)) for k in (1, 2)]
            + [_r(rt.lap_to_excel_roundtrip_from_db(v, t, no_gears))],
            "svt_rows": [rt._svt_first_data_row(svt), rt._svt_first_data_row(svt2), rt._svt_first_data_row(None, 7)],
            "tan": [rt._wrap_tan_in_radians(s) for s in ("=TAN(A1)+tan(B2*(1+2))", '=TAN("a,b")&TAN(C3', "=SIN(A1)",
                                                         "TAN(A1)")],
            "split": [rt._split_args(s, i) for s, i in (('f(a,"b,c",(d,e))', 2), ("g(a,b", 2), ('h("(",x)', 2))]}


def _edit(kind):
    """The stock workbook with the corrections' inputs moved off their happy path. 1: gear cells in every allowed
    number format and a date-formatted cell past the gear block, the pack labels reordered and correctly spelled,
    lower-case MIN/MAX/SUM in ThermalLoad with a unit label without brackets, and a formula left below the EMF
    block. 2: a ThermalLoad sum over the wrong rows, a numeric BearingBlowOut column with a short range, and EMF
    columns of which only the second needs the rewrite while the pack has no voltage row."""
    wb = openpyxl.load_workbook(io.BytesIO(_stock()))
    ep, tl, bb, em, pk = (wb[n] for n in ("ElecPropulsion", "ThermalLoad", "BearingBlowOut", "EMFs",
                                         "Battery Pack Calcs"))
    if kind == 1:
        for col, fmt in zip("HIJKLM", ("0", "0.00", "0.000", "0.0000", "General", "mm:ss")):
            ep[f"{col}1"].number_format = fmt
        ep["W1"] = 0.5
        ep["W1"].number_format = "mm:ss"
        for a, b in ((1, 3), (12, 17)):
            ra, rb = (pk.cell(a, 1).value, pk.cell(a, 2).value), (pk.cell(b, 1).value, pk.cell(b, 2).value)
            pk.cell(a, 1, rb[0]); pk.cell(a, 2, rb[1]); pk.cell(b, 1, ra[0]); pk.cell(b, 2, ra[1])
        pk["A2"] = "Parallel Battery Count"
        tl["B4"] = tl["B4"].value.replace("MIN(", "min(")
        tl["B5"] = tl["B5"].value.replace("MAX(", "max(")
        tl["E1"] = "Joule Heat kW"
        tl["B6"] = "=sum(F1:F40)"
        em["B60"] = "=1+1"
    elif kind == 3:
        for col, val in zip("HIJ", ("abc", "=1/0", 0)):
            ep[f"{col}1"] = val
        svt = wb["SpeedVsTime"]
        last = svt.max_row
        for i in range(3):
            svt.cell(last + 1 + i, 1, 100.0 + i)
            svt.cell(last + 1 + i, 2, 5.0)
        pk.insert_rows(4)
        pk["A4"] = "Spare label"
        pk["C5"] = 99.0
        for r in range(1, pk.max_row + 1):          # values that disagree with the primary inputs
            lab = str(pk.cell(r, 1).value or "")
            if lab.startswith("Battery Pack Nominal Voltage"):
                pk.cell(r, 2, 480.0)
            elif lab.startswith("Battery Pack Cell Count"):
                pk.cell(r, 2, 500)
            elif lab.startswith("Pack Capacity"):
                pk.cell(r, 2, 20.0)
    else:
        tl["B6"] = "=sum(F1:F12)"
        for r in range(1, 41):
            bb.cell(r, 7, float(r))
        bb["B19"] = "=MAX(G1:G2)"
        em["E1"] = em["B1"].value
        em["B1"] = "='Battery Pack Calcs'!B12*2"
        pk["A12"] = "Pack voltage"
    buf = io.BytesIO()
    wb.save(buf)
    return buf.getvalue()


def _helpers3():
    """The round trip on input it refuses or defaults: one speed point, a workbook without a speed sheet or a
    propulsion sheet, every lap figure left at its default; the profile resampler at its edges; and the pack reader
    on a sheet with no labels."""
    v, t = _lap()
    src = _stock()
    only = openpyxl.Workbook()
    only.active.title = "Notes"
    ob = io.BytesIO()
    only.save(ob)
    svt_only = openpyxl.load_workbook(io.BytesIO(src))
    for ws in list(svt_only.worksheets):
        if ws.title != "SpeedVsTime":
            svt_only.remove(ws)
    sb = io.BytesIO()
    svt_only.save(sb)
    plain = openpyxl.Workbook()
    ws = plain.active
    for row in ((50,), (4,), (140,), (3.6,), (4.2,)):
        ws.append(row)
    partial = openpyxl.Workbook().active
    for row in (("Series Battery Count", 140), ("Nominal Battery Voltage (V)", 3.6)):
        partial.append(row)
    warn2 = []
    renamed = openpyxl.load_workbook(io.BytesIO(src))
    for old_name, new_name in (("SpeedVsTime", "Profile"), ("ElecPropulsion", "Drive"),
                               ("Battery Pack Calcs", "Cells")):
        renamed[old_name].title = new_name
    rb = io.BytesIO()
    renamed.save(rb)
    params = rt.extract_params_from_excel(src)
    motor = {**(params.get("motor") or {}), "wheel_diam_in": 16.0, "pack_voltage_ep_v": 450.0, "motor_pf": 0.9,
             "motor_efficiency": 0.93, "motor_peak_torque_nm": 50.0, "motor_max_rpm": 3000.0,
             "motor_peak_power_kw": 10.0}
    pack = {**(params.get("pack") or {}), "fuse_max_a": 75.0}
    nov = {k: v_ for k, v_ in pack.items() if k != "pack_voltage_v"}
    zero = {**(params.get("motor") or {}), "motor_peak_torque_nm": 0, "motor_max_rpm": 0, "motor_peak_power_kw": 0}
    shout = openpyxl.load_workbook(io.BytesIO(src))
    shout["SpeedVsTime"].title = "SPEED VS TIME"
    shout["SPEED VS TIME"]["A1"] = "t"
    shb = io.BytesIO()
    shout.save(shb)
    flat = openpyxl.load_workbook(io.BytesIO(_stock(live=False)))
    for cell, val in (("B6", 0.93), ("B11", 0.9), ("B8", 450.0)):
        flat["ElecPropulsion"][cell] = val
    fb = io.BytesIO()
    flat.save(fb)
    ext = []
    for rows in (((0.0, 1.0), (0.5, 2.0), (1.0, 3.0), (1.5, "x")), (("t", "v"), (0.0, 1.0), (0.5, 2.0), ("y", 4.0)),
                 ((0.0, 1.0),)):
        ws_e = openpyxl.Workbook().active
        for row in rows:
            ws_e.append(row)
        ext.append(list(rt.native_profile_extent(openpyxl.Workbook(), None, ws_e)))
    warn = []
    out = {"zero_limits": _r(rt.lap_to_excel_roundtrip_from_db(v, t, {**params, "motor": zero})),
           "bare_motor": _r(rt.lap_to_excel_roundtrip_from_db(v, t, {**params, "motor": {}})),
           "shouted": _r(rt.lap_to_excel_roundtrip(v, t, shb.getvalue())),
           "flat_motor": (lambda r_: {"result": _r(r_), "book": _book(r_.excel_bytes)})(
               rt.lap_to_excel_roundtrip(v, t, fb.getvalue(), lap_time_s=19.5)),
           "extent_svt": ext,
           "pack_partial": [_r(rt.read_pack_values(partial, warn2)), warn2],
           "renamed": _r(rt.lap_to_excel_roundtrip(v, t, rb.getvalue(), lap_time_s=19.5)),
           "custom_motor": [_r(rt.lap_to_excel_roundtrip_from_db(v, t, {**params, "motor": motor, "pack": p}))
                            for p in (pack, nov)],
           "one_point": _r(rt.lap_to_excel_roundtrip(v[:1], t[:1], src)),
           "no_svt": _r(rt.lap_to_excel_roundtrip(v, t, ob.getvalue())),
           "no_ep": _r(rt.lap_to_excel_roundtrip(v, t, sb.getvalue())),
           "resample": [_r(rt.resample_profile(x, n)) for x, n in (([1.0, 2.0], 0), ([], 3), ([4.0], 2),
                                                                   ([1, 2, 3], 3), ([0.0, 3.0], 4), ([1.0, 2.0], 1))],
           "pack_plain": [_r(rt.read_pack_values(ws, warn)), warn]}
    r = rt.lap_to_excel_roundtrip(v, t, src)
    out["defaults"] = {"result": _r(r), "book": _book(r.excel_bytes)}
    return out


def _edited4():
    """No dependent sheets and three numeric rows past the profile: only ElecPropulsion's own references give the
    extent its formulas are wired to; a motor with its own efficiency, power factor and wheel on a flattened book."""
    wb = openpyxl.load_workbook(io.BytesIO(_stock(dependents=False)))
    svt = wb["SpeedVsTime"]
    last = svt.max_row
    for i in range(3):
        svt.cell(last + 1 + i, 1, 100.0 + i)
        svt.cell(last + 1 + i, 2, 5.0)
    buf = io.BytesIO()
    wb.save(buf)
    v, t = _lap()
    r = rt.lap_to_excel_roundtrip(v, t, buf.getvalue(), lap_time_s=float(t[-1]))
    ep = openpyxl.load_workbook(io.BytesIO(buf.getvalue()))["ElecPropulsion"]
    return {"result": _r(r), "book": _book(r.excel_bytes),
            "extent": rt.native_profile_extent(None, ep, svt)}


def _helpers4():
    """Gear cells read back as times of day, ratios from formulas alone, a two-point lap, lap figures with more
    decimals than the sheet keeps, an enhanced book with every lap figure left out, a lighter air
    density, a fuse at exactly the lap's peak and a pack too small for the lap."""
    import datetime as dt
    v, t = _lap()
    src = _stock()
    params = rt.extract_params_from_excel(src)
    ws_f = openpyxl.load_workbook(io.BytesIO(src))["ElecPropulsion"]
    r = rt.lap_to_excel_roundtrip(v, t, src)
    th = rt.compute_cell_thermals(r.current_draw_a, r.time_s, r.pack)
    soc = rt.compute_soc_and_stop(r.power_kw, r.time_s, r.pack, r.motor)
    mp = rt.compute_minimum_feasible_pack(r.power_kw, r.time_s, r.current_draw_a, r.pack, r.motor)
    base = rt.lap_to_excel_roundtrip_from_db(v, t, params)
    at_peak = {**params, "pack": {**params["pack"], "fuse_max_a": float(base.peak_current_a)}}
    tiny = {**params, "pack": {**params["pack"], "pack_capacity_ah": 0.001}}
    precise = rt.lap_to_excel_roundtrip(v, t, src, lap_time_s=19.53719, top_speed_ms=27.123456,
                                        avg_speed_ms=13.765432)
    thin = rt.lap_to_excel_roundtrip(v, t, src, vehicle={"rho_air": 1.0, "drivetrain_eff": 0.8})
    return {"time_ratios": [_r(rt.gear_ratio_value(x)) for x in (dt.time(2, 24, 0), dt.time(0, 0, 1, 500000),
                                                                dt.time(3, 25, 43), dt.time(0, 1, 0))],
            "formula_only": _r(rt.read_gear_ratios(None, ws_f, [])),
            "two_points": _r(rt.lap_to_excel_roundtrip(v[:2], t[:2], src)),
            "precise": {"result": _r(precise), "book": _book(precise.excel_bytes)},
            "thin_air": {"result": _r(thin), "book": _book(thin.excel_bytes)},
            "enhanced_defaults": _book(rt.build_enhanced_excel(r, src, th, soc, mp)),
            "fuse_at_peak": _r(rt.lap_to_excel_roundtrip_from_db(v, t, at_peak)),
            "tiny_pack": _r(rt.lap_to_excel_roundtrip_from_db(v, t, tiny)),
            "gear_selector": [rt.selected_gear(_thermal(x)) for x in ("=1/1", "=1/15", "=1/16", "=1/0", 0.125, None)],
            "flat_motor_raw": (lambda r_: {"result": _r(r_), "book": _book(r_.excel_bytes)})(
                rt.lap_to_excel_roundtrip(v, t, _flat_motor(), correct_workbook=False))}


def _thermal(b2):
    wb = openpyxl.Workbook()
    wb.active.title = "ThermalLoad"
    wb.active["B2"] = b2
    return wb


def _flat_motor():
    """A flattened stock workbook with its own motor efficiency, power factor and pack voltage."""
    flat = openpyxl.load_workbook(io.BytesIO(_stock(live=False)))
    for cell, val in (("B6", 0.93), ("B11", 0.9), ("B8", 450.0)):
        flat["ElecPropulsion"][cell] = val
    fb = io.BytesIO()
    flat.save(fb)
    return fb.getvalue()


def _edited(kind):
    src = _edit(kind)
    v, t = _lap()
    r = rt.lap_to_excel_roundtrip(v, t, src, lap_time_s=float(t[-1]))
    return {"result": _r(r), "book": _book(r.excel_bytes)}


def _cases():
    """case name -> a function computing it (computed one at a time, so a broken case fails before the rest)."""
    out = {name: (lambda name=name, kw=kw: _case(name, kw, "ramp")) for name, kw in BOOKS.items()}
    out["live"] = lambda: _case("live", {}, "ramp", short=True)
    out["edited"] = lambda: _edited(1)
    out["edited2"] = lambda: _edited(2)
    out["edited3"] = lambda: _edited(3)
    out["edited4"] = _edited4
    out["helpers3"] = _helpers3
    out["helpers4"] = _helpers4
    out["helpers"] = _helpers
    out["live_const_gear3"] = lambda: _case("live", {}, "const", gear=3)
    out["flat_uncorrected"] = lambda: _case("flat", dict(live=False), "const", correct_workbook=False)
    out["live_vehicle"] = lambda: _case("live", {}, "ramp", vehicle={"mass_kg": 260.0, "cda": 0.9, "crr": 0.02})
    out["from_db"] = _from_db
    return out


def test_every_workbook_word_for_word():
    cases = _cases()
    if os.environ.get("KINEMATIK_REGOLD"):
        got = json.loads(json.dumps({k: f() for k, f in cases.items()}, default=str))
        GOLD.write_text(json.dumps(got, indent=0) + "\n", encoding="utf-8")
    want = json.loads(GOLD.read_text(encoding="utf-8"))
    assert set(cases) == set(want)
    for case, f in cases.items():
        got = json.loads(json.dumps(f(), default=str))
        if isinstance(want[case], dict) and "result" in want[case]:
            for part in want[case]:
                _same(got[part], want[case][part], f"{case}.{part}", rel=1e-8, abs_=1e-12)
        else:
            _same(got, want[case], case, rel=1e-8, abs_=1e-12)
