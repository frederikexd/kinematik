# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""Word-for-word golden for reading throttle-return numbers from real data (suspension/throttle_return_ingest.py).

Bench logs under every header spelling the column picker knows (and some it must refuse), without headers, in mm and
m, as hung kgf, with one, two and many points, flat, falling, non-linear, non-finite and unreadable; pedal dimensions
against CAD envelopes in every unit spelling, exactly on and either side of the too-big and too-small bounds. Every
fit, finding and cross-check is pinned.

Regenerate after a deliberate change: KINEMATIK_REGOLD=1 pytest tests/test_mutation_throttle_return_ingest.py
"""
from __future__ import annotations

import json
import math
import os
from pathlib import Path

import pytest

from suspension import throttle_return_ingest as ti

GOLD = Path(__file__).parent / "golden" / "throttle_return_ingest.json"


def _r(v):
    if isinstance(v, float):
        return v if not math.isfinite(v) else float(f"{v:.12g}")
    if isinstance(v, dict):
        return {k: _r(x) for k, x in v.items()}
    if isinstance(v, (list, tuple)):
        return [_r(x) for x in v]
    return v


def _fit(*a, **k):
    return _r(ti.spring_rate_from_bench_log(*a, **k).as_dict())


LINEAR = "\n".join(f"{x},{2.5 * x + 1.0}" for x in (1, 2, 3, 4, 5))


def _logs() -> dict:
    logs = {
        "mm_header": b"force_N,deflection_mm\n10,1\n20,2\n30,3.1\n40,3.9\n",
        "m_header": b"load,travel\n10,0.001\n20,0.002\n30,0.0031\n",
        "reversed": b"deflection_mm,force_N\n1,10\n2,20\n3,31\n4,39\n",
        "no_header": ("\n".join(f"{x},{10 * x}" for x in (1, 2, 3, 4))).encode(),
        "one_col": b"force\n1\n2\n3\n",
        "one_col_noheader": b"1\n2\n3\n",
        "unknown_header": b"alpha,beta\n1,10\n2,20\n3,30\n",
        "bom": "﻿f,x\n1,0.5\n2,1.0\n3,1.5\n".encode(),
        "latin1": "Kraft \xe9,stretch\n1,2\n2,4\n3,6\n".encode("latin-1"),
        "blank_rows": b"\n , \nforce,disp\n\n5,1\n10,2\n15,3\n",
        "empty": b"",
        "spaces": b" \n , \n",
        "flat": b"force,deflection\n10,1\n20,1\n30,1\n",
        "falling": b"force,deflection\n30,1\n20,2\n10,3\n",
        "curved": b"force,deflection\n1,1\n4,2\n9,3\n16,4\n25,5\n100,6\n",
        "two": b"force,deflection\n10,1\n20,2\n",
        "one": b"force,deflection\n10,2\n",
        "one_zero": b"force,deflection\n10,0\n",
        "junk_rows": b"force,deflection\n10,1\nabc,2\n20,\n30,3\n1e999,4\nnan,5\n40,4\n50\n",
        "no_usable": b"force,deflection\nx,y\n,\n",
        "inf_rate": b"force,deflection\n1e308,1e-300\n-1e308,-1e-300\n1e308,2e-300\n",
        "same_force": b"force,deflection\n5,1\n5,2\n5,3\n",
        "kgf": b"weight,extension_mm\n1,2\n2,4\n3,6\n",
        "linear": ("force_n,x_mm\n" + LINEAR).encode(),
        "huge_field": b"force,deflection\n" + b'"' + b"1" * 200000 + b'",1\n',
        "ragged": b"force,deflection,extra\n10,1\n20,2,z\n30\n40,4\n",
        "numeric_header": b"10,1,label\n20,2,a\n30,3,b\n40,5,c\n",
        "header_only": b"alpha,beta\n",
        "known_header_only": b"force,deflection\n",
        "overflow": b"force,deflection\n1.7e308,1\n1.7e308,2\n1.7e308,3\n",
        "small_forces": b"force,deflection_mm\n0.1,1\n0.2,2\n0.31,3\n",
        "not_utf8": b"force,deflection\n\xff10,1\n20,2\n30,3\n40,4\n",
    }
    for k in ti._FORCE_KEYS:
        logs[f"fkey_{k}"] = f"{k},deflection\n10,1\n20,2\n30,3\n".encode()
    for k in ti._DEFL_KEYS:
        logs[f"dkey_{k}"] = f"force,{k}\n10,1\n20,2\n30,3\n".encode()
    for t in ("Newtons Applied", "Load (N)", "Weight_kg", "FORCE", "spring force"):
        logs[f"ftok_{t}"] = f"{t},travel_mm\n10,1\n20,2\n30,3\n".encode()
    for t in ("Deflection (mm)", "displacement_m", "Total Travel", "Stretch mm", "Extension", "disp-mm", "x [mm]"):
        logs[f"dtok_{t}"] = f"load,{t}\n10,1\n20,2\n30,3\n".encode()
    out = {}
    for name, data in logs.items():
        out[name] = _fit(data)
    for name in ("mm_header", "no_header", "m_header", "kgf", "curved", "two", "linear"):
        out[f"{name}|m"] = _fit(logs[name], deflection_in_mm=False)
        out[f"{name}|mm"] = _fit(logs[name], deflection_in_mm=True)
        out[f"{name}|kgf"] = _fit(logs[name], force_in_kgf=True)
        out[f"{name}|min2"] = _fit(logs[name], min_points=2)
        out[f"{name}|min5"] = _fit(logs[name], min_points=5)
        out[f"{name}|r2"] = _fit(logs[name], r2_floor=0.5)
        out[f"{name}|r2hi"] = _fit(logs[name], r2_floor=0.99999)
        out[f"{name}|r2one"] = _fit(logs[name], r2_floor=1.0)
    out["not_bytes"] = _fit("force,deflection\n1,2\n")
    return out


def _helpers() -> dict:
    heads = [["force", "deflection"], ["Deflection", "Force"], ["x", "f"], ["n", "mm"], ["mm", "n"], ["a", "b"],
             ["travel_mm", "travel_mm"], ["load", "load"], ["deflect", "x_mm", "force"], ["weight_n", "disp"],
             ["Defl MM", "N"], [], ["force"], ["F", "X"], [None, "x"]]
    return {"pick": [list(ti._pick_columns(h)) for h in heads],
            "norm": [ti._norm(s) for s in ("  Force (N) ", "", None, "x_mm", "ÄB-c")],
            "to_mm": [_r(ti._to_mm(v, u)) for v in (2.0, None) for u in
                      ("mm", "millimeter", "millimetre", "millimeters", "millimetres", "m", "meter", "metre", "meters",
                       "metres", "cm", "centimeter", "centimetre", "in", "inch", "inches", "ft", "foot", "feet",
                       " MM ", "Inch", "yard", "", None)]}


def _cad() -> dict:
    out = {}
    manifests = {"none": None, "empty": {}, "prov_none": {"provenance": None},
                 "no_coord": {"provenance": {"units": "mm"}}, "bad_coord": {"provenance": {"units": "mm", "max_coord": "x"}},
                 "unknown_unit": {"provenance": {"units": "yard", "max_coord": 10}},
                 "mm": {"provenance": {"units": "mm", "max_coord": 100}},
                 "MM": {"provenance": {"units": "MM", "max_coord": 100}},
                 "millimetre": {"provenance": {"units": "millimetre", "max_coord": "100"}},
                 "millimeter": {"provenance": {"units": "millimeter", "max_coord": 100}},
                 "inch": {"provenance": {"units": "in", "max_coord": 4}},
                 "m": {"provenance": {"units": "m", "max_coord": 0.1}},
                 "no_units": {"provenance": {"max_coord": 100}}}
    dims = [(20, 8, 150), (20, 8, 210), (20, 8, 211), (1, 1, 2), (1, 1, 5), (-300, 1, 1), (4, 4, 4), (1, 300, 1),
            (1, -3, 1)]
    for mn, m in manifests.items():
        for d in dims:
            out[f"{mn}|{d}"] = _r(ti.crosscheck_pedal_against_cad(*d, m).as_dict())
    env = 200.0
    for nm, v in {"hi_edge": env * 1.05, "lo_edge": env * 0.02, "hi_in": env * 1.05 - 1e-9,
                  "lo_in": env * 0.02 + 1e-9}.items():
        out[nm] = _r(ti.crosscheck_pedal_against_cad(v, 0, 0, manifests["mm"]).as_dict())
    return out


def _cases() -> dict:
    return {"logs": _logs, "helpers": _helpers, "cad": _cad}


_CASES = _cases()
if os.environ.get("KINEMATIK_REGOLD"):
    GOLD.write_text(json.dumps({k: json.loads(json.dumps(f(), ensure_ascii=False)) for k, f in _CASES.items()},
                               ensure_ascii=False, indent=0) + "\n", encoding="utf-8")


def _want():
    return json.loads(GOLD.read_text(encoding="utf-8"))


def test_the_golden_names_every_case():
    assert set(_CASES) == set(_want())


@pytest.mark.parametrize("case", sorted(_CASES))
def test_every_log_word_for_word(case):
    assert json.loads(json.dumps(_CASES[case](), ensure_ascii=False)) == _want()[case], case
