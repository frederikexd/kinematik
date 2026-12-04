# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""Golden for the 2-D panel and lumped-vortex section solvers (suspension/aero/panel2d.py).

Joukowski sections of several thickness and camber, free and over a road at several heights, at several onset
angles, plus a section translated far from the origin and panel helpers on hand-made points. Every lift
coefficient, camber line, thickness factor and induced-velocity matrix is pinned to 10 significant digits.

Regenerate after a deliberate change: KINEMATIK_REGOLD=1 pytest tests/test_mutation_panel2d.py
"""
from __future__ import annotations

import json
import math
import os
from pathlib import Path

import numpy as np
import pytest

from tests._golden import _same

from suspension.aero import panel2d as p2

GOLD = Path(__file__).parent / "golden" / "panel2d.json"


def _f(v):
    if isinstance(v, (list, tuple, np.ndarray)):
        return [_f(x) for x in v]
    v = float(v)
    return v if not math.isfinite(v) else float(f"{v:.10g}")


SECTIONS = {"thin": (0.05, 0.02, 40), "cambered": (0.1, 0.08, 60), "thick": (0.15, 0.0, 50), "default": None}


def _section(name):
    a = SECTIONS[name]
    return p2.joukowski_section() if a is None else p2.joukowski_section(*a)


def _solvers() -> dict:
    out = {}
    for name in SECTIONS:
        x, z, exact = _section(name)
        xc, zc = p2.camber_line(x, z)
        xc2, zc2 = p2.camber_line(x, z, 30)
        row = {"exact": _f([exact(a) for a in (0.0, 0.05, -0.1)]), "xz": _f([x[::7], z[::7]]),
               "camber": _f([xc[::10], zc[::10]]), "camber30": _f([xc2, zc2])}
        for a in (0.0, 0.07, -0.05):
            row[f"thick_free_{a}"] = _f(p2.thick_cl(x, z, a))
            row[f"thin_free_{a}"] = _f(p2.thin_cl(xc, zc, a))
            noisy = name == "thick" and a == 0.0   # a flat camber line at zero incidence has no lift, free or over the road,
            if not noisy:                          # so the factor divides by round-off
                row[f"factor_free_{a}"] = _f(p2.thickness_factor(x, z, None, a))
            for h in (0.15, 0.4):
                dz = h - float(z.min())
                row[f"thick_{h}_{a}"] = _f(p2.thick_cl(x, z + dz, a, h))
                row[f"thin_{h}_{a}"] = _f(p2.thin_cl(xc, zc + dz, a, h))
                if not noisy:
                    row[f"factor_{h}_{a}"] = _f(p2.thickness_factor(x, z, h, a))
        row["defaults"] = _f([p2.thick_cl(x, z), p2.thin_cl(xc, zc)]
                             + ([] if name == "thick" else [p2.thickness_factor(x, z, None)]))   # the same zero-lift ratio
        out[name] = row
    x, z, _ = _section("cambered")
    out["far"] = _f([p2.thick_cl(x + 1000.0, z + 1.0, 0.05), p2.thick_cl(x * 2.0, z * 2.0, 0.05)])
    return out


def _helpers() -> dict:
    x = np.array([1.0, 0.5, 0.0, 0.5, 1.0])
    z = np.array([0.0, -0.1, 0.0, 0.12, 0.0])
    pan = p2._panels(x, z)
    xa, za, xb, zb = pan[:4]
    px, pz = np.array([0.3, 2.0, 0.75, 0.0]), np.array([0.5, -1.0, -0.05, 0.0])
    free = p2._induced(px, pz, xa, za, xb, zb)
    own = p2._induced(pan[4], pan[5], xa, za, xb, zb, own=True)
    nown = p2._induced(pan[4], pan[5], xa, za, xb, zb)
    return {"panels": _f([list(a) for a in pan]), "free": _f([a.tolist() for a in free]),
            "own": _f([a.tolist() for a in own]), "not_own": _f([np.nan_to_num(a, posinf=9e9, neginf=-9e9).tolist()
                                                               for a in nown]),
            "all": list(p2.__all__)}


def _cases() -> dict:
    return {"solvers": _solvers, "helpers": _helpers}


_CASES = _cases()
if os.environ.get("KINEMATIK_REGOLD"):
    GOLD.write_text(json.dumps({k: f() for k, f in _CASES.items()}, indent=0) + "\n", encoding="utf-8")


def _want():
    return json.loads(GOLD.read_text(encoding="utf-8"))


def test_the_golden_names_every_case():
    assert set(_CASES) == set(_want())


@pytest.mark.parametrize("case", sorted(_CASES))
def test_every_section_word_for_word(case):
    _same(json.loads(json.dumps(_CASES[case]())), _want()[case], case, rel=1e-9, abs_=2e-8)
