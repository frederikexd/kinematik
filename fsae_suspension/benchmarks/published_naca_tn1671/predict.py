"""Blind prediction: lift-curve slope of the three tapered 45-degree swept wings of NACA TN 1671 (Latko and Cowan,
Langley stability tunnel), with KinematiK's vortex lattice.

Read before predicting: the report's abstract only (aspect ratio 2.61; 45 degrees of sweep at the quarter-chord line;
taper ratios 1.00, 0.50 and 0.25; NACA 0012 normal to the quarter-chord line). No result, table or figure was read
before this file and predictions.json were committed.

Each wing is a thin flat plate (thickness, tips and the tunnel not modelled) with straight leading and trailing edges:
root chord c_r, tip chord taper x c_r, span from the aspect ratio, and the quarter-chord line swept at the stated
angle. Free air, 40 spanwise x 10 chordwise panels, slope from C_L at +1 and -1 deg, the set-up of the ARC CP-916 and
NACA TN 1669 tests. `slope_per_deg(aspect_ratio, sweep_qc_deg, taper)` is the frozen model.
"""
import hashlib
import json
import math
import os
import sys
import tempfile
from pathlib import Path

import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from suspension.aero.backends import Attitude, CaseSpec  # noqa: E402
from suspension.aero.vortex_lattice import VortexLatticeModel  # noqa: E402

C_ROOT = 0.2
THICK = 0.002


def wing_mesh(aspect_ratio: float, sweep_qc_deg: float, taper: float):
    """Two quadrilateral prisms (one per half), each a box whose eight corners are moved onto the planform."""
    ct = taper * C_ROOT
    b = aspect_ratio * (C_ROOT + ct) / 2.0          # AR = b^2 / S, S = b (c_r + c_t) / 2
    s = b / 2.0
    t = math.tan(math.radians(sweep_qc_deg))
    tip_le = 0.25 * C_ROOT + s * t - 0.25 * ct
    halves = []
    for side in (1.0, -1.0):
        box = trimesh.creation.box(extents=[1.0, 1.0, THICK])
        v = box.vertices.copy()
        for k in range(len(v)):
            front, tip = v[k, 0] < 0, v[k, 1] > 0      # leading or trailing edge; root or tip
            x = (tip_le if tip else 0.0) + (0.0 if front else (ct if tip else C_ROOT))
            y = side * (s if tip else 0.0)
            v[k, 0], v[k, 1] = x, y
        halves.append(trimesh.Trimesh(vertices=v, faces=box.faces, process=True))
    m = trimesh.util.concatenate(halves)
    m.fix_normals()
    m.apply_translation([-(tip_le + ct) / 2.0, 0.0, 0.0])
    return m, b * (C_ROOT + ct) / 2.0


def slope_per_deg(aspect_ratio: float, sweep_qc_deg: float, taper: float, ns: int = 40, nc: int = 10) -> float:
    mesh, area = wing_mesh(aspect_ratio, sweep_qc_deg, taper)
    with tempfile.TemporaryDirectory() as d:
        path = os.path.join(d, "wing.stl")
        mesh.export(path)
        cl = {}
        for a in (1.0, -1.0):
            r = VortexLatticeModel(ns, nc).solve(CaseSpec(attitude=Attitude(pitch_deg=a, ride_height_mm=50000.0),
                                                          geometry_path=path, reference_area_m2=area))
            cl[a] = r.c_lift
    return abs(cl[1.0] - cl[-1.0]) / 2.0


if __name__ == "__main__":
    preds = {f"taper {tr:.2f}": round(slope_per_deg(2.61, 45.0, tr), 5) for tr in (1.00, 0.50, 0.25)}
    checks = {"untapered AR 2.61 sweep 45 (NACA TN 1669 prediction 0.04577)": round(slope_per_deg(2.61, 45.0, 1.0), 5),
              "untapered AR 4 unswept (ARC CP-916 prediction 0.06417)": round(slope_per_deg(4.0, 0.0, 1.0), 5)}
    out = {"source": "NACA TN 1671, Latko and Cowan, effect of taper ratio on 45 degree swept wings of aspect ratio 2.61",
           "model": "KinematiK vortex lattice, thin flat tapered plate, quarter-chord swept 45 deg, free air, 40 x 10 panels, +/-1 deg",
           "consistency_checks": checks, "lift_slope_per_deg": preds}
    txt = json.dumps(out, indent=1) + "\n"
    Path(__file__).with_name("predictions.json").write_text(txt)
    print(txt)
    print("sha256", hashlib.sha256(txt.encode()).hexdigest())
