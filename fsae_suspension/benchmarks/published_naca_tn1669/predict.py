"""Blind prediction: lift-curve slope of the untapered wings of NACA TN 1669 (Goodman and Brewer, Langley stability
tunnel), with KinematiK's vortex lattice.

Read before predicting: the report's abstract, and by the repository owner a check that its model section gives each
wing's aspect ratio and sweep and that a lift-curve slope is reported. No result, table or figure of results was read
before this file and predictions.json were committed.

Each wing is a thin flat plate (the section's mean line; thickness, tips and the tunnel are not modelled) of the
stated aspect ratio and sweep: an untapered planform swept back with constant streamwise chord, so the leading and
trailing edges and the quarter-chord line all have the stated sweep, and the aspect ratio is span^2 / area. Free air,
40 spanwise x 10 chordwise panels, slope from C_L at +1 and -1 deg, as for ARC CP-916 (benchmarks/published_arc_cp916).
`slope_per_deg(aspect_ratio, sweep_deg)` is the frozen model for any wing the report lists.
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

CHORD = 0.2
THICK = 0.002


def wing_mesh(aspect_ratio: float, sweep_deg: float):
    """A thin swept-back untapered plate: chord CHORD (m) streamwise, span = aspect_ratio x chord. Two sheared boxes,
    one per half, so each half is a parallelogram with the stated sweep."""
    s = aspect_ratio * CHORD / 2.0
    t = math.tan(math.radians(sweep_deg))
    halves = []
    for side in (1.0, -1.0):
        b = trimesh.creation.box(extents=[CHORD, s, THICK])
        b.apply_translation([0.0, side * s / 2.0, 0.0])
        v = b.vertices.copy()
        v[:, 0] += np.abs(v[:, 1]) * t
        halves.append(trimesh.Trimesh(vertices=v, faces=b.faces, process=True))
    m = trimesh.util.concatenate(halves)
    m.apply_translation([-(s * t) / 2.0, 0.0, 0.0])
    return m, 2.0 * s * CHORD


def slope_per_deg(aspect_ratio: float, sweep_deg: float, ns: int = 40, nc: int = 10) -> float:
    mesh, area = wing_mesh(aspect_ratio, sweep_deg)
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
    grid = {}
    for ar in (1.34, 2.61, 5.16):
        for sw in (0.0, 45.0, 60.0):
            grid[f"AR {ar}, sweep {sw:g}"] = round(slope_per_deg(ar, sw), 5)
    check = round(slope_per_deg(4.0, 0.0), 5)
    out = {"source": "NACA TN 1669, Goodman and Brewer, low-speed tests of untapered wings, Langley stability tunnel",
           "model": "KinematiK vortex lattice, thin flat untapered plate, constant streamwise chord, free air, 40 x 10 panels, +/-1 deg",
           "note": "grid of the planforms expected; any wing the report lists is computed with slope_per_deg(aspect_ratio, sweep_deg) unchanged",
           "consistency_check_AR4_unswept_per_deg": check,
           "lift_slope_per_deg": grid}
    txt = json.dumps(out, indent=1) + "\n"
    Path(__file__).with_name("predictions.json").write_text(txt)
    print(txt)
    print("sha256", hashlib.sha256(txt.encode()).hexdigest())
