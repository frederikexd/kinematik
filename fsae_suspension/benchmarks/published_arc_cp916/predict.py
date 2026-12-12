"""Blind prediction: lift-curve slope of the RAE rectangular wings of Brebner & Wyatt, ARC CP-916 (1967).

Inputs read before predicting: Section 2 only (rectangular planforms, aspect ratios 4.0, 2.5, 1.4, 1.0, 0.5; RAE 101
section, t/c 0.10; series A symmetric; rounded tips; Re 1.6e6 and 3.2e6 on a 24 in chord; tunnel corrections
applied). The results sections and tables were not read before this file and its output were committed.

KinematiK's vortex lattice models a thin flat plate of the rectangle span x chord (the symmetric section's mean line;
thickness and rounded tips are not modelled), in free air, 40 spanwise x 10 chordwise panels, slope from C_L at
+1 and -1 deg, as in scripts/vortex_lattice_benchmark.py.
"""
import hashlib, json, math, os, sys, tempfile
from pathlib import Path
import trimesh
ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from suspension.aero.backends import Attitude, CaseSpec
from suspension.aero.vortex_lattice import VortexLatticeModel


def slope(ar, ns=40, nc=10, chord=0.2):
    span = ar * chord
    with tempfile.TemporaryDirectory() as d:
        path = os.path.join(d, "wing.stl")
        trimesh.creation.box(extents=[chord, span, 0.002]).export(path)
        cl = {}
        for a in (1.0, -1.0):
            r = VortexLatticeModel(ns, nc).solve(CaseSpec(attitude=Attitude(pitch_deg=a, ride_height_mm=50000.0),
                                                          geometry_path=path, reference_area_m2=span * chord))
            cl[a] = r.c_lift
    return abs(cl[1.0] - cl[-1.0]) / (2 * math.radians(1.0))


rows = {f"{ar}": {"lift_slope_per_rad": round(slope(ar), 4), "lift_slope_per_deg": round(slope(ar) * math.pi / 180, 5)}
        for ar in (4.0, 2.5, 1.4, 1.0, 0.5)}
res = {"source": "Brebner & Wyatt, Low speed wind tunnel tests on a series of rectangular wings of varying aspect "
                  "ratio and aerofoil section, ARC CP-916 (1967); inputs from Section 2 only",
       "model": "KinematiK vortex lattice, thin flat rectangle, free air, 40 x 10 panels, +/-1 deg",
       "predictions": rows}
txt = json.dumps(res, indent=1) + "\n"
Path(__file__).with_name("predictions.json").write_text(txt)
print("sha256", hashlib.sha256(txt.encode()).hexdigest()); print(json.dumps(rows, indent=1))
