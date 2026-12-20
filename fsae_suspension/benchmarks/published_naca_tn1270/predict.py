"""Blind prediction: lift-curve slope of the seven tapered NACA 44-series wings of NACA TN 1270 (Neely, Bollech,
Westrick and Graham, Langley 19-foot pressure tunnel), with KinematiK's vortex lattice, before and after the section
lift-slope correction (suspension/aero/section_slope.py, commit 1d0ee3b).

Read before predicting, by the repository owner: the WINGS text, Table I and Figure 1 (aspect ratio, taper ratio
root/tip, sections, no sweep of the quarter-chord line), the Reynolds number range (1.5 to 7.0 million) and that lift
was measured in the tunnel. By the registrant: the summary only. No lift curve or results table was read.

Each wing is the frozen thin tapered plate of ../published_naca_tn1671/predict.py (wing_mesh): straight edges,
quarter-chord line unswept, streamwise tips, free air, 40 x 10 panels, slope from C_L at +1 and -1 deg.
  before: slope_per_deg from that file, unchanged (the model as it was for TN 2445).
  after:  the same mesh and solve with spec.extra["section_lift_slope_per_deg"] = 0.100, the default rule fixed in
          section_slope.py before this report was screened (no section data from the report were used).
"""
import hashlib
import importlib.util
import json
import os
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]))
from suspension.aero import section_slope  # noqa: E402
from suspension.aero.backends import Attitude, CaseSpec  # noqa: E402
from suspension.aero.vortex_lattice import VortexLatticeModel  # noqa: E402

_spec = importlib.util.spec_from_file_location("tn1671", HERE.parent / "published_naca_tn1671" / "predict.py")
tn1671 = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(tn1671)

# designation: (aspect ratio, taper ratio as the report gives it, root chord / tip chord), from Table I
WINGS = {
    "2.5-8-44,16": (8.04, 2.5), "2.5-10-44,20": (10.05, 2.5), "2.5-12-44,24": (12.06, 2.5),
    "2.5-8-44,24": (8.04, 2.5), "3.5-8-44,14.7": (8.03, 3.5), "3.5-10-44,18.4": (10.04, 3.5),
    "3.5-12-44,22.1": (12.06, 3.5),
}


def slope_after(aspect_ratio, taper, a0=section_slope.TEXTBOOK_SECTION_SLOPE_PER_DEG, ns=40, nc=10):
    mesh, area = tn1671.wing_mesh(aspect_ratio, 0.0, taper)
    with tempfile.TemporaryDirectory() as d:
        path = os.path.join(d, "wing.stl")
        mesh.export(path)
        cl = {}
        for a in (1.0, -1.0):
            r = VortexLatticeModel(ns, nc).solve(CaseSpec(
                attitude=Attitude(pitch_deg=a, ride_height_mm=50000.0), geometry_path=path,
                reference_area_m2=area, extra={"section_lift_slope_per_deg": a0}))
            cl[a] = r.c_lift
    return abs(cl[1.0] - cl[-1.0]) / 2.0


if __name__ == "__main__":
    preds = {}
    for name, (ar, lam) in WINGS.items():
        taper = 1.0 / lam
        before, after = tn1671.slope_per_deg(ar, 0.0, taper), slope_after(ar, taper)
        preds[name] = {"aspect_ratio": ar, "taper_tip_over_root": round(taper, 4),
                       "before_per_deg": round(before, 5), "after_per_deg": round(after, 5),
                       "ratio": round(after / before, 4)}
        print(name, preds[name], flush=True)
    out = {"source": "NACA TN 1270, Neely, Bollech, Westrick and Graham, 1947; inputs from the WINGS text and Table I",
           "model_before": "../published_naca_tn1671/predict.py slope_per_deg, unchanged",
           "model_after": "same mesh and solve, section_lift_slope_per_deg = 0.100 (suspension/aero/section_slope.py)",
           "lift_slope_per_deg": preds}
    txt = json.dumps(out, indent=1) + "\n"
    (HERE / "predictions.json").write_text(txt)
    print("sha256", hashlib.sha256(txt.encode()).hexdigest())
