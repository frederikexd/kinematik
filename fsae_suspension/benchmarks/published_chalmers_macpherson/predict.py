"""Blind prediction for the MacPherson model of Öhammar et al. (Chalmers bachelor's thesis 2017:04).

Inputs are Appendix A.1 only (full-size hardpoints, mm). The measured MacPherson results in Appendix B were not read
before this file and its output were committed (the double-wishbone column of Appendix B was read for the earlier,
separate double-wishbone test). Paper axes: x rearward, y left-negative, z up; this is a left corner, mirrored to a
right corner (y = -Y). The physical model is 1:5, so the curve is also given against 1:5 wheel travel (full-size / 5).
"""
import json, math, sys, hashlib
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from suspension.topologies import macpherson_strut
from suspension.adapter import GenericKinematics as _A

P = {  # Appendix A.1, X, Y, Z (mm, full size)
    "wc_disc": (1513.32, -845.793, 247.864), "wc_off": (1513.32, -793.8, 247.047),
    "lower_front_inner": (1531.2, -373, 161), "lower_rear_inner": (1815, -408, 168),
    "lower_outer": (1500.4, -767.7, 126.5), "strut_top": (1566.861, -589.724, 815.471),
    "strut_lower": (1510.8, -649, 285.717), "tie_rod_outer": (1664.5, -732.3, 205.5),
    "tie_rod_inner": (1708, -370, 223.5)}
k = lambda X, Y, Z: np.array([X, -Y, Z], float)
wc = k(*P["wc_disc"]); inner = k(*P["wc_off"])
out_axis = wc - inner                       # the disc-to-rim point is the outboard one
static_camber = -math.degrees(math.atan2(out_axis[2], out_axis[1]))
R = 310.0  # assumed full-size tyre radius; camber and toe over wheel-centre travel do not depend on it
m = macpherson_strut(k(*P["strut_top"]), k(*P["lower_front_inner"]), k(*P["lower_rear_inner"]),
                     k(*P["lower_outer"]), k(*P["strut_lower"]), k(*P["tie_rod_inner"]), k(*P["tie_rod_outer"]),
                     wc, wc - np.array([0, 0, R]), static_camber=static_camber, static_toe=0.0)
rows = []
wc0 = m.solve(0.0)["wheel_center"][2]
for s in m.sweep(-150.0, 150.0, 61):
    t = float(s["travel"])                      # the template drives the lower ball joint height
    w = float(s["wheel_center"][2] - wc0)       # wheel-centre travel, which is what the comparison uses
    rows.append({"travel_full_mm": round(t, 3), "travel_1to5_mm": round(t / 5, 3),
                 "wheel_centre_travel_full_mm": round(w, 3), "wheel_centre_travel_1to5_mm": round(w / 5, 3),
                 "camber_deg": round(float(_A._camber(s["spin_axis"])), 4), "toe_deg": round(float(_A._toe(s["spin_axis"])), 4), "converged": bool(s["converged"])})
res = {"source": "Öhammar, Grundén, Jaleby, Arvidsson, Hellsten, Medbo, 'Design and 3D Printing of Down-scaled "
                  "Passenger Vehicle Chassis', Chalmers bachelor's thesis 2017:04, Appendix A.1 (inputs only)",
       "travel": "travel_*: lower-ball-joint vertical travel (the template's drive); wheel_centre_travel_*: vertical wheel-centre travel; both from static, + = jounce",
       "static_camber_deg_from_axis": round(static_camber, 4), "assumed_tyre_radius_mm": R, "predictions": rows}
txt = json.dumps(res, indent=1, ensure_ascii=False) + "\n"
Path(__file__).with_name("predictions.json").write_text(txt, encoding="utf-8")
print("sha256", hashlib.sha256(txt.encode()).hexdigest(), len(rows))
