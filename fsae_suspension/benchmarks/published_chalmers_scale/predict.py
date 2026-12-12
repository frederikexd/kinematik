"""Blind prediction for the 1:5 double-wishbone model of Öhammar et al. (Chalmers bachelor's thesis 2017:04).

Inputs are Appendix A.2 only (hardpoints, mm, 1:5 scale). The thesis's measured results (Appendix B) were not read
before this file and its output were committed. Paper axes: X forward, Y outboard, Z up, origin at the lower wishbone
pivot height. KinematiK axes: x rearward, y outboard (right corner), z up, so x = -X.
"""
import json, math, sys, hashlib
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from suspension.kinematics import Hardpoints, SuspensionKinematics

P = {  # Appendix A.2, X, Y, Z (mm, 1:5)
    "lower_rear_inner": (-33.5, 73.8, 0), "lower_front_inner": (33.5, 73.8, 0), "lower_outer": (0, 153.8, 0),
    "upper_rear_inner": (-28.5, 75.511, 49.076), "upper_front_inner": (28.5, 75.511, 49.076),
    "upper_outer": (0, 143.113, 56.43), "spring_inner": (0, 81.511, 58.268), "pushrod_outer": (0, 111.8, 0),
    "tie_rod_inner": (-41.52, 73.8, 21.5), "tie_rod_outer": (-31.005, 147.647, 21.448),
    "wc_disc": (0, 158.775, 28.304), "wc_off": (0, 169.175, 28.393)}
k = lambda X, Y, Z: np.array([-X, Y, Z], float)
wc = k(*P["wc_disc"]); off = k(*P["wc_off"])
axis = off - wc
static_camber = -math.degrees(math.atan2(axis[2], axis[1]))   # spin axis rising outboard = top leans in = negative
static_toe = 0.0                                                # the two wheel-centre points share X
R = 63.0   # assumed tyre radius at 1:5 (camber and toe over wheel-centre travel do not depend on it)
hp = Hardpoints(
    upper_front_inner=k(*P["upper_front_inner"]), upper_rear_inner=k(*P["upper_rear_inner"]),
    lower_front_inner=k(*P["lower_front_inner"]), lower_rear_inner=k(*P["lower_rear_inner"]),
    upper_outer=k(*P["upper_outer"]), lower_outer=k(*P["lower_outer"]),
    tie_rod_inner=k(*P["tie_rod_inner"]), tie_rod_outer=k(*P["tie_rod_outer"]),
    wheel_center=wc, contact_patch=wc - np.array([0, 0, R]),
    pushrod_outer=k(*P["pushrod_outer"]), spring_inner=k(*P["spring_inner"]),
    actuation="direct", pushrod_attach="lower", static_camber=static_camber, static_toe=static_toe)
sk = SuspensionKinematics(hp)
rows = []
for s in sk.sweep(-40.0, 40.0, 81):
    rows.append({"travel_mm": round(float(s.travel), 3), "camber_deg": round(float(s.camber), 4),
                 "toe_deg": round(float(s.toe), 4), "converged": bool(s.converged)})
out = {"source": "Öhammar, Grundén, Jaleby, Arvidsson, Hellsten, Medbo, 'Design and 3D Printing of Down-scaled "
                  "Passenger Vehicle Chassis', Chalmers bachelor's thesis 2017:04, Appendix A.2 (inputs only)",
       "scale": "1:5, mm; travel = vertical wheel-centre travel from the static position, + = jounce",
       "static_camber_deg_from_axis": round(static_camber, 4), "assumed_tyre_radius_mm": R,
       "predictions": rows}
txt = json.dumps(out, indent=1, ensure_ascii=False) + "\n"
f = Path(__file__).with_name("predictions.json"); f.write_text(txt, encoding="utf-8")
print("sha256", hashlib.sha256(txt.encode()).hexdigest(), "rows", len(rows), "all converged", all(r["converged"] for r in rows))
