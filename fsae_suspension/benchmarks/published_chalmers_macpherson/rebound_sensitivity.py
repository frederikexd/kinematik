"""After-the-fact rebound check for the two Chalmers 2017 blind tests (not part of either registered comparison).

Written after both results were read. It asks whether the rebound differences can come from the 1:5 model being built
slightly off its drawings: every hardpoint coordinate (mm at 1:5) is moved by a random normal error of sigma 0.25,
0.5 and 1.0 mm, 200 builds each (seed 0), and the camber change from static is recomputed at the measured travel.
It also gives the rebound travel at which the nominal curve would match the measured camber change.
Run: python fsae_suspension/benchmarks/published_chalmers_macpherson/rebound_sensitivity.py (about 5 minutes).
"""
import sys, math, warnings
from pathlib import Path
import numpy as np
warnings.filterwarnings("ignore")
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from suspension.kinematics import Hardpoints, SuspensionKinematics
from suspension.topologies import macpherson_strut
from suspension.adapter import GenericKinematics as _A
rng = np.random.default_rng(0)

# ---------- double wishbone (1:5, mm) ----------
DW = {"lower_rear_inner": (-33.5, 73.8, 0), "lower_front_inner": (33.5, 73.8, 0), "lower_outer": (0, 153.8, 0),
    "upper_rear_inner": (-28.5, 75.511, 49.076), "upper_front_inner": (28.5, 75.511, 49.076),
    "upper_outer": (0, 143.113, 56.43), "spring_inner": (0, 81.511, 58.268), "pushrod_outer": (0, 111.8, 0),
    "tie_rod_inner": (-41.52, 73.8, 21.5), "tie_rod_outer": (-31.005, 147.647, 21.448),
    "wc_disc": (0, 158.775, 28.304), "wc_off": (0, 169.175, 28.393)}
def dw_curve(P):
    k = lambda X, Y, Z: np.array([-X, Y, Z], float)
    wc = k(*P["wc_disc"]); ax = k(*P["wc_off"]) - wc
    sc = -math.degrees(math.atan2(ax[2], ax[1]))
    hp = Hardpoints(upper_front_inner=k(*P["upper_front_inner"]), upper_rear_inner=k(*P["upper_rear_inner"]),
        lower_front_inner=k(*P["lower_front_inner"]), lower_rear_inner=k(*P["lower_rear_inner"]),
        upper_outer=k(*P["upper_outer"]), lower_outer=k(*P["lower_outer"]),
        tie_rod_inner=k(*P["tie_rod_inner"]), tie_rod_outer=k(*P["tie_rod_outer"]),
        wheel_center=wc, contact_patch=wc - np.array([0, 0, 63.0]),
        pushrod_outer=k(*P["pushrod_outer"]), spring_inner=k(*P["spring_inner"]),
        actuation="direct", pushrod_attach="lower", static_camber=sc, static_toe=0.0)
    ss = SuspensionKinematics(hp).sweep(-30.0, 25.0, 111)
    t = np.array([s.travel for s in ss]); c = np.array([s.camber for s in ss]); ok = all(s.converged for s in ss)
    return t, c, ok

# ---------- MacPherson (full size, mm) ----------
MP = {"wc_disc": (1513.32, -845.793, 247.864), "wc_off": (1513.32, -793.8, 247.047),
    "lower_front_inner": (1531.2, -373, 161), "lower_rear_inner": (1815, -408, 168),
    "lower_outer": (1500.4, -767.7, 126.5), "strut_top": (1566.861, -589.724, 815.471),
    "strut_lower": (1510.8, -649, 285.717), "tie_rod_outer": (1664.5, -732.3, 205.5),
    "tie_rod_inner": (1708, -370, 223.5)}
def mp_curve(P):
    k = lambda X, Y, Z: np.array([X, -Y, Z], float)
    wc = k(*P["wc_disc"]); oa = wc - k(*P["wc_off"])
    sc = -math.degrees(math.atan2(oa[2], oa[1]))
    m = macpherson_strut(k(*P["strut_top"]), k(*P["lower_front_inner"]), k(*P["lower_rear_inner"]),
        k(*P["lower_outer"]), k(*P["strut_lower"]), k(*P["tie_rod_inner"]), k(*P["tie_rod_outer"]),
        wc, wc - np.array([0, 0, 310.0]), static_camber=sc, static_toe=0.0)
    wc0 = m.solve(0.0)["wheel_center"][2]
    ss = m.sweep(-90.0, 70.0, 81)
    t = np.array([(s["wheel_center"][2] - wc0) / 5 for s in ss]); c = np.array([_A._camber(s["spin_axis"]) for s in ss])
    ok = all(s["converged"] for s in ss); o = np.argsort(t)
    return t[o], c[o], ok

def at(t, c, x): return float(np.interp(x, t, c))
cases = {"double wishbone": (DW, dw_curve, 1.0, (16.15, -2.80), (-23.60, 1.03), -0.52),
         "MacPherson": (MP, mp_curve, 5.0, (8.55, -0.93), (-11.75, 1.34), -0.52)}
for name, (P, f, scale, J, R, ms) in cases.items():
    t, c, ok = f(P); c0 = at(t, c, 0)
    print(f"\n== {name} (nominal, converged={ok})")
    print(f" change from static: jounce pred {at(t,c,J[0])-c0:+.2f} meas {J[1]-ms:+.2f} | rebound pred {at(t,c,R[0])-c0:+.2f} meas {R[1]-ms:+.2f}")
    sl = (at(t,c,R[0]+0.5)-at(t,c,R[0]-0.5))
    print(f" slope at rebound {sl:.3f} deg/mm (1:5); travel that would give the measured rebound change: ", end="")
    d = c - c0; target = R[1]-ms; m = t < 0
    print(f"{float(np.interp(target, d[m][::-1] if d[m][0]>d[m][-1] else d[m], t[m][::-1] if d[m][0]>d[m][-1] else t[m])):.1f} mm (reported {R[0]})")
    for sig in (0.25, 0.5, 1.0):   # build/print error per coordinate, mm at 1:5
        jr, rr = [], []
        for _ in range(200):
            Q = {kk: tuple(np.array(v) + rng.normal(0, sig*scale, 3)) for kk, v in P.items()}
            try:
                tt, cc, ok = f(Q)
            except Exception: continue
            if not ok: continue
            q0 = at(tt, cc, 0); jr.append(at(tt,cc,J[0])-q0); rr.append(at(tt,cc,R[0])-q0)
        jr, rr = np.array(jr), np.array(rr)
        print(f" sigma {sig} mm (1:5): n={len(rr)}  jounce change {jr.mean():+.2f}±{jr.std():.2f}  rebound change {rr.mean():+.2f}±{rr.std():.2f}"
              f"  P(rebound change >= measured {R[1]-ms:+.2f}) = {np.mean(rr >= R[1]-ms):.2f}")
