"""Blind prediction of standing-start acceleration for Waikato's W-FS-18 (Piebenga, University of Waikato
thesis 2021, 'Effect of drivetrain set up on acceleration, torque, shifting and track times').

Inputs read before this file was pushed: Table 1 (car), Table 4 (the five rear sprockets tested), Table 6 (gearbox),
the dynamometer screen of Figure 39 (read from its pixels: the torque curve below), and the methods' description of
the tests (sections 3.1.1 and 3.1.2). The measured results (sections 1.1.4 and 4.2, and anything after 4.1.2) were not
read. Every input the thesis does not give is KinematiK's default, declared in REGISTRATION.md, never chosen for
this car.
"""
import hashlib
import json
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from suspension.ice_powertrain import EngineMap, Gearbox, ICEVehicle, simulate_launch

# Figure 39: torque from the power trace (kW, read from the pixels every 250 rpm) / angular speed; the torque trace
# read the same way agrees within 0.5 N·m. The screen's own readouts: 64.55 N·m at 5043 rpm, 43.6 kW at 7665 rpm.
RPM = [4500, 4750, 5000, 5250, 5500, 5750, 6000, 6250, 6500, 6750, 7000, 7250, 7500, 7750, 8000]
POWER_KW = [27.21, 29.42, 33.57, 35.29, 36.50, 37.28, 38.94, 40.90, 42.04, 42.48, 42.15, 43.03, 43.25, 43.36, 42.64]
TORQUE_NM = [round(p * 1e3 / (n * 2 * math.pi / 60), 2) for p, n in zip(POWER_KW, RPM)]
PEAK_TORQUE_RPM = 5043.0                    # the screen's readout at peak torque
PRIMARY = 79 / 36                           # Table 6
GEARS = (2.5, 1.75, 28 / 21, 23 / 21, 22 / 23, 20 / 23)   # Table 6's ratios in brackets (2.5, 1.75, 1.33, 1.1, 0.96, 0.87)
FRONT_TEETH = 16
REAR_TEETH = (39, 42, 44, 46, 48)           # Table 4
TYRE_RADIUS_M = 18.0 * 0.0254 / 2 * 0.97    # 18.0 in Hoosier, loaded radius as the ledger protocol (x 0.97)
SPEEDS_KMH = (40, 60, 80, 100)


def car() -> ICEVehicle:
    """Table 1: 191 kg wet + 75 kg driver, 50 % rear, CG 0.305 m, wheelbase 1535 mm; everything else the default."""
    return ICEVehicle(mass_kg=266.0, driven_weight_frac=0.50, cg_height_m=0.305, wheelbase_m=1.535)


def engine() -> EngineMap:
    """Figure 39's curve; the limiter at its last point (8000 rpm)."""
    return EngineMap(rpm=RPM, torque_nm=TORQUE_NM, redline_rpm=8000.0, displacement_cc=690.0, source="dyno",
                     name="KTM 690 Duke R (W-FS-18, Figure 39)")


def gearbox(rear_teeth: int) -> Gearbox:
    """Efficiency 1: Figure 39 is a hub dynamometer (Dynapack, ratio 11.520 = primary x 2nd gear x 48/16), so its
    engine torque already carries the chain and gearbox losses."""
    return Gearbox(primary=PRIMARY, ratios=GEARS, final_drive=rear_teeth / FRONT_TEETH, efficiency=1.0,
                   tire_radius_m=TYRE_RADIUS_M, source="Piebenga 2021, Table 6")


def time_to(res, kmh: float) -> float | None:
    """Time (s) to reach kmh from rest within the 75 m run, or None if not reached."""
    v = np.asarray(res.v_ms) * 3.6
    hit = np.nonzero(v >= kmh)[0]
    return round(float(res.t_s[hit[0]]), 3) if hit.size else None


def time_to_distance(res, metres: float) -> float | None:
    """Time (s) from rest to `metres` (m), or None beyond the run."""
    x = np.asarray(res.x_m)
    hit = np.nonzero(x >= metres)[0]
    return round(float(res.t_s[hit[0]]), 3) if hit.size else None


def time_between(res, kmh_from: float, kmh_to: float) -> float | None:
    """Time (s) from kmh_from to kmh_to within the run (a rolling-start split), or None if not reached."""
    t0, t1 = time_to(res, kmh_from), time_to(res, kmh_to)
    return None if t0 is None or t1 is None else round(t1 - t0, 3)


def launch(rear_teeth: int, distance_m: float = 75.0):
    """The registered launch for one sprocket, run to distance_m (m)."""
    return simulate_launch(engine(), gearbox(rear_teeth), car(), launch_rpm=PEAK_TORQUE_RPM, distance_m=distance_m)


def predict() -> list[dict]:
    rows = []
    for teeth in REAR_TEETH:
        res = launch(teeth)
        rows.append({"rear_sprocket": teeth, "final_drive": round(teeth / FRONT_TEETH, 4),
                     "t_75m_s": round(res.time_s, 3), "trap_speed_kmh": round(res.trap_speed_kmh, 2),
                     **{f"t_0_{s}_kmh_s": time_to(res, s) for s in SPEEDS_KMH},
                     "upshifts": len(res.shifts), "warnings": res.warnings})
    return rows


def main() -> None:
    rows = predict()
    order = [r["rear_sprocket"] for r in sorted(rows, key=lambda r: r["t_75m_s"])]
    out = {"source": "Piebenga 2021, University of Waikato: Tables 1, 4, 6, Figure 39, sections 3.1.1-3.1.2 "
                     "(inputs only)",
           "predictions": rows, "fastest_to_slowest_75m": order}
    path = Path(__file__).with_name("predictions.json")
    path.write_text(json.dumps(out, indent=1) + "\n")
    print("sha256", hashlib.sha256(path.read_bytes()).hexdigest())


if __name__ == "__main__":
    main()
