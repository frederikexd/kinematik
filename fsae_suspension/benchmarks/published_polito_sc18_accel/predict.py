"""Blind prediction of the SC18's run on a 75 m acceleration straight (Marongiu, 'Creation and Validation of a
Formula SAE Vehicle Model', Politecnico di Torino thesis; Squadra Corse PoliTo's SC18, a four-motor EV).

Inputs read before this file was pushed: section 2.1 (mass, weight split, CG height, wheelbase, track, motors,
reduction, aero), the CG-height table in section 3.2 (total mass, loaded radius) and the powertrain pages of section
3.2 (motor data, the 80 kW limit), and section 4.1 (the course: 75 m, FS rules). The logged run and every comparison
(sections 4.2 onward) were not read. Anything the thesis does not give is KinematiK's default, declared in
REGISTRATION.md.
"""
import hashlib
import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from suspension.dynamics import VehicleDynamics, VehicleParams
from suspension.laptime import MotorMap, Powertrain, acceleration_time
from suspension.tiremodel import default_tire

CAR_KG = 200.0                 # section 2.1 and the section 3.2 table ("total mass of the vehicle")
DRIVER_KG = 68.0               # not given: the prediction ledger's driver (protocol v1)
REAR_SHARE = 0.56              # section 2.1 (b = 671 mm of a 1525 mm wheelbase, section 3.2)
CG_MM, WHEELBASE_MM, TRACK_MM = 245.0, 1525.0, 1200.0
MOTOR_TORQUE_NM, MOTORS = 21.0, 4    # per motor, section 2.1
POWER_LIMIT_KW = 80.0          # the car's limit, section 2.1
MAX_RPM, REDUCTION = 20000.0, 14.82
LOADED_RADIUS_M = 0.237        # section 3.2 table
CDA_M2, CLA_M2 = 1.03, 3.7     # section 2.1's "Cx and [Cz]", read as areas (m²): their ratio is the stated 3.6
SPEEDS_KMH = (40, 60, 80, 100)


def car(mass_kg: float = CAR_KG + DRIVER_KG):
    """VehicleDynamics and Powertrain for the SC18 with `mass_kg` (kg) on board."""
    params = VehicleParams(mass=mass_kg, cg_height=CG_MM, wheelbase=WHEELBASE_MM, track_front=TRACK_MM,
                           track_rear=TRACK_MM, weight_dist_front=1.0 - REAR_SHARE)
    veh = VehicleDynamics(params, tire=default_tire())
    mmap = MotorMap.from_peak(MOTORS * MOTOR_TORQUE_NM, POWER_LIMIT_KW, MAX_RPM, final_drive=REDUCTION,
                              wheel_radius_m=LOADED_RADIUS_M)
    pt = Powertrain(power_kw=POWER_LIMIT_KW, max_tractive_n=math.inf, drive="awd", motor_map=mmap,
                    cda=CDA_M2, cla=CLA_M2)
    return veh, pt


def run(mass_kg: float = CAR_KG + DRIVER_KG, distance_m: float = 75.0):
    """The run from rest to distance_m (m): (LapResult, times along it in s), the times rebuilt exactly as
    acceleration_time steps (seed speed 0.1 m/s)."""
    veh, pt = car(mass_kg)
    res = acceleration_time(veh, pt, distance_m=distance_m)
    t, times = 0.0, [0.0]
    s, v = res.s, res.v
    for k in range(1, len(v)):
        v_prev = 0.1 if k == 1 else v[k - 1]
        t += (s[k] - s[k - 1]) / max(0.5 * (v_prev + v[k]), 0.05)
        times.append(t)
    return res, times


def time_to_speed(times, v_ms, kmh: float) -> float | None:
    """First time (s) the run reaches kmh, interpolated between steps, or None."""
    target = kmh / 3.6
    for k in range(1, len(v_ms)):
        if v_ms[k] >= target:
            f = (target - v_ms[k - 1]) / max(v_ms[k] - v_ms[k - 1], 1e-12)
            return round(times[k - 1] + f * (times[k] - times[k - 1]), 3)
    return None


def predict(mass_kg: float) -> dict:
    res, times = run(mass_kg)
    return {"mass_kg": mass_kg, "t_75m_s": round(res.lap_time_s, 3), "speed_75m_kmh": round(res.v[-1] * 3.6, 2),
            **{f"t_0_{s}_kmh_s": time_to_speed(times, res.v, s) for s in SPEEDS_KMH},
            "warning": res.warning}


def main() -> None:
    out = {"source": "Marongiu, Politecnico di Torino thesis (SC18): sections 2.1, 3.2 (CG table, powertrain), "
                     "4.1 (inputs only)",
           "primary": predict(CAR_KG + DRIVER_KG),
           "reported_not_scored": {"if 200 kg already includes the driver": predict(CAR_KG)}}
    path = Path(__file__).with_name("predictions.json")
    path.write_text(json.dumps(out, indent=1) + "\n")
    print("sha256", hashlib.sha256(path.read_bytes()).hexdigest())


if __name__ == "__main__":
    main()
