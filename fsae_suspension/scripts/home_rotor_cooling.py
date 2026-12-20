# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""A used 285 mm vented car rotor, warmed in hot tap water and left to cool hanging upright in still room air.
Two predictions of how fast it cools, both registered before it was heated (benchmarks/home_rotor_cooling).

    python scripts/home_rotor_cooling.py 50 20            # predictions for a 50 °C start in a 20 °C room
    python scripts/home_rotor_cooling.py --score log.csv  # score a logged run (see REGISTRATION.md)

At these temperatures radiation carries about two thirds of the heat, so the test checks KinematiK's whole standstill
heat loss, not convection alone. The two predictions differ only in the area that radiates:

    as_is     KinematiK's lumped rotor today: convection and radiation both over the whole wetted area
    envelope  radiation only from the outer surfaces; the vane channels mostly radiate into each other
"""
from __future__ import annotations

import csv
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from suspension.brake_thermal import BrakeThermalParams, h_rotating_disc  # noqa: E402

BENCH = ROOT / "benchmarks" / "home_rotor_cooling"

# Measured with a ruler and a luggage scale before registration, mm and kg.
GEOMETRY = {
    "outer_diameter_mm": 285.0,
    "ring_inner_diameter_mm": 139.0,
    "ring_thickness_mm": 22.4,
    "plate_thickness_mm": 7.0,
    "vane_count": 54,
    "vane_width_mm": 7.0,
    "vane_length_mm": 58.0,
    "hat_outer_diameter_mm": 163.0,
    "hat_height_mm": 29.0,
    "centre_bore_mm": 59.0,
    "mass_kg": 6.0,
}
LIMIT = 0.30          # a prediction passes when its half time is within 30 % of the logged one
MIN_EXCESS_K = 15.0   # a run starting less than 15 K above the room is not scored
_SIGMA = 5.670374419e-8


def _annulus_mm2(d_out: float, d_in: float) -> float:
    return math.pi / 4.0 * (d_out ** 2 - d_in ** 2)


def areas_m2(g: dict = GEOMETRY) -> dict:
    """Wetted and outer (radiating) areas from the measured geometry, m².

    The vane gap is the ring thickness less both plates (the measured plates and gap add to more than the measured
    ring); the vanes start at the outer edge and run inward for their measured length; the hat is a cylinder of its
    outer diameter and height, wetted inside and out, with a bolt face wetted on both sides."""
    od, rid = g["outer_diameter_mm"], g["ring_inner_diameter_mm"]
    tp, n = g["plate_thickness_mm"], g["vane_count"]
    gap = g["ring_thickness_mm"] - 2.0 * tp
    vane_id = od - 2.0 * g["vane_length_mm"]
    hod, hh, bore = g["hat_outer_diameter_mm"], g["hat_height_mm"], g["centre_bore_mm"]
    parts = {
        "outboard_face": _annulus_mm2(od, hod),
        "inboard_face": _annulus_mm2(od, rid),
        "outer_rim_plates": math.pi * od * 2.0 * tp,
        "inner_rim": math.pi * rid * tp,
        "channel_plates": 2.0 * (_annulus_mm2(od, vane_id) - n * g["vane_width_mm"] * g["vane_length_mm"]),
        "vane_sides": n * 2.0 * g["vane_length_mm"] * gap,
        "hat": 2.0 * math.pi * hod * hh + 2.0 * _annulus_mm2(hod, bore),
    }
    wetted = sum(parts.values())
    outer = (parts["outboard_face"] + parts["inboard_face"] + math.pi * od * g["ring_thickness_mm"]
             + parts["inner_rim"] + parts["hat"])
    return {"wetted": wetted * 1e-6, "outer": outer * 1e-6,
            "parts": {k: round(v * 1e-6, 5) for k, v in parts.items()}}


def predict(t0_c: float, tamb_c: float, variant: str = "as_is", *, mass_kg: float | None = None,
            emissivity: float | None = None, minutes: int = 180, dt_s: float = 0.5) -> dict:
    """Lumped cooling of the rotor from t0_c in a room at tamb_c (°C). Returns the half time (min, when the rotor's
    excess over the room has halved) and the temperature (°C) every minute.

    Convection is KinematiK's standstill coefficient, h_rotating_disc at 0 m/s, over the wetted area; specific heat
    and emissivity are BrakeThermalParams' defaults unless given."""
    if variant not in ("as_is", "envelope"):
        raise ValueError("variant is 'as_is' or 'envelope'")
    if t0_c <= tamb_c:
        raise ValueError("the rotor must start warmer than the room")
    p = BrakeThermalParams()
    a = areas_m2()
    m = GEOMETRY["mass_kg"] if mass_kg is None else float(mass_kg)
    eps = p.emissivity if emissivity is None else float(emissivity)
    a_conv = a["wetted"]
    a_rad = a["wetted"] if variant == "as_is" else a["outer"]
    heat_cap = m * p.cp_rotor
    ta_k = tamb_c + 273.15
    half_k = 0.5 * (t0_c - tamb_c)
    t, temp, half = 0.0, float(t0_c), None
    curve = [round(temp, 2)]
    steps_per_min = int(round(60.0 / dt_s))
    for minute in range(1, minutes + 1):
        for _ in range(steps_per_min):
            h = h_rotating_disc(GEOMETRY["outer_diameter_mm"], 0.0, t_disc_c=temp, t_amb_c=tamb_c)
            q = h * a_conv * (temp - tamb_c) + eps * _SIGMA * a_rad * ((temp + 273.15) ** 4 - ta_k ** 4)
            new = temp - q / heat_cap * dt_s
            if half is None and new - tamb_c <= half_k:
                half = (t + dt_s * (temp - tamb_c - half_k) / (temp - new)) / 60.0
            temp, t = new, t + dt_s
        curve.append(round(temp, 2))
    return {"variant": variant, "half_time_min": None if half is None else round(half, 2),
            "temperature_c_each_minute": curve, "emissivity": eps, "mass_kg": m,
            "area_convection_m2": round(a_conv, 4), "area_radiation_m2": round(a_rad, 4)}


def logged_half_time(times_min: list[float], temps_c: list[float], tamb_c: float) -> float | None:
    """Minutes until the logged excess over the room first halves, by straight-line interpolation; None if it never
    does in the log."""
    half_k = 0.5 * (temps_c[0] - tamb_c)
    for i in range(1, len(temps_c)):
        a, b = temps_c[i - 1] - tamb_c, temps_c[i] - tamb_c
        if b <= half_k:
            return times_min[i - 1] + (times_min[i] - times_min[i - 1]) * (a - half_k) / (a - b)
    return None


def score(times_min: list[float], temps_c: list[float], tamb_c: float, *, mass_kg: float | None = None) -> dict:
    """Score both registered predictions on a logged run: t = 0 at the first reading after the rotor hangs, room
    temperature tamb_c. Pass: half time within LIMIT of the logged one."""
    if len(times_min) != len(temps_c) or len(times_min) < 2:
        raise ValueError("need matching time and temperature lists of at least two readings")
    if temps_c[0] - tamb_c < MIN_EXCESS_K:
        return {"scorable": False, "reason": f"started less than {MIN_EXCESS_K:g} K above the room"}
    logged = logged_half_time(times_min, temps_c, tamb_c)
    if logged is None:
        return {"scorable": False, "reason": "the log ends before the excess over the room has halved"}
    out = {"scorable": True, "logged_half_time_min": round(logged, 2), "runs": {}}
    for v in ("as_is", "envelope"):
        pr = predict(temps_c[0], tamb_c, v, mass_kg=mass_kg, minutes=int(math.ceil(max(times_min))) + 1)
        rel = pr["half_time_min"] / logged - 1.0
        curve = pr["temperature_c_each_minute"]
        sq = []
        for tm, tc in zip(times_min, temps_c):
            i = min(int(tm), len(curve) - 2)
            sq.append((curve[i] + (curve[i + 1] - curve[i]) * (tm - i) - tc) ** 2)
        out["runs"][v] = {"predicted_half_time_min": pr["half_time_min"], "rel": round(rel, 4),
                          "passed": abs(rel) <= LIMIT, "rms_k": round(math.sqrt(sum(sq) / len(sq)), 2)}
    return out


def _read_log(path: Path) -> tuple[list[float], list[float], float]:
    """CSV with columns time_min,temp_c; a first line '# room_c,<value>' gives the room temperature."""
    lines = path.read_text().splitlines()
    tamb = float(lines[0].split(",")[1])
    rows = list(csv.DictReader(lines[1:]))
    return [float(r["time_min"]) for r in rows], [float(r["temp_c"]) for r in rows], tamb


def main(argv: list[str]) -> int:
    if len(argv) == 2 and argv[0] == "--score":
        times, temps, tamb = _read_log(Path(argv[1]))
        print(json.dumps(score(times, temps, tamb), indent=1))
        return 0
    t0, ta = (float(argv[0]), float(argv[1])) if len(argv) == 2 else (50.0, 20.0)
    for v in ("as_is", "envelope"):
        r = predict(t0, ta, v)
        print(f"{v:9s} half time {r['half_time_min']:.1f} min; at 30/60/90 min: "
              + ", ".join(f"{r['temperature_c_each_minute'][k]:.1f} °C" for k in (30, 60, 90)))
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
