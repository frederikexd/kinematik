# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""
Coolant temperature over a run: a lumped transient model of a liquid cooling loop.

The loop is one thermal mass C (J/K: the coolant plus the metal it wets) at one temperature T, taken as the radiator
inlet. Heat goes in from the power trace and leaves through the radiator, rated by effectiveness-NTU
(cooling.radiator_heat_w) with the UA scaled to the moment's air and coolant flows (cooling.ua_at_flow), or, for a
radiator with no rating, worked out from its core geometry at each moment's flows and temperatures
(radiator_geometry.ua_from_geometry):

    C dT/dt = Q_in(t) - eps * C_min * (T - T_air)

Air through the core is air_speed_ratio x vehicle speed (never below min_air_speed_m_s, for a fan) over the core's
face area. Between samples the inputs are held at the earlier sample, and each step is solved exactly (an exponential
approach to that step's equilibrium), so it is stable at any sample rate and conserves energy:
the heat in, minus the heat out, equals C times the temperature change.

Optionally, the parts that make the heat (motor and inverter) get a thermal mass of their own, joined to the coolant
by a conductance. Their loss then heats them first and reaches the coolant with a lag; a potted motor, whose potting
conducts poorly, keeps much of a run's heat. Added after a blind prediction for a team's run assumed all the loss
reached the coolant at once and ran too hot (docs/case-studies/uon-cooling-blind-miss.md). Off unless both fields are
given; nothing is tuned to that run.

    C_parts dT_parts/dt = Q_in(t) - G (T_parts - T)
    C dT/dt             = G (T_parts - T) - eps * C_min * (T - T_air)

What it leaves out, by design: the time the coolant takes to travel round the loop, the temperature differences
inside the motor and inverter (beyond the optional lumped parts), heat lost from housings and hoses, and the fan's
own map. Each one is a reason a
logged trace can differ from this one. Written before any team's logged temperatures were received.
"""
from __future__ import annotations

import csv
import io
import math
import sys
from dataclasses import dataclass, field
from pathlib import Path

from suspension.cooling import coolant, radiator_heat_w, ua_at_flow
from suspension.radiator_geometry import FlatTubeCore, ua_from_geometry

#: Specific heats of the metals a loop is usually made of, J/kg·K.
METAL_CP_J_KGK = {"aluminium": 900.0, "steel": 490.0, "copper": 385.0, "cast_iron": 460.0}


def thermal_mass_j_k(coolant_volume_l: float, coolant_key: str = "water",
                     metal_kg: dict[str, float] | None = None) -> float:
    """The loop's heat capacity (J/K) from its coolant volume (litres) and the metal it wets (kg per metal)."""
    c = coolant(coolant_key)
    total = coolant_volume_l / 1000.0 * c.rho_kg_m3 * c.cp_j_kgk
    for metal, kg in (metal_kg or {}).items():
        total += kg * METAL_CP_J_KGK[metal]
    return total


def air_density_kg_m3(ambient_c: float, pressure_pa: float = 101325.0) -> float:
    """Dry-air density (kg/m³) at a temperature (°C) and pressure (Pa)."""
    return pressure_pa / (287.05 * (ambient_c + 273.15))


@dataclass
class TransientLoop:
    """A cooling loop for simulate(). Units are in each field's name: W/K, m/s, m², L/min, J/K."""
    thermal_mass_j_k: float
    ua_ref_w_per_k: float                 # the radiator's UA at its rating point
    ua_ref_air_speed_m_s: float           # air speed through the core at the rating point
    core_face_area_m2: float
    flow_lpm: float
    coolant_key: str = "water"
    ua_ref_flow_lpm: float | None = None  # coolant flow at the rating point (None: same as flow_lpm)
    air_speed_ratio: float = 1.0          # air speed through the core / vehicle speed
    min_air_speed_m_s: float = 0.0        # with a fan running, air never drops below this
    arrangement: str = "both_unmixed"
    notes: list[str] = field(default_factory=list)
    core: FlatTubeCore | dict | None = None   # core geometry: rates the UA from it (ua_ref fields then unused)
    ua_scale: float = 1.0                     # multiplies the UA: 1 as rated; a calibration from a logged run sets it
    parts_thermal_mass_j_k: float | None = None      # motor + inverter heat capacity, J/K (None: heat goes straight in)
    parts_to_coolant_w_per_k: float | None = None    # conductance from those parts to the coolant, W/K

    def __post_init__(self) -> None:
        if not self.ua_scale > 0.0:
            raise ValueError("ua_scale must be positive")
        if isinstance(self.core, dict):
            self.core = FlatTubeCore(**self.core)
        if self.core is not None:
            self.core_face_area_m2 = self.core.face_area_m2
        parts = (self.parts_thermal_mass_j_k, self.parts_to_coolant_w_per_k)
        if (parts[0] is None) != (parts[1] is None):
            raise ValueError("give both parts_thermal_mass_j_k and parts_to_coolant_w_per_k, or neither")
        if parts[0] is not None and not (parts[0] > 0.0 and parts[1] > 0.0):
            raise ValueError("the parts' thermal mass and conductance must be positive")

    @property
    def has_parts(self) -> bool:
        """True when the motor and inverter carry their own thermal mass."""
        return self.parts_thermal_mass_j_k is not None


def _step(t_c: float, q_in: float, k: float, t_air: float, c: float, dt: float) -> float:
    """Exact update over dt (s) for C dT/dt = q_in - k (T - t_air), q_in in W, k in W/K, C in J/K; °C in and out."""
    if k <= 0.0:
        return t_c + q_in * dt / c
    t_eq = t_air + q_in / k
    return t_eq + (t_c - t_eq) * math.exp(-k * dt / c)


def _step_two(t_parts_c: float, t_c: float, q_in: float, g: float, k: float, t_air: float,
              c_parts: float, c: float, dt: float) -> tuple[float, float]:
    """Exact update over dt (s) of the parts and coolant temperatures (°C) for the two-node loop (W, W/K, J/K)."""
    import numpy as np
    from scipy.linalg import expm
    a = np.array([[-g / c_parts, g / c_parts, q_in / c_parts],
                  [g / c, -(g + k) / c, k * t_air / c],
                  [0.0, 0.0, 0.0]])
    x = expm(a * dt) @ np.array([t_parts_c, t_c, 1.0])
    return float(x[0]), float(x[1])


def simulate(loop: TransientLoop, time_s, heat_w, speed_m_s, ambient_c, start_c: float) -> dict:
    """Coolant temperature (°C) at each sample of a run; time in s, heat into the coolant in W, vehicle speed in m/s,
    ambient in °C (one value or one per sample). Returns lists: time_s, coolant_c (radiator inlet), radiator_out_c,
    q_rad_w, plus energy_in_j and energy_out_j."""
    n = len(time_s)
    if not (len(heat_w) == len(speed_m_s) == n) or n < 1:
        raise ValueError("time, heat and speed need the same number of samples")
    amb = [float(ambient_c)] * n if isinstance(ambient_c, (int, float)) else [float(a) for a in ambient_c]
    if len(amb) != n:
        raise ValueError("ambient needs one value or one per sample")
    cl = coolant(loop.coolant_key)
    m_cool = loop.flow_lpm / 60.0 / 1000.0 * cl.rho_kg_m3
    m_cool_ref = (loop.ua_ref_flow_lpm if loop.ua_ref_flow_lpm is not None else loop.flow_lpm) / 60.0 / 1000.0 * cl.rho_kg_m3

    def rating(i: int, t_c: float) -> tuple[float, dict]:
        rho = air_density_kg_m3(amb[i])
        v_core = max(loop.air_speed_ratio * float(speed_m_s[i]), loop.min_air_speed_m_s)
        m_air = rho * loop.core_face_area_m2 * v_core
        if m_air <= 0.0:
            return 0.0, dict(q_w=0.0, coolant_out_c=t_c)
        if loop.core is not None:
            if loop.coolant_key != "water":
                raise ValueError("the geometry rating has water properties only")
            ua = ua_from_geometry(loop.core, m_air, m_cool, amb[i], t_c)["ua_w_per_k"]
        else:
            m_air_ref = rho * loop.core_face_area_m2 * loop.ua_ref_air_speed_m_s
            ua = ua_at_flow(loop.ua_ref_w_per_k, m_air_ref, m_air, m_cool_ref, m_cool)
        ua *= loop.ua_scale
        r = radiator_heat_w(ua_w_per_k=ua, air_mass_flow_kg_s=m_air, coolant_mass_flow_kg_s=m_cool,
                            coolant_cp_j_kgk=cl.cp_j_kgk, coolant_in_c=t_c, air_in_c=amb[i],
                            arrangement=loop.arrangement)
        k = r["effectiveness"] * min(m_air * 1007.0, m_cool * cl.cp_j_kgk)
        return k, r

    temps, outs, q_rad = [float(start_c)], [], []
    parts = [float(start_c)]
    e_in = e_out = 0.0
    for i in range(n):
        k, r = rating(i, temps[-1])
        q_rad.append(r["q_w"])
        outs.append(r["coolant_out_c"])
        if i == n - 1:
            break
        dt = float(time_s[i + 1]) - float(time_s[i])
        if dt < 0:
            raise ValueError("time must not go backwards")
        stored_j = 0.0
        if loop.has_parts:
            p_new, t_new = _step_two(parts[-1], temps[-1], float(heat_w[i]), loop.parts_to_coolant_w_per_k, k,
                                     amb[i], loop.parts_thermal_mass_j_k, loop.thermal_mass_j_k, dt)
            stored_j = loop.parts_thermal_mass_j_k * (p_new - parts[-1])
            parts.append(p_new)
        else:
            t_new = _step(temps[-1], float(heat_w[i]), k, amb[i], loop.thermal_mass_j_k, dt)
        e_in += float(heat_w[i]) * dt
        e_out += float(heat_w[i]) * dt - loop.thermal_mass_j_k * (t_new - temps[-1]) - stored_j
        temps.append(t_new)
    out = dict(time_s=[float(t) for t in time_s], coolant_c=temps, radiator_out_c=outs, q_rad_w=q_rad,
               energy_in_j=e_in, energy_out_j=e_out)
    if loop.has_parts:
        out["parts_c"] = parts
    return out


def read_trace_csv(data: bytes) -> dict[str, list[float]]:
    """A run from CSV with a header row: time_s, heat_w, speed_m_s and optionally ambient_c (s, W, m/s, °C).
    Header names are matched without case; extra columns are ignored."""
    rows = list(csv.reader(io.StringIO(data.decode("utf-8-sig"))))
    head = [h.strip().lower() for h in rows[0]]
    need = ["time_s", "heat_w", "speed_m_s"]
    missing = [h for h in need if h not in head]
    if missing:
        raise ValueError(f"CSV needs columns {', '.join(need)} (missing {', '.join(missing)})")
    cols = {h: head.index(h) for h in need + (["ambient_c"] if "ambient_c" in head else [])}
    out: dict[str, list[float]] = {h: [] for h in cols}
    for r in rows[1:]:
        if not r or not any(x.strip() for x in r):
            continue
        for h, i in cols.items():
            out[h].append(float(r[i]))
    return out


def main(argv: list[str] | None = None) -> int:
    """Command line: python -m suspension.cooling_transient TRACE.csv LOOP.json; prints the predicted trace as CSV."""
    import json
    args = sys.argv[1:] if argv is None else argv
    if len(args) != 2:
        print("usage: python -m suspension.cooling_transient TRACE.csv LOOP.json\n"
              "  TRACE.csv: time_s, heat_w, speed_m_s[, ambient_c]\n"
              "  LOOP.json: TransientLoop fields, plus start_c and ambient_c (if not in the CSV)")
        return 2
    trace = read_trace_csv(Path(args[0]).read_bytes())
    cfg = json.loads(Path(args[1]).read_text())
    start_c = cfg.pop("start_c")
    ambient = trace.get("ambient_c") or cfg.pop("ambient_c")
    cfg.pop("ambient_c", None)
    res = simulate(TransientLoop(**cfg), trace["time_s"], trace["heat_w"], trace["speed_m_s"], ambient, start_c)
    print("time_s,coolant_c,radiator_out_c,q_rad_w")
    for row in zip(res["time_s"], res["coolant_c"], res["radiator_out_c"], res["q_rad_w"]):
        print(",".join(f"{x:.4f}" for x in row))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
