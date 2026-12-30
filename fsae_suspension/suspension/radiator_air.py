# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""
How hard a radiator core is for the air to get through: its pressure drop, the numbers a CFD model of it needs, and the most
air a car's own speed can push through it.

The core is described as in radiator_geometry.FlatTubeCore, with plain or louvered fins. The drop is the friction along the
fins plus the losses at the core's front and back:

    dp = (f A/Ac + Kc + Ke) rho v_c^2 / 2

at the air speed v_c between the fins. Plain fins: laminar rectangular channel friction (Shah and London; Blasius when
turbulent) with the extra loss of the developing flow. Louvered fins: the friction formula of Dong et al. (2007), times 1.3,
because it read low against measured pressure drops. Checked in the open, not blind (benchmarks/radiator_air_drop): 190
measured points on 15 louvered cores are all between 0.7 and 1.4 times the result; one plain core within 6 % at 3 points.
Every result comes with that range. It takes the fins' own size as known: a guessed fin height, thickness or louver adds to it.

For CFD the drop is fitted as dp = a v + b v^2 with v the air speed in front of the core, and given as the two coefficients
of a porous zone as thick as the core. A real core is almost closed sideways: set the other directions much higher.

    python -m suspension.radiator_air --config core.json
"""
from __future__ import annotations

import argparse
import json

from suspension.pack_fan import channel_friction
from suspension.radiator_geometry import FlatTubeCore, Louver, air_props

R_AIR_J_KGK, P_ATM_PA = 287.05, 101325.0
ENTRY_K, EXIT_K, DEVELOPING_K = 0.4, 0.2, 1.2     # losses in dynamic pressures between the fins (dimensionless)
LOUVER_CORRECTION = 1.3                           # measured over calculated, two papers (benchmarks/radiator_air_drop)
LOUVER_RANGE, PLAIN_RANGE = (0.70, 1.40), (0.80, 1.25)      # shares of the result (dimensionless)
FIT_SPEEDS_M_S = (2.0, 3.0, 4.0, 5.0, 6.0, 8.0, 10.0, 12.0, 15.0)


def air_density_kg_m3(t_c: float) -> float:
    """Dry air at sea-level pressure and t_c (°C), kg/m³."""
    return P_ATM_PA / (R_AIR_J_KGK * (t_c + 273.15))


def louver_friction(re_lp: float, louver: Louver, *, fin_pitch_m: float, gap_m: float, depth_m: float) -> float:
    """Fanning friction factor (dimensionless) of louvered fins at a louver-pitch Reynolds number re_lp (dimensionless),
    lengths in m: Dong et al. (2007), made from 20 cores, before LOUVER_CORRECTION."""
    lp = louver.pitch_m
    return (0.54486 * re_lp ** -0.3068 * (louver.angle_deg / 90.0) ** 0.444 * (fin_pitch_m / lp) ** -0.9925
            * (gap_m / lp) ** 0.5458 * (louver.length_m / lp) ** -0.2003 * (depth_m / lp) ** 0.0688)


def pressure_drop_pa(core: FlatTubeCore, face_m_s: float, air_c: float = 25.0) -> dict:
    """The core's pressure drop (Pa) at the mean air speed in front of it (m/s) and air temperature (°C), as drop_pa with
    low_pa and high_pa, the range the measurements support. Air that heats up on the way through adds a few percent."""
    if face_m_s < 0:
        raise ValueError("the air speed cannot be negative")
    pitch, gap, depth = core.core_width_m / core.fins_per_row, core.gap(), core.core_depth_m
    w = pitch - core.fin_thickness_m
    tube_pitch = gap + core.channel_inner_height_m + 2.0 * core.channel_wall_m
    if w <= 0:
        raise ValueError("the fins are thicker than their pitch: no air can pass")
    if face_m_s == 0:
        return dict(drop_pa=0.0, low_pa=0.0, high_pa=0.0)
    v = face_m_s * pitch * tube_pitch / (w * gap)                 # between the fins
    rho, mu = air_density_kg_m3(air_c), air_props(air_c)[0]
    if core.louver is None:
        dh = 2.0 * w * gap / (w + gap)
        k = channel_friction(rho * v * dh / mu, min(w, gap) / max(w, gap)) * depth / dh + DEVELOPING_K + ENTRY_K + EXIT_K
        lo, hi = PLAIN_RANGE
    else:
        if min(core.louver.pitch_m, core.louver.length_m, core.louver.angle_deg) <= 0 or core.louver.length_m > gap:
            raise ValueError("the louver's pitch, length and angle must be positive, and its length at most the gap")
        f = louver_friction(rho * v * core.louver.pitch_m / mu, core.louver, fin_pitch_m=pitch, gap_m=gap, depth_m=depth)
        k = LOUVER_CORRECTION * (f * 2.0 * (w + gap) * depth / (w * gap) + ENTRY_K + EXIT_K)
        lo, hi = LOUVER_RANGE
    drop = 0.5 * k * rho * v * v
    return dict(drop_pa=drop, low_pa=lo * drop, high_pa=hi * drop)


def cfd_coefficients(core: FlatTubeCore, air_c: float = 25.0) -> dict:
    """dp = a v + b v² over 2 to 15 m/s in front of the core (dp in Pa, v in m/s): a_pa_s_m and b_pa_s2_m2, the same as a
    porous zone as thick as the core (viscous_1_m2 in 1/m², inertial_1_m in 1/m: dp/L = mu D v + C rho v²/2), and the
    fit's largest error as a share of the drop (dimensionless)."""
    pts = [(v, pressure_drop_pa(core, v, air_c)["drop_pa"]) for v in FIT_SPEEDS_M_S]
    # least squares on dp/v = a + b v, each point weighted by v/dp so that relative errors count the same
    s = [sum((v / p) ** 2 * t for (v, p), t in zip(pts, terms)) for terms in (
        [1.0] * len(pts), [v for v, _ in pts], [v * v for v, _ in pts], [p / v for v, p in pts], [p for _, p in pts])]
    det = s[0] * s[2] - s[1] ** 2
    a, b = (s[3] * s[2] - s[1] * s[4]) / det, (s[0] * s[4] - s[1] * s[3]) / det
    if a < 0:                                                                         # keep the porous zone physical
        a, b = 0.0, s[4] / s[2]
    depth, rho, mu = core.core_depth_m, air_density_kg_m3(air_c), air_props(air_c)[0]
    return dict(a_pa_s_m=a, b_pa_s2_m2=b, viscous_1_m2=a / (mu * depth), inertial_1_m=2.0 * b / (rho * depth),
                fit_error=max(abs((a * v + b * v * v) / p - 1.0) for v, p in pts))


def most_air(core: FlatTubeCore, car_m_s: float, air_c: float = 25.0) -> dict:
    """The air a car's speed (m/s) could push through the core at air_c (°C) if all its dynamic pressure (push_pa, Pa) were
    used on the core: face_m_s (m/s) in front of it and kg_s (kg/s), with the range of the drop. A real duct gives less.
    A fan or strong suction behind the radiator can add to it."""
    if car_m_s <= 0:
        raise ValueError("the car's speed must be positive")
    push = 0.5 * air_density_kg_m3(air_c) * car_m_s ** 2

    def solve(key: str) -> float:
        """Face speed (m/s) at which the drop equals the push (Pa); never above the car's own speed."""
        lo, hi = 0.0, car_m_s
        for _ in range(60):  # pragma: no mutate (bisection count)
            mid = 0.5 * (lo + hi)
            lo, hi = (mid, hi) if pressure_drop_pa(core, mid, air_c)[key] < push else (lo, mid)
        return lo
    v = solve("drop_pa")
    per = air_density_kg_m3(air_c) * core.face_area_m2
    return dict(push_pa=push, face_m_s=v, low_m_s=solve("high_pa"), high_m_s=solve("low_pa"), kg_s=per * v,
                low_kg_s=per * solve("high_pa"), high_kg_s=per * solve("low_pa"))


def report(core: FlatTubeCore, *, speeds_m_s: tuple = (2.0, 5.0, 10.0), car_m_s: float | None = None,
           air_c: float = 25.0) -> str:
    """A short plain-text report: the drop (Pa) at each air speed (m/s), the CFD coefficients and, with a car speed (m/s),
    the most air it can push through (kg/s)."""
    c = cfd_coefficients(core, air_c)
    lines = [f"Pressure drop through the core, {'plain' if core.louver is None else 'louvered'} fins, air at {air_c:g} °C:"]
    for v in speeds_m_s:
        p = pressure_drop_pa(core, v, air_c)
        lines.append(f"  {v:g} m/s in front of the core: {p['drop_pa']:.0f} Pa ({p['low_pa']:.0f} to {p['high_pa']:.0f})")
    lines += [f"For CFD: drop in Pa = {c['a_pa_s_m']:.3g} v + {c['b_pa_s2_m2']:.3g} v², with v in m/s in front of the core.",
              f"As a porous zone {1000 * core.core_depth_m:g} mm thick: viscous resistance {c['viscous_1_m2']:.3g} 1/m², "
              f"inertial resistance {c['inertial_1_m']:.3g} 1/m. Set the sideways directions about 1000 times higher."]
    if car_m_s:
        m = most_air(core, car_m_s, air_c)
        lines.append(f"At {3.6 * car_m_s:.0f} km/h the air can push with {m['push_pa']:.0f} Pa. If all of it were used on the core: "
                     f"{m['face_m_s']:.1f} m/s, {m['kg_s']:.2f} kg/s ({m['low_kg_s']:.2f} to {m['high_kg_s']:.2f}). "
                     "A real duct gives less; a fan can add to it.")
    lines.append("Checked against measured cores, not blind. A guessed fin height or louver makes it less certain than the range says.")
    return "\n".join(lines)


def core_from_dict(d: dict) -> FlatTubeCore:
    """A core from plain values in mm: height_mm, width_mm, depth_mm, fin_pitch_mm, fin_height_mm (the gap between tubes),
    tube_mm (outside height) and, optional, fin_thickness_mm and louver_pitch_mm, louver_length_mm, louver_angle_deg (°)."""
    need = {"height_mm", "width_mm", "depth_mm", "fin_pitch_mm", "fin_height_mm", "tube_mm"}
    louver = {"louver_pitch_mm", "louver_length_mm", "louver_angle_deg"}
    if need - set(d) or set(d) - need - louver - {"fin_thickness_mm"}:
        raise ValueError(f"give {', '.join(sorted(need))} and optionally fin_thickness_mm and the louver's three values")
    if 0 < len(louver & set(d)) < 3:
        raise ValueError("a louver needs its pitch, length and angle")
    if min(d.values()) <= 0:
        raise ValueError("all values must be positive")
    mm = {k: v / 1000.0 for k, v in d.items()}
    wall = min(0.0003, mm["tube_mm"] / 4.0)
    return FlatTubeCore(mm["height_mm"], mm["width_mm"], mm["depth_mm"],
                        max(2, round(mm["height_mm"] / (mm["fin_height_mm"] + mm["tube_mm"]))), mm["tube_mm"] - 2.0 * wall,
                        mm["depth_mm"], max(1, round(mm["width_mm"] / mm["fin_pitch_mm"])), gap_m=mm["fin_height_mm"],
                        channel_wall_m=wall, fin_thickness_m=mm.get("fin_thickness_mm", 0.0001),
                        louver=Louver(mm["louver_pitch_mm"], mm["louver_length_mm"], d["louver_angle_deg"])
                        if louver <= set(d) else None)


def main(argv=None) -> int:
    """Command line: read {"core": {... in mm}, "speeds_m_s": [...], "car_m_s": 20, "air_c": 25} from JSON and print the
    report (Pa, m/s, kg/s)."""
    ap = argparse.ArgumentParser(prog="python -m suspension.radiator_air",
                                 description="A radiator core's pressure drop on the air side, and its numbers for CFD.")
    ap.add_argument("--config", required=True, help="JSON with the core's size in mm")
    with open(ap.parse_args(argv).config, encoding="utf-8") as f:
        d = json.load(f)
    print(report(core_from_dict(d["core"]), speeds_m_s=tuple(d.get("speeds_m_s", (2.0, 5.0, 10.0))), car_m_s=d.get("car_m_s"),
                 air_c=d.get("air_c", 25.0)))
    return 0


if __name__ == "__main__":  # pragma: no cover
    raise SystemExit(main())
