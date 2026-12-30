# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""Radiator design check: can a radiator reject a target heat at a design point, from its core size alone?

For a team with a radiator's outer core dimensions, tube rows and fin pitch but no datasheet rating. The UA comes from
radiator_geometry.ua_from_geometry (plain fins, no louvres), the heat from cooling.radiator_heat_w (crossflow
effectiveness-NTU), the coolant's properties from cooling.coolant. Three things the core size does not give are
assumptions, swept or stated: the clear gap between tubes (the fin height, swept), the tube's inner height and wall,
and treating the tube rows as one deep tube.

What it reports at the design point: the UA the target needs, the UA and heat from the geometry with plain fins, the
same times a model factor (for example 1.4, what Nottingham's plain-finned radiator shed over the geometry rating,
docs/case-studies/uon-cooling-blind-miss.md), the factor still missing to reach the target, and the most heat the air
can carry at full and half air flow (air heated to the coolant's inlet temperature). A rough design check: in a blind
test on a published radiator the plain-fin rating was about half the measured air-side heat transfer
(benchmarks/published_michigan_radiator). The air limit is an energy balance and holds. With one measured point, use
radiator_from_point.

    python -m suspension.radiator_check --config radiator.json
"""
from __future__ import annotations

import argparse
import json
from dataclasses import dataclass, field

from suspension import cooling
from suspension import radiator_geometry as rg

R_AIR_J_KGK = 287.05
P_ATM_PA = 101325.0


@dataclass
class RadiatorDesignPoint:
    """A radiator and its design point. Lengths in mm, flows in L/min (coolant) and m³/h (air), temperatures in °C."""
    core_height_mm: float
    core_width_mm: float
    core_depth_mm: float
    tube_rows: int
    fin_pitch_mm: float
    coolant_lpm: float
    coolant_in_c: float
    air_m3_h: float
    air_in_c: float
    target_kw: float
    coolant_key: str = "water"
    fin_gaps_mm: list = field(default_factory=lambda: [6.0, 8.0, 10.0])   # assumed clear gap between tubes, swept
    tube_inner_height_mm: float = 1.4     # assumed
    tube_wall_mm: float = 0.3             # assumed
    model_factor: float = 1.4             # applied on top of the plain-fin UA; 1.0 for the geometry alone
    louver_pitch_mm: float | None = None  # louvered fins: give all three; model_factor is then not used
    louver_length_mm: float | None = None    # across the gap between tubes
    louver_angle_deg: float | None = None


def air_density_kg_m3(t_c: float) -> float:
    """Dry air at sea-level pressure (ideal gas), kg/m³."""
    return P_ATM_PA / (R_AIR_J_KGK * (t_c + 273.15))


def louvered(dp: RadiatorDesignPoint) -> bool:
    """Whether the fins are louvered (dimensionless flag). ValueError when only some louver numbers are given."""
    given = [v is not None for v in (dp.louver_pitch_mm, dp.louver_length_mm, dp.louver_angle_deg)]
    if any(given) and not all(given):
        raise ValueError("louvered fins need the louver's pitch, length and angle, all three")
    return all(given)


def _core(dp: RadiatorDesignPoint, gap_mm: float) -> rg.FlatTubeCore:
    h, w, d = dp.core_height_mm / 1000.0, dp.core_width_mm / 1000.0, dp.core_depth_mm / 1000.0
    wall, inner, gap = dp.tube_wall_mm / 1000.0, dp.tube_inner_height_mm / 1000.0, gap_mm / 1000.0
    tube = inner + 2.0 * wall
    n = int((h + gap) // (tube + gap))
    return rg.FlatTubeCore(core_height_m=h, core_width_m=w, core_depth_m=d, n_channels=n,
                           channel_inner_height_m=inner,
                           channel_inner_depth_m=d - 2.0 * wall * dp.tube_rows,   # the rows as one deep tube
                           fins_per_row=round(w / (dp.fin_pitch_mm / 1000.0)),
                           fin_rows_per_gap=1, rows_stacked=True, gap_m=gap, channel_wall_m=wall,
                           louver=(rg.Louver(dp.louver_pitch_mm / 1000.0, dp.louver_length_mm / 1000.0,
                                             dp.louver_angle_deg) if louvered(dp) else None))


def _heat_w(ua: float, m_air: float, m_cool: float, cp: float, dp: RadiatorDesignPoint) -> float:
    return cooling.radiator_heat_w(ua_w_per_k=ua, air_mass_flow_kg_s=m_air, coolant_mass_flow_kg_s=m_cool,
                                   coolant_cp_j_kgk=cp, coolant_in_c=dp.coolant_in_c, air_in_c=dp.air_in_c)["q_w"]


def heat_from_ua_w(dp: RadiatorDesignPoint, ua_w_per_k: float) -> float:
    """The heat (W) at dp for a UA in W/K."""
    cool = cooling.coolant(dp.coolant_key)
    return _heat_w(ua_w_per_k, dp.air_m3_h / 3600.0 * air_density_kg_m3(dp.air_in_c),
                   dp.coolant_lpm / 60000.0 * cool.rho_kg_m3, cool.cp_j_kgk, dp)


def ua_needed_w_per_k(target_w: float, m_air: float, m_cool: float, cp: float, dp: RadiatorDesignPoint) -> float | None:
    """The UA (W/K) that rejects target_w at the design point, by bisection on the heat; None when even an infinite
    UA cannot (the air or the coolant cannot carry that much)."""
    lo, hi = 0.0, 1.0
    while _heat_w(hi, m_air, m_cool, cp, dp) < target_w:
        hi *= 2.0
        if hi > 1e9:
            return None
    for _ in range(200):  # pragma: no mutate (bisection count: converged long before)
        mid = 0.5 * (lo + hi)
        if _heat_w(mid, m_air, m_cool, cp, dp) < target_w:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def check(dp: RadiatorDesignPoint) -> dict:
    """The design check at dp: flows, the UA the target needs, the plain-fin UA and heat for each assumed fin gap,
    the factored ones, the factor still missing, and the air-limited heat at full and half air flow. Mass flows in
    kg/s, face velocity in m/s, UA in W/K, heat in kW, fin gaps in mm."""
    if dp.tube_rows < 1 or min(dp.core_height_mm, dp.core_width_mm, dp.core_depth_mm, dp.fin_pitch_mm,
                               dp.coolant_lpm, dp.air_m3_h, dp.target_kw) <= 0:
        raise ValueError("dimensions, flows, the target and the tube rows must all be positive")
    if (not dp.fin_gaps_mm or min(dp.fin_gaps_mm) <= 0
            or min(dp.tube_inner_height_mm, dp.tube_wall_mm, dp.model_factor) <= 0):
        raise ValueError("the fin gaps, the tube's inner height and wall, and the model factor must all be positive")
    if dp.coolant_in_c <= dp.air_in_c:
        raise ValueError("the coolant must enter hotter than the air")
    if 2.0 * dp.tube_wall_mm * dp.tube_rows >= dp.core_depth_mm:
        raise ValueError(f"the tube walls ({dp.tube_rows} rows × 2 × {dp.tube_wall_mm:g} mm) fill the "
                         f"{dp.core_depth_mm:g} mm core thickness: no depth is left for the coolant")
    for gap in dp.fin_gaps_mm:
        if _core(dp, gap).n_channels < 2:
            raise ValueError(f"the {dp.core_height_mm:g} mm core is too short for two tubes with a {gap:g} mm fin gap")
    cool = cooling.coolant(dp.coolant_key)
    m_cool = dp.coolant_lpm / 60000.0 * cool.rho_kg_m3
    m_air = dp.air_m3_h / 3600.0 * air_density_kg_m3(dp.air_in_c)
    face_m2 = dp.core_height_mm * dp.core_width_mm / 1e6
    target_w = dp.target_kw * 1000.0
    ua_req = ua_needed_w_per_k(target_w, m_air, m_cool, cool.cp_j_kgk, dp)
    dt = dp.coolant_in_c - dp.air_in_c
    factor = 1.0 if louvered(dp) else dp.model_factor
    rows = []
    for gap in dp.fin_gaps_mm:
        core = _core(dp, gap)
        rated = rg.ua_from_geometry(core, m_air, m_cool, dp.air_in_c, dp.coolant_in_c)
        ua = rated["ua_w_per_k"]
        ua_f = ua * factor
        rows.append(dict(**({"re_louver": rated["re_louver"]} if louvered(dp) else {}), fin_gap_mm=gap, n_tubes=core.n_channels, fins_per_row=core.fins_per_row,
                         ua_w_per_k=ua, q_kw=_heat_w(ua, m_air, m_cool, cool.cp_j_kgk, dp) / 1000.0,
                         ua_factored_w_per_k=ua_f,
                         q_factored_kw=_heat_w(ua_f, m_air, m_cool, cool.cp_j_kgk, dp) / 1000.0,
                         extra_factor_needed=(None if ua_req is None else ua_req / ua_f)))
    return dict(coolant=cool.key, coolant_mass_flow_kg_s=m_cool, air_mass_flow_kg_s=m_air,
                face_velocity_m_s=dp.air_m3_h / 3600.0 / face_m2, target_kw=dp.target_kw,
                ua_needed_w_per_k=ua_req, model_factor=factor, louvered=louvered(dp), rows=rows,
                air_limit_kw=m_air * rg.AIR_CP_J_KGK * dt / 1000.0,
                air_limit_half_flow_kw=0.5 * m_air * rg.AIR_CP_J_KGK * dt / 1000.0)


ROUGH = ("Rough, not for choosing a radiator: rating one from its dimensions missed a blind test on a published radiator "
         "(air side 38 to 49 % too low, and 13 to 29 % too low with the 1.4). Measure one point and use "
         "radiator_from_point instead.")


LOUVERED = ("Louvered fins, from a published formula. Against 218 measured points on 18 published heat exchangers it was "
            "between 24 % too low and 94 % too high on the air side; worst for widely spaced fins in slow air. "
            "radiator_decision gives the range for your radiator. Not blind tested, and all the air must go through "
            "the core. One measured point is better: use radiator_from_point.")


def summary(res: dict) -> str:
    """A short plain-text report of check()."""
    qs = [r["q_kw"] for r in res["rows"]]
    qf = [r["q_factored_kw"] for r in res["rows"]]
    lines = [f"Face velocity {res['face_velocity_m_s']:.2f} m/s; air {res['air_mass_flow_kg_s']:.3f} kg/s, "
             f"coolant {res['coolant_mass_flow_kg_s']:.3f} kg/s ({res['coolant']}).",
             (f"UA needed for {res['target_kw']:g} kW: {res['ua_needed_w_per_k']:.0f} W/K."
              if res["ua_needed_w_per_k"] is not None
              else f"No UA reaches {res['target_kw']:g} kW: the flows cannot carry it."),
             (f"Louvered fins: {min(qs):.1f} to {max(qs):.1f} kW." if res["louvered"] else
              f"Plain fins: {min(qs):.1f} to {max(qs):.1f} kW. Times {res['model_factor']:g}: {min(qf):.1f} to "
              f"{max(qf):.1f} kW."),
             f"Most the air can carry: {res['air_limit_kw']:.1f} kW at full flow, "
             f"{res['air_limit_half_flow_kw']:.1f} kW at half."]
    need = [r["extra_factor_needed"] for r in res["rows"] if r["extra_factor_needed"] is not None]
    if need:
        lines.append(f"Still missing to reach the target: {min(need):.2f} to {max(need):.2f} times the factored UA.")
    lo, hi = rg.LOUVER_RE_RANGE
    if any(not lo <= r.get("re_louver", lo) <= hi for r in res["rows"]):
        lines.append("The air speed is outside the range the louver formula was made for.")
    lines.append(LOUVERED if res["louvered"] else ROUGH)
    return "\n".join(lines)


def main(argv=None) -> int:
    """Command line: read a design point from JSON (mm, L/min, m³/h, °C, kW) and print the check (kg/s, W/K, kW)."""
    ap = argparse.ArgumentParser(prog="python -m suspension.radiator_check",
                                 description="Radiator design check from core size, at a design point.")
    ap.add_argument("--config", required=True, help="JSON with RadiatorDesignPoint fields")
    a = ap.parse_args(argv)
    with open(a.config, encoding="utf-8") as f:
        dp = RadiatorDesignPoint(**json.load(f))
    print(summary(check(dp)))
    return 0


if __name__ == "__main__":  # pragma: no cover
    raise SystemExit(main())
