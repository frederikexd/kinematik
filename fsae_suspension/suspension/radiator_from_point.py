# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""A radiator measured once: its heat at other air flows and temperatures.

Give one measured point (air flow, coolant flow, both inlet temperatures, and the heat or the coolant's temperature
drop). The UA that explains it is solved with cooling.radiator_heat_w and carried to other air flows with
cooling.ua_at_flow. No core dimensions are used.

How far it has been tested, all on published wind-tunnel radiators: a louvered core predicted blind from one point at
half to twice its air flow, 3 of 3 points within 10 % (benchmarks/published_michigan_louvered), and another
radiator's 18 points within 8 % (benchmarks/radiator_measured). Changing the coolant flow was up to 15 % off. Not
tested on a car. Outside half to twice the measured air flow a result is marked as untested.

A wrong measurement carries straight through: the coolant's temperature drop is often small, so match both sensors in
the same water first.

    python -m suspension.radiator_from_point --config point.json
"""
from __future__ import annotations

import argparse
import json
from dataclasses import dataclass

from suspension import cooling
from suspension.radiator_check import air_density_kg_m3

TESTED_LOW, TESTED_HIGH = 0.5, 2.0       # tested range of the air flow, as a share of the measured one
MAX_NTU = 100.0                          # a radiator already rejects all it can; the exchanger series ends above this


@dataclass
class MeasuredPoint:
    """One measured point: air flow through the core in m³/h, coolant flow in L/min, inlet temperatures in °C, and
    either the heat in kW or the coolant's temperature drop in °C. sensor_error_c is what the two coolant sensors read
    apart in the same water, in °C."""
    air_m3_h: float
    coolant_lpm: float
    coolant_in_c: float
    air_in_c: float
    heat_kw: float | None = None
    coolant_drop_c: float | None = None
    coolant_key: str = "water"
    sensor_error_c: float = 0.0


def _flows(air_m3_h: float, air_in_c: float, lpm: float, cool) -> tuple[float, float]:
    """Air and coolant mass flow (kg/s) from the air flow (m³/h) at its inlet temperature (°C) and the coolant's
    (L/min)."""
    return air_m3_h / 3600.0 * air_density_kg_m3(air_in_c), lpm / 60000.0 * cool.rho_kg_m3


def _q(ua: float, m_air: float, m_cool: float, cp: float, t_cool: float, t_air: float) -> float:
    return cooling.radiator_heat_w(ua_w_per_k=ua, air_mass_flow_kg_s=m_air, coolant_mass_flow_kg_s=m_cool,
                                   coolant_cp_j_kgk=cp, coolant_in_c=t_cool, air_in_c=t_air)["q_w"]


def measured_heat_w(p: MeasuredPoint) -> float:
    """The point's heat (W): as given, or from the coolant's flow and temperature drop."""
    if (p.heat_kw is None) == (p.coolant_drop_c is None):
        raise ValueError("give either the measured heat or the coolant's temperature drop, not both")
    cool = cooling.coolant(p.coolant_key)
    if p.heat_kw is not None:
        return p.heat_kw * 1000.0
    return p.coolant_lpm / 60000.0 * cool.rho_kg_m3 * cool.cp_j_kgk * p.coolant_drop_c


def rated_ua_w_per_k(p: MeasuredPoint) -> float:
    """The UA (W/K) that gives the measured heat at the measured point. ValueError when no radiator could: more heat
    than the air or the coolant can carry, which means one of the measurements is off."""
    if min(p.air_m3_h, p.coolant_lpm) <= 0 or p.coolant_in_c <= p.air_in_c or p.sensor_error_c < 0:
        raise ValueError("the flows must be positive, the coolant hotter than the air, and the sensor error not negative")
    q = measured_heat_w(p)
    if q <= 0:
        raise ValueError("the measured heat must be positive")
    cool = cooling.coolant(p.coolant_key)
    m_air, m_cool = _flows(p.air_m3_h, p.air_in_c, p.coolant_lpm, cool)
    lo, hi = 0.0, MAX_NTU * min(m_air * 1007.0, m_cool * cool.cp_j_kgk)
    if _q(hi, m_air, m_cool, cool.cp_j_kgk, p.coolant_in_c, p.air_in_c) < q:
        raise ValueError("the measured heat is more than this air and coolant can carry: check the flows and sensors")
    for _ in range(100):  # pragma: no mutate (bisection count: converged long before)
        mid = 0.5 * (lo + hi)
        if _q(mid, m_air, m_cool, cool.cp_j_kgk, p.coolant_in_c, p.air_in_c) < q:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def predict(p: MeasuredPoint, air_flows_m3_h: list, *, coolant_in_c: float | None = None,
            air_in_c: float | None = None, coolant_lpm: float | None = None) -> dict:
    """Heat (kW) at each air flow (m³/h), at the measured temperatures (°C) and coolant flow (L/min) unless others
    are given, with whether each air flow is in the tested range, the UA (W/K), and the sensor error as a share of the
    measured heat (dimensionless)."""
    ua = rated_ua_w_per_k(p)
    cool = cooling.coolant(p.coolant_key)
    t_c = p.coolant_in_c if coolant_in_c is None else coolant_in_c
    t_a = p.air_in_c if air_in_c is None else air_in_c
    lpm = p.coolant_lpm if coolant_lpm is None else coolant_lpm
    if not air_flows_m3_h or min(air_flows_m3_h) <= 0 or lpm <= 0 or t_c <= t_a:
        raise ValueError("the air and coolant flows must be positive and the coolant hotter than the air")
    m_ref, c_ref = _flows(p.air_m3_h, p.air_in_c, p.coolant_lpm, cool)
    rows = []
    for v in air_flows_m3_h:
        m_air, m_cool = _flows(v, t_a, lpm, cool)
        q = _q(cooling.ua_at_flow(ua, m_ref, m_air, c_ref, m_cool), m_air, m_cool, cool.cp_j_kgk, t_c, t_a)
        ratio = m_air / m_ref
        rows.append(dict(air_m3_h=v, heat_kw=q / 1000.0,
                         tested_range=TESTED_LOW - 1e-9 <= ratio <= TESTED_HIGH + 1e-9))
    err_w = p.sensor_error_c * c_ref * cool.cp_j_kgk
    return dict(ua_w_per_k=ua, measured_kw=measured_heat_w(p) / 1000.0, rows=rows,
                coolant_flow_changed=abs(lpm - p.coolant_lpm) > 1e-9,
                sensor_error_share=err_w / measured_heat_w(p))


def sensor_warning(res: dict) -> str | None:
    """What to do when the sensor error (°C) is over 10 % of the measured heat (W); None when it isn't."""
    if res["sensor_error_share"] <= 0.10:
        return None
    return (f"The sensor error is {100 * res['sensor_error_share']:.0f} % of the measured heat, and every result here "
            "carries it. Match the two sensors in the same water, or use less coolant flow, and measure again.")


def summary(res: dict) -> str:
    """A short plain-text report of predict()."""
    lines = [f"Measured: {res['measured_kw']:.2f} kW (UA {res['ua_w_per_k']:.0f} W/K)."]
    for r in res["rows"]:
        lines.append(f"  {r['air_m3_h']:.0f} m³/h: {r['heat_kw']:.2f} kW"
                     + ("" if r["tested_range"] else "  (untested: outside half to twice the measured air flow)"))
    if res["coolant_flow_changed"]:
        lines.append("The coolant flow differs from the measured one: up to 15 % off in earlier tests.")
    if sensor_warning(res):
        lines.append(sensor_warning(res))
    lines.append("Tested on published wind-tunnel radiators, not on a car.")
    return "\n".join(lines)


def main(argv=None) -> int:
    """Command line: read {"point": {...}, "air_flows_m3_h": [...]} from JSON (m³/h, L/min, °C, kW), with optional
    coolant_in_c, air_in_c (°C) and coolant_lpm (L/min) to predict at, and print the report (kW, W/K)."""
    ap = argparse.ArgumentParser(prog="python -m suspension.radiator_from_point",
                                 description="A radiator measured once: its heat at other air flows.")
    ap.add_argument("--config", required=True, help="JSON with a measured point and the air flows to predict")
    a = ap.parse_args(argv)
    with open(a.config, encoding="utf-8") as f:
        cfg = json.load(f)
    point, flows = MeasuredPoint(**cfg.pop("point")), cfg.pop("air_flows_m3_h")
    print(summary(predict(point, flows, **cfg)))
    return 0


if __name__ == "__main__":  # pragma: no cover
    raise SystemExit(main())
