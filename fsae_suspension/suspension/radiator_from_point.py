# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""A radiator measured once or twice: its heat at other air flows and temperatures.

Give one measured point (air flow, coolant flow, both inlet temperatures, and the heat or the coolant's temperature
drop). The UA that explains it is solved with cooling.radiator_heat_w and carried to other air flows with
cooling.ua_at_flow. No core dimensions are used.

**Two points at different air flows are much better than one.** Radiators differ in how strongly their UA follows the
air flow, and one point cannot show it. With a second point that exponent is solved instead of assumed.

How far it has been tested, all on published measurements. Blind, from one point: a louvered core at half to
twice its air flow, 3 of 3 within 10 % (benchmarks/published_michigan_louvered). Blind, from two points: a car radiator at
air speeds up to 2.2 m/s, 6 of 6 within 5 % (benchmarks/published_taler_radiator). In an open check on 20 measured heat
exchangers (tests/test_radiator_from_point.py) the UA from one point was within 20 % for 89 % of the predictions and up to
39 % off; from two points, within 10 % for 99 %. The range reported with each result holds at least 99 % of those.
Changing the coolant flow was up to 15 % off. In an open check on a road car while driving, 19 of 19 runs were within 16 %,
mostly too high, and uneven air explains little of it (benchmarks/falcon_road). Not tested on a
Formula Student car. Outside the tested air flows a result is marked.

A wrong measurement carries straight through: the coolant's temperature drop is often small, so match both sensors in
the same water first.

    python -m suspension.radiator_from_point --config point.json
"""
from __future__ import annotations

import argparse
import json
import math
from dataclasses import dataclass

from suspension import cooling
from suspension.radiator_check import air_density_kg_m3

TESTED_LOW, TESTED_HIGH = 0.5, 2.0       # one point: tested range of the air flow, as a share of the measured one
EXPONENT_RANGE, ONE_POINT_MARGIN = (0.35, 0.90), 0.07    # UA ~ air flow^n: what 20 measured exchangers span, and scatter
TWO_POINT_REACH, TWO_POINT_MARGIN = 1.5, 0.10            # two points: tested to 1.5 times beyond them, UA within 10 %
NEAR = 1.2                                               # a check this close to a given air flow is an easy one
MIN_POINT_RATIO = 1.5                                    # the two air flows must differ at least this much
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


def air_exponent(p: MeasuredPoint, second: MeasuredPoint) -> float:
    """n in UA ~ air flow^n (dimensionless) from two measured points. ValueError when they cannot show it: air flows
    less than 1.5 times apart, a different coolant or coolant flow, or a UA that does not rise believably."""
    if second.coolant_key != p.coolant_key or abs(second.coolant_lpm / p.coolant_lpm - 1.0) > 0.10:
        raise ValueError("both points need the same coolant and the same coolant flow, within 10 %")
    cool = cooling.coolant(p.coolant_key)
    ratio = _flows(second.air_m3_h, second.air_in_c, 1.0, cool)[0] / _flows(p.air_m3_h, p.air_in_c, 1.0, cool)[0]
    if max(ratio, 1.0 / ratio) < MIN_POINT_RATIO:
        raise ValueError("the two air flows must be at least 1.5 times apart")
    n = math.log(rated_ua_w_per_k(second) / rated_ua_w_per_k(p)) / math.log(ratio)
    if not 0.1 <= n <= 1.1:
        raise ValueError("the two points don't fit one radiator: check both measurements")
    return n


def predict(p: MeasuredPoint, air_flows_m3_h: list, *, second: MeasuredPoint | None = None,
            coolant_in_c: float | None = None, air_in_c: float | None = None, coolant_lpm: float | None = None) -> dict:
    """Heat (kW) at each air flow (m³/h), at the measured temperatures (°C) and coolant flow (L/min) unless others
    are given, with the low and high end of its range (kW), whether each air flow is in the tested range, the UA (W/K),
    and the sensor error as a share of the measured heat (dimensionless). A second point at another air flow narrows
    the range."""
    ua = rated_ua_w_per_k(p)
    n = None if second is None else air_exponent(p, second)
    cool = cooling.coolant(p.coolant_key)
    t_c = p.coolant_in_c if coolant_in_c is None else coolant_in_c
    t_a = p.air_in_c if air_in_c is None else air_in_c
    lpm = p.coolant_lpm if coolant_lpm is None else coolant_lpm
    if not air_flows_m3_h or min(air_flows_m3_h) <= 0 or lpm <= 0 or t_c <= t_a:
        raise ValueError("the air and coolant flows must be positive and the coolant hotter than the air")
    m_ref, c_ref = _flows(p.air_m3_h, p.air_in_c, p.coolant_lpm, cool)
    points = [p] if second is None else [p, second]
    err = max(q.sensor_error_c * _flows(q.air_m3_h, q.air_in_c, q.coolant_lpm, cool)[1] * cool.cp_j_kgk
              / measured_heat_w(q) for q in points)
    reach_lo, reach_hi = TESTED_LOW, TESTED_HIGH
    if second is not None:
        ends = sorted([1.0, _flows(second.air_m3_h, second.air_in_c, 1.0, cool)[0] / m_ref])
        reach_lo, reach_hi = ends[0] / TWO_POINT_REACH, ends[1] * TWO_POINT_REACH
    rows = []
    for v in air_flows_m3_h:
        m_air, m_cool = _flows(v, t_a, lpm, cool)
        ratio = m_air / m_ref
        base = cooling.ua_at_flow(ua, m_ref, m_ref, c_ref, m_cool)          # at the coolant flow asked for
        if n is None:
            mid = cooling.ua_at_flow(ua, m_ref, m_air, c_ref, m_cool)
            ends = [base * ratio ** e for e in EXPONENT_RANGE]
            lo, hi = min(ends) * (1 - ONE_POINT_MARGIN), max(ends) * (1 + ONE_POINT_MARGIN)
        else:
            mid = base * ratio ** n
            lo, hi = mid * (1 - TWO_POINT_MARGIN), mid * (1 + TWO_POINT_MARGIN)
        q, q_lo, q_hi = (_q(u, m_air, m_cool, cool.cp_j_kgk, t_c, t_a) / 1000.0 for u in (mid, lo, hi))
        rows.append(dict(air_m3_h=v, heat_kw=q, low_kw=q_lo * max(0.0, 1 - err), high_kw=q_hi * (1 + err),
                         tested_range=reach_lo - 1e-9 <= ratio <= reach_hi + 1e-9))
    return dict(ua_w_per_k=ua, measured_kw=measured_heat_w(p) / 1000.0, rows=rows,
                coolant_flow_changed=abs(lpm - p.coolant_lpm) > 1e-9,
                sensor_error_share=err, points=len(points), air_exponent=n)


def check(p: MeasuredPoint, other: MeasuredPoint, second: MeasuredPoint | None = None) -> dict:
    """The prediction against a point you also measured but did not give to it: predicted and measured heat (kW), the range (kW), the
    error in percent, whether it is inside the range, and notes. Its own temperatures (°C) and coolant flow (L/min) are used."""
    if other.coolant_key != p.coolant_key:
        raise ValueError("the check needs the same coolant as the first point")
    r = predict(p, [other.air_m3_h], second=second, coolant_in_c=other.coolant_in_c, air_in_c=other.air_in_c,
                coolant_lpm=other.coolant_lpm)
    row, kw, notes = r["rows"][0], measured_heat_w(other) / 1000.0, []
    if kw <= 0:
        raise ValueError("the measured heat must be positive")
    if any(max(q.air_m3_h / other.air_m3_h, other.air_m3_h / q.air_m3_h) < NEAR for q in (p, second) if q is not None):
        notes.append("this air flow is close to a point it was given, so this is an easy check")
    if not row["tested_range"]:
        notes.append("this air flow is outside the range the method was checked at")
    sensor = other.sensor_error_c * other.coolant_lpm / 60000.0 * cooling.coolant(other.coolant_key).rho_kg_m3 \
        * cooling.coolant(other.coolant_key).cp_j_kgk / (1000.0 * kw)
    if max(sensor, r["sensor_error_share"]) > 0.10:
        notes.append("the sensor difference is over 10 % of a measured heat, so the measurement itself is uncertain")
    return dict(predicted_kw=row["heat_kw"], low_kw=row["low_kw"], high_kw=row["high_kw"], measured_kw=kw, points=r["points"],
                error_percent=100.0 * (row["heat_kw"] / kw - 1.0), inside=row["low_kw"] <= kw <= row["high_kw"], notes=notes)


def check_lines(c: dict) -> str:
    """The result of `check` for the person who measured it, in kW and %."""
    from .self_check import signed
    return "\n".join([f"Predicted {c['predicted_kw']:.2f} kW, range {c['low_kw']:.2f} to {c['high_kw']:.2f} kW. You measured {c['measured_kw']:.2f} kW.",
                      f"{signed(c['error_percent'], '%').capitalize()}, {'inside' if c['inside'] else 'outside'} the range.",
                      *(f"Note: {n}." for n in c["notes"])])


def check_share(c: dict) -> str:
    """The same as text to share: only the error (%), no flow, heat or temperature."""
    from .self_check import share_text, signed
    return share_text(f"a radiator's heat at another air speed, from {'one measured point' if c['points'] == 1 else 'two measured points'}",
                      signed(c["error_percent"], "%"), "inside the range" if c["inside"] else "outside the range", notes=tuple(c["notes"]))


def verdict(row: dict, target_kw: float) -> str:
    """One predicted row against a target heat (kW), in plain words."""
    rng = f"{row['low_kw']:.1f} to {row['high_kw']:.1f} kW against {target_kw:g} kW"
    if not row["tested_range"]:
        return f"Untested air flow, no verdict: {rng}."
    if row["low_kw"] >= target_kw:
        return f"Enough, even at the low end: {rng}. Confirm it with a test."
    if row["high_kw"] < target_kw:
        return f"Not enough, even at the high end: {rng}."
    return f"Too close to call: {rng}. Measure at this air flow."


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
        lines.append(f"  {r['air_m3_h']:.0f} m³/h: {r['heat_kw']:.2f} kW ({r['low_kw']:.2f} to {r['high_kw']:.2f})"
                     + ("" if r["tested_range"] else "  (untested: outside the air flows this was checked at)"))
    if res["points"] == 1:
        lines.append("From one point. A second one, at 1.5 times this air flow or more, makes the range much smaller.")
    if res["coolant_flow_changed"]:
        lines.append("The coolant flow differs from the measured one: up to 15 % off in earlier tests.")
    if sensor_warning(res):
        lines.append(sensor_warning(res))
    lines.append("Checked on published measurements. On a road car it read up to 15 % too high; not tested on a Formula Student car.")
    return "\n".join(lines)


def main(argv=None) -> int:
    """Command line: read {"point": {...}, "air_flows_m3_h": [...]} from JSON (m³/h, L/min, °C, kW), with optional
    second (another point like the first), coolant_in_c, air_in_c (°C) and coolant_lpm (L/min) to predict at, and print the report (kW, W/K)."""
    ap = argparse.ArgumentParser(prog="python -m suspension.radiator_from_point",
                                 description="A radiator measured once: its heat at other air flows.")
    ap.add_argument("--config", required=True, help="JSON with a measured point and the air flows to predict")
    a = ap.parse_args(argv)
    with open(a.config, encoding="utf-8") as f:
        cfg = json.load(f)
    point, flows = MeasuredPoint(**cfg.pop("point")), cfg.pop("air_flows_m3_h")
    second = cfg.pop("second", None)
    print(summary(predict(point, flows, second=None if second is None else MeasuredPoint(**second), **cfg)))
    return 0


if __name__ == "__main__":  # pragma: no cover
    raise SystemExit(main())
