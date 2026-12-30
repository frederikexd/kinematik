# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""What to do with a radiator estimate: go ahead, measure first, or change something.

radiator_check gives one heat for one air flow. A team rarely knows its air flow that well, and some of the air may go
around the core. This module runs the same check over what is uncertain and compares the whole range with the target:

    enough    even the lowest estimate reaches the target
    short     even the highest estimate does not
    no_air    the air cannot carry the target heat, whatever the radiator (an energy balance)
    measure   the target lies inside the range: the estimate cannot decide it

The range on the rating holds every one of 218 measured points for louvered fins (radiator_geometry.louver_error_range),
and is a factor of two either way for plain fins, which missed their blind test by about that much. The shares of air for a sealed and an open radiator are assumptions, not measurements. An early check: a test
still decides.
"""
from __future__ import annotations

from dataclasses import replace

from suspension.radiator_check import RadiatorDesignPoint, check, heat_from_ua_w
from suspension.radiator_geometry import louver_error_range

UA_RANGE_PLAIN = (0.5, 2.0)              # share of the plain-fin UA, without the model factor
AIR_PATHS = {"sealed": (0.95, 1.0), "open": (0.5, 1.0)}     # share of the air that goes through the core, assumed


def face_speed(readings_m_s: list) -> tuple[float, float]:
    """The mean air speed over the core face (m/s) from readings spread over it (m/s), and its uncertainty as a share
    of the mean (dimensionless): half the spread between the highest and lowest, at least 5 %, and 30 % for a single
    reading, since the center of a core is often faster than the rest."""
    if not readings_m_s or min(readings_m_s) <= 0:
        raise ValueError("give at least one air speed, all positive, in m/s")
    mean = sum(readings_m_s) / len(readings_m_s)
    if len(readings_m_s) == 1:
        return mean, 0.30
    return mean, max(0.05, 0.5 * (max(readings_m_s) - min(readings_m_s)) / mean)


def _heats(dp: RadiatorDesignPoint, air_m3_h: float, end: int | None) -> list:
    """Heat (W) for each fin gap at an air flow (m³/h): as rated for None, or at the low (0) or high (1) end of the
    rating's own range."""
    at = replace(dp, air_m3_h=air_m3_h, model_factor=1.0)
    out = []
    for r in check(at)["rows"]:
        share = (1.0 if end is None else UA_RANGE_PLAIN[end] if dp.louver_pitch_mm is None else
                 louver_error_range(r["re_louver"], dp.fin_pitch_mm / 1e3, dp.louver_pitch_mm / 1e3)[end])
        out.append(heat_from_ua_w(at, r["ua_w_per_k"] * share))
    return out


def decide(dp: RadiatorDesignPoint, *, air_error: float = 0.2, air_path: str = "open") -> dict:
    """The range of the heat (kW) over the air flow's uncertainty (air_error, a share of it, dimensionless), the share of the air that
    goes through the core (air_path: sealed or open), and the rating's own error; the verdict against dp's target; and
    which unknown widens the range most."""
    if not 0 <= air_error < 1:
        raise ValueError("the air flow's uncertainty must be a share from 0 to below 1")
    if air_path not in AIR_PATHS:
        raise ValueError(f"air_path must be one of: {', '.join(AIR_PATHS)}")
    share_lo, share_hi = AIR_PATHS[air_path]
    air_lo, air_hi = dp.air_m3_h * (1 - air_error) * share_lo, dp.air_m3_h * (1 + air_error) * share_hi
    low, high = min(_heats(dp, air_lo, 0)), max(_heats(dp, air_hi, 1))
    limit = check(replace(dp, air_m3_h=air_hi))["air_limit_kw"]
    target = dp.target_kw * 1000.0
    if limit * 1000.0 < target:
        verdict = "no_air"
    elif low >= target:
        verdict = "enough"
    elif high < target:
        verdict = "short"
    else:
        verdict = "measure"
    air_only = max(_heats(dp, air_hi, None)) - min(_heats(dp, air_lo, None))
    ua_only = max(_heats(dp, dp.air_m3_h, 1)) - min(_heats(dp, dp.air_m3_h, 0))
    return dict(verdict=verdict, low_kw=low / 1000.0, high_kw=high / 1000.0, target_kw=dp.target_kw,
                air_limit_kw=limit, biggest="air" if air_only >= ua_only else "fins")


_NEXT = {"air": "Biggest unknown: the air. Measure its speed at several places over the core, and seal the gaps around it.",
         "fins": "Biggest unknown: the radiator itself. Measure one point, or ask the supplier for one tested figure."}


def message(res: dict) -> str:
    """The verdict of decide() in plain words, with the range (kW) and what to find out next."""
    rng = f"{res['low_kw']:.0f} to {res['high_kw']:.0f} kW against a target of {res['target_kw']:g} kW"
    if res["verdict"] == "no_air":
        return (f"Not enough air. Even a perfect radiator could reject at most {res['air_limit_kw']:.0f} kW with this air, "
                f"and the target is {res['target_kw']:g} kW.")
    head = {"enough": "Probably enough", "short": "Probably too small", "measure": "Too close to call: measure first"}
    tail = " Confirm it with a test." if res["verdict"] == "enough" else " " + _NEXT[res["biggest"]]
    return f"{head[res['verdict']]}. {rng}.{tail}"
