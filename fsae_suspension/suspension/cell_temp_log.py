# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""
The rest of a run's battery or motor temperature, from its first part.

Log the pack current and one cell temperature (such as the hottest) for the first part of a run. This fits how fast that cell
heats up for its current and how fast it cools, and predicts it for any current after that: the rest of the run, a second
driver, a harder stint. No cell type, layout, fan or resistance is needed, because the log already contains them:

    dT/dt = heating * I^2 - (T - T_air) / tau

The heating (°C per A² per second) and the start temperature are least-squares fits for each cooling time tau, and every tau
that fits the log about as well as the best one counts. The prediction is the middle of what they give and the range holds all
of them, because the single best fit of a short log often shows no cooling at all and then predicts too hot.
Current gaps (a driver change with the logger off) count as no current.

The same works for a motor, with its own current (or its torque: only the shape matters) and temperature. Blind on one race
car's endurance (benchmarks/afa_motor_temperature) it was 1.5 °C high for the second driver, but up to 15 °C low in the first
minutes after the stop, where the motor cooled slower than while driving.

What it does not know: anything the first part did not show. The heating is constant, so it goes wrong when the cells start
cold (their resistance falls a lot as they warm) or run nearly empty, and it assumes the same airflow throughout. In practice
on a public set of lab drives of one cell (benchmarks/cell_temp_log) the range held with air at 10 °C or warmer and a load
between half and twice the fitted one, and did not hold below that, so `report` warns outside those limits. The temperature
is what the sensor sees: the inside of the cell is hotter. It is not a safety limit.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

TAUS_S = tuple(np.geomspace(120.0, 30000.0, 60))      # cooling times tried, s
SAME_FIT = 1.10                                       # a tau counts when its misfit is within this factor of the best
SENSOR_C = 0.05                                       # and this much more, °C
MARGIN_C, MARGIN_SHARE = 0.5, 0.15                    # added to the range: °C, and share of the rise (dimensionless)
MIN_RISE_C = 3.0                                      # the first part must heat up at least this much, °C
LONGEST_GAP_S = 2.0                                   # a longer gap in the log counts as no current, s
LONG_STOP_S = 60.0                                    # report warns about a gap longer than this, s
LOAD_RATIO = (0.5, 2.0)                               # mean squared current, predicted over fitted part, where the range held
COLDEST_AIR_C = 10.0                                  # and the coldest air where it held, °C


@dataclass
class TempFit:
    """What the first part of the log showed. `options`: (tau in s, heating in °C/(A² s), start in °C above the air) for every
    cooling time that fits, the best first; misfit_c is the best one's root mean square, °C."""
    air_c: float
    options: list
    misfit_c: float
    rise_c: float


def per_second(time_s, current_a) -> tuple[np.ndarray, np.ndarray]:
    """(seconds from the start, mean squared current in A² over each second) from the current (A) logged
    at time_s (s), with any spacing. A gap longer than LONGEST_GAP_S counts as no current."""
    t, i = np.asarray(time_s, float), np.asarray(current_a, float)
    if t.size < 2 or t.size != i.size or not (np.all(np.isfinite(t)) and np.all(np.isfinite(i))) or np.any(np.diff(t) < 0):
        raise ValueError("the times must rise and the current must have a number at each of them")
    t = t - t[0]
    dt = np.diff(t)
    part = np.where(dt > LONGEST_GAP_S, 0.0, 0.5 * (i[1:] ** 2 + i[:-1] ** 2) * dt)
    total = np.concatenate(([0.0], np.cumsum(part)))
    grid = np.arange(0.0, np.floor(t[-1]) + 1.0)
    return grid[:-1], np.diff(np.interp(grid, t, total))


def _respond(i2: np.ndarray, tau: float) -> np.ndarray:
    """Temperature (°C) at the start of each second for a heating of 1, from the squared current (A²) and tau (s)."""
    keep, out, x = np.exp(-1.0 / tau), np.empty(i2.size), 0.0
    gain = tau * (1.0 - keep)
    for k, q in enumerate(i2):
        out[k] = x
        x = keep * x + gain * q
    return out


def fit(time_s, current_a, temp_time_s, temp_c, air_c: float | None = None) -> TempFit:
    """Fit the first part: the current (A) at time_s (s), the temperature (°C) at temp_time_s (s, the same clock). air_c is the
    air around the cells (°C); left out, it is taken as the first temperature."""
    t0 = float(np.asarray(time_s, float)[0])
    _, i2 = per_second(time_s, current_a)
    tt, temp = np.asarray(temp_time_s, float) - t0, np.asarray(temp_c, float)
    use = (tt >= 0) & (tt < i2.size) & np.isfinite(temp)
    if use.sum() < 10:
        raise ValueError("fewer than 10 temperatures in this part of the log")
    at, temp = tt[use].astype(int), temp[use]
    air = float(temp[0]) if air_c is None else float(air_c)
    rise = float(temp.max() - temp[0])
    if rise < MIN_RISE_C:
        raise ValueError(f"the temperature rose only {rise:.1f} °C: log a longer or harder part, at least {MIN_RISE_C:g} °C")
    found = []
    for tau in TAUS_S:
        a = np.column_stack([_respond(i2, tau)[at], np.exp(-at / tau)])
        (heat, start), *_ = np.linalg.lstsq(a, temp - air, rcond=None)
        if heat > 0:
            found.append((float(np.sqrt(np.mean((a @ (heat, start) - (temp - air)) ** 2))), (float(tau), float(heat), float(start))))
    if not found:
        raise ValueError("the temperature does not rise with the current: check the log")
    found.sort(key=lambda f: f[0])
    best = found[0][0]
    return TempFit(air, [o for m, o in found if m <= SAME_FIT * best + SENSOR_C], best, rise)


def predict(f: TempFit, time_s, current_a) -> dict:
    """The temperature over the whole run, first part included: seconds, temp_c, low_c and high_c (°C), from its current (A) at
    time_s (s), starting at the same moment as the fitted part."""
    grid, i2 = per_second(time_s, current_a)
    runs = np.array([f.air_c + heat * _respond(i2, tau) + start * np.exp(-grid / tau) for tau, heat, start in f.options])
    low, high = runs.min(axis=0), runs.max(axis=0)
    middle = 0.5 * (low + high)
    wide = MARGIN_C + MARGIN_SHARE * np.maximum(middle - f.air_c, 0.0)
    return dict(seconds=grid, temp_c=middle, low_c=low - wide, high_c=high + wide)


def read_log(text: str) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """(time in s, current in A, temperature in °C) from pasted or uploaded text: three columns with commas, semicolons, tabs
    or spaces between them. A title line is skipped, and the temperature may be missing in any line (NaN then)."""
    rows, bad = [], 0
    for line in text.lstrip("\ufeff").splitlines():
        if not line.strip():
            continue
        cut = next((c for c in (";", "\t", ",") if c in line), None)
        cells = [c.strip() for c in line.split(cut)]
        if cut in (";", "\t"):
            cells = [c.replace(",", ".") for c in cells]
        try:
            rows.append((float(cells[0]), float(cells[1]), float(cells[2]) if len(cells) > 2 and cells[2] else np.nan))
        except (ValueError, IndexError):
            bad += 1
            if rows or bad > 3:
                raise ValueError(f"cannot read this line: {line.strip()[:60]!r}. Each line needs a time in seconds, a "
                                 "current in A and a temperature in °C") from None
    if len(rows) < 20:
        raise ValueError("fewer than 20 lines with numbers")
    t, i, c = np.array(rows).T
    if np.any(np.diff(t) < 0):
        raise ValueError("the times must rise from line to line, in seconds")
    if float(np.median(np.diff(t))) > LONGEST_GAP_S:
        raise ValueError(f"the current must be logged at least every {LONGEST_GAP_S:g} s")
    return t, i, c


def run(time_s, current_a, temp_c, split_s: float, *, air_c: float | None = None, harder: float = 1.0) -> dict:
    """Fit the log before split_s (s from its start) and predict all of it. air_c: air around the cells, °C. harder multiplies the
    current after the split (dimensionless), for a harder or easier second part. Returns predict's arrays and: split_s, fit,
    warnings, highest (°C, after the split) with its low and high, and, where the log has temperatures after the split and harder
    is 1, measured_highest (°C) and inside (share of those temperatures in the range, dimensionless)."""
    t, i, temp = (np.asarray(a, float) for a in (time_s, current_a, temp_c))
    t = t - t[0]
    first = t <= split_s
    if first.all() or first.sum() < 10:
        raise ValueError("the first part must end inside the log")
    seen = first & np.isfinite(temp)
    f = fit(t[first], i[first], t[seen], temp[seen], air_c)
    out = predict(f, t, np.where(first, i, i * harder))
    grid, i2 = per_second(t, np.where(first, i, i * harder))
    before, after = grid < split_s, grid >= split_s
    if not after.any():
        raise ValueError("there is less than a second of log after the first part")
    load = float(np.mean(i2[after]) / max(np.mean(i2[before]), 1e-12))
    warnings = []
    if not LOAD_RATIO[0] <= load <= LOAD_RATIO[1]:
        warnings.append(f"The heating load after the first part is {load:.1f} times the load before it. The range was only right "
                        f"between {LOAD_RATIO[0]:g} and {LOAD_RATIO[1]:g} times.")
    if f.air_c < COLDEST_AIR_C:
        warnings.append(f"Below {COLDEST_AIR_C:g} °C the cells' resistance changes too much for this method, and the range was "
                        "often wrong.")
    stops = float(np.max(np.diff(t)))
    if stops > LONG_STOP_S:
        warnings.append(f"The log has a gap of {stops / 60:.0f} min. Do not trust the first 5 minutes after it: with the car stopped, things "
                        "cool differently than while driving.")
    if air_c is None:
        warnings.append("The air is taken as warm as the first temperature. Enter its temperature if the car started warm.")
    k = np.flatnonzero(after)
    out.update(split_s=float(split_s), fit=f, load=load, warnings=warnings, highest=float(out["temp_c"][k].max()),
               highest_low=float(out["low_c"][k].max()), highest_high=float(out["high_c"][k].max()))
    later = ~first & np.isfinite(temp)
    if harder == 1.0 and later.any():
        at = np.minimum(t[later].astype(int), grid.size - 1)
        out.update(measured_highest=float(temp[later].max()),
                   inside=float(np.mean((temp[later] >= out["low_c"][at]) & (temp[later] <= out["high_c"][at]))))
    return out


def check_share(r: dict, what: str) -> str | None:
    """How far off the highest temperature after the first part was, as text to share: °C and the share of readings inside the range (%),
    no temperature or current. what: "battery cell" or "motor". None where the log has no temperatures after the first part."""
    if "measured_highest" not in r:
        return None
    from .self_check import share_text, signed
    ratio = f"{r['load']:.1f} times the heating load" if r["load"] < 10 else "over 10 times the heating load"
    notes = [f"the rest of the run had {ratio} of the first part"]
    if not LOAD_RATIO[0] <= r["load"] <= LOAD_RATIO[1]:
        notes.append("that is outside the loads the range was checked at")
    return share_text(f"a {what}'s highest temperature for the rest of a run, from the first {r['split_s'] / 60:.0f} min",
                      signed(r["highest"] - r["measured_highest"], "°C"), f"{100 * r['inside']:.0f} % of the readings inside the range",
                      notes=tuple(notes))


def report(r: dict) -> str:
    """The result of `run` in a few lines: temperatures in °C, times in minutes."""
    f = r["fit"]
    lines = [f"First {r['split_s'] / 60:.0f} min: it warmed up by {f.rise_c:.1f} °C, and the fit is {f.misfit_c:.1f} °C off on average.",
             f"After that, highest temperature: {r['highest']:.0f} °C, range {r['highest_low']:.0f} to {r['highest_high']:.0f} °C."]
    if "measured_highest" in r:
        lines.append(f"Your log's highest after that: {r['measured_highest']:.1f} °C. The prediction did not use it. "
                     f"{100 * r['inside']:.0f} % of those temperatures are inside the range.")
    return "\n".join(lines + [f"Note: {w}" for w in r["warnings"]])
