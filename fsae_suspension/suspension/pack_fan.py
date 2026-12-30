# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================

"""
How much air a fan really moves through a battery pack.

A fan's rated airflow (cfm) is measured with nothing in front of it. Cells are in the way, so the pack gets less, and
a longer or tighter pack gets less still. `pack_thermal`'s duct mode pushes the airflow it is given through the pack,
so giving it the rating makes the cells read too cool. This module finds the airflow the pack does get:

  1. the pressure needed to push air between the cells (Zukauskas' charts for tube banks) and in and out of
     the case,
  2. the pressure the fan can give at each airflow (its curve),
  3. the airflow where the two are equal.

Open channels beside or between the cell blocks (`Bypass`) are an easier way through than the gaps between the cells.
Every path sees the same pressure, so a channel can take most of the air, and only what is left cools the cells.

Use the result as `AirflowParams.duct_cfm`, or call `airflow_from_fan`. If you have measured the airflow in the duct,
use that instead: it beats any of this.

Honest scope: correlations and a datasheet curve, not a measured pack. Inlet holes and slots
count through `PackFan.through_opening`. Grilles, filters, bends and busbars in the airstream add pressure that is not
here unless `duct_loss_k` includes it, so the real airflow is lower. A fan's curve
is printed for air at 20 °C: warm air is thinner and gets less pressure, so set `PackFan.air_c`. Benchmark:
docs/ACCUMULATOR_HARNESS_BENCHMARK_PLAN.md, addenda 5 and 6.
"""

from __future__ import annotations

import math
import re
from dataclasses import dataclass, field, replace

import numpy as np

from .pack_thermal import AirflowParams, PackLayout

CFM_TO_M3S = 0.000471947443
AIR_RHO_KG_M3 = 1.1644                 # air at 30 °C, 1 atm (CoolProp), kg/m³, as AirflowParams' other properties
DUCT_LOSS_K = 1.5                      # sharp-edged inlet (0.5) + the outlet's lost speed (1.0), on the face speed
RE_CHARTED = (300.0, 40000.0)          # gap-speed Reynolds range of the friction table
PITCH_CHARTED = 1.25                   # tightest pitch over diameter on Zukauskas' charts (unitless)
OPENING_FLOW_FACTOR = 0.6              # share of a sharp-edged hole the air really fills (unitless)
FAN_AIR_C = 20.0                       # air temperature a fan's datasheet curve is for (1.2 kg/m³), °C
RE_LAMINAR = 2300.0                    # an open channel's flow is taken as laminar up to this Reynolds number

#: What one unit on a fan's datasheet is in cfm and in Pa.
CFM_PER = {"cfm": 1.0, "m³/min": 1.0 / 60.0 / CFM_TO_M3S, "m³/h": 1.0 / 3600.0 / CFM_TO_M3S}
PA_PER = {"Pa": 1.0, "inH₂O": 249.089, "mmH₂O": 9.80665}


#: Zukauskas' friction factor for a square-pitched bank (1972 charts, as digitized in the open-source `ht` library,
#: MIT): one row per Reynolds number in `_RE`, one column per pitch over diameter in `_PITCH`.
_RE = np.array([300, 500, 700, 1000, 1500, 2200, 3300, 5000, 10000, 20000, 30000, 40000], float)  # pragma: no mutate (table axis, checked against ht)
_PITCH = np.array([1.25, 1.3, 1.4, 1.5, 1.6, 1.75, 2.0, 2.25, 2.5])  # pragma: no mutate (as above)
_F_INLINE = """
    0.719 0.623 0.468 0.356 0.281 0.225 0.226 0.257 0.218
    0.513 0.448 0.346 0.275 0.232 0.207 0.225 0.249 0.197
    0.439 0.386 0.304 0.249 0.217 0.203 0.225 0.244 0.183
    0.438 0.388 0.311 0.258 0.227 0.210 0.225 0.236 0.176
    0.489 0.439 0.358 0.299 0.260 0.230 0.225 0.226 0.178
    0.518 0.470 0.391 0.332 0.289 0.249 0.226 0.218 0.179
    0.531 0.486 0.410 0.351 0.307 0.263 0.229 0.213 0.180
    0.510 0.470 0.401 0.347 0.306 0.265 0.231 0.214 0.182
    0.450 0.422 0.373 0.333 0.302 0.267 0.232 0.211 0.183
    0.404 0.383 0.346 0.314 0.287 0.255 0.220 0.198 0.182
    0.376 0.359 0.329 0.301 0.277 0.246 0.209 0.187 0.180
    0.358 0.344 0.318 0.293 0.270 0.240 0.201 0.180 0.178
"""  # pragma: no mutate
_F_STAGGERED = """
    1.322 1.208 1.021 0.883 0.787 0.705 0.671 0.665 0.570
    1.065 0.980 0.840 0.736 0.664 0.601 0.574 0.566 0.493
    0.942 0.870 0.754 0.667 0.606 0.554 0.529 0.522 0.459
    0.844 0.785 0.688 0.615 0.564 0.518 0.494 0.485 0.431
    0.764 0.713 0.630 0.569 0.525 0.485 0.464 0.456 0.411
    0.711 0.667 0.593 0.537 0.498 0.461 0.440 0.431 0.391
    0.663 0.621 0.552 0.502 0.467 0.437 0.424 0.418 0.376
    0.607 0.570 0.511 0.468 0.440 0.418 0.412 0.408 0.364
    0.526 0.496 0.448 0.413 0.389 0.370 0.364 0.361 0.329
    0.482 0.456 0.415 0.384 0.363 0.345 0.337 0.334 0.308
    0.497 0.471 0.428 0.396 0.375 0.356 0.349 0.346 0.319
    0.532 0.503 0.456 0.422 0.398 0.378 0.371 0.369 0.340
"""  # pragma: no mutate
_LN_F = {False: np.log(np.array(_F_INLINE.split(), float).reshape(len(_RE), len(_PITCH))),
         True: np.log(np.array(_F_STAGGERED.split(), float).reshape(len(_RE), len(_PITCH)))}


def bank_friction(re: float, pitch_over_d: float, staggered: bool = False) -> float:
    """Zukauskas' friction factor (unitless) for a square-pitched tube bank, Re on the gap speed and the diameter: each
    row costs f times the dynamic pressure in the gaps. Straight lines between the chart's points on log scales; the
    end values are held outside Re 300 to 40,000 and above 2.5 diameters.

    The charts stop at 1.25 diameters. Tighter than that the factor is raised by (1.25 / pitch)², the way the loss of
    air slowing down again after each gap grows as the gap closes (Borda-Carnot). That part has no benchmark."""
    table = _LN_F[bool(staggered)]
    by_pitch = [np.interp(math.log(re), np.log(_RE), table[:, j]) for j in range(len(_PITCH))]
    f = math.exp(float(np.interp(math.log(pitch_over_d), np.log(_PITCH), by_pitch)))
    return f * max(PITCH_CHARTED / pitch_over_d, 1.0) ** 2


def opening_pressure_pa(cfm, area_cm2: float):
    """Pressure (Pa) an airflow in cfm loses in an opening of `area_cm2` (cm²): 0.5·ρ·(Q / (0.6·A))². 0.6 is the usual
    flow factor of a sharp-edged hole. 0 cm² leaves the opening out."""
    if area_cm2 <= 0:
        return 0.0 * cfm
    return 0.5 * AIR_RHO_KG_M3 * (cfm * CFM_TO_M3S / (OPENING_FLOW_FACTOR * area_cm2 * 1e-4)) ** 2


@dataclass
class PackFan:
    """A fan from its datasheet: `free_cfm` with nothing in front of it, `stall_pa` with the outlet blocked. With only
    those two, the curve between them is a straight line. `points` ((cfm, Pa), ...) from the datasheet's curve is
    better: a real fan's curve bends away from that line. `count` identical fans side by side. `air_c` is the
    temperature (°C) of the air the fan moves: the curve's pressures, printed for 20 °C air, drop with its density."""
    free_cfm: float
    stall_pa: float
    points: tuple[tuple[float, float], ...] = ()
    count: int = 1
    name: str = "fan"
    air_c: float = 20.0

    def curve(self) -> tuple[np.ndarray, np.ndarray]:
        """(airflow in cfm, static pressure in Pa), rising airflow, all `count` fans together."""
        pts = sorted(self.points) if self.points else [(0.0, self.stall_pa), (self.free_cfm, 0.0)]
        thin = (FAN_AIR_C + 273.15) / (self.air_c + 273.15)
        return np.array([p[0] for p in pts]) * self.count, np.array([p[1] for p in pts]) * thin

    def pressure_pa(self, cfm: float) -> float:
        """Static pressure (Pa) the fans give together at an airflow in cfm; 0 past the end of the curve."""
        q, p = self.curve()
        return float(np.interp(cfm, q, p, right=0.0))

    def through_opening(self, area_cm2: float) -> PackFan:
        """These fans behind an opening of `area_cm2` (cm², all its holes together) that all their air passes: inlet
        holes, or the slot in front of the fans. `opening_pressure_pa` comes off the pressure at every airflow. 0 cm²
        leaves the opening out."""
        q, p = self.curve()
        if area_cm2 <= 0 or p[0] <= 0:
            return self
        flow = np.union1d(np.linspace(0.0, float(q[-1]), 401), q)  # pragma: no mutate (steps along the curve)
        left = np.interp(flow, q, p) - opening_pressure_pa(flow, area_cm2)
        stops = np.flatnonzero(left <= 0.0)                   # up to the first airflow they cannot push through it
        if stops.size:
            end = int(stops[0])
            last = flow[end - 1] + (flow[end] - flow[end - 1]) * left[end - 1] / (left[end - 1] - left[end])
            flow, left = np.append(flow[:end], last), np.append(left[:end], 0.0)
        thin = (FAN_AIR_C + 273.15) / (self.air_c + 273.15)   # curve() applies it, so it is taken out here
        return replace(self, free_cfm=float(flow[-1]), stall_pa=float(left[0]) / thin, count=1,
                       points=tuple((float(a), float(b) / thin) for a, b in zip(flow, left)))


def parse_curve(text: str, flow_unit: str = "cfm", pressure_unit: str = "Pa") -> tuple[tuple[float, float], ...]:
    """`PackFan.points` from a datasheet's curve typed as one "airflow pressure" pair per line, in the units given
    (`CFM_PER`, `PA_PER`). The two numbers are split by a space, tab, semicolon or comma; "1,5 300" and "1,5; 300"
    are read with decimal commas. Raises ValueError saying which line is wrong."""
    pts = []
    for i, line in enumerate(text.splitlines(), 1):
        if not line.strip():
            continue
        parts = [p for p in re.split(r"[;\s]+", line.strip()) if p]
        if len(parts) == 1:
            parts = parts[0].split(",")
        try:
            q, p = (float(x.replace(",", ".")) for x in parts)
        except ValueError:
            raise ValueError(f"Line {i} needs two numbers, airflow then pressure: {line.strip()!r}") from None
        if not (0.0 <= q < math.inf and 0.0 <= p < math.inf):
            raise ValueError(f"Line {i} has a negative or infinite number: {line.strip()!r}")
        pts.append((q * CFM_PER[flow_unit], p * PA_PER[pressure_unit]))
    if len({q for q, _ in pts}) < len(pts):
        raise ValueError("Two points have the same airflow.")
    if len(pts) < 2:
        raise ValueError("A curve needs at least two points.")
    return tuple(sorted(pts))


@dataclass
class Bypass:
    """`count` equal open channels the air can take instead of the gaps between the cells, `width_mm` wide each, as
    high as the cells and as long as the bank. Leave out the half gap that every outer cell has to its wall."""
    width_mm: float
    count: int = 1


@dataclass
class PackAirflow:
    """The airflow a fan moves through a pack, and what it was worked out from."""
    cfm: float                          # airflow between the cells, cfm: the part that cools them
    share: float                        # that airflow over the fan's free airflow (unitless)
    pressure_pa: float                  # pressure across the pack and case at that airflow, Pa
    gap_speed_ms: float                 # speed between the cells, m/s
    re: float                           # Reynolds number on that speed and the cell diameter
    warnings: list[str] = field(default_factory=list)
    bypass_cfm: float = 0.0             # airflow through the open channels, cfm


def _geometry(layout: PackLayout, air: AirflowParams) -> tuple[float, float, float]:
    """(pitch, cell diameter, duct face area) in m, m and m² for air along the pack's columns."""
    pitch = layout.cell.pitch_mm * 1e-3
    return pitch, air.cell_diameter_mm * 1e-3, layout.rows * pitch * air.cell_length_mm * 1e-3


def _gap_speed(cfm: float, layout: PackLayout, air: AirflowParams) -> float:
    """Air speed between the cells (m/s) at an airflow in cfm, as the duct mode uses it. With the same pitch both ways
    the gap across the flow is the narrowest one, staggered or not."""
    pitch, d, face = _geometry(layout, air)
    return cfm * CFM_TO_M3S / face * pitch / (pitch - d)


def bank_pressure_pa(cfm: float, layout: PackLayout, airflow: AirflowParams | None = None) -> float:
    """Pressure (Pa) to push an airflow (cfm) between the cells, along the pack's columns; infinite if the cells
    touch."""
    air = airflow or AirflowParams()
    pitch, d, _ = _geometry(layout, air)
    if pitch <= d:
        return math.inf
    if cfm <= 0:
        return 0.0
    v = _gap_speed(cfm, layout, air)
    f = bank_friction(v * d / air.air_nu_m2_s, pitch / d, air.staggered)
    return 0.5 * f * AIR_RHO_KG_M3 * v * v * layout.cols


def pack_pressure_pa(cfm: float, layout: PackLayout, airflow: AirflowParams | None = None,
                     duct_loss_k: float = DUCT_LOSS_K) -> float:
    """Pressure (Pa) across the cells plus the case's inlet and outlet (`duct_loss_k` times the dynamic pressure at
    the duct face) at an airflow in cfm."""
    air = airflow or AirflowParams()
    v_face = max(cfm, 0.0) * CFM_TO_M3S / _geometry(layout, air)[2]
    return bank_pressure_pa(cfm, layout, air) + duct_loss_k * 0.5 * AIR_RHO_KG_M3 * v_face * v_face


def channel_friction(re_: float, aspect: float) -> float:
    """Darcy friction factor (unitless) of a smooth rectangular channel, Re on the hydraulic diameter, `aspect` short
    side over long side: Shah and London's fit for laminar flow, Blasius for turbulent."""
    if re_ > RE_LAMINAR:  # pragma: no mutate (the edge itself)
        return 0.316 * re_ ** -0.25
    a = aspect
    return 96.0 * (1 - 1.3553 * a + 1.9467 * a ** 2 - 1.7012 * a ** 3 + 0.9564 * a ** 4 - 0.2537 * a ** 5) / re_


def bypass_cfm(pressure_pa: float, layout: PackLayout, bypass: Bypass | None, airflow: AirflowParams | None = None,
               duct_loss_k: float = DUCT_LOSS_K) -> float:
    """Airflow (cfm) through the open channels with a pressure (Pa) across the pack; 0 without channels."""
    air = airflow or AirflowParams()
    if bypass is None or bypass.width_mm <= 0 or bypass.count <= 0 or pressure_pa <= 0:  # pragma: no mutate (each edge gives zero either way)
        return 0.0
    w, h = bypass.width_mm * 1e-3, air.cell_length_mm * 1e-3
    dh, aspect, length = 2 * w * h / (w + h), min(w, h) / max(w, h), layout.cols * layout.cell.pitch_mm * 1e-3

    def pressure(v: float) -> float:
        return (duct_loss_k + channel_friction(v * dh / air.air_nu_m2_s, aspect) * length / dh) * 0.5 * AIR_RHO_KG_M3 * v * v

    lo, hi = 0.0, 1.0  # pragma: no mutate (as above)
    while pressure(hi) < pressure_pa:  # pragma: no mutate (any speed above the answer will do)
        hi *= 2.0  # pragma: no mutate (as above)
    for _ in range(50):  # pragma: no mutate (bisection count)
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if pressure(mid) < pressure_pa else (lo, mid)  # pragma: no mutate (a tie is the root)
    return lo * w * h * bypass.count / CFM_TO_M3S


def _total_cfm(cfm: float, layout: PackLayout, air: AirflowParams, duct_loss_k: float, bypass: Bypass | None) -> float:
    """Everything the fan has to deliver (cfm) for `cfm` to go between the cells."""
    return cfm + bypass_cfm(pack_pressure_pa(cfm, layout, air, duct_loss_k), layout, bypass, air, duct_loss_k)


def cells_share_cfm(total_cfm: float, layout: PackLayout, bypass: Bypass | None, airflow: AirflowParams | None = None,
                    duct_loss_k: float = DUCT_LOSS_K) -> float:
    """The part (cfm) of a measured total airflow that goes between the cells; the rest takes the open channels."""
    air = airflow or AirflowParams()
    if layout.cell.pitch_mm <= air.cell_diameter_mm:
        return 0.0
    lo, hi = 0.0, max(float(total_cfm), 0.0)
    for _ in range(60):  # pragma: no mutate (bisection count)
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if _total_cfm(mid, layout, air, duct_loss_k, bypass) < total_cfm else (lo, mid)  # pragma: no mutate (a tie is the root)
    return hi


def pack_airflow(layout: PackLayout, fan: PackFan, airflow: AirflowParams | None = None,
                 duct_loss_k: float = DUCT_LOSS_K, bypass: Bypass | None = None) -> PackAirflow:
    """The airflow (cfm) where the fan's pressure equals the pack's, with any open channels taking their part. The
    pack's pressure only rises with airflow, so a fan whose pressure only falls meets it once: bisection. A curve that
    rises again somewhere can meet it more than once: then the lowest airflow is given, with a warning."""
    air = airflow or AirflowParams()
    q_fan, p_fan = fan.curve()
    free = float(q_fan[-1])
    if layout.cell.pitch_mm <= air.cell_diameter_mm:
        return PackAirflow(0.0, 0.0, fan.pressure_pa(0.0), 0.0, 0.0,
                           ["The cells touch, so no air passes between them: treated as still air."])

    def spare(cfm: float) -> float:
        """Fan pressure left over (Pa) with this airflow between the cells."""
        return (fan.pressure_pa(_total_cfm(cfm, layout, air, duct_loss_k, bypass))
                - pack_pressure_pa(cfm, layout, air, duct_loss_k))

    lo, hi, warn = 0.0, free, []
    if np.any(np.diff(p_fan) > 0):  # pragma: no mutate (a flat stretch is met once too, so scanning it changes nothing)
        grid = np.linspace(0.0, cells_share_cfm(free, layout, bypass, air, duct_loss_k), 401)  # pragma: no mutate (scan steps)
        can = [spare(q) > 0 for q in grid]  # pragma: no mutate (a tie is the root)
        stops = [k for k, (a, b) in enumerate(zip(can, can[1:])) if a and not b]
        if stops:
            lo, hi = float(grid[stops[0]]), float(grid[stops[0] + 1])  # pragma: no mutate (a wider bracket finds the same root here)
        if len(stops) > 1:
            warn.append(f"The fan's curve meets this pack at {len(stops)} airflows, so the fan can surge between them. "
                        "This is the lowest. Pick a fan that meets the pack only once.")
    for _ in range(60):  # pragma: no mutate (bisection count)
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if spare(mid) > 0 else (lo, mid)  # pragma: no mutate (a tie is the root)
    v = _gap_speed(lo, layout, air)
    re_ = v * air.cell_diameter_mm * 1e-3 / air.air_nu_m2_s
    dp = pack_pressure_pa(lo, layout, air, duct_loss_k)
    if p_fan[-1] > 1.01 * dp > 0:  # pragma: no mutate (any small margin)
        warn.append("The fan's curve stops before the pack does: the airflow is held at its last point. Add the points "
                    "up to zero pressure.")
    if re_ < RE_CHARTED[0] or re_ > RE_CHARTED[1]:  # pragma: no mutate (the edge itself; both sides are tested)
        warn.append(f"Reynolds number {re_:.0f} between the cells is outside the {RE_CHARTED[0]:.0f} to "
                    f"{RE_CHARTED[1]:.0f} of the pressure-drop charts: the airflow here is an extrapolation.")
    if layout.cell.pitch_mm < PITCH_CHARTED * air.cell_diameter_mm:
        warn.append(f"Cell pitch {layout.cell.pitch_mm:g} mm is under {PITCH_CHARTED:g} x the {air.cell_diameter_mm:g} "
                    "mm can: the pressure-drop charts stop there, so the airflow here is an extrapolation. Measure it.")
    return PackAirflow(lo, lo / free if free > 0 else 0.0, dp, v, re_, warn,
                       bypass_cfm(dp, layout, bypass, air, duct_loss_k))


def airflow_from_fan(layout: PackLayout, fan: PackFan, airflow: AirflowParams | None = None,
                     duct_loss_k: float = DUCT_LOSS_K, bypass: Bypass | None = None) -> AirflowParams:
    """The pack thermal model's airflow settings with `duct_cfm` (cfm) set to what the fan moves between the cells."""
    air = airflow or AirflowParams()
    return replace(air, mode="duct", duct_cfm=pack_airflow(layout, fan, air, duct_loss_k, bypass).cfm)
