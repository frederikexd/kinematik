# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""
A radiator's UA from its core geometry: flat water channels with plain (unlouvered) fins between them.

For a radiator with no datasheet rating. The core is n flat channels stacked across its height, each running the
core's width, with fin rows in the gaps between neighbouring channels. The rows sit either stacked one above the other
inside a gap (each row a gap/rows tall, the full depth long) or one behind the other (the full gap tall, depth/rows
long, the air restarting at each row). The UA is the two film resistances and the channel wall in series:

    1/UA = 1/(eta_o h_air A_air) + t_wall/(k_wall A_channel) + 1/(h_water A_channel)

Both films use the mean Nusselt number for simultaneously developing laminar flow (Stephan 1959, parallel plates,
constant wall temperature), with its fully developed limit taken from the passage's own aspect ratio (Shah & London
1978, rectangular ducts). Its entry limit, 0.67 (Re Pr Dh/L)^0.5 Pr^-0.17, is the flat-plate boundary layer, so a
short fin row is rated as a plate and a long one as a duct. Above Re 2300 the water film uses Gnielinski. The air film
adds Gnielinski's turbulent value to the laminar one from Re 1000 up, blended as (laminar^3 + turbulent^3)^(1/3), since
fin passages leave laminar flow gradually. Checked in the open, not blind, against a published plate-fin surface
(benchmarks/platefin_measured): 12 of 12 points within 20 %, against 3 of 12 with the laminar film alone.
Air and water properties follow the temperature (Sutherland's law; Vogel's equation for water viscosity).

Louvered fins (FlatTubeCore.louver) use the measured correlation of Chang and Wang (1997) instead for the air film. In open
checks on 18 published heat exchangers (218 measured points, benchmarks/louver_measured) it was between 24 % too low and
94 % too high: worst for widely spaced fins at low air speed. louver_error_range gives that band. No blind test yet.

Plain fins: textbook correlations, not fitted to any radiator: no louvres, no fin-to-tube contact resistance, no fouling,
no maldistribution of air or water. Written before any team's logged temperatures were received.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

AIR_CP_J_KGK = 1007.0
WATER_CP_J_KGK = 4180.0
WATER_RHO_KG_M3 = 997.0


@dataclass
class Louver:
    """A louvered fin's cuts: the louver pitch along the air path and the louver's length across the gap between
    tubes, both in m, and its angle in degrees."""
    pitch_m: float
    length_m: float
    angle_deg: float


@dataclass
class FlatTubeCore:
    """Core geometry. Lengths in m; conductivities in W/m·K. The channels run across core_width_m; air crosses
    core_depth_m. Give gap_m (the clear gap between neighbouring channels) or leave it None to work it out from the
    core height, the channel count and channel_wall_m."""
    core_height_m: float
    core_width_m: float
    core_depth_m: float
    n_channels: int
    channel_inner_height_m: float          # the channel's small inside dimension
    channel_inner_depth_m: float           # inside, along the air path
    fins_per_row: int                      # fins across the core width in one row
    fin_rows_per_gap: int = 1
    rows_stacked: bool = True              # True: rows one above the other in a gap; False: one behind the other
    gap_m: float | None = None
    channel_wall_m: float = 0.0003
    fin_thickness_m: float = 0.0001
    fin_k_w_mk: float = 180.0              # aluminium alloy
    wall_k_w_mk: float = 180.0
    louver: Louver | None = None           # louvered fins; None for plain ones

    @property
    def face_area_m2(self) -> float:
        """Frontal area (m²)."""
        return self.core_height_m * self.core_width_m

    def gap(self) -> float:
        """The clear gap between neighbouring channels (m)."""
        if self.gap_m is not None:
            return self.gap_m
        tube = self.channel_inner_height_m + 2.0 * self.channel_wall_m
        g = (self.core_height_m - self.n_channels * tube) / (self.n_channels - 1)
        if g <= 0.0:
            raise ValueError("the channels fill the core height: no gap is left for fins")
        return g


def nu_rectangular_fd(aspect: float) -> float:
    """Fully developed laminar Nusselt number (dimensionless), constant wall temperature, rectangular duct of
    aspect ratio short/long side (dimensionless; Shah & London 1978). 7.54 for parallel plates, 2.98 for a square."""
    a = min(max(aspect, 0.0), 1.0)
    if a > 1.0 - 1e-12:
        return 2.976
    return 7.541 * (1 - 2.610 * a + 4.970 * a ** 2 - 5.119 * a ** 3 + 2.702 * a ** 4 - 0.548 * a ** 5)


def nu_developing(re: float, pr: float, dh_m: float, length_m: float, aspect: float) -> float:
    """Mean Nusselt number (dimensionless) over a passage length_m (m) of hydraulic diameter dh_m (m), for
    simultaneously developing laminar flow at a Reynolds and Prandtl number (dimensionless): Stephan's form with the
    fully developed limit of the passage's aspect ratio."""
    x = length_m / max(dh_m * re * pr, 1e-12)
    dev = 0.024 * x ** -1.14 / (1.0 + 0.0358 * pr ** 0.17 * x ** -0.64)
    return nu_rectangular_fd(aspect) + dev


def nu_gnielinski(re: float, pr: float) -> float:
    """Turbulent Nusselt number (dimensionless) at a Reynolds and Prandtl number (dimensionless), Gnielinski."""
    f = (0.790 * math.log(re) - 1.64) ** -2
    return (f / 8.0) * (re - 1000.0) * pr / (1.0 + 12.7 * math.sqrt(f / 8.0) * (pr ** (2.0 / 3.0) - 1.0))


def nu_air(re: float, pr: float, dh_m: float, length_m: float, aspect: float) -> float:
    """Mean Nusselt number (dimensionless) of a fin passage length_m (m) long, hydraulic diameter dh_m (m), at a
    Reynolds and Prandtl number (dimensionless): the developing laminar value, blended with Gnielinski's turbulent
    one above Re 1000, where that correlation starts from zero."""
    lam = nu_developing(re, pr, dh_m, length_m, aspect)
    if re <= 1000.0:
        return lam
    return (lam ** 3 + nu_gnielinski(re, pr) ** 3) ** (1.0 / 3.0)


LOUVER_RE_RANGE = (100.0, 3000.0)         # louver-pitch Reynolds number the correlation was made for


def j_louver(re_lp: float, louver: Louver, *, fin_pitch_m: float, gap_m: float, depth_m: float, tube_pitch_m: float,
             fin_thickness_m: float) -> float:
    """Colburn j (dimensionless) of louvered fins between flat tubes at a louver-pitch Reynolds number re_lp
    (dimensionless), lengths in m: the correlation of Chang and Wang (1997), made from 91 measured heat exchangers.
    They report 89.3 % of the corrugated-fin data within 15 %."""
    lp = louver.pitch_m
    return (re_lp ** -0.49 * (louver.angle_deg / 90.0) ** 0.27 * (fin_pitch_m / lp) ** -0.14 * (gap_m / lp) ** -0.29
            * (depth_m / lp) ** -0.23 * (louver.length_m / lp) ** 0.68 * (tube_pitch_m / lp) ** -0.28
            * (fin_thickness_m / lp) ** -0.05)


def louver_error_range(re_lp: float, fin_pitch_m: float, louver_pitch_m: float) -> tuple[float, float]:
    """How far the measured j can be from j_louver, as (lowest, highest) shares of it (dimensionless), at a louver-pitch
    Reynolds number re_lp (dimensionless) and fin and louver pitch (m). Set to hold every one of 218 measured points on 18
    published heat exchangers (benchmarks/louver_measured): where the fins stand further apart than the louvers are
    long along the air path, the formula reads much too high at low air speed."""
    if fin_pitch_m <= louver_pitch_m:
        return 0.70, 1.35
    if re_lp < 600.0:
        return 0.50, 1.15
    if re_lp < 1000.0:
        return 0.65, 1.15
    return 0.75, 1.25


def air_props(t_c: float) -> tuple[float, float, float]:
    """Air viscosity (Pa·s), conductivity (W/m·K) and Prandtl number (dimensionless) at t_c (°C), at 1 atm."""
    t = t_c + 273.15
    mu = 1.716e-5 * (t / 273.15) ** 1.5 * (273.15 + 110.4) / (t + 110.4)
    k = 0.0241 * (t / 273.15) ** 0.81
    return mu, k, mu * AIR_CP_J_KGK / k


def water_props(t_c: float) -> tuple[float, float, float]:
    """Water viscosity (Pa·s), conductivity (W/m·K) and Prandtl number (dimensionless) at t_c (°C), 0 to 100 °C."""
    t = min(max(t_c, 0.0), 100.0)
    mu = 2.414e-5 * 10 ** (247.8 / (t + 273.15 - 140.0))
    k = 0.5706 + 0.00175 * t - 6.46e-6 * t ** 2
    return mu, k, mu * WATER_CP_J_KGK / k


def ua_from_geometry(core: FlatTubeCore, air_mass_flow_kg_s: float, water_mass_flow_kg_s: float,
                     air_c: float, water_c: float) -> dict:
    """The core's UA (W/K) at an air and water mass flow (kg/s) and air and water temperature (°C), with each film
    coefficient (W/m²K), area (m²), Reynolds number and the overall fin efficiency (dimensionless). Water only."""
    gaps = core.n_channels - 1
    rows = core.fin_rows_per_gap
    g = core.gap()
    pitch = core.core_width_m / core.fins_per_row
    w = pitch - core.fin_thickness_m                                   # passage width between fins
    if core.rows_stacked:
        h_p = (g - (rows - 1) * core.fin_thickness_m) / rows           # passage height
        length, restarts = core.core_depth_m, 1
    else:
        h_p, length, restarts = g, core.core_depth_m / rows, rows
    lanes = gaps * core.fins_per_row * (rows if core.rows_stacked else 1)   # parallel air passages
    a_free = lanes * w * h_p
    dh = 2.0 * w * h_p / (w + h_p)
    aspect = min(w, h_p) / max(w, h_p)

    out = dict(ua_w_per_k=0.0, h_air=0.0, h_water=0.0, a_air_m2=0.0, a_water_m2=0.0, re_air=0.0, re_water=0.0,
               eta_o=1.0)
    if air_mass_flow_kg_s <= 0.0 or water_mass_flow_kg_s <= 0.0:
        return out

    mu_a, k_a, pr_a = air_props(air_c)
    re_a = air_mass_flow_kg_s / a_free * dh / mu_a
    if core.louver is None:
        h_a = nu_air(re_a, pr_a, dh, length, aspect) * k_a / dh
    else:
        if min(core.louver.pitch_m, core.louver.length_m, core.louver.angle_deg) <= 0 or core.louver.length_m > g:
            raise ValueError("the louver's pitch, length and angle must be positive, and its length at most the gap")
        flux = air_mass_flow_kg_s / a_free
        out["re_louver"] = flux * core.louver.pitch_m / mu_a
        j = j_louver(out["re_louver"], core.louver, fin_pitch_m=pitch, gap_m=g, depth_m=core.core_depth_m,
                     tube_pitch_m=g + core.channel_inner_height_m + 2.0 * core.channel_wall_m,
                     fin_thickness_m=core.fin_thickness_m)
        h_a = j * flux * AIR_CP_J_KGK / pr_a ** (2.0 / 3.0)
    a_air = lanes * restarts * 2.0 * (w + h_p) * length
    # Primary surface: the channel faces the passages touch. The rest (fin walls, any separators) is fin, conducting
    # from the channel on each side towards the middle of the gap.
    a_primary = gaps * core.fins_per_row * restarts * 2.0 * w * length
    m = math.sqrt(2.0 * h_a / (core.fin_k_w_mk * core.fin_thickness_m))
    ml = m * g / 2.0
    eta_f = math.tanh(ml) / ml if ml > 0 else 1.0
    eta_o = 1.0 - (a_air - a_primary) / a_air * (1.0 - eta_f)

    mu_w, k_w, pr_w = water_props(water_c)
    a_flow = core.n_channels * core.channel_inner_height_m * core.channel_inner_depth_m
    dh_w = 2.0 * core.channel_inner_height_m * core.channel_inner_depth_m / (
        core.channel_inner_height_m + core.channel_inner_depth_m)
    re_w = water_mass_flow_kg_s / a_flow * dh_w / mu_w
    asp_w = core.channel_inner_height_m / core.channel_inner_depth_m
    if re_w < 2300.0:
        nu_w = nu_developing(re_w, pr_w, dh_w, core.core_width_m, asp_w)
    else:
        nu_w = nu_gnielinski(re_w, pr_w)
    h_w = nu_w * k_w / dh_w
    a_water = core.n_channels * 2.0 * (core.channel_inner_height_m + core.channel_inner_depth_m) * core.core_width_m

    r = 1.0 / (eta_o * h_a * a_air) + core.channel_wall_m / (core.wall_k_w_mk * a_water) + 1.0 / (h_w * a_water)
    out.update(ua_w_per_k=1.0 / r, h_air=h_a, h_water=h_w, a_air_m2=a_air, a_water_m2=a_water, re_air=re_a,
               re_water=re_w, eta_o=eta_o)
    return out
