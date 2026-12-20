# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""Convection from a spinning vented brake disc: the outer surfaces and the vane channels taken apart.

WHY. brake_thermal.h_rotating_disc treats any rotor as a flat spinning disc. Against a vented 288 mm car disc spinning
in still air (Tirovic et al., Cranfield 2020, Figure 7) it read about half the measured convection at every speed,
even given the disc's wetted area (benchmarks/published_cranfield_fingered_hub): a flat disc does not count the air the
vanes pump through the channels.

THE MODEL. Two heat paths over two areas, combined as an equivalent coefficient over the whole wetted area:

- Outer surfaces (faces, rims, hat), area `outer`: a disc spinning in air, the larger of the laminar
  (Nu_r = 0.36 Re_r^0.5, Cobb and Saunders 1956) and turbulent (Nu_r = 0.015 Re_r^0.8) forms, radius-based; a cross
  flow over the face as a flat plate of length D (laminar 0.664 Re^0.5 Pr^1/3, or the mixed form above
  Re = 5e5), combined with the spin in quadrature on h; and never below KinematiK's still-air coefficient.
- Vane channels, area `channels`: the turbulent-duct form Nu = CHANNEL_COEFF x Re^0.8 x Pr^0.4, with
  Re = V x D_h / nu, D_h the mean channel's hydraulic diameter and V the air speed through the channels: the vanes'
  tip speed and CROSSFLOW_GAIN times the cross flow, combined in quadrature. Air blowing across a vented disc drives
  air through its channels as well as over its faces.

Air properties at the film temperature (Incropera Table A.4).

PROVENANCE AND STATUS: A DEVELOPMENT MODEL, NOT VALIDATED. Both constants are fitted on data already seen: Figures 7
(still air) and 9 (parallel cross flow) of the Cranfield paper, with the channel geometry the paper does not give
assumed (benchmarks/vented_disc/fit.json). They reproduce those 27 points within 11 %, which they set and so cannot
validate. The first version, with the cross flow on the outer surfaces only, missed Figure 9 when tested on it blind
(benchmarks/published_cranfield_fingered_hub/RESULTS_FIG9.md). This version then MISSED its first blind test on
another disc, a pin-vented anti-coning disc (Mingozzi et al., Cranfield 2023): 58 to 76 % high at every point, where
brake_thermal.h_rotating_disc was within 17 % (benchmarks/published_cranfield_pin_disc/RESULTS.md). The channels add
as much as the disc pumps, and the constants carry the Lotus disc's curved vanes. Do not use it for another disc
design; it is kept as the record of what the Lotus disc needed.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from suspension.brake_thermal import h_still_air_disc

# fitted on Cranfield Figures 7 and 9, solid hub Lotus Elise S2 disc, 275 °C (benchmarks/vented_disc/fit.json)
CHANNEL_COEFF = 0.0436
CROSSFLOW_GAIN = 1.36

# Dry air at 1 atm (Incropera, Table A.4): T (K), k (W/m·K), kinematic viscosity (m²/s), Prandtl.
_T = (300.0, 350.0, 400.0, 450.0, 500.0, 550.0, 600.0)
_K = (0.0263, 0.0300, 0.0338, 0.0373, 0.0407, 0.0439, 0.0469)
_NU = (15.89e-6, 20.92e-6, 26.41e-6, 32.39e-6, 38.79e-6, 45.57e-6, 52.69e-6)
_PR = (0.707, 0.700, 0.690, 0.686, 0.684, 0.683, 0.685)


def air_properties(t_film_k: float) -> tuple[float, float, float]:
    """Dry air at 1 atm and the film temperature `t_film_k` (K): thermal conductivity (W/m·K), kinematic viscosity
    (m²/s) and Prandtl number (dimensionless), linear in Incropera's Table A.4 and held flat outside 300-600 K."""
    t = min(max(float(t_film_k), _T[0]), _T[-1])
    i = next(j for j in range(1, len(_T)) if t <= _T[j])  # pragma: no mutate (from 0 is the same: at 300 K it wraps with f = 1)
    f = (t - _T[i - 1]) / (_T[i] - _T[i - 1])
    return tuple(tab[i - 1] + (tab[i] - tab[i - 1]) * f for tab in (_K, _NU, _PR))


@dataclass(frozen=True)
class VentedDisc:
    """A vented disc for this model. Diameters, gap and vane width in mm; areas in m² (rotor_area.rotor_areas gives
    them from a ruler). `gap_mm` is the axial width of the vane channels; `vane_width_mm` a vane's circumferential
    width at mid-radius; `vane_length_mm` defaults to the ring's radial width."""

    outer_diameter_mm: float
    ring_inner_diameter_mm: float
    gap_mm: float
    vane_count: int
    vane_width_mm: float
    outer_area_m2: float
    channel_area_m2: float
    vane_length_mm: float | None = None

    @property
    def wetted_area_m2(self) -> float:
        """Outer plus channel area, m²."""
        return self.outer_area_m2 + self.channel_area_m2


def _check(d: VentedDisc) -> None:
    if not 0 < d.ring_inner_diameter_mm < d.outer_diameter_mm:
        raise ValueError("need 0 < ring inner diameter < outer diameter (mm)")
    if d.gap_mm <= 0 or d.vane_count < 1 or d.vane_width_mm < 0:
        raise ValueError("need a positive gap, at least one vane and a non-negative vane width (mm)")
    if d.outer_area_m2 <= 0 or d.channel_area_m2 < 0:
        raise ValueError("need a positive outer area and a non-negative channel area (m²)")


def channel_geometry(d: VentedDisc) -> tuple[float, float, float]:
    """The mean channel's hydraulic diameter (m), length (m) and mean radius (m): a rectangle `gap_mm` high and as
    wide as the pitch at mid-radius less a vane."""
    _check(d)
    r_o, r_i = d.outer_diameter_mm / 2000.0, d.ring_inner_diameter_mm / 2000.0
    length = (d.outer_diameter_mm - d.ring_inner_diameter_mm) / 2000.0 if d.vane_length_mm is None \
        else d.vane_length_mm / 1000.0
    r_m = 0.5 * (r_o + r_i)
    width = 2.0 * math.pi * r_m / d.vane_count - d.vane_width_mm / 1000.0
    if width <= 0:  # pragma: no mutate (< differs only at exact float equality)
        raise ValueError("the vanes as given leave no channel between them")
    gap = d.gap_mm / 1000.0
    return 2.0 * width * gap / (width + gap), length, r_m


def h_outer(d: VentedDisc, rpm: float, *, crossflow_ms: float = 0.0, t_disc_c: float = 100.0,
            t_amb_c: float = 25.0) -> float:
    """Convection coefficient (W/m²K) of the outer surfaces of a disc spinning at `rpm` (rev/min) in a cross flow of
    `crossflow_ms` (m/s), the disc at `t_disc_c` and the air at `t_amb_c` (°C)."""
    _check(d)
    k, nu, pr = air_properties(0.5 * (t_disc_c + t_amb_c) + 273.15)
    r_o = d.outer_diameter_mm / 2000.0
    omega = abs(float(rpm)) * 2.0 * math.pi / 60.0
    re_r = omega * r_o * r_o / nu
    h_spin = max(0.36 * re_r ** 0.5, 0.015 * re_r ** 0.8) * k / r_o
    dia = 2.0 * r_o
    re_x = abs(float(crossflow_ms)) * dia / nu
    nu_x = 0.664 * re_x ** 0.5 * pr ** (1.0 / 3.0) if re_x <= 5e5 else (0.037 * re_x ** 0.8 - 871.0) * pr ** (1.0 / 3.0)
    h_cross = nu_x * k / dia
    h = math.sqrt(h_spin ** 2 + h_cross ** 2)
    return float(max(h, h_still_air_disc(d.outer_diameter_mm, t_disc_c, t_amb_c)))


def h_channels(d: VentedDisc, rpm: float, *, crossflow_ms: float = 0.0, t_disc_c: float = 100.0,
               t_amb_c: float = 25.0, channel_coeff: float | None = None, crossflow_gain: float | None = None) -> float:
    """Convection coefficient (W/m²K) of the vane-channel walls of a disc spinning at `rpm` (rev/min) in a cross flow
    of `crossflow_ms` (m/s), the disc at `t_disc_c` and the air at `t_amb_c` (°C): Nu = `channel_coeff`
    (dimensionless, default CHANNEL_COEFF) x Re^0.8 x Pr^0.4 on the channel's hydraulic diameter and the air speed
    through it, the vanes' tip speed and `crossflow_gain` (dimensionless, default CROSSFLOW_GAIN) times the cross
    flow, in quadrature."""
    c = CHANNEL_COEFF if channel_coeff is None else float(channel_coeff)
    g = CROSSFLOW_GAIN if crossflow_gain is None else float(crossflow_gain)
    if c < 0 or g < 0:
        raise ValueError("the channel coefficient and the cross-flow gain cannot be negative")
    k, nu, pr = air_properties(0.5 * (t_disc_c + t_amb_c) + 273.15)
    dh, _length, _r_m = channel_geometry(d)
    tip = abs(float(rpm)) * 2.0 * math.pi / 60.0 * d.outer_diameter_mm / 2000.0
    speed = math.hypot(tip, g * abs(float(crossflow_ms)))
    return float(c * (speed * dh / nu) ** 0.8 * pr ** 0.4 * k / dh)


def h_vented(d: VentedDisc, rpm: float, *, crossflow_ms: float = 0.0, t_disc_c: float = 100.0,
             t_amb_c: float = 25.0, channel_coeff: float | None = None, crossflow_gain: float | None = None) -> float:
    """Equivalent convection coefficient (W/m²K) over the whole wetted area of a vented disc spinning at `rpm`
    (rev/min) in a cross flow of `crossflow_ms` (m/s), the disc at `t_disc_c` and the air at `t_amb_c` (°C): the
    outer surfaces and the channels weighted by their areas. Multiply by `wetted_area_m2` for the conductance
    (W/K)."""
    ho = h_outer(d, rpm, crossflow_ms=crossflow_ms, t_disc_c=t_disc_c, t_amb_c=t_amb_c)
    hc = h_channels(d, rpm, crossflow_ms=crossflow_ms, t_disc_c=t_disc_c, t_amb_c=t_amb_c,
                    channel_coeff=channel_coeff, crossflow_gain=crossflow_gain)
    return float((ho * d.outer_area_m2 + hc * d.channel_area_m2) / d.wetted_area_m2)
