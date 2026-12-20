# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================

"""
Section lift-curve slope, carried to a finite wing.

WHY THIS EXISTS
---------------
The vortex lattice solves a thin camber surface, so every section in it lifts
at the thin-airfoil 2 pi per radian. A real section at wind-tunnel and FSAE
Reynolds numbers lifts less: its boundary layer thickens toward the trailing
edge and the section slope falls, more on thicker sections. In the blind test
of NACA TN 2445 (benchmarks/published_naca_tn2445) the three flat-plate wings
came out within 8 % (median -0.9 %), while wings with NACA 0012, 23012 and 0015
sections read high by medians of 8.5, 10.0 and 13.0 %.

WHAT IT DOES
------------
Given the section slope a0 (per degree, from section data at the right
Reynolds number), kappa = a0 / (2 pi per radian). Helmbold's relation
(as in DATCOM 4.1.3.2, incompressible),

    C_L_alpha = 2 pi A / (2 + sqrt(A^2 (1 + tan^2 Lambda_c/2) / kappa^2 + 4)),

says how much of a section loss reaches the wing: nearly all of it at high
aspect ratio, little at low aspect ratio or high sweep, where the slope is set
by the planform. The lattice keeps its own answer for the planform and is
scaled by the ratio of Helmbold at kappa to Helmbold at kappa = 1.

THE DEFAULT, AND WHERE IT CAME FROM
----------------------------------
TEXTBOOK_SECTION_SLOPE_PER_DEG = 0.100 is the usual rule-of-thumb section slope
for conventional airfoils (TN 2445's own calculation used 0.099). It is offered
for when no section data exist. It was chosen after the TN 2445 results were
read, so TN 2445 is not evidence for it; a test on data it has not seen is. It
is not applied unless asked for. A flat plate with sharp edges needs no
correction: the three in TN 2445 matched without one.

LIMITS
------
Linear range only. With endplates or in ground effect the ratio uses the
geometric aspect ratio, which understates the correction. A measured section
slope already contains thickness, so it is not combined with the inviscid
section_profile factor of the lattice.
"""

from __future__ import annotations

import math

THIN_AIRFOIL_PER_DEG = 2.0 * math.pi * math.pi / 180.0
TEXTBOOK_SECTION_SLOPE_PER_DEG = 0.100


def kappa(section_slope_per_deg: float) -> float:
    """Section slope as a fraction of the thin-airfoil 2 pi per radian."""
    a0 = float(section_slope_per_deg)
    if not 0.0 < a0 <= 0.2:
        raise ValueError(f"section lift-curve slope {a0} per degree is outside (0, 0.2]")
    return a0 / THIN_AIRFOIL_PER_DEG


def helmbold_slope_per_rad(aspect_ratio: float, tan_half_chord_sweep: float, k: float = 1.0) -> float:
    """Helmbold's lift-curve slope of a finite wing, per radian, incompressible."""
    a = float(aspect_ratio)
    if a <= 0.0:
        raise ValueError(f"aspect ratio {a} must be positive")
    t2 = float(tan_half_chord_sweep) ** 2
    return 2.0 * math.pi * a / (2.0 + math.sqrt(a * a * (1.0 + t2) / (k * k) + 4.0))


def helmbold_ratio(aspect_ratio: float, tan_half_chord_sweep: float, k: float) -> float:
    """How much of a section-slope factor k reaches the wing: slope at k over slope at 1."""
    return (helmbold_slope_per_rad(aspect_ratio, tan_half_chord_sweep, k)
            / helmbold_slope_per_rad(aspect_ratio, tan_half_chord_sweep))


def planform(grid) -> tuple[float, float]:
    """Aspect ratio and tan(half-chord sweep) of a lattice grid (grid[i][j], i spanwise, j chordwise).

    Both returned values are dimensionless. The grid may be in any consistent length unit (the lattice uses m).

    Projected on the x-y plane: chord is the streamwise extent at each station, the area its trapezoid
    integral over span, and the half-chord sweep a least-squares line of half-chord x against distance
    from the centre of the span. Sign is irrelevant to Helmbold, so it is returned as found.
    """
    import numpy as np

    g = np.asarray(grid)
    y = g[:, 0, 1]
    x_le, x_te = g[:, 0, 0], g[:, -1, 0]
    order = np.argsort(y)
    y, x_le, x_te = y[order], x_le[order], x_te[order]
    chord = x_te - x_le
    area = float(np.sum(0.5 * (chord[1:] + chord[:-1]) * np.diff(y)))
    span = float(y[-1] - y[0])
    if area <= 0.0:
        raise ValueError("planform has no area")
    r = np.abs(y - 0.5 * (y[0] + y[-1]))
    xm = 0.5 * (x_le + x_te)
    slope = float(np.polyfit(r, xm, 1)[0])
    return span * span / area, slope
