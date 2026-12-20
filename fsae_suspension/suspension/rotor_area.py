# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""A brake rotor's air-wetted area from measurements a ruler gives.

KinematiK's default convective area is the friction annulus times an area factor of 2.4, which suits a solid FSAE
rotor. A vented disc has far more surface: on a 288 mm car disc (Tirovic et al., Cranfield 2020) the measured wetted
area was 0.2495 m², about 8 times the annulus the default uses, so with the default the model credited it with about a
third of its area (benchmarks/published_cranfield_fingered_hub). This module works the area out from the rotor's own
dimensions, splits it into the outer surfaces (which also radiate to the room) and the vane channels (which mostly
radiate into each other), and gives the area factor that reproduces it in the Brakes panel.

The shapes are simplified: straight vanes of constant width running inward from the outer edge, a hat that is a
cylinder of its outer diameter and height, wetted inside and out, and a bolt face wetted on both sides. A CAD wetted
area, when you have one, is better.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

_MM2_TO_M2 = 1e-6


def _annulus_mm2(d_out_mm: float, d_in_mm: float) -> float:
    return math.pi / 4.0 * (d_out_mm ** 2 - d_in_mm ** 2)


@dataclass(frozen=True)
class RotorAreas:
    """A rotor's areas, m². `wetted` is every air-wetted surface; `outer` the surfaces that see the room (faces,
    rims, hat), which radiate to it; `channels` the vane-channel walls, zero for a solid rotor. `parts` itemises
    `wetted`, m² each."""

    wetted: float
    outer: float
    channels: float
    parts: dict = field(default_factory=dict)


def rotor_areas(*, outer_diameter_mm: float, ring_inner_diameter_mm: float, ring_thickness_mm: float,
                plate_thickness_mm: float | None = None, vane_count: int = 0, vane_width_mm: float = 0.0,
                vane_length_mm: float | None = None, hat_outer_diameter_mm: float | None = None,
                hat_height_mm: float = 0.0, centre_bore_mm: float = 0.0) -> RotorAreas:
    """Areas of a solid or vented rotor (m²) from its dimensions (mm).

    Solid when `vane_count` is 0 or `plate_thickness_mm` is None. For a vented rotor the vane gap is the ring
    thickness less both plates, and the vanes run inward from the outer edge for `vane_length_mm` (default: to the
    ring's inner edge). The hat, if `hat_outer_diameter_mm` is given, is a cylinder of that diameter and
    `hat_height_mm`, wetted inside and out, with a bolt face from the hat diameter to `centre_bore_mm` wetted on both
    sides; its face covers the ring's outboard face inside the hat diameter."""
    od, rid, t = float(outer_diameter_mm), float(ring_inner_diameter_mm), float(ring_thickness_mm)
    if t <= 0 or not 0 < rid < od:                 # 0 < rid < od also makes the outer diameter positive
        raise ValueError("need 0 < ring inner diameter < outer diameter, and a positive ring thickness (mm)")
    vented = vane_count > 0 and plate_thickness_mm is not None
    hod = None if hat_outer_diameter_mm is None else float(hat_outer_diameter_mm)
    if hod is not None and not float(centre_bore_mm) < hod <= od:
        raise ValueError("the hat's outer diameter must be above the centre bore and no larger than the rotor (mm)")
    parts: dict[str, float] = {}
    parts["outboard_face"] = _annulus_mm2(od, max(rid, hod or 0.0))
    parts["inboard_face"] = _annulus_mm2(od, rid)
    if vented:
        tp = float(plate_thickness_mm)
        gap = t - 2.0 * tp
        if tp <= 0 or gap <= 0:
            raise ValueError("the two plates must be thinner than the ring (mm)")
        vl = (od - rid) / 2.0 if vane_length_mm is None else float(vane_length_mm)
        if not 0 < vl <= (od - rid) / 2.0:
            raise ValueError("the vanes must fit between the ring's inner and outer edges (mm)")
        vane_id = od - 2.0 * vl
        footprint = vane_count * float(vane_width_mm) * vl
        if footprint >= _annulus_mm2(od, vane_id):  # pragma: no mutate (> differs only at exact float equality)
            raise ValueError("the vanes as given would fill the whole channel annulus")
        parts["outer_rim"] = math.pi * od * 2.0 * tp
        parts["inner_rim"] = math.pi * rid * 2.0 * tp
        parts["channel_plates"] = 2.0 * (_annulus_mm2(od, vane_id) - footprint)
        parts["vane_sides"] = vane_count * 2.0 * vl * gap
        outer_rims = math.pi * od * t + math.pi * rid * t
    else:
        parts["outer_rim"] = math.pi * od * t
        parts["inner_rim"] = math.pi * rid * t
        outer_rims = parts["outer_rim"] + parts["inner_rim"]
    if hod is not None:
        parts["hat"] = 2.0 * math.pi * hod * float(hat_height_mm) + 2.0 * _annulus_mm2(hod, float(centre_bore_mm))
    wetted = sum(parts.values())
    channels = parts.get("channel_plates", 0.0) + parts.get("vane_sides", 0.0)
    outer = parts["outboard_face"] + parts["inboard_face"] + outer_rims + parts.get("hat", 0.0)
    return RotorAreas(wetted=wetted * _MM2_TO_M2, outer=outer * _MM2_TO_M2, channels=channels * _MM2_TO_M2,
                      parts={k: v * _MM2_TO_M2 for k, v in parts.items()})


def equivalent_area_factor(wetted_area_m2: float, diameter_mm: float, hat_clearance_mm: float = 40.0) -> float:
    """The Brakes panel's cooling-area factor (dimensionless) that makes its annulus estimate equal `wetted_area_m2`
    (m²): the annulus is the outer radius (`diameter_mm`/2, mm) less `hat_clearance_mm` (mm), as
    brake_thermal.convective_area_m2 takes it."""
    r_out = float(diameter_mm) / 2000.0
    r_in = max(r_out - float(hat_clearance_mm) / 1000.0, 0.02)
    annulus = math.pi * (r_out ** 2 - r_in ** 2)
    if annulus <= 0:
        raise ValueError("the hat clearance leaves no annulus")
    return float(wetted_area_m2) / annulus


def default_area_shortfall(areas: RotorAreas, diameter_mm: float, area_factor: float = 2.4,
                           hat_clearance_mm: float = 40.0) -> float:
    """How many times the rotor's wetted area (m², from `areas`) exceeds the area the Brakes panel credits it with
    at `area_factor` (dimensionless) on a `diameter_mm` (mm) rotor: 1 means they agree, 3 means the panel sees a
    third of the surface."""
    if area_factor <= 0:
        raise ValueError("the area factor must be positive")
    return equivalent_area_factor(areas.wetted, diameter_mm, hat_clearance_mm) / float(area_factor)
