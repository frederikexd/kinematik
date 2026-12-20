# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/rotor_area.py — a rotor's wetted area from a ruler, in the Brakes panel
# ============================================================================
"""Rotor wetted area from measurements. The areas come from suspension/rotor_area.py; this module reads the
dimensions, shows the areas and the cooling-area factor that reproduces them, and warns when the factor in use credits
the rotor with too little surface."""
from __future__ import annotations

from suspension import rotor_area as _ra

SHORTFALL_WARN = 1.3   # warn when the panel's factor credits less than 1/1.3 of the rotor's wetted area


def render(diameter_mm: float, area_factor: float, key: str = "_ra"):
    """Work out the wetted area of a solid or vented rotor of `diameter_mm` (mm) from its dimensions, and compare it
    with the area the panel's cooling-area factor `area_factor` (dimensionless) gives it."""
    import streamlit as st
    with st.expander("Rotor wetted area from measurements (needed for vented rotors)"):
        st.caption("The default cooling-area factor suits a solid FSAE rotor. A vented disc has several times more "
                   "surface: on a 288 mm car disc the default credited about a third of it. Measure the rotor and "
                   "set the factor shown here.")
        vented = st.radio("Rotor type", ["Solid", "Vented"], horizontal=True, key=key + "_type") == "Vented"
        c1, c2, c3 = st.columns(3)
        rid = c1.number_input("Ring inner diameter (mm)", 10.0, float(diameter_mm) - 1.0,
                              min(float(diameter_mm) * 0.6, float(diameter_mm) - 1.0), 1.0, key=key + "_rid",
                              help="Inner edge of the friction ring, where it meets the hat.")
        thick = c2.number_input("Ring thickness (mm)", 1.0, 60.0, 22.0 if vented else 5.0, 0.5, key=key + "_t",
                                help="Total, both plates and the vane gap for a vented rotor.")
        hod = c3.number_input("Hat outer diameter (mm, 0 = no hat)", 0.0, float(diameter_mm), 0.0, 1.0,
                              key=key + "_hod")
        c4, c5, c6 = st.columns(3)
        hat_h = c4.number_input("Hat height (mm)", 0.0, 100.0, 0.0, 1.0, key=key + "_hh")
        bore = c5.number_input("Centre bore (mm)", 0.0, float(diameter_mm), 0.0, 1.0, key=key + "_bore")
        plate = vanes = vw = vl = None
        if vented:
            c7, c8, c9, c10 = st.columns(4)
            plate = c7.number_input("Plate thickness (mm)", 0.5, 30.0, 7.0, 0.5, key=key + "_plate")
            vanes = int(c8.number_input("Vane count", 1, 200, 37, 1, key=key + "_n"))
            vw = c9.number_input("Vane width (mm)", 0.0, 40.0, 6.0, 0.5, key=key + "_vw")
            vl = c10.number_input("Vane length (mm, 0 = ring width)", 0.0, 200.0, 0.0, 1.0, key=key + "_vl")
        try:
            areas = _ra.rotor_areas(
                outer_diameter_mm=float(diameter_mm), ring_inner_diameter_mm=rid, ring_thickness_mm=thick,
                plate_thickness_mm=plate, vane_count=vanes or 0, vane_width_mm=vw or 0.0,
                vane_length_mm=(vl or None), hat_outer_diameter_mm=(hod or None), hat_height_mm=hat_h,
                centre_bore_mm=bore)
        except ValueError as exc:
            st.warning("These dimensions do not describe a rotor: " + str(exc))
            return None
        factor = _ra.equivalent_area_factor(areas.wetted, diameter_mm)
        shortfall = _ra.default_area_shortfall(areas, diameter_mm, area_factor)
        m1, m2, m3, m4 = st.columns(4)
        m1.metric("Wetted area (m²)", round(areas.wetted, 4))
        m2.metric("Outer surfaces (m²)", round(areas.outer, 4))
        m3.metric("Vane channels (m²)", round(areas.channels, 4))
        m4.metric("Cooling-area factor to use", round(factor, 2))
        if shortfall > SHORTFALL_WARN:
            st.warning("The cooling-area factor above credits this rotor with about 1/" + str(round(shortfall, 1))
                       + " of its wetted area. Set it to " + str(round(factor, 1)) + ".")
        st.caption("Simplified shapes: straight vanes, a cylindrical hat. A CAD wetted area is better when you have "
                   "one. With the right area, KinematiK's convection was within 17 % on a pin-vented disc but about "
                   "half the measurement on a curved-vane disc that pumps more air (benchmarks/published_cranfield_*): "
                   "on a vented rotor, treat its rotor temperatures as an upper bound.")
        return areas
