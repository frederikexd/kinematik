# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""App panel: a radiator core's pressure drop on the air side, and its numbers for CFD (suspension/radiator_air.py)."""
from __future__ import annotations

# (field of radiator_air.core_from_dict, label, min, max, default, step), mm and degrees
_CORE = (("height_mm", "Core height (mm)", 10.0, 2000.0, 280.0, 1.0), ("width_mm", "Core width (mm)", 10.0, 2000.0, 280.0, 1.0),
         ("depth_mm", "Core thickness (mm)", 5.0, 300.0, 36.0, 1.0), ("fin_pitch_mm", "Fin pitch (mm)", 0.5, 10.0, 1.3, 0.01),
         ("fin_height_mm", "Fin height, the gap between tubes (mm)", 2.0, 30.0, 8.0, 0.1),
         ("tube_mm", "Tube height, outside (mm)", 0.8, 20.0, 2.0, 0.1), ("fin_thickness_mm", "Fin thickness (mm)", 0.03, 0.5, 0.1, 0.01))
_LOUVER = (("louver_pitch_mm", "Louver pitch, along the air path (mm)", 0.3, 5.0, 1.3, 0.1),
           ("louver_length_mm", "Louver length, across the gap (mm)", 1.0, 25.0, 6.5, 0.1),
           ("louver_angle_deg", "Louver angle (degrees)", 5.0, 45.0, 26.0, 1.0))


def render():
    """The 'Radiator in CFD' panel: the core's size in, its pressure drop and porous-zone numbers out."""
    import streamlit as st

    from suspension import radiator_air as ra

    with st.expander("🌬️ Radiator in your CFD? Its pressure drop from the core's size", expanded=False):
        st.caption("A CFD model of the car needs to know how hard the radiator is for the air to get through. This gives the "
                   "pressure drop, the two numbers for a porous zone, and the most air the car's speed can push through. "
                   "Fins per inch to pitch: 25.4 divided by the fins per inch. A supplier's measured curve is better.")

        def numbers(fields):
            cols = st.columns(3)
            return {k: cols[i % 3].number_input(label, lo, hi, default, step, key=f"ra_{k}")
                    for i, (k, label, lo, hi, default, step) in enumerate(fields)}
        size = numbers(_CORE)
        fins = st.radio("Fins", ("Louvered", "Plain"), key="ra_fins", horizontal=True,
                        help="Louvered fins have rows of small angled slits. They can triple the pressure drop.")
        if fins == "Louvered":
            size.update(numbers(_LOUVER))
        c1, c2, _ = st.columns(3)
        car = c1.number_input("Car speed (km/h)", 1.0, 400.0, 60.0, 5.0, key="ra_car")
        air = c2.number_input("Air temperature (°C)", -20.0, 60.0, 25.0, 1.0, key="ra_air")
        try:
            text = ra.report(ra.core_from_dict(size), car_m_s=car / 3.6, air_c=air)
        except ValueError as e:
            st.error(f"Could not calculate it: {e}")
            return
        st.text(text)
