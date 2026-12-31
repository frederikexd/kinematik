# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/brake_options.py — optional brake heat inputs in the Rotor thermal view
# ============================================================================
"""Three options for the rotor thermal view: the heat split from the rotor's and pads' materials, a surface layer for
short stops, and a parked rotor's cool-down with or without a blower. The numbers come from
suspension/brake_thermal.py. None of them is a default and none has been checked against a measurement; the panels say
so."""
from __future__ import annotations

from suspension import brake_thermal as _bt

G_MS2 = 9.81
STOP_DECEL_G = 1.2          # the fade test's deceleration
SWEPT_RING = "Full swept ring"
PAD_AREA = "Pad contact area for both"


def heat_split(diameter_mm: float, material_key: str, key: str = "_bo") -> float | None:
    """Work out the rotor's share of the friction heat (0 to 1) for a rotor of `diameter_mm` (mm) and a chosen pad.
    Returns the share when the user switches it on, None to keep the default."""
    import streamlit as st
    mat = _bt.material(material_key)
    with st.expander("Heat split between rotor and pads (optional)"):
        st.caption("By default 90 % of the friction heat goes into the rotor. This works it out from how readily each "
                   "material takes in heat, sqrt(k ρ c), and the areas. It is not checked against a measurement yet. "
                   "Take the pad's properties from its supplier; the values shown are typical, not yours.")
        c1, c2, c3, c4 = st.columns(4)
        k = c1.number_input("Pad conductivity (W/mK)", 0.1, 100.0, 5.0, 0.1, key=key + "_k")
        rho = c2.number_input("Pad density (kg/m³)", 500.0, 9000.0, 2800.0, 50.0, key=key + "_rho")
        cp = c3.number_input("Pad specific heat (J/kgK)", 100.0, 3000.0, 900.0, 10.0, key=key + "_cp")
        area_cm2 = c4.number_input("Pad contact area, all pads (cm²)", 2.0, 400.0, 36.0, 1.0, key=key + "_a",
                                   help="Both pads on one rotor added together.")
        basis = st.radio("Rotor area to use", [PAD_AREA, SWEPT_RING], horizontal=True, key=key + "_basis",
                         format_func=lambda b: f"{b} (recommended)" if b == PAD_AREA else b,
                         help="Heat crosses only where the pads touch the rotor, so the pad contact area is recommended for "
                         "both. The full swept ring puts nearly all the heat in the rotor. It reads hotter, so use it if "
                         "you want the cautious side.")
        e_r = _bt.effusivity(mat.k_w_mK, mat.rho_kg_m3, mat.cp_j_kgK)
        e_p = _bt.effusivity(k, rho, cp)
        pad_m2 = area_cm2 / 1e4
        ring_m2 = _bt.convective_area_m2(diameter_mm, area_factor=2.0)
        shares = {name: _bt.heat_partition_rotor(rotor_effusivity=e_r, rotor_area_m2=a, pad_effusivity=e_p,
                                                 pad_area_m2=pad_m2)
                  for name, a in ((SWEPT_RING, ring_m2), (PAD_AREA, pad_m2))}
        m1, m2 = st.columns(2)
        m1.metric("Rotor share, full swept ring (%)", round(100.0 * shares[SWEPT_RING], 1))
        m2.metric("Rotor share, pad contact area for both (%)", round(100.0 * shares[PAD_AREA], 1))
        if shares[PAD_AREA] < _bt.BrakeThermalParams().heat_to_rotor:
            st.caption("With the pad contact area this rotor reads cooler than with the default, and the pads take more heat. "
                       "Check it against a measured rotor temperature before you rely on it.")
        if st.checkbox("Use this split in this view", value=False, key=key + "_use"):
            st.caption("Used for the single stop, the lap power, the fade test and the optimiser below. Run the lap sim "
                       "again to update the average power.")
            return shares[basis]
    return None


def surface_layer(diameter_mm: float, thickness_mm: float, v0_ms: float, q_rotor_j: float, material_key: str,
                  key: str = "_bo") -> None:
    """Show whether a stop from `v0_ms` (m/s) is short enough for a surface layer to matter on this rotor (mm), and
    the temperature rise (°C) `q_rotor_j` (J) gives the layer and the whole rotor."""
    import streamlit as st
    mat = _bt.material(material_key)
    with st.expander("Surface layer for a short stop (optional)"):
        st.caption("In a short stop only the outside of a thick rotor heats up. This compares how deep the heat gets "
                   "with half the rotor's thickness. For a solid rotor; not checked against a measurement.")
        half = thickness_mm / 2.0
        if st.session_state.get(key + "_layer", 0.0) > half:      # the rotor was made thinner than twice the layer
            st.session_state[key + "_layer"] = float(half)
        layer = st.number_input("Layer on each face (mm)", 0.1, float(half), min(1.0, float(half)), 0.1,
                                key=key + "_layer", help="A choice, not a measured value. Set it before you compare "
                                "with your own data.")
        stop_s = v0_ms / (STOP_DECEL_G * G_MS2)
        depth = _bt.heat_depth_mm(k_w_mK=mat.k_w_mK, rho_kg_m3=mat.rho_kg_m3, cp_j_kgK=mat.cp_j_kgK, time_s=stop_s)
        ring_m2 = _bt.convective_area_m2(diameter_mm, area_factor=2.0)

        def rise(depth_mm: float) -> float:
            m = _bt.surface_layer_mass_kg(rho_kg_m3=mat.rho_kg_m3, rubbed_area_m2=ring_m2, layer_mm=depth_mm)
            return q_rotor_j / (m * mat.cp_j_kgK)
        c1, c2, c3, c4 = st.columns(4)
        c1.metric("Heat depth in this stop (mm)", round(depth, 1))
        c2.metric("Half the thickness (mm)", round(half, 1))
        c3.metric("Rise, whole rotor (°C)", round(rise(half)))
        c4.metric("Rise, layer only (°C)", round(rise(layer)))
        if depth >= half:
            st.info("The heat reaches the middle of this rotor during the stop, so use the whole rotor. The layer would "
                    "read too hot.")
        else:
            st.warning("The heat does not reach the middle, so the surface runs hotter than the average. The "
                       "surface-and-core panel works that out through the thickness; use it instead of a guessed layer.")


def parked_cooldown(diameter_mm: float, rotor_mass_kg: float, area_factor: float, material_key: str,
                    key: str = "_bo") -> None:
    """Show how many minutes a parked rotor (mm, kg) takes to cool in still air and with a blower."""
    import streamlit as st
    mat = _bt.material(material_key)
    with st.expander("Parked rotor: cool-down with or without a blower"):
        st.caption("For a pit stop or driver change. The air speed is the speed over the rotor, not at the blower. "
                   "Heat into the hub and wheel is left out, and the blower case is not checked against a measurement.")
        c1, c2, c3, c4 = st.columns(4)
        t0 = c1.number_input("Rotor starts at (°C)", 60.0, 900.0, 300.0, 10.0, key=key + "_t0")
        t1 = c2.number_input("Cool to (°C)", 30.0, 800.0, 100.0, 10.0, key=key + "_t1")
        amb = c3.number_input("Air temperature (°C)", -10.0, 50.0, 25.0, 1.0, key=key + "_amb")
        v = c4.number_input("Air speed over the rotor (m/s)", 0.0, 60.0, 10.0, 1.0, key=key + "_v")
        area = _bt.convective_area_m2(diameter_mm, area_factor=area_factor)
        try:
            still, blown = (_bt.parked_cooldown_s(
                rotor_mass_kg=rotor_mass_kg, cp_j_kgK=mat.cp_j_kgK, area_m2=area, diameter_mm=diameter_mm,
                t_start_c=t0, t_end_c=t1, t_amb_c=amb, air_speed_ms=speed, emissivity=mat.emissivity)
                for speed in (0.0, v))
        except ValueError as exc:
            st.warning("Check the temperatures: " + str(exc) + ".")
            return
        m1, m2 = st.columns(2)
        m1.metric("Still air (min)", round(still / 60.0, 1))
        m2.metric("With the blower (min)", round(blown / 60.0, 1))


def render(diameter_mm: float, thickness_mm: float, v0_ms: float, q_rotor_j: float, rotor_mass_kg: float,
           area_factor: float, material_key: str, key: str = "_bo") -> None:
    """Draw the two panels that only show numbers: the surface layer (mm, m/s, J) and the parked cool-down (mm, kg).
    `heat_split` is drawn on its own, earlier in the view, because the rest of the view uses what it returns."""
    surface_layer(diameter_mm, thickness_mm, v0_ms, q_rotor_j, material_key, key=key)
    parked_cooldown(diameter_mm, rotor_mass_kg, area_factor, material_key, key=key)
