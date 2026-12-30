# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""App panel: a radiator measured once, its heat at other air flows (suspension/radiator_from_point.py)."""
from __future__ import annotations


def render():
    """The 'Measured your radiator once?' panel: one measured point in, the heat at other air flows out."""
    import pandas as pd
    import streamlit as st

    from suspension import cooling
    from suspension import radiator_from_point as rp
    from suspension.provenance import graded

    with st.expander("🌡️ Measured your radiator once? Predict it at other air speeds", expanded=False):
        st.caption("The best way to use KinematiK for a radiator. One measured point is enough, no dimensions needed. "
                   "Tested blind on a published louvered radiator: 3 of 3 points within 10 %, from half to twice the "
                   "measured air flow. Not tested on a car yet.")
        st.markdown("**Your measurement**")
        c1, c2, c3 = st.columns(3)
        air = c1.number_input("Air flow through the core (m³/h)", 1.0, 50000.0, 1000.0, 50.0, key="rp_air",
                              help="Mean air speed over the core face (m/s) x face area (m²) x 3600. Measure at "
                                   "several places: one reading in the center is often too high.")
        lpm = c2.number_input("Coolant flow (L/min)", 0.1, 500.0, 20.0, 1.0, key="rp_lpm")
        cool = c3.selectbox("Coolant", list(cooling.COOLANTS), key="rp_cool",
                            format_func=lambda k: cooling.COOLANTS[k].name)
        t_c = c1.number_input("Coolant into the radiator (°C)", 0.0, 150.0, 80.0, 1.0, key="rp_tc")
        t_a = c2.number_input("Air into the radiator (°C)", -20.0, 80.0, 25.0, 1.0, key="rp_ta")
        drop = c3.number_input("Coolant temperature drop (°C)", 0.01, 100.0, 5.0, 0.1, key="rp_drop")
        err = c1.number_input("Sensor difference in the same water (°C)", 0.0, 10.0, 0.2, 0.05, key="rp_err",
                              help="Hold both coolant sensors in the same water and note how far apart they read.")
        st.markdown("**Predict at**")
        c1, c2 = st.columns(2)
        t_c2 = c1.number_input("Coolant into the radiator (°C) ", 0.0, 150.0, 80.0, 1.0, key="rp_tc2")
        t_a2 = c2.number_input("Air into the radiator (°C) ", -20.0, 80.0, 25.0, 1.0, key="rp_ta2")
        try:
            res = rp.predict(rp.MeasuredPoint(air_m3_h=air, coolant_lpm=lpm, coolant_in_c=t_c, air_in_c=t_a,
                                              coolant_drop_c=drop, coolant_key=cool, sensor_error_c=err),
                             [air * k for k in (0.5, 0.75, 1.0, 1.25, 1.5, 2.0)], coolant_in_c=t_c2, air_in_c=t_a2)
        except ValueError as e:
            st.error(f"Could not predict: {e}")
            return
        st.dataframe(pd.DataFrame([{"air flow (m³/h)": round(r["air_m3_h"]), "heat (kW)": round(r["heat_kw"], 2),
                                    "tested range": "yes" if r["tested_range"] else "no"} for r in res["rows"]]),
                     hide_index=True)
        st.markdown("At one and a half times your air flow: "
                    + graded(res["rows"][4]["heat_kw"], "modelled", "kW", limited_by="your one measured point"))
        if rp.sensor_warning(res):
            st.warning(rp.sensor_warning(res))
