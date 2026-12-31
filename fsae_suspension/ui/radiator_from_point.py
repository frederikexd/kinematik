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
    from ui.cell_temp_log import share

    with st.expander("🌡️ Measured your radiator? Predict it at other air speeds", expanded=False):
        st.caption("The best way to use KinematiK for a radiator: no dimensions needed, and a supplier's tested figure "
                   "counts as a measurement. **Two points are much better than one:** on 20 measured heat exchangers, "
                   "two points gave the UA within 10 % for 99 % of the predictions, one point only for 55 %. On a "
                   "road car it read up to 15 % too high. Not tested on a Formula Student car yet.")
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
        two = st.checkbox("I have a second point, at another air flow", key="rp_two",
                          help="At least 1.5 times higher or lower, with the same coolant flow.")
        if two:
            c1, c2, c3 = st.columns(3)
            air_b = c1.number_input("Second air flow (m³/h)", 1.0, 50000.0, 2000.0, 50.0, key="rp_air_b")
            drop_b = c2.number_input("Second coolant temperature drop (°C)", 0.01, 100.0, 7.0, 0.1, key="rp_drop_b")
        st.markdown("**Predict at**")
        c1, c2, c3 = st.columns(3)
        t_c2 = c1.number_input("Coolant into the radiator (°C) ", 0.0, 150.0, 80.0, 1.0, key="rp_tc2")
        t_a2 = c2.number_input("Air into the radiator (°C) ", -20.0, 80.0, 25.0, 1.0, key="rp_ta2")
        target = c3.number_input("Heat you need (kW)", 0.1, 500.0, 8.0, 0.5, key="rp_target")
        want = c1.number_input("Air flow you expect (m³/h)", 1.0, 50000.0, 1500.0, 50.0, key="rp_want")

        def point(flow, dt):
            return rp.MeasuredPoint(air_m3_h=flow, coolant_lpm=lpm, coolant_in_c=t_c, air_in_c=t_a, coolant_drop_c=dt,
                                    coolant_key=cool, sensor_error_c=err)
        try:
            res = rp.predict(point(air, drop), [want] + [air * k for k in (0.5, 0.75, 1.0, 1.25, 1.5, 2.0)],
                             second=point(air_b, drop_b) if two else None, coolant_in_c=t_c2, air_in_c=t_a2)
        except ValueError as e:
            st.error(f"Could not predict: {e}")
            return
        st.markdown("At the air flow you expect: " + graded(res["rows"][0]["heat_kw"], "modelled", "kW", calibrated=False,
                                                            limited_by="your measured points"))
        st.info(rp.verdict(res["rows"][0], target))
        st.dataframe(pd.DataFrame([{"air flow (m³/h)": round(r["air_m3_h"]), "heat (kW)": round(r["heat_kw"], 2),
                                    "from (kW)": round(r["low_kw"], 2), "to (kW)": round(r["high_kw"], 2),
                                    "checked range": "yes" if r["tested_range"] else "no"} for r in res["rows"][1:]]),
                     hide_index=True)
        if rp.sensor_warning(res):
            st.warning(rp.sensor_warning(res))
        if st.checkbox("I measured another air flow too: check the prediction", key="rp_check",
                       help="Enter a point you did not use above. The prediction does not see it."):
            c1, c2, c3 = st.columns(3)
            air_k = c1.number_input("Its air flow (m³/h)", 1.0, 50000.0, 1500.0, 50.0, key="rp_air_k")
            t_ck = c2.number_input("Its coolant into the radiator (°C)", 0.0, 150.0, t_c, 1.0, key="rp_tc_k")
            t_ak = c3.number_input("Its air into the radiator (°C)", -20.0, 80.0, t_a, 1.0, key="rp_ta_k")
            drop_k = c1.number_input("Its coolant temperature drop (°C)", 0.01, 100.0, 6.0, 0.1, key="rp_drop_k")
            try:
                other = rp.MeasuredPoint(air_m3_h=air_k, coolant_lpm=lpm, coolant_in_c=t_ck, air_in_c=t_ak, coolant_drop_c=drop_k,
                                         coolant_key=cool, sensor_error_c=err)
                done = rp.check(point(air, drop), other, point(air_b, drop_b) if two else None)
            except ValueError as e:
                st.error(f"Could not check it: {e}")
                return
            st.text(rp.check_lines(done))
            share(rp.check_share(done))
