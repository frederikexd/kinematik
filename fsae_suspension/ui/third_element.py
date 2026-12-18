# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/third_element.py — the Third element panel in the Kinematics tab
# ============================================================================
"""A heave spring or damper between the left and right rockers: its length over heave and roll, motion ratio and
added wheel rate. All physics lives in suspension/third_element.py; this module reads inputs and draws."""
from __future__ import annotations

_AXLES = ("Front", "Rear")


def render(front_kin, rear_kin):
    """Draw the panel for whichever axle has a pushrod and rocker."""
    import plotly.graph_objects as go
    import streamlit as st

    from suspension.third_element import ThirdElement, summary

    axles = {name: k for name, k in zip(_AXLES, (front_kin, rear_kin)) if k is not None and k.hp.has_rocker()}
    if not axles:
        return
    with st.expander("Third element (heave spring between the rockers)", expanded=False):
        st.caption("For an element linking a point on the right rocker to the same point on the left rocker. The car "
                   "is taken as symmetric. A separate heave rocker or shuttle is not modelled yet.")
        axle = st.radio("Axle", list(axles), horizontal=True, key="te_axle")
        kin = axles[axle]
        start = [float(v) for v in kin.hp.rocker_spring]
        cols = st.columns(4)
        point = [cols[i].number_input(f"Rocker point {c} (mm)", value=start[i], step=1.0, key=f"te_{axle}_{c}")
                 for i, c in enumerate("xyz")]
        rate = cols[3].number_input("Element rate (N/mm, 0 for a damper only)", min_value=0.0, value=0.0,
                                    step=10.0, key=f"te_{axle}_k")
        st.caption("Corner axes: x rearward, y outboard on the right, z up. The default point is the rocker's "
                   "spring point; move it to where the element attaches.")
        try:
            result = ThirdElement(kin, point).analyse(rate_n_per_mm=rate if rate > 0 else None)
        except ValueError as err:
            st.warning(str(err))
            return
        st.markdown(summary(result))
        fig = go.Figure()
        fig.add_trace(go.Scatter(x=result.travel_mm, y=result.heave_length_mm, name="heave (both wheels)"))
        fig.add_trace(go.Scatter(x=result.travel_mm, y=result.roll_length_mm, name="roll (right +, left −)"))
        fig.update_layout(xaxis_title="wheel travel (mm, + bump)", yaxis_title="element length (mm)", height=320,
                          margin=dict(l=10, r=10, t=30, b=10))
        st.plotly_chart(fig, width="stretch")
