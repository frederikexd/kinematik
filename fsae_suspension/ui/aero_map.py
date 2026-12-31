# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/aero_map.py — downforce over ride height and yaw, in the Aero tab
# ============================================================================
"""Aero view: the reference model swept over ride height and yaw."""
from __future__ import annotations


def render(app, _aero_forces, _aero_area, _aero_ride, _aero_yaw, _aero_v, _aero_v_ms):
    """Draw the map: reference area in m^2, ride height in mm, yaw in deg, speed in km/h (`_aero_v`) and m/s (`_aero_v_ms`).
    `_aero_forces` is the tab's force function (N)."""
    import numpy as np
    import plotly.graph_objects as go
    import streamlit as st
    from suspension import units as units_mod

    st.markdown(
        '<p class="hint">The <b>aero map</b>: how downforce, drag and balance move '
        'as the car changes attitude through a lap — ride height (bumps, braking '
        'dive, ground effect) crossed with yaw (sideslip in corners). This is the '
        'map the lap sim queries at every point on track. A flat, predictable map '
        'is a fast, drivable car; cliffs in it are where drivers lose confidence.</p>',
        unsafe_allow_html=True)
    _hs = np.linspace(15, 55, 24)
    _yaws = np.linspace(0, 8, 24)
    _what = st.radio("Show", ["Downforce (N)", "Drag (N)", "Aero balance (% front)"],
                     horizontal=True, key="aero_map_what")
    Z = np.zeros((len(_yaws), len(_hs)))
    for iy, yw in enumerate(_yaws):
        for ih, h in enumerate(_hs):
            d, r, cl, cd, fb = _aero_forces(h, yw, _aero_v_ms, _aero_area)
            Z[iy, ih] = (d if _what.startswith("Downforce")
                         else r if _what.startswith("Drag") else fb * 100.0)
    _is_force = not _what.startswith("Aero")   # Downforce/Drag are in N
    if _is_force:
        Z = np.array([[units_mod.from_metric(v, "N") for v in row] for row in Z])
    _uLn = units_mod.label("mm")
    _uF = units_mod.label("N")
    _uSpd = units_mod.label("km/h")
    _cbar_title = (_uF if _is_force else "% front")
    _scale = ("Tealrose" if _what.startswith("Aero") else
              "Viridis" if _what.startswith("Downforce") else "Inferno")
    fh = go.Figure(data=go.Heatmap(
        x=[units_mod.from_metric(h, "mm") for h in _hs], y=_yaws, z=Z,
        colorscale=_scale, colorbar=dict(title=_cbar_title)))
    fh.add_trace(go.Scatter(x=[units_mod.from_metric(_aero_ride, "mm")],
                            y=[_aero_yaw], mode="markers",
                            marker=dict(color="#ffffff", size=11, symbol="x"),
                            name="current", showlegend=False))
    fh.update_layout(
        title="{} vs ride height × yaw @ {:.0f} {}".format(
            _what, units_mod.from_metric(_aero_v, "km/h"), _uSpd),
        xaxis_title=f"ride height ({_uLn})", yaxis_title="yaw / sideslip (°)",
        height=440, paper_bgcolor="rgba(0,0,0,0)", plot_bgcolor="rgba(0,0,0,0)",
        font=dict(color="#cdd6df", size=11), margin=dict(l=0, r=0, t=36, b=0))
    st.plotly_chart(fh, width='stretch', key="aero_map")
    st.markdown(
        '<p class="hint">The white × is your current attitude. Watch downforce fall '
        'and drag rise toward higher yaw — that\u2019s the car stalling in sideslip — '
        'and downforce build toward lower ride height. This map is the analytic '
        'surrogate — for the real flow on your own geometry, use '
        '<b>Panel-method solver (your STL)</b> in the tool menu above, then '
        'correlate it against your Fluent runs with <b>ANSYS run-log '
        'consolidation</b>.</p>',
        unsafe_allow_html=True)
