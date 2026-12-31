# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/aero_downforce.py — downforce, drag and ground effect at one attitude, in the Aero tab
# ============================================================================
"""Aero view: what ride height and yaw do to downforce and drag, from the reference model."""
from __future__ import annotations


def render(app, _aero_forces, _aero_area, _aero_ride, _aero_yaw, _aero_v, _aero_v_ms):
    """Draw the view: reference area in m^2, ride height in mm, yaw in deg, speed in km/h (`_aero_v`) and m/s (`_aero_v_ms`).
    `_aero_forces` is the tab's force function (N)."""
    import numpy as np
    import plotly.graph_objects as go
    import streamlit as st
    from suspension import units as units_mod

    gcol = st.columns(2)
    _uSpd = units_mod.label("km/h")
    _uF = units_mod.label("N")
    _uLn = units_mod.label("mm")
    # (a) force vs speed
    _vs = np.linspace(20, 120, 40)  # km/h
    _dfs, _drs = [], []
    for v in _vs:
        d, r, *_ = _aero_forces(_aero_ride, _aero_yaw, v / 3.6, _aero_area)
        _dfs.append(d); _drs.append(r)
    _vs_u = [units_mod.from_metric(v, "km/h") for v in _vs]
    f1 = go.Figure()
    f1.add_trace(go.Scatter(x=_vs_u,
                            y=[units_mod.from_metric(v, "N") for v in _dfs],
                            name=f"Downforce ({_uF})",
                            line=dict(color="#37e0d0", width=3)))
    f1.add_trace(go.Scatter(x=_vs_u,
                            y=[units_mod.from_metric(v, "N") for v in _drs],
                            name=f"Drag ({_uF})",
                            line=dict(color="#ff9f43", width=3)))
    f1.add_vline(x=units_mod.from_metric(_aero_v, "km/h"),
                 line=dict(color="#6f7d8c", dash="dot"))
    f1.update_layout(
        title="Force vs speed (∝ V²)", xaxis_title=f"speed ({_uSpd})",
        yaxis_title=f"force ({_uF})", height=340,
        paper_bgcolor="rgba(0,0,0,0)", plot_bgcolor="rgba(0,0,0,0)",
        font=dict(color="#cdd6df", size=11), margin=dict(l=0, r=0, t=36, b=0),
        legend=dict(bgcolor="rgba(0,0,0,0)"))
    gcol[0].plotly_chart(f1, width='stretch', key="aero_fvs")
    # (b) ground effect: downforce vs ride height
    _hs = np.linspace(12, 60, 40)
    _dfh = [_aero_forces(h, _aero_yaw, _aero_v_ms, _aero_area)[0] for h in _hs]
    f2 = go.Figure()
    f2.add_trace(go.Scatter(
        x=[units_mod.from_metric(h, "mm") for h in _hs],
        y=[units_mod.from_metric(v, "N") for v in _dfh], name="Downforce",
        line=dict(color="#5ad17a", width=3),
        fill="tozeroy", fillcolor="rgba(90,209,122,0.12)"))
    f2.add_vline(x=units_mod.from_metric(_aero_ride, "mm"),
                 line=dict(color="#6f7d8c", dash="dot"))
    f2.update_layout(
        title="Ground effect: downforce vs ride height",
        xaxis_title=f"ride height ({_uLn})  ← lower = closer to ground",
        yaxis_title=f"downforce ({_uF}) @ %.0f {_uSpd}" % units_mod.from_metric(_aero_v, "km/h"),
        height=340,
        paper_bgcolor="rgba(0,0,0,0)", plot_bgcolor="rgba(0,0,0,0)",
        font=dict(color="#cdd6df", size=11), margin=dict(l=0, r=0, t=36, b=0),
        legend=dict(bgcolor="rgba(0,0,0,0)"))
    f2.update_xaxes(autorange="reversed")
    gcol[1].plotly_chart(f2, width='stretch', key="aero_ge")
    st.markdown(
        '<p class="hint">Downforce scales with the square of speed, so the aero '
        'package earns its drag mostly in the fast parts of the lap — and lowering '
        'the car strengthens the floor\u2019s ground effect until it saturates. '
        'Push the ride height down and watch the green curve climb; that\u2019s the '
        'physics the panel-method solve reproduces from your actual floor geometry, '
        'not a tuned constant.</p>', unsafe_allow_html=True)
