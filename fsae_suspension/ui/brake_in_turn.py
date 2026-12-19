# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/brake_in_turn.py — braking in a turn with per-wheel toe compliance
# ============================================================================
"""Braking in a turn (ISO 7975 style) on the two-track car of suspension/brake_in_turn.py, rigid against compliant.
All numbers and labels come from that module; this one reads the inputs and draws."""
from __future__ import annotations

_P = "_bit_"
_COLORS = {"rigid": "#1f77b4", "compliant": "#d62728"}
_DASH = {"rigid": "solid", "compliant": "dash"}


def _defaults() -> dict:
    """Panel defaults: the reference car, 15 m/s, 2.5 deg of steer, 0.5 g of braking, 0.5 deg/kN rear toe-out."""
    from suspension.brake_in_turn import TwoTrack
    car = TwoTrack()
    return {"v": 15.0, "steer": 2.5, "brake": 0.5, "m": car.mass_kg, "a": car.a_m, "b": car.b_m,
            "tf": car.track_f_m, "tr": car.track_r_m, "h": car.cg_height_m, "iz": car.iz_kgm2,
            "roll": car.front_roll_share, "bias": car.brake_bias_front, "sigma": car.sigma_m, "mux": car.mu_x,
            "cxf": 0.0, "cxr": 0.5, "cyf": 0.0, "cyr": 0.0}


def _car_from_state(state):
    from suspension.brake_in_turn import TwoTrack, rad_per_n
    d = _defaults()
    g = {k: float(state.get(_P + k, d[k])) for k in d}
    return TwoTrack(mass_kg=g["m"], a_m=g["a"], b_m=g["b"], track_f_m=g["tf"], track_r_m=g["tr"],
                    cg_height_m=g["h"], iz_kgm2=g["iz"], front_roll_share=g["roll"], brake_bias_front=g["bias"],
                    sigma_m=g["sigma"], mu_x=g["mux"], cx_f=rad_per_n(g["cxf"]), cx_r=rad_per_n(g["cxr"]),
                    cy_f=rad_per_n(g["cyf"]), cy_r=rad_per_n(g["cyr"]))


def render():
    """Draw the panel."""
    import math
    from dataclasses import replace

    import pandas as pd
    import plotly.graph_objects as go
    import streamlit as st

    from suspension import brake_in_turn as bt
    from suspension.report_capture import HEADING_KEY

    for k, v in _defaults().items():
        st.session_state.setdefault(_P + k, v)
    with st.expander("Braking in a turn (ISO 7975-style), rigid vs. toe compliance", expanded=False):
        st.caption("A two-track car with MF5.2 tyres, load transfer and tyre relaxation settles in a turn, then "
                   "brakes with the steer held. Each wheel's toe changes with its own braking and side force, and "
                   "goes straight into its slip angle. A yaw rate or curvature ratio above the rigid car's means "
                   "the car tightens into the turn under braking. Not modelled: roll and pitch dynamics, camber "
                   "change, brake lock-up, nonlinear compliance. Defaults are illustrative; enter your own.")
        c = st.columns(4)
        c[0].number_input("Speed (m/s)", min_value=0.5, step=1.0, key=_P + "v")
        c[1].number_input("Steer (deg, road wheel)", step=0.5, key=_P + "steer")
        c[2].number_input("Braking (g)", min_value=0.0, step=0.1, key=_P + "brake")
        c[3].number_input("Brake bias (front share)", min_value=0.0, max_value=1.0, step=0.01, key=_P + "bias")
        c = st.columns(4)
        c[0].number_input("Rear toe-out per kN of braking (deg/kN)", step=0.1, format="%.3f", key=_P + "cxr")
        c[1].number_input("Front toe-out per kN of braking (deg/kN)", step=0.1, format="%.3f", key=_P + "cxf")
        c[2].number_input("Rear toe-out per kN of outboard side force (deg/kN)", step=0.1, format="%.3f",
                          key=_P + "cyr")
        c[3].number_input("Front toe-out per kN of outboard side force (deg/kN)", step=0.1, format="%.3f",
                          key=_P + "cyf")
        c = st.columns(5)
        c[0].number_input("Mass (kg)", min_value=1.0, step=5.0, key=_P + "m")
        c[1].number_input("CG to front axle (m)", min_value=0.01, step=0.01, format="%.4f", key=_P + "a")
        c[2].number_input("CG to rear axle (m)", min_value=0.01, step=0.01, format="%.4f", key=_P + "b")
        c[3].number_input("CG height (m)", min_value=0.0, step=0.01, key=_P + "h")
        c[4].number_input("Yaw inertia (kg·m²)", min_value=0.1, step=5.0, format="%.1f", key=_P + "iz")
        c = st.columns(5)
        c[0].number_input("Front track (m)", min_value=0.1, step=0.01, key=_P + "tf")
        c[1].number_input("Rear track (m)", min_value=0.1, step=0.01, key=_P + "tr")
        c[2].number_input("Front share of lateral load transfer", min_value=0.0, max_value=1.0, step=0.05,
                          key=_P + "roll")
        c[3].number_input("Tyre relaxation length (m)", min_value=0.01, step=0.05, key=_P + "sigma")
        c[4].number_input("Friction ellipse mu_x", min_value=0.1, step=0.1, key=_P + "mux")
        try:
            car = _car_from_state(st.session_state)
        except ValueError as err:
            st.warning(str(err))
            return
        run_kw = {"speed_ms": float(st.session_state[_P + "v"]), "steer_deg": float(st.session_state[_P + "steer"]),
                  "brake_g": float(st.session_state[_P + "brake"])}
        rigid = replace(car, cx_f=0.0, cx_r=0.0, cy_f=0.0, cy_r=0.0)
        try:
            runs = {"rigid": bt.simulate(rigid, **run_kw), "compliant": bt.simulate(car, **run_kw)}
        except ValueError as err:
            st.warning(str(err))
            return
        rows = {name: bt.metrics(h) for name, h in runs.items()}
        st.session_state[HEADING_KEY] = "Braking in a turn: results"
        t = bt.table(rows)
        st.dataframe(pd.DataFrame({k: ["–" if v is None else str(v) for v in vals] if k != "Metric" else vals
                                   for k, vals in t.items()}), hide_index=True, width="stretch")
        figs = [go.Figure(), go.Figure()]
        for name, h in runs.items():
            line = dict(color=_COLORS[name], width=2, dash=_DASH[name])
            label = name[:1].upper() + name[1:]
            figs[0].add_trace(go.Scatter(x=h["t"], y=[math.degrees(r) for r in h["r"]], name=label, line=line))
            figs[1].add_trace(go.Scatter(x=h["t"], y=h["beta_deg"], name=label, line=line))
        cols = st.columns(2)
        for col, fig, (title, yt) in zip(cols, figs, (("Yaw rate", "yaw rate (deg/s)"),
                                                      ("Body slip angle", "body slip (deg)"))):
            fig.add_vline(x=runs["rigid"]["brake_at_s"], line=dict(color="gray", width=1, dash="dot"))
            fig.update_layout(title=title, xaxis_title="time (s)", yaxis_title=yt, height=320,
                              showlegend=fig is figs[0], margin=dict(l=10, r=10, t=40, b=10),
                              legend=dict(x=0.02, y=0.04, xanchor="left", yanchor="bottom",
                                          bgcolor="rgba(0,0,0,0)"))
            col.plotly_chart(fig, width="stretch")
        st.caption("The dotted line is the brake application. In a left turn (positive steer), negative body slip is "
                   "the tail stepping out; as the car slows, body slip turns positive on its own.")
        st.session_state[HEADING_KEY] = "Braking in a turn: inputs"
        st.caption("Inputs used")
        st.dataframe(pd.DataFrame(bt.inputs_table(car, **run_kw)), hide_index=True, width="stretch")
