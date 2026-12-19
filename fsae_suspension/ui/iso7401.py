# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/iso7401.py — the Step steer and sine sweep panel in Roll & Load Transfer
# ============================================================================
"""ISO 7401-style step steer and sine sweep on the single-track car, rigid and with front compliance steer, side by
side. All physics lives in suspension/iso7401.py; this module reads inputs and draws."""
from __future__ import annotations

_P = "iso_"          # widget key prefix
_COLORS = {"rigid": "#257de0", "compliant": "#f47230", "compliance understeer": "#f47230",
           "compliance oversteer": "#00b894"}
_DASH = {"rigid": "solid", "compliant": "dash", "compliance understeer": "dash",
         "compliance oversteer": "dot"}              # broken lines so all stay visible when the cars behave alike


def _use_corner(hp):
    """Button callback: set the compliance input from the front corner (uniform tubes, static load)."""
    import streamlit as st

    from suspension import iso7401 as iso
    from suspension.compliance import CompliantCorner
    car = _car_from_state(st.session_state)
    try:
        e_f = iso.compliance_steer(CompliantCorner.uniform_tube(hp), iso.static_front_corner_load(car))
    except ValueError as err:
        st.session_state[_P + "corner_err"] = str(err)
        return
    st.session_state.pop(_P + "corner_err", None)
    st.session_state[_P + "ef"] = iso.deg_per_kn(e_f)


def _defaults():
    from suspension.steering_response import tire_derived_single_track
    car = tire_derived_single_track()
    return {"v": car.speed_ms, "m": car.mass_kg, "a": car.a_m, "b": car.b_m, "iz": car.iz, "cf": car.cf_n_per_rad,
            "cr": car.cr_n_per_rad, "sigma": car.sigma_m, "ef": 0.1, "delta": 1.0, "ramp": 0.1, "both": True}


def _car_from_state(state):
    from suspension.steering_response import SingleTrack
    d = _defaults()
    g = {k: float(state.get(_P + k, d[k])) for k in d}
    return SingleTrack(mass_kg=g["m"], a_m=g["a"], b_m=g["b"], iz_kgm2=g["iz"], speed_ms=g["v"], cf_n_per_rad=g["cf"],
                       cr_n_per_rad=g["cr"], sigma_m=g["sigma"])


def render(front_hp=None):
    """Draw the panel. front_hp (Hardpoints of a double-wishbone front corner) enables taking the compliance steer
    from that corner."""
    from dataclasses import replace

    import numpy as np
    import plotly.graph_objects as go
    import streamlit as st

    from suspension import iso7401 as iso

    for k, v in _defaults().items():
        st.session_state.setdefault(_P + k, v)
    with st.expander("Step steer and sine sweep (ISO 7401-style), rigid vs. compliant", expanded=False):
        st.caption("Transient response on a single-track car with tyre relaxation: the same car with a rigid front "
                   "and with front compliance steer. Response and peak times are measured from 50 % of the steer "
                   "input. Defaults are the reference car; enter your own. Not modelled yet: roll and load transfer, "
                   "rear compliance steer, nonlinear tyres.")
        c = st.columns(4)
        c[0].number_input("Speed (m/s)", min_value=0.1, step=1.0, key=_P + "v")
        c[1].number_input("Mass (kg)", min_value=1.0, step=5.0, key=_P + "m")
        c[2].number_input("CG to front axle (m)", min_value=0.01, step=0.01, format="%.4f", key=_P + "a")
        c[3].number_input("CG to rear axle (m)", min_value=0.01, step=0.01, format="%.4f", key=_P + "b")
        c = st.columns(4)
        c[0].number_input("Yaw inertia (kg·m²)", min_value=0.1, step=5.0, format="%.1f", key=_P + "iz")
        c[1].number_input("Front axle cornering stiffness (N/rad)", min_value=1.0, step=1000.0,
                          format="%.0f", key=_P + "cf")
        c[2].number_input("Rear axle cornering stiffness (N/rad)", min_value=1.0, step=1000.0,
                          format="%.0f", key=_P + "cr")
        c[3].number_input("Tyre relaxation length (m)", min_value=0.01, step=0.05, key=_P + "sigma")
        c = st.columns(3)
        c[0].number_input("Front compliance steer (deg per kN of axle side force, + understeer)",
                          step=0.01, format="%.3f", key=_P + "ef")
        c[1].number_input("Step steer (deg, road wheel)", min_value=0.01, step=0.5, key=_P + "delta")
        c[2].number_input("Steer ramp time (s)", min_value=0.001, step=0.05, format="%.3f",
                          key=_P + "ramp")
        both = st.checkbox("Run both signs: compliance understeer (+) and oversteer (−), as in the published "
                           "comparison", key=_P + "both")
        if front_hp is not None:
            st.button("Use the front corner's compliance (uniform tubes, static load)", key=_P + "corner",
                      on_click=_use_corner, args=(front_hp,))
            if st.session_state.get(_P + "corner_err"):
                st.warning(st.session_state[_P + "corner_err"])
        car = _car_from_state(st.session_state)
        e_f = iso.rad_per_n(float(st.session_state[_P + "ef"]))
        step_kw = {"delta_deg": float(st.session_state[_P + "delta"]), "ramp_s": float(st.session_state[_P + "ramp"])}
        cases = ({"rigid": 0.0, "compliance understeer": abs(e_f), "compliance oversteer": -abs(e_f)} if both
                 else {"rigid": 0.0, "compliant": e_f})
        try:
            rows = iso.compare_signs(car, e_f, **step_kw) if both else iso.compare(car, e_f, **step_kw)
            runs = {}
            for name, ef in cases.items():
                c = replace(car, e_f_rad_per_n=ef)
                runs[name] = (iso.step_steer(c, **step_kw), iso.sweep_curves(c))
        except ValueError as err:
            st.warning(str(err))
            return
        import pandas as pd

        from suspension.report_capture import HEADING_KEY
        # Named tables, so the feature report prints the inputs beside the results and can be reproduced.
        st.session_state[HEADING_KEY] = "Step steer and sine sweep: results"
        # One column per car and one row per metric, so every metric fits on screen whatever its width.
        t = iso.table(rows)
        shown = pd.DataFrame([{"Metric": k, **{c: "–" if v is None else str(v) for c, v in zip(t["Case"], vals)}}
                              for k, vals in t.items() if k != "Case"])
        st.dataframe(shown, hide_index=True, width="stretch")
        figs = [go.Figure() for _ in range(3)]
        for name, (step, sweep) in runs.items():
            line = dict(color=_COLORS[name], width=2, dash=_DASH[name])
            label = name[:1].upper() + name[1:]
            figs[0].add_trace(go.Scatter(x=step.t_s, y=np.degrees(step.yaw_rate_rad_s), name=label, line=line))
            figs[1].add_trace(go.Scatter(x=sweep["f_hz"], y=sweep["gain_ratio"], name=label, line=line))
            figs[2].add_trace(go.Scatter(x=sweep["f_hz"], y=sweep["phase_lag_deg"], name=label, line=line))
        labels = (("Step steer", "time (s)", "yaw rate (deg/s)"),
                  ("Sine sweep: gain", "steer frequency (Hz)", "gain / steady state"),
                  ("Sine sweep: phase", "steer frequency (Hz)", "phase lag (deg)"))
        cols = st.columns(3)
        for col, fig, (title, xt, yt) in zip(cols, figs, labels):
            # The legend sits inside the step chart's empty lower right, so it takes no width from the plot.
            fig.update_layout(title=title, xaxis_title=xt, yaxis_title=yt, height=320, showlegend=fig is figs[0],
                              legend=dict(x=0.98, y=0.04, xanchor="right", yanchor="bottom",
                                          bgcolor="rgba(0,0,0,0)"),
                              margin=dict(l=10, r=10, t=40, b=10))
            if fig is figs[0]:          # the first second holds the rise and overshoot; a slow ramp gets more
                fig.update_xaxes(range=[0.0, min(3.0, max(1.0, 5.0 * step_kw["ramp_s"]))])
            col.plotly_chart(fig, width="stretch")
        # Always rendered, so the feature report prints the inputs and its numbers can be reproduced.
        st.session_state[HEADING_KEY] = "Step steer and sine sweep: inputs"
        st.caption("Inputs used")
        st.dataframe(pd.DataFrame(iso.inputs_table(car, float(st.session_state[_P + "ef"]), step_kw["delta_deg"],
                                                   step_kw["ramp_s"])), hide_index=True, width="stretch")
