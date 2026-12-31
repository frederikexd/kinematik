# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/transient.py — a transient run, in Track Testing
# ============================================================================
"""What the car does in the second after a steer, brake or curb input. The math is in suspension/transient.py."""
from __future__ import annotations


#  TRACK TESTING — TRANSIENT section (was tab_tr). Rendered inside a collapsible
#  window on the merged Track Testing tab.
def render(app, veh):
    """Draw the section. Time in s, speed in m/s, forces in N, angles in deg. `veh` is the vehicle model."""
    import plotly.graph_objects as go
    import streamlit as st
    from ui.shell import PLOT_LAYOUT
    render_process_library, umetric = app.render_process_library, app.umetric

    try:
      render_process_library("suspension", key_prefix="transient_pl")
    except Exception:
      pass
    st.markdown("#### ◢ TRANSIENT — explicit high-frequency time-step solver")
    st.markdown(
        '<p class="hint">The LAP TIME tab is <b>quasi-steady-state</b>: it assumes the '
        'car sits at a balanced equilibrium at every point and solves a speed profile. '
        'This solver integrates the full vehicle DAE <b>millisecond by millisecond</b> '
        '(explicit RK4 @ 1&nbsp;ms) on the <i>same</i> tyre, damper and geometry, so it '
        'shows what QSS assumes away: turn-in lag and yaw overshoot, snap-oversteer and '
        'the countersteer that catches it, pitch/dive through a brake&nbsp;→&nbsp;throttle '
        'transition, and kerb strikes (wheel hop, contact-load spikes, wheel lift).</p>',
        unsafe_allow_html=True)

    _veh_tr = veh  # the live model the rest of the app already solved

    def _trfig(title, xtitle, ytitle, height=320):
        f = go.Figure()
        f.update_layout(**PLOT_LAYOUT, title=title, xaxis_title=xtitle,
                        yaxis_title=ytitle, height=height)
        return f

    _MAN = [
        "Step steer (turn-in & yaw overshoot)",
        "Snap-oversteer + recovery",
        "Brake → throttle (pitch & dive)",
        "Kerb strike (wheel hop & lift)",
        "Transient vs QSS corner (the rise QSS skips)",
    ]
    mlabel = st.selectbox("Manoeuvre", _MAN, key="tr_maneuver")
    cc = st.columns(4)

    show_uncaught = False
    if mlabel.startswith("Step steer"):
        steer_deg = cc[0].number_input("Steer angle (°)", 0.5, 12.0, 4.0, 0.5,
                                       key="tr_ss_steer")
        u0 = cc[1].number_input("Entry speed", 3.0, 40.0, 18.0, 1.0,
                                key="tr_ss_u0")
        kind, kw = "step_steer", dict(steer_deg=float(steer_deg), u0=float(u0))
    elif mlabel.startswith("Snap"):
        u0 = cc[0].number_input("Entry speed", 5.0, 40.0, 16.0, 1.0,
                                key="tr_so_u0")
        steer_deg = cc[1].number_input("Corner steer (°)", 1.0, 8.0, 3.8, 0.2,
                                       key="tr_so_steer")
        brake_stab = cc[2].number_input("Trailing-brake stab (0–1)", 0.0, 1.0, 0.45,
                                        0.05, key="tr_so_bs")
        show_uncaught = cc[3].checkbox("Overlay uncaught spin", value=True,
                                       key="tr_so_unc")
        kind, kw = "snap_oversteer", dict(u0=float(u0), steer_deg=float(steer_deg),
                                          brake_stab=float(brake_stab), recover=True)
    elif mlabel.startswith("Brake"):
        u0 = cc[0].number_input("Entry speed", 5.0, 40.0, 25.0, 1.0,
                                key="tr_bt_u0")
        kind, kw = "brake_to_throttle", dict(u0=float(u0))
    elif mlabel.startswith("Kerb"):
        u0 = cc[0].number_input("Speed", 3.0, 40.0, 20.0, 1.0, key="tr_cb_u0")
        curb_h = cc[1].number_input("Kerb height", 5.0, 80.0, 30.0, 5.0,
                                    key="tr_cb_h") / 1000.0
        wsel = cc[2].selectbox("Wheels over kerb",
                               ["FL + RL (left side)", "FL only", "All four"],
                               key="tr_cb_w")
        wheels = {"FL + RL (left side)": ("FL", "RL"), "FL only": ("FL",),
                  "All four": ("FL", "FR", "RL", "RR")}[wsel]
        kind, kw = "curb_strike", dict(u0=float(u0), curb_h=float(curb_h),
                                       wheels=wheels)
    else:
        u0 = cc[0].number_input("Entry speed", 5.0, 40.0, 16.0, 1.0,
                                key="tr_qs_u0")
        kind, kw = "_settling", dict(u0=float(u0))

    _run_and_plot(app, _trfig, _veh_tr, kind, kw, mlabel, show_uncaught)


def _run_and_plot(app, _trfig, _veh_tr, kind, kw, mlabel, show_uncaught):
    """Run the maneuver and plot it: time in s, yaw rate in deg/s, loads in N."""
    import numpy as np
    import plotly.graph_objects as go
    import streamlit as st
    from suspension import transient as transient_mod
    from ui.shell import AMBER, CYAN, DIM, RED
    umetric = app.umetric

    run = st.button("▶ Run transient simulation", type="primary", key="tr_run")
    if run:
        with st.spinner("Integrating the vehicle DAE at 1 ms… (a few seconds)"):
            try:
                if kind == "_settling":
                    sr = transient_mod.transient_vs_qss_corner(_veh_tr, u0=kw["u0"])
                    st.session_state["_tr_result"] = ("settling", sr, None, mlabel)
                elif kind == "snap_oversteer" and show_uncaught:
                    res = transient_mod.run_maneuver(_veh_tr, kind, **kw)
                    kw_u = dict(kw); kw_u["recover"] = False
                    res_u = transient_mod.run_maneuver(_veh_tr, kind, **kw_u)
                    st.session_state["_tr_result"] = (kind, res, res_u, mlabel)
                else:
                    res = transient_mod.run_maneuver(_veh_tr, kind, **kw)
                    st.session_state["_tr_result"] = (kind, res, None, mlabel)
            except Exception as e:
                st.session_state["_tr_result"] = ("error", str(e), None, mlabel)

    stored = st.session_state.get("_tr_result")
    if not stored:
        st.info("Pick a manoeuvre, set the inputs, and press **Run**. The solver "
                "reuses the tyre, damper and geometry from the rest of the app, so "
                "every setup change you make elsewhere shows up here too.")
    elif stored[0] == "error":
        st.error(f"Transient run failed: {stored[1]}")
    else:
        kind_done, res, res_u, label_done = stored
        st.caption(f"Showing: **{label_done}**")

        if kind_done == "settling":
            sr = res
            if not sr.ok:
                st.warning("Settling analysis returned a flagged result.")
            m = st.columns(5)
            m[0].metric("QSS max lat g", f"{sr.qss_max_ay_g:.2f}")
            m[1].metric("Transient steady", f"{sr.steady_ay_g:.2f} g")
            m[2].metric("Peak (overshoot)",
                        f"{sr.peak_ay_g:.2f} g", f"{sr.overshoot_pct:+.1f}%")
            m[3].metric("Rise time (90%)",
                        ("—" if not np.isfinite(sr.rise_time_s)
                         else f"{sr.rise_time_s*1000:.0f} ms"))
            m[4].metric("Settle (±5%)",
                        ("—" if not np.isfinite(sr.settle_time_s)
                         else f"{sr.settle_time_s*1000:.0f} ms"))
            rr = sr.result
            fig = _trfig("Lateral g — the rise QSS replaces with a single number",
                         "time (s)", "lateral g", height=360)
            fig.add_trace(go.Scatter(x=rr.t, y=np.abs(rr.ay), mode="lines",
                          line=dict(color=CYAN, width=2), name="transient ay"))
            fig.add_hline(y=sr.steady_ay_g, line=dict(color=AMBER, dash="dash"),
                          annotation_text="transient steady")
            fig.add_hline(y=sr.qss_max_ay_g, line=dict(color=RED, dash="dot"),
                          annotation_text="QSS max")
            st.plotly_chart(fig, width='stretch')
            st.caption("QSS reports the steady corner as one number. The transient "
                       "solver shows the car building up to it — the rise time, any "
                       "overshoot, and the settle — the unsettled phase QSS assumes "
                       "away. The steady value sits below the QSS limit because this "
                       "is a sub-limit corner, by construction.")
            warns = list(getattr(sr, "warnings", []) or [])
        else:
            s = res.summary()
            warns = list(res.warnings or [])
            if not res.ok:
                st.warning("Run hit a numerical limit and the trace was truncated — "
                           "metrics below are from what completed.")

            if kind_done == "step_steer":
                m = st.columns(4)
                m[0].metric("Peak yaw rate", f"{s.get('peak_yaw_rate_deg_s',0):.0f} °/s")
                m[1].metric("Steady yaw rate", f"{np.degrees(res.r[-1]):.0f} °/s")
                m[2].metric("Peak lateral g", f"{s.get('peak_ay_g',0):.2f}")
                m[3].metric("Peak body roll", f"{s.get('peak_roll_deg',0):.2f} °")
                g1, g2 = st.columns(2)
                f1 = _trfig("Yaw rate — overshoot then settle", "time (s)", "yaw rate (°/s)")
                f1.add_trace(go.Scatter(x=res.t, y=np.degrees(res.r), mode="lines",
                             line=dict(color=CYAN, width=2), name="yaw rate"))
                f1.add_hline(y=np.degrees(res.r[-1]), line=dict(color=DIM, dash="dash"),
                             annotation_text="steady")
                g1.plotly_chart(f1, width='stretch')
                f2 = _trfig("Lateral g & body roll", "time (s)", "lateral g")
                f2.add_trace(go.Scatter(x=res.t, y=res.ay, mode="lines",
                             line=dict(color=AMBER, width=2), name="lateral g"))
                f2.add_trace(go.Scatter(x=res.t, y=np.degrees(res.roll), mode="lines",
                             line=dict(color=RED, width=1.4), name="roll (°)", yaxis="y2"))
                f2.update_layout(yaxis2=dict(title="roll (°)", overlaying="y",
                                 side="right", gridcolor="#1d242c"))
                g2.plotly_chart(f2, width='stretch')

            elif kind_done == "snap_oversteer":
                m = st.columns(3)
                m[0].metric("Caught: final sideslip", f"{np.degrees(res.beta[-1]):.1f} °")
                if res_u is not None:
                    m[1].metric("Uncaught: final sideslip",
                                f"{np.degrees(res_u.beta[-1]):.0f} °", "spins", delta_color="inverse")
                m[2].metric("Peak yaw rate", f"{s.get('peak_yaw_rate_deg_s',0):.0f} °/s")
                f1 = _trfig("Body sideslip β — divergence vs recovery",
                            "time (s)", "sideslip β (°)", height=360)
                if res_u is not None:
                    f1.add_trace(go.Scatter(x=res_u.t, y=np.degrees(res_u.beta),
                                 mode="lines", line=dict(color=RED, width=2),
                                 name="uncaught → spins"))
                f1.add_trace(go.Scatter(x=res.t, y=np.degrees(res.beta), mode="lines",
                             line=dict(color="#3ec46d", width=2),
                             name="feedback countersteer → caught"))
                st.plotly_chart(f1, width='stretch')
                f2 = _trfig("Steer input (the catch) & yaw rate", "time (s)", "steer (°)")
                f2.add_trace(go.Scatter(x=res.t, y=np.degrees(res.steer), mode="lines",
                             line=dict(color=AMBER, width=1.6), name="steer (°)"))
                f2.add_trace(go.Scatter(x=res.t, y=np.degrees(res.r), mode="lines",
                             line=dict(color=CYAN, width=1.4), name="yaw rate (°/s)", yaxis="y2"))
                f2.update_layout(yaxis2=dict(title="yaw rate (°/s)", overlaying="y",
                                 side="right", gridcolor="#1d242c"))
                st.plotly_chart(f2, width='stretch')
                st.caption("Lift-off plus a trailing-brake stab unloads the rear; "
                           "uncaught it diverges into a spin, while a state-feedback "
                           "countersteer pulls the sideslip back toward zero — the "
                           "recovery a steady-state model can't represent because it "
                           "never lets the car leave equilibrium.")

            elif kind_done == "brake_to_throttle":
                m = st.columns(4)
                m[0].metric("Pitch dive", f"{np.degrees(res.pitch.min()):.2f} °")
                m[1].metric("Pitch squat", f"{np.degrees(res.pitch.max()):.2f} °")
                m[2].metric("Peak decel", f"{res.ax.min():.2f} g")
                m[3].metric("Peak accel", f"{res.ax.max():.2f} g")
                f1 = _trfig("Pitch — dive under braking, squat under power",
                            "time (s)", "pitch (°)  (− dive / + squat)", height=340)
                f1.add_trace(go.Scatter(x=res.t, y=np.degrees(res.pitch), mode="lines",
                             line=dict(color="#a855f7", width=2), name="pitch (°)"))
                f1.add_trace(go.Scatter(x=res.t, y=res.ax, mode="lines",
                             line=dict(color=AMBER, width=1.2), name="long. g", yaxis="y2"))
                f1.update_layout(yaxis2=dict(title="long. accel (g)", overlaying="y",
                                 side="right", gridcolor="#1d242c"))
                st.plotly_chart(f1, width='stretch')
                f2 = _trfig("Axle vertical load through the transition",
                            "time (s)", "axle load (N)")
                f2.add_trace(go.Scatter(x=res.t, y=res.Fz[:, 0] + res.Fz[:, 1],
                             mode="lines", line=dict(color=CYAN, width=1.6),
                             name="front axle"))
                f2.add_trace(go.Scatter(x=res.t, y=res.Fz[:, 2] + res.Fz[:, 3],
                             mode="lines", line=dict(color=RED, width=1.6),
                             name="rear axle"))
                st.plotly_chart(f2, width='stretch')
                st.caption("The sprung mass rocks forward (dive) then back (squat); the "
                           "digressive damper sets how fast the ringing settles. QSS has "
                           "no pitch degree of freedom, so this whole transient is "
                           "invisible to it.")

            elif kind_done == "curb_strike":
                m = st.columns(3)
                umetric(m[0], "Peak contact load", s.get('max_Fz_N', 0), "N")
                umetric(m[1], "Min contact load", s.get('min_Fz_N', 0), "N")
                m[2].metric("Wheel lift?", "yes" if s.get("wheel_lift") else "no")
                names = ["FL", "FR", "RL", "RR"]
                cols = [CYAN, AMBER, RED, "#3ec46d"]
                f1 = _trfig("Contact vertical load — spike & wheel lift",
                            "time (s)", "Fz (N)", height=340)
                for i in range(4):
                    f1.add_trace(go.Scatter(x=res.t, y=res.Fz[:, i], mode="lines",
                                 line=dict(color=cols[i], width=1.4), name=names[i]))
                f1.add_hline(y=0, line=dict(color=DIM, width=1))
                st.plotly_chart(f1, width='stretch')
                f2 = _trfig("Suspension (wheel) velocity — the high-frequency hop",
                            "time (s)", "wheel vel (m/s, + bump)")
                for i in range(4):
                    f2.add_trace(go.Scatter(x=res.t, y=res.susp_vel[:, i], mode="lines",
                                 line=dict(color=cols[i], width=1.2), name=names[i]))
                st.plotly_chart(f2, width='stretch')
                st.caption("The unsprung mass hops at ~15–20 Hz; the contact load spikes "
                           "well above static and can momentarily drop to zero (wheel "
                           "lift). A QSS point mass has no unsprung mass and cannot "
                           "represent this millisecond-scale event at all.")

        st.caption(f"Tyre: {res.meta.get('tire','n/a') if kind_done!='settling' else _veh_tr.grip_model_name()}"
                   if kind_done != "settling" else
                   f"Grip model: {_veh_tr.grip_model_name()}")
        if warns:
            with st.expander(f"⚠ {len(warns)} solver warning(s)"):
                for w in warns:
                    st.write("• " + str(w))
        st.markdown(
            '<p class="hint">Honest scope: this resolves the dominant transient modes '
            '(yaw/sideslip, heave/pitch/roll, four unsprung wheel-hops, lateral tyre '
            'relaxation). Longitudinal force is demanded and friction-ellipse-limited '
            'rather than spun up as full slip-ratio wheel states, and tyre thermal state '
            'and a closed-loop racing line are out of scope — flagged, not faked. '
            'Use QSS (LAP TIME) for the lap-time number; use this for the unsteady '
            'behaviour behind it.</p>', unsafe_allow_html=True)
