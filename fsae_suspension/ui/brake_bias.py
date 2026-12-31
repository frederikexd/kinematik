# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/brake_bias.py — front/rear bias and which axle locks first, in the Brakes tab
# ============================================================================
"""Brakes view: the brake bias that suits the car's weight transfer, which axle locks first and the torque per corner that
locks it. The numbers come from the car's mass, CG height and wheelbase."""
from __future__ import annotations


def render(app, _mass, _cgh, _wb, _wdf, _mu, _g, _wheel_r_mm):
    """Draw the bias view. Mass in kg, CG height and wheelbase in mm, front weight share 0 to 1, grip mu unitless,
    g in m/s^2, wheel radius in mm. Stores the lock-up torque per corner (N*m) for the hydraulic view."""
    import numpy as np
    import plotly.graph_objects as go
    import streamlit as st
    from suspension import units as units_mod
    unum = app.unum

    bc = st.columns(4)
    _decel = bc[0].slider("Decel target (g)", 0.8, 2.0, 1.4, 0.1,
                          help="The brake test needs the tyres at their limit. FSAE "
                               "cars on slicks brake at ~1.4–1.8 g.")
    _bias = bc[1].slider("Front brake bias (%)", 50, 80, 65, 1,
                         help="Share of brake torque sent to the front axle. Set it "
                              "near the ideal so the front locks just before the rear.") / 100.0
    st.session_state["brake_front_bias_pct"] = int(round(_bias * 100))
    _mu_b = bc[2].slider("Tyre μ (braking)", 1.0, 2.0, value=float(round(_mu, 2)), step=0.05,
                         help="Peak longitudinal grip. From the car's tyre model by default.")
    _wheel_r_mm = unum(bc[3], "Loaded tyre radius (mm)", 180, 280,
                       float(_wheel_r_mm), "mm", step=2.0,
                       help="Sets the brake torque needed at a given decel.")
    st.session_state.brake_wheel_r = _wheel_r_mm

    # static axle loads
    W = _mass * _g
    Wf_static = W * _wdf
    Wr_static = W * (1 - _wdf)
    # longitudinal load transfer at the decel target
    dW = _decel * W * (_cgh / _wb)
    Wf = Wf_static + dW
    Wr = max(Wr_static - dW, 0.0)
    # ideal bias = front's share of the dynamic normal load (matches lock-up)
    _ideal_bias = Wf / max(Wf + Wr, 1.0)
    # the decel the car can actually reach before EITHER axle locks given the bias.
    # brake force per axle is bias-limited; an axle locks when demanded force > μ·N.
    # demanded total decel force at decel a: F = a·W, split by bias.
    # find max a where front demand ≤ μ·Wf(a) AND rear demand ≤ μ·Wr(a).
    def _locks(a):
        dWa = a * W * (_cgh / _wb)
        Wfa = Wf_static + dWa
        Wra = max(Wr_static - dWa, 0.0)
        F = a * W
        Ff = F * _bias
        Fr = F * (1 - _bias)
        return (Ff > _mu_b * Wfa + 1e-6, Fr > _mu_b * Wra + 1e-6, Wfa, Wra)
    # sweep decel to find first lock
    _amax = 0.0
    _first = None
    for a in np.linspace(0.1, 2.2, 220):
        fl, rl, _, _ = _locks(a)
        if fl or rl:
            _amax = a
            _first = "front" if fl and not rl else ("rear" if rl and not fl else "both")
            break
    else:
        _amax = 2.2
        _first = "neither (raise decel)"

    mc = st.columns(4)
    mc[0].metric("Ideal front bias", f"{_ideal_bias*100:.0f}%",
                 help="Front share of the dynamic load at this decel — match the slider to it.")
    mc[1].metric("Your bias", f"{_bias*100:.0f}%",
                 delta=f"{(_bias-_ideal_bias)*100:+.0f}% vs ideal")
    mc[2].metric("Locks first", _first.title(),
                 help="You want FRONT first (stable). Rear-first is twitchy/unstable.")
    mc[3].metric("Max decel before lock", f"{_amax:.2f} g")

    # torque needed at each axle to lock at the decel target
    Tf_lock = _mu_b * Wf * (_wheel_r_mm / 1000.0)   # total front-axle torque to lock
    Tr_lock = _mu_b * Wr * (_wheel_r_mm / 1000.0)
    st.session_state.brake_Tf = Tf_lock / 2.0  # per corner
    st.session_state.brake_Tr = Tr_lock / 2.0

    # plot: brake-force distribution vs ideal (the classic brake-bias diagram)
    _as = np.linspace(0, 1.8, 60)
    _ideal_front = []
    for a in _as:
        dWa = a * W * (_cgh / _wb)
        Wfa = Wf_static + dWa
        Wra = max(Wr_static - dWa, 0.0)
        _ideal_front.append(Wfa / max(Wfa + Wra, 1.0) * 100)
    fb = go.Figure()
    fb.add_trace(go.Scatter(x=_as, y=_ideal_front, name="Ideal front bias",
                            line=dict(color="#37e0d0", width=3)))
    fb.add_hline(y=_bias * 100, line=dict(color="#ff9f43", dash="dash"),
                 annotation_text="your fixed bias", annotation_position="top left")
    fb.add_vline(x=_decel, line=dict(color="#6f7d8c", dash="dot"))
    fb.update_layout(
        title="Ideal front brake bias vs deceleration",
        xaxis_title="deceleration (g)", yaxis_title="front bias (%)", height=340,
        paper_bgcolor="rgba(0,0,0,0)", plot_bgcolor="rgba(0,0,0,0)",
        font=dict(color="#cdd6df", size=11), margin=dict(l=0, r=0, t=36, b=0),
        legend=dict(bgcolor="rgba(0,0,0,0)"))
    st.plotly_chart(fb, width='stretch', key="brake_bias")

    # FSAE lock-all-four verdict
    if _first == "front":
        st.success(f"✓ Stable bias: the front locks first (at {_amax:.2f} g), then the "
                   "rear — the car stays straight in the brake test. The hydraulic "
                   "sizing view checks you can actually generate the torque to lock all four.")
    elif _first == "rear":
        st.error(f"✗ Rear locks first (at {_amax:.2f} g) — unstable, the car will spin "
                 f"under heavy braking. Move bias forward (toward {_ideal_bias*100:.0f}%).")
    else:
        st.info(f"Both axles reach the limit together at ~{_amax:.2f} g — neutral. A "
                "touch of extra front bias makes it stable.")
    _uM = units_mod.label("kg")
    _uTq = units_mod.label("N·m")
    _Wf = units_mod.from_metric(Wf / _g, "kg")
    _Wr = units_mod.from_metric(Wr / _g, "kg")
    _Wfs = units_mod.from_metric(Wf_static / _g, "kg")
    _Wrs = units_mod.from_metric(Wr_static / _g, "kg")
    _Tf = units_mod.from_metric(Tf_lock / 2, "N·m")
    _Tr = units_mod.from_metric(Tr_lock / 2, "N·m")
    st.markdown(
        f'<p class="hint">At {_decel:.1f} g the front axle carries '
        f'<b>{_Wf:.0f} {_uM}</b> and the rear <b>{_Wr:.0f} {_uM}</b> (static was '
        f'{_Wfs:.0f}/{_Wrs:.0f}). To lock the tyres you need '
        f'<b>{_Tf:.0f} {_uTq}</b> per front corner and <b>{_Tr:.0f} {_uTq}</b> '
        f'per rear corner — carried into the hydraulic sizing view.</p>',
        unsafe_allow_html=True)
