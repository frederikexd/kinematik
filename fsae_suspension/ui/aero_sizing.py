# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/aero_sizing.py — how big a wing or diffuser has to be, in the Aero tab
# ============================================================================
"""Aero view: the wing area and diffuser that give the downforce you ask for."""
from __future__ import annotations


def render(app, _aero_area, _aero_v, _aero_v_ms, _RHO, _df):
    """Draw the view: reference area in m^2, speed in km/h (`_aero_v`) and m/s (`_aero_v_ms`), air density in kg/m^3,
    downforce at the tab's attitude in N."""
    import plotly.graph_objects as go
    import streamlit as st
    from suspension import interfaces as interfaces_mod
    from suspension import units as units_mod
    umetric, uval, publish_ledger = app.umetric, app.uval, app.publish_ledger

    st.markdown(
        '<p class="hint">Size the aero package to a <b>downforce target</b> and see '
        'the drag it costs and the balance it lands. A first-order sizing: element '
        'area × its lift coefficient sets each surface\u2019s contribution; the '
        'diffuser multiplies floor load through ground effect. Use it to set the '
        'target the wing leads then design to in CFD.</p>', unsafe_allow_html=True)
    sc = st.columns(3)
    _target = sc[0].number_input(
        "Downforce target @ {:.0f} {}".format(
            units_mod.from_metric(_aero_v, "km/h"), units_mod.label("km/h")),
        100.0, 2000.0, value=max(300.0, round(_df, -1)),
        step=25.0)
    _split = sc[1].slider("Front/rear split (% front)", 30, 60, 45, 1,
                          help="Aero balance target. Match it to your mechanical "
                               "balance so the car doesn't change character with speed.")
    _diff_gain = sc[2].slider("Diffuser/floor share (%)", 0, 60, 35, 5,
                              help="Fraction of downforce from the floor + diffuser "
                                   "rather than the wings. Floor downforce is far "
                                   "cheaper in drag — FSAE-legal and efficient.")
    q = 0.5 * _RHO * _aero_v_ms * _aero_v_ms * _aero_area
    # element cl needed to hit the target, given the floor share
    _wing_force = _target * (1 - _diff_gain / 100.0)
    _floor_force = _target * (_diff_gain / 100.0)
    _cl_needed = (_target / q) if q else 0.0
    # drag model: wings ~ induced + profile (k·cl²+cd0); floor cheaper
    _cd0 = 0.9
    _wing_cl = (_wing_force / q) if q else 0.0
    _floor_cl = (_floor_force / q) if q else 0.0
    _wing_drag = q * (_cd0 * 0.4 + 0.13 * _wing_cl * _wing_cl)
    _floor_drag = q * (0.05 + 0.03 * _floor_cl * _floor_cl)
    _tot_drag = _wing_drag + _floor_drag
    _ld_sized = (_target / _tot_drag) if _tot_drag else 0.0
    rc = st.columns(4)
    rc[0].metric("Total C_L·A needed", f"{_cl_needed*_aero_area:.2f} m²"
                 if False else f"{_cl_needed:.2f}",
                 help="Effective lift coefficient at this area to hit the target.")
    umetric(rc[1], "Wings carry", _wing_force, "N", delta=f"{100-_diff_gain}%")
    umetric(rc[2], "Floor/diffuser carry", _floor_force, "N", delta=f"{_diff_gain}%")
    umetric(rc[3], "Drag cost", _tot_drag, "N", delta=f"L/D {_ld_sized:.2f}")
    # bar: front vs rear contribution
    _uF = units_mod.label("N")
    _uSpd = units_mod.label("km/h")
    fbar = go.Figure()
    fbar.add_trace(go.Bar(
        x=["Front axle", "Rear axle"],
        y=[units_mod.from_metric(_target * _split / 100.0, "N"),
           units_mod.from_metric(_target * (100 - _split) / 100.0, "N")],
        marker_color=["#37e0d0", "#ff9f43"]))
    fbar.update_layout(
        title="Downforce split to hit {:0.0f} {} @ {:.0f} {}".format(
            units_mod.from_metric(_target, "N"), _uF,
            units_mod.from_metric(_aero_v, "km/h"), _uSpd),
        yaxis_title=f"downforce ({_uF})", height=300,
        paper_bgcolor="rgba(0,0,0,0)", plot_bgcolor="rgba(0,0,0,0)",
        font=dict(color="#cdd6df", size=11), margin=dict(l=0, r=0, t=36, b=0))
    st.plotly_chart(fbar, width='stretch', key="aero_split")
    st.info("Tip: pushing the floor/diffuser share up buys downforce at a fraction "
            "of the wing's drag — it's the efficient, FSAE-legal way to add load. "
            "Set this target, then the wing lead designs the element stack to it in "
            "CFD and verifies with the Fluent deck.")
    # offer to write the target into the car's declared downforce (closes the loop)
    if st.button("Use this as the car's declared downforce",
                 key="aero_set_downforce",
                 help="Writes (downforce, speed) into the aerodynamics interface so "
                      "the 3D model wings, lap sim and heatmap all reflect it."):
        try:
            _led_a = interfaces_mod.IntegrationLedger.from_dict(st.session_state.ledger)
            _it = _led_a.get("aerodynamics") or interfaces_mod.SubsystemInterface(name="aerodynamics")
            _it.downforce_n_at_v = (float(_target), float(_aero_v_ms))
            _it.drag_n_at_v = (float(_tot_drag), float(_aero_v_ms))
            _led_a.set(_it)
            publish_ledger(_led_a.as_dict())
            st.success("Declared. The aero wings, lap sim and heatmap now use "
                       f"{uval(_target, 'N')} @ {uval(_aero_v, 'km/h')}.")
            st.rerun()
        except Exception as _e2:
            st.warning(f"Couldn't write it: {_e2}")
