# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/brake_hydraulics.py — pedal, master cylinder, caliper and rotor sizing, in the Brakes tab
# ============================================================================
"""Brakes view: the hydraulic chain from the driver's foot to the torque that locks the wheel."""
from __future__ import annotations


def render(app):
    """Draw the hydraulic view. It starts from the torque per corner (N*m) that the bias view stored."""
    import numpy as np
    import plotly.graph_objects as go
    import streamlit as st
    from suspension import analytics as _axn
    from suspension import interfaces as interfaces_mod
    from suspension import units as units_mod
    unum, umetric, publish_ledger = app.unum, app.umetric, app.publish_ledger

    st.markdown(
        '<p class="hint">Size the hydraulic chain to deliver the lock-up torque the '
        'bias view found, and see the <b>pedal force</b> a driver needs. The chain: '
        'pedal ratio multiplies foot force → master cylinder makes line pressure → '
        'caliper pistons clamp the pad → pad friction on the rotor makes torque.</p>',
        unsafe_allow_html=True)
    _Tf_need = float(st.session_state.get("brake_Tf", 380.0))
    _Tr_need = float(st.session_state.get("brake_Tr", 180.0))

    hc = st.columns(4)
    _axle = hc[0].selectbox("Sizing for", ["Front corner", "Rear corner"])
    _T_need = _Tf_need if _axle.startswith("Front") else _Tr_need
    _pedal_ratio = hc[1].number_input("Pedal ratio", 3.0, 8.0, value=5.0, step=0.25,
                                      help="Mechanical advantage of the brake pedal (lever).")
    st.session_state["brake_pedal_ratio"] = float(_pedal_ratio)
    _mc_dia = unum(hc[2], "Master cyl. ⌀ (mm)", 12, 25, 15.875, "mm", step=0.397,
                   help="Smaller bore = more line pressure for the same pedal force, "
                        "but more pedal travel. 5/8\" = 15.875 mm is common.")
    # Carried so Packaging & travel describes the SAME cylinder, not a second one.
    st.session_state["brake_mc_bore_mm"] = float(_mc_dia)
    _pad_mu = hc[3].number_input("Pad friction μ", 0.3, 0.6, value=0.45, step=0.01,
                                 help="Brake pad coefficient of friction against the rotor.")

    hc2 = st.columns(4)
    _cal_pistons = hc2[0].number_input("Caliper pistons (per side)", 1, 4, value=2, step=1)
    _cal_dia = unum(hc2[1], "Caliper piston ⌀ (mm)", 20, 45, 30, "mm", step=1.0)
    _rotor_dia = unum(hc2[2], "Rotor ⌀ (mm)", 180, 300, 220, "mm", step=5.0,
                      help="Bigger rotor = more torque arm = less clamp needed.")
    st.session_state["brake_rotor_dia_mm"] = float(_rotor_dia)
    _pedal_force = unum(hc2[3], "Driver pedal force (N)", 100, 1200, 500, "N",
                        step=25.0, help="A strong driver can apply ~600–800 N.")
    st.session_state["brake_driver_pedal_force"] = float(_pedal_force)

    # hydraulic chain
    _A_mc = np.pi * (_mc_dia / 1000.0 / 2) ** 2          # master cyl area m²
    _A_cal = np.pi * (_cal_dia / 1000.0 / 2) ** 2 * _cal_pistons  # total caliper piston area
    _line_force = _pedal_force * _pedal_ratio            # N at master cyl pushrod
    _line_pressure = _line_force / max(_A_mc, 1e-9)      # Pa
    _clamp = _line_pressure * _A_cal                     # N clamp force (one pad pair)
    # effective radius ~ rotor radius minus a pad half-height; approx 0.92·outer R
    _r_eff = (_rotor_dia / 1000.0 / 2) * 0.92
    _T_made = 2 * _clamp * _pad_mu * _r_eff              # ×2 friction faces
    _ratio = _T_made / max(_T_need, 1e-6)

    m = st.columns(4)
    umetric(m[0], "Line pressure", _line_pressure / 1e5, "bar",
            help="Hydraulic pressure at this pedal force. Race systems run 30–80 bar.")
    umetric(m[1], "Clamp force", _clamp, "N")
    umetric(m[2], "Torque made", _T_made, "N·m",
            help="Brake torque this corner can generate at the chosen pedal force.")
    umetric(m[3], "Torque needed", _T_need, "N·m",
            delta=f"{(_ratio-1)*100:+.0f}% margin",
            delta_color=("normal" if _ratio >= 1 else "inverse"))

    # pedal force actually required to hit lock-up
    _pf_req = _pedal_force / max(_ratio, 1e-6)
    _uTq = units_mod.label("N·m")
    _uFc = units_mod.label("N")
    _Tm = units_mod.from_metric(_T_made, "N·m")
    _Tn = units_mod.from_metric(_T_need, "N·m")
    _pfr = units_mod.from_metric(_pf_req, "N")
    _pf = units_mod.from_metric(_pedal_force, "N")
    if _ratio >= 1.0:
        st.success(f"✓ This corner can lock the tyre: it makes {_Tm:.0f} {_uTq}, and "
                   f"only {_pfr:.0f} {_uFc} of pedal force is needed to reach the "
                   f"{_Tn:.0f} {_uTq} lock-up torque (you set {_pf:.0f} {_uFc}). "
                   "Combined with a front-first bias, the car passes the lock-all-four test.")
    else:
        st.error(f"✗ Under-sized: at {_pf:.0f} {_uFc} pedal force this corner only "
                 f"makes {_Tm:.0f} of the {_Tn:.0f} {_uTq} needed to lock. Drop the "
                 "master-cylinder bore, raise the pedal ratio, or fit a bigger rotor/caliper.")

    # bar: torque-made vs needed for this corner at the current driver pedal force
    fbar = go.Figure()
    fbar.add_trace(go.Bar(x=["This corner"], y=[_Tm], name="Torque made",
                          marker_color="#5ad17a"))
    fbar.add_trace(go.Bar(x=["This corner"], y=[_Tn], name="Torque to lock",
                          marker_color="#ff5a52"))
    fbar.update_layout(
        barmode="group", title=f"Brake torque made vs needed ({_axle.lower()})",
        yaxis_title=f"torque ({_uTq})", height=300,
        paper_bgcolor="rgba(0,0,0,0)", plot_bgcolor="rgba(0,0,0,0)",
        font=dict(color="#cdd6df", size=11), margin=dict(l=0, r=0, t=36, b=0),
        legend=dict(bgcolor="rgba(0,0,0,0)"))
    st.plotly_chart(fbar, width='stretch', key="brake_torque")

    if st.button("Declare brake torque/corner in the INTEGRATION ledger",
                 key="brake_declare",
                 help="Writes the lock-up brake torque into the brakes interface so "
                      "the 3D model disc size, heatmap and checks use it."):
        try:
            _axn.engage("brakes", "declare_torque")
        except Exception:
            pass
        try:
            _led_b = interfaces_mod.IntegrationLedger.from_dict(st.session_state.ledger)
            _it = _led_b.get("brakes") or interfaces_mod.SubsystemInterface(name="brakes")
            _it.brake_torque_nm = round(max(_Tf_need, _Tr_need), 0)
            _led_b.set(_it)
            publish_ledger(_led_b.as_dict())
            st.success(f"Declared "
                       f"{units_mod.from_metric(max(_Tf_need,_Tr_need), 'N·m'):.0f} "
                       f"{units_mod.label('N·m')}/corner. The 3D brake "
                       "discs and heatmap now reflect it.")
            try:
                _axn.complete("brakes", "declare_torque")
            except Exception:
                pass
            st.rerun()
        except Exception as _e4:
            st.warning(f"Couldn't declare: {_e4}")
            try:
                _axn.error("brakes", _e4, kind="declare_torque_failed")
            except Exception:
                pass
