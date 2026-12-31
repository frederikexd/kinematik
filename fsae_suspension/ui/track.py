# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/track.py — the Track Testing tab: lap time, g-g-V and transient, one at a time
# ============================================================================
"""The Track Testing tab: the powertrain and aero numbers once, then lap time (ui/laptime.py), the g-g-V diagram (ui/ggv.py) or a
transient run (ui/transient.py)."""
from __future__ import annotations


def render(app, hp_dict, kin, live_tire, rear_kin, veh):
    """Draw the tab. Power in kW, force in N, areas in m^2. `kin` and `rear_kin` are the suspension solutions, `veh` the vehicle
    model, `live_tire` the tire model from the Tire tab or None."""
    import streamlit as st
    from suspension import ggv as ggv_mod
    from suspension import laptime as lap_mod
    from suspension import tiremodel as tire_mod
    from ui import ggv as ggv_ui
    from ui import transient as transient_ui
    render_car_basics, unum = app.render_car_basics, app.unum

    render_car_basics("track")
    st.markdown(
        '<div class="brand"><span class="mark">Track testing</span>'
        '<span class="sub">Lap time · GGV envelope · transient · EV round-trip</span>'
        '</div>', unsafe_allow_html=True)

    # ---- SHARED Powertrain & aero — feeds BOTH the Lap Time and GGV sims ---- #
    with st.expander("⚙️ Powertrain & aero (shared — feeds lap time & GGV; "
                     "defaults are sensible FSAE-EV values)", expanded=False):
        pc = st.columns(4)
        pw = pc[0].number_input("Peak power", 10.0, 200.0, value=80.0, step=5.0,
                                key="tt_pw")
        tract = pc[1].number_input("Traction cap", 500.0, 6000.0, value=2600.0,
                                   step=100.0, key="tt_tract")
        cda = unum(pc[2], "Drag CdA (m²)", 0.0, 3.0, 1.10, 'm²', step=0.05, key="tt_cda")
        cla = unum(pc[3], "Downforce ClA (m²)", 0.0, 6.0, 2.60, 'm²', step=0.1, key="tt_cla")
        pc2 = st.columns(4)
        drive = pc2[0].selectbox("Drive", ["rwd", "awd"], index=0, key="tt_drive")
        brake_g = pc2[1].number_input("Brake cap (g)", 0.5, 3.0, value=1.8,
                                      step=0.1, key="tt_brake")
        crr = pc2[2].number_input("Rolling res. crr", 0.005, 0.05, value=0.018,
                                  step=0.002, format="%.3f", key="tt_crr")
        eff = pc2[3].number_input("Drivetrain eff.", 0.5, 1.0, value=0.90,
                                  step=0.01, key="tt_eff")

        # --- Motor map (used by the Lap Time sim) --------------------------- #
        st.markdown("**Motor map** (lap time) — replace the flat power cap with a "
                    "real torque/speed curve. The flat cap is the cruder model; the "
                    "map is strictly better when you have the numbers.")
        use_map = st.checkbox("Use a motor torque/speed map", value=False,
                              key="tt_usemap",
                              help="Enter your motor's peak torque, peak power and "
                                   "redline (from the datasheet). Builds a "
                                   "representative torque-plateau + constant-power "
                                   "curve — clearly flagged as representative, not a "
                                   "measured dyno pull.")
        _motor_map = None
        if use_map:
            mpc = st.columns(3)
            mt = unum(mpc[0], "Peak torque (N·m)", 20.0, 600.0, 230.0, "N·m",
                      step=10.0)
            mp = unum(mpc[1], "Peak power (kW)", 10.0, 200.0, 80.0, "kW", step=5.0)
            mr_in = mpc[2].number_input("Redline (rpm)", 3000.0, 30000.0,
                                        value=6000.0, step=500.0, key="tt_redline")
            mpc2 = st.columns(2)
            fd = mpc2[0].number_input("Final drive ratio", 1.0, 10.0, value=3.5,
                                      step=0.1, key="tt_fd")
            wr_ = unum(mpc2[1], "Loaded wheel radius (m)", 0.15, 0.30, 0.20, "m",
                       step=0.005, fmt="%.3f")
            _motor_map = lap_mod.MotorMap.from_peak(mt, mp, mr_in, final_drive=fd,
                                                    wheel_radius_m=wr_)
            st.caption(f"Motor map source: {_motor_map.source} (from datasheet "
                       "peaks; for a measured curve construct MotorMap(rpm, "
                       "torque_nm) in code).")

        # --- Combined-slip tire (used by the GGV envelope) ------------------ #
        st.markdown("**Combined-slip coupling** (GGV) — how lateral and "
                    "longitudinal grip trade against each other (corner "
                    "entry/exit). The symmetric friction circle is the honest "
                    "default; calibrate the exponents and the longitudinal/lateral "
                    "mu ratio once you have drive/brake TTC data.")
        use_comb = st.checkbox("Use a combined-slip tire (friction ellipse)",
                               value=False, key="tt_usecomb")
        _comb_tire = None
        if use_comb:
            cc = st.columns(3)
            mxr = cc[0].number_input("μx / μy ratio", 0.8, 1.4, value=1.05,
                                     step=0.05, key="tt_mxr",
                                     help="Peak longitudinal grip / peak lateral "
                                          "grip. >1 is typical (tires put down more "
                                          "Fx than Fy).")
            kx = cc[1].number_input("ellipse exp. kx", 1.5, 3.0, value=2.0,
                                    step=0.1, key="tt_kx")
            ky = cc[2].number_input("ellipse exp. ky", 1.5, 3.0, value=2.0,
                                    step=0.1, key="tt_ky")
            is_cal = st.checkbox("These exponents are fitted to my Fx TTC data",
                                 value=False, key="tt_iscal")
            _comb_tire = tire_mod.CombinedSlipTire(
                lateral=tire_mod.PacejkaLateral(
                    coeffs=dict(st.session_state.tire_coeffs),
                    FNOMIN=st.session_state.tire_fnomin),
                mu_x_ratio=mxr, ell_kx=kx, ell_ky=ky, is_calibrated=is_cal)
            st.caption("Status: " + _comb_tire.status())

    # Build the two powertrain objects both sims need from the shared inputs:
    #   _pt      → Lap Time sim   (carries the optional motor map)
    #   _gp      → GGV envelope   (via a Powertrain carrying the combined-slip tire)
    _pt = lap_mod.Powertrain(power_kw=pw, max_tractive_n=tract, drivetrain_eff=eff,
                             cda=cda, cla=cla, crr=crr, drive=drive,
                             brake_g_cap=brake_g, motor_map=_motor_map)
    _pt_ggv = lap_mod.Powertrain(power_kw=pw, max_tractive_n=tract,
                                 drivetrain_eff=eff, cda=cda, cla=cla, crr=crr,
                                 drive=drive, brake_g_cap=brake_g,
                                 combined_tire=_comb_tire)
    _gp = ggv_mod.GGVParams.from_powertrain(_pt_ggv)

    # Each section below contains its OWN inner expanders (electrical check, GGV
    # sweeps, solver warnings…), and Streamlit forbids an expander inside an
    # expander. So instead of wrapping each section in st.expander (which would
    # error), we give the tab a section switch: pick a section and it renders on
    # its own, one at a time — the same "one window open" behaviour, nesting-safe.
    _tt_section = st.radio(
        "Section", ["🏁 Lap time", "🟢 GGV diagram", "〰️ Transient"],
        horizontal=True, key="tt_section",
        help="Powertrain & aero above is shared across Lap time and GGV. Pick a "
             "section to open it; the others stay collapsed.")

    if _tt_section.startswith("🏁"):
        try:
            from ui import laptime as _laptime_ui
            _laptime_ui.render(app, _pt, kin, rear_kin, veh, live_tire)
        except Exception as _lt_e:
            st.error(f"Lap time section unavailable: {_lt_e}")
    elif _tt_section.startswith("🟢"):
        try:
            ggv_ui.render(app, hp_dict, veh, _gp, _pt_ggv, pw, tract, eff, cda, cla, crr, drive, brake_g)
        except Exception as _ggv_e:
            st.error(f"GGV section unavailable: {_ggv_e}")
    else:
        try:
            transient_ui.render(app, veh)
        except Exception as _tr_e:
            st.error(f"Transient section unavailable: {_tr_e}")
