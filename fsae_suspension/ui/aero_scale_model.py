# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/aero_scale_model.py — plan a wind-tunnel model and score it, in the Aero tab
# ============================================================================
"""Aero view: scale, Reynolds number, build tolerance and run plan of a wind-tunnel model, and what its measurements say about the
full-size car. The math is in suspension/aero/."""
from __future__ import annotations


def render(app, _aero_area):
    """Draw the view: the reference area in m^2."""
    import streamlit as st
    from suspension.aero import MountAlignment
    from suspension.aero import ScaleSpec
    from suspension.aero import ScaledRunPlan
    from suspension.aero import SimilitudePlan
    from suspension.aero import ToleranceBudget
    from suspension.aero import windtunnel as wt_mod
    unum, publish_export_geometry = app.unum, app.publish_export_geometry

    st.markdown(
        '<p class="hint">Plan a <b>scaled-model wind tunnel run</b> before you test. '
        'Three decisions quietly mortgage every scaled-model correlation: '
        '<b>Reynolds similitude</b> (does the wind tunnel run fast enough to match the '
        'flow regime?), <b>build tolerance</b> (does the machining/print error '
        'swamp the coefficient you are trying to measure?), and <b>mount alignment</b> '
        '(did a weld-tab shift the incidence after you fixed the Dzus holes?). '
        'Fill in your scale decision and the as-built deviations — the plan tells you '
        'whether the coefficient will transfer, and what uncertainty band to carry '
        'into the correlation. All three feed directly into '
        '<code>TunnelProvenance</code> / <code>PhysicalAeroMap</code> so a scaled '
        'coefficient is never silently read as a full-car number.</p>',
        unsafe_allow_html=True)

    with st.expander("1 · Scale decision", expanded=False):
        # ── 1. Geometry ──────────────────────────────────────────────────── #
        _sc_cols = st.columns([1, 1, 1, 1])
        _sc_ratio = _sc_cols[0].number_input(
            "Scale ratio (model/full)", 0.10, 1.0, value=0.4, step=0.05,
            help="0.4 = 40% = 1:2.5 model.  Full-size dimensions are recovered as "
                 "scaled ÷ ratio — the two can never drift apart.")
        _sc_chord = unum(_sc_cols[1], "Scaled chord (mm)", 50.0, 2000.0, 500.0, 'mm', step=10.0, help="Streamwise reference length OF THE MODEL.  Sets the Reynolds number.")
        _sc_height = unum(_sc_cols[2], "Scaled height (mm)", 0.0, 1000.0, 260.0, 'mm', step=5.0, help="Spanwise height of the scaled article (optional — used for blockage "
                 "and frontal area, not similitude).")
        _sc_width = unum(_sc_cols[3], "Scaled width (mm)", 0.0, 1000.0, 250.0, 'mm', step=5.0, help="Depth / width of the scaled article.")

        try:
            _spec = ScaleSpec(
                ratio=_sc_ratio,
                scaled_chord_mm=_sc_chord,
                scaled_height_mm=_sc_height if _sc_height > 0 else None,
                scaled_width_mm=_sc_width if _sc_width > 0 else None,
            )
            _sm_cols = st.columns(3)
            _sm_cols[0].info(f"**Scale:** {_spec.label()}")
            _sm_cols[1].info(f"**Full-size chord:** {_spec.full_chord_mm:.0f} mm")
            if _spec.full_height_mm is not None and _spec.full_width_mm is not None:
                _sm_cols[2].info(
                    f"**Full-size envelope:** {_spec.full_height_mm:.0f} × "
                    f"{_spec.full_width_mm:.0f} mm (H × W)")
            # Publish the REAL full-size wing chord for the DXF exporter: the
            # airfoil section a member extrudes to span, at two typical FSAE
            # thicknesses to mesh both.
            try:
                publish_export_geometry("aerodynamics", {
                    "chord_mm": float(_spec.full_chord_mm),
                    "thickness_fracs": [0.12, 0.16],
                    "source": f"scale model {_spec.label()}",
                })
            except Exception:
                pass
        except ValueError as _sve:
            st.error(f"Scale spec error: {_sve}")
            _spec = None

    if _spec is not None:

        with st.expander("2 · Reynolds similitude", expanded=False):
            # ── 2. Similitude ─────────────────────────────────────────────── #
            _sim_cols = st.columns([1, 1, 1])
            _full_speed_kmh = unum(_sim_cols[0], "Full-size race speed (km/h)", 10.0, 200.0, 60.0, 'km/h', step=5.0, help="The on-track speed you want the scaled run to reproduce. "
                     "FSAE corners are 40–70 km/h; endurance straight ~100+.")
            _tunnel_max_kmh = unum(_sim_cols[1], "Tunnel max speed (km/h)", 10.0, 300.0, 160.0, 'km/h', step=5.0, help="Your tunnel's ceiling. A 40%-scale model at 60 km/h full-size "
                     "needs 150 km/h to match Reynolds — check the tunnel can reach it.")
            _temp_c = unum(_sim_cols[2], "Air temperature (°C)", -10.0, 50.0, 15.0, '°C', step=1.0, help="Shop / tunnel temperature. Kinematic viscosity varies ~5% over "
                     "a typical seasonal range — worth getting right.")

            _sim = SimilitudePlan.match_reynolds(
                _spec,
                full_speed_ms=_full_speed_kmh / 3.6,
                tunnel_max_speed_ms=_tunnel_max_kmh / 3.6,
                temp_c=_temp_c,
            )
            _sim_metric_cols = st.columns(4)
            _sim_metric_cols[0].metric(
                "Full-size Re", f"{_sim.full_reynolds:.2e}",
                help="Reynolds number the full-size part sees at race speed.")
            _sim_metric_cols[1].metric(
                "Matched tunnel speed",
                f"{_sim.matched_speed_ms * 3.6:.0f} km/h",
                help="Speed the tunnel must reach to give the model the same Re.")
            _sim_metric_cols[2].metric(
                "Achieved Re", f"{_sim.achieved_reynolds:.2e}",
                delta=f"{(_sim.reynolds_match_ratio - 1.0) * 100:+.0f}% vs full-size",
                delta_color="normal" if _sim.reachable else "inverse",
                help="Re the model will actually see at the tunnel's achievable speed.")
            _sim_metric_cols[3].metric(
                "Re match", f"{_sim.reynolds_match_ratio * 100:.0f}%",
                help="1.0 = perfect similitude; below ~80% the coefficient may not "
                     "transfer reliably.")
            if _sim.reachable and not _sim.warnings:
                st.success(f"✅ {_sim.verdict}")
            elif _sim.reachable:
                st.warning(f"⚠️ {_sim.verdict}")
            else:
                st.error(f"❌ {_sim.verdict}")


        with st.expander("3 · Build tolerance budget", expanded=False):
            # ── 3. Build tolerance ────────────────────────────────────────── #
            st.markdown(
                '<p class="hint">Enter the <em>as-built</em> deviations from the CAD '
                'for your scaled part. Leave a field at 0 to omit that source. '
                'An <b>unmeasured build has unknown, not zero, uncertainty</b> — the '
                'report says so explicitly.</p>',
                unsafe_allow_html=True)
            _tol_cols = st.columns([1, 1, 1, 1])
            _dev_chord = unum(_tol_cols[0], "Chord deviation (mm)", 0.0, 50.0, 0.0, 'mm', step=0.5, help="Streamwise chord built long or short of nominal. "
                     "~1:1 fractional error on C_l reference.")
            _dev_camber = unum(_tol_cols[1], "Camber / LE deviation (mm)", 0.0, 20.0, 0.0, 'mm', step=0.5, help="Leading-edge or camber-line off the CAD — the big one on a "
                     "moldless / 3-D-printed part. ~3× chord-fraction onto C_l.")
            _dev_span = unum(_tol_cols[2], "Span deviation (mm)", 0.0, 50.0, 0.0, 'mm', step=0.5, help="Span (height) built off-nominal. ~1:1 onto C_l via planform area.")
            _dev_wave = unum(_tol_cols[3], "Surface waviness (mm)", 0.0, 5.0, 0.0, 'mm', step=0.1, help="Print-layer steps / weave print-through. Trips the boundary layer "
                     "and loads heavily onto C_d (~2.5×), little onto C_l.")

            _budget = ToleranceBudget(_spec)
            if _dev_chord > 0:
                _budget.add_chord_deviation_mm(_dev_chord)
            if _dev_camber > 0:
                _budget.add_camber_deviation_mm(_dev_camber)
            if _dev_span > 0 and _sc_height > 0:
                _budget.add_span_deviation_mm(_dev_span, _sc_height)
            if _dev_wave > 0:
                _budget.add_surface_waviness_mm(_dev_wave)
            _tol_report = _budget.report()

            _tol_m = st.columns(2)
            _tol_m[0].metric(
                "C_L uncertainty (build)",
                f"±{_tol_report.cl_uncertainty_frac * 100:.1f}%",
                help="RSS of all entered deviation sources on the lift coefficient.")
            _tol_m[1].metric(
                "C_D uncertainty (build)",
                f"±{_tol_report.cd_uncertainty_frac * 100:.1f}%",
                help="RSS of all entered deviation sources on the drag coefficient.")
            with st.expander("Tolerance breakdown", expanded=False):
                st.code(_tol_report.summary, language=None)


        with st.expander("4 · Mount alignment (the Dzus-weld lesson)", expanded=False):
            # ── 4. Mount alignment ────────────────────────────────────────── #
            st.markdown(
                '<p class="hint">Mounting tabs can move during welding — '
                '<b>do not drill or finalise Dzus holes before welding is complete.</b> '
                'Enter the as-built incidence error and any fore/aft shift; they fold '
                'into the same uncertainty band as the build tolerance above.</p>',
                unsafe_allow_html=True)
            _mnt_cols = st.columns(2)
            _mnt_inc = _mnt_cols[0].number_input(
                "Incidence error (°)", 0.0, 10.0, value=0.0, step=0.25,
                help="As-built pitch / angle-of-attack of the element vs the CAD. "
                     "Even 1° shifts C_l measurably on a high-load FSAE element.")
            _mnt_pos = unum(_mnt_cols[1], "Fore/aft position error (mm)", 0.0, 50.0, 0.0, 'mm', step=1.0, help="How far the element sits forward/aft of its design station.")
            _mount = MountAlignment(
                incidence_error_deg=_mnt_inc,
                position_error_mm=_mnt_pos,
            )
            st.info(_mount.status())


        with st.expander("5 · Scaled run plan & provenance", expanded=False):
            # ── 5. Combined plan & provenance ─────────────────────────────── #
            _plan = ScaledRunPlan(similitude=_sim, tolerance=_budget, mount=_mount)
            _plan_cols = st.columns(3)
            _plan_cols[0].metric(
                "Run speed",
                f"{_sim.achievable_speed_ms * 3.6:.0f} km/h",
                help="Tunnel speed to use for this scaled run.")
            _plan_cols[1].metric(
                "Model Re", f"{_plan.tunnel_reynolds():.2e}",
                help="Reynolds number the model will see — carry this into TunnelProvenance.")
            _plan_cols[2].metric(
                "Combined C_L uncertainty",
                f"±{_plan.combined_cl_uncertainty_frac() * 100:.1f}%",
                help="Build tolerance and mount error combined in quadrature. A CFD "
                     "correlation that lands inside this band has confirmed nothing the "
                     "build didn't already allow.")
            with st.expander("Full run-plan report", expanded=True):
                st.code(_plan.report(), language=None)


        with st.expander("6 · Record wind tunnel results → Physical Aero Map", expanded=False):
            # ── 6. Tunnel provenance & physical aero map ──────────────────── #
            st.markdown(
                '<p class="hint">After the wind tunnel run, log your measured coefficients '
                'here. The run-plan settings above (scale, Reynolds, uncertainty) are '
                'automatically carried into every measurement as <b>provenance</b> — '
                'no copy-pasting needed. The resulting Physical Aero Map feeds straight '
                'into the lap sim.</p>',
                unsafe_allow_html=True)

            # Facility inputs — the few fields the plan doesn't already know
            _prov_cols = st.columns([2, 1, 1])
            _prov_facility = _prov_cols[0].text_input(
                "Tunnel facility name", value="in-house tunnel",
                key="sm_prov_facility",
                help="Name of the wind tunnel used for this run (appears in all "
                     "downstream provenance labels).")
            _prov_ground = _prov_cols[1].selectbox(
                "Tunnel floor type",
                ["moving-belt", "fixed-floor", "suction-fixed"],
                key="sm_prov_ground",
                help="Moving belt is the only ground-effect-true state. "
                     "Fixed floor underpredicts underbody downforce — flagged in provenance.")
            _prov_blk = _prov_cols[2].checkbox(
                "Blockage-corrected", value=True, key="sm_prov_blk",
                help="Were the coefficients corrected for solid + wake blockage? "
                     "Uncorrected coefficients are inflated by the test-section walls.")

            _GS_SM = {"moving-belt": wt_mod.GroundState.MOVING_BELT,
                      "fixed-floor": wt_mod.GroundState.FIXED_FLOOR,
                      "suction-fixed": wt_mod.GroundState.SUCTION_FIXED}

            # Build TunnelProvenance from the plan (no manual copy required)
            _sm_prov = wt_mod.TunnelProvenance(
                facility=_prov_facility or "tunnel",
                ground_state=_GS_SM[_prov_ground],
                model_scale=_plan.model_scale(),
                blockage_corrected=bool(_prov_blk),
                reynolds=_plan.tunnel_reynolds(),
                reference_area_m2=float(_aero_area),
                reference_length_m=float(_sc_chord) / 1000.0,
                notes=_plan.provenance(),
            )
            st.info(f"**Provenance status:** {_sm_prov.status()}")

            # Wheelbase for ride-height → attitude conversion
            _prov_wb_cols = st.columns([1, 1, 2])
            _sm_wb = unum(_prov_wb_cols[0], "Wheelbase (mm)", 1000.0, 2000.0, 1550.0, 'mm', step=10.0, key="sm_prov_wb", help="Distance between front and rear ride-height reference planes.")
            _sm_ref_len = unum(_prov_wb_cols[1], "Reference length (mm)", 100.0, 2000.0, float(_sc_chord), 'mm', step=10.0, key="sm_prov_reflen", help="Streamwise reference length for coefficient normalisation — "
                     "defaults to the scaled chord above.")

            # Measured points: upload CSV or enter manually
            st.markdown("**Add measured points**")
            _input_mode = st.radio(
                "How do you want to enter results?",
                ["Upload CSV", "Enter manually"],
                horizontal=True, key="sm_input_mode")

            _phys_map = wt_mod.PhysicalAeroMap(
                _sm_prov,
                reference_area_m2=float(_aero_area),
                reference_length_m=float(_sm_ref_len) / 1000.0,
                wheelbase_mm=float(_sm_wb),
            )

            if _input_mode == "Upload CSV":
                st.markdown(
                    '<p class="hint">One row per ride-height point. '
                    'Required columns: <code>front_mm, rear_mm, speed_ms, c_lift, c_drag</code>. '
                    'Optional: <code>aero_balance_front</code>. '
                    'Sign convention: <b>c_lift negative = downforce</b>.</p>',
                    unsafe_allow_html=True)
                _sm_csv = st.file_uploader(
                    "Physical aero-map CSV", type=["csv"], key="sm_phys_csv")
                if _sm_csv is not None:
                    try:
                        import csv as _csv2, io as _io3
                        _raw2 = _sm_csv.getvalue().decode("utf-8", errors="replace")
                        _rdr2 = _csv2.DictReader(_io3.StringIO(_raw2))
                        _n_rows2 = 0
                        for _row2 in _rdr2:
                            def _f2(k, d=None):
                                v = (_row2.get(k) or "").strip()
                                return float(v) if v not in ("", None) else d
                            _bal2 = _f2("aero_balance_front", None)
                            _rh2 = wt_mod.RideHeights(
                                front_mm=_f2("front_mm", 30.0),
                                rear_mm=_f2("rear_mm", 30.0),
                                speed_ms=_f2("speed_ms", 20.0),
                                wheelbase_mm=float(_sm_wb))
                            _phys_map.add_measurement(
                                _rh2,
                                c_lift=_f2("c_lift"),
                                c_drag=_f2("c_drag"),
                                aero_balance_front=_bal2)
                            _n_rows2 += 1
                        st.success(
                            f"✅ Loaded {len(_phys_map)} measurement(s) from {_n_rows2} row(s).")
                    except Exception as _e_csv:
                        st.error(f"Couldn't parse CSV: {_e_csv}")

            else:  # Manual entry
                st.markdown(
                    '<p class="hint">Enter one measurement point at a time. '
                    'Sign convention: <b>c_lift negative = downforce</b>.</p>',
                    unsafe_allow_html=True)
                _man_cols = st.columns([1, 1, 1, 1, 1, 1])
                _man_front = unum(_man_cols[0], "Front RH (mm)", 10.0, 150.0, 30.0, 'mm', step=2.5, key="sm_man_front")
                _man_rear = unum(_man_cols[1], "Rear RH (mm)", 10.0, 150.0, 30.0, 'mm', step=2.5, key="sm_man_rear")
                _man_speed = unum(_man_cols[2], "Speed (m/s)", 5.0, 100.0, float(round(_sim.achievable_speed_ms, 1)), 'm/s', step=1.0, key="sm_man_speed", help="Defaults to the planned tunnel speed from section 2.")
                _man_cl = _man_cols[3].number_input(
                    "C_lift (−ve = downforce)", -5.0, 5.0, value=-1.0, step=0.05,
                    key="sm_man_cl")
                _man_cd = _man_cols[4].number_input(
                    "C_drag", 0.0, 5.0, value=0.3, step=0.01,
                    key="sm_man_cd")
                _man_bal = _man_cols[5].number_input(
                    "Aero balance (0–1, opt.)", 0.0, 1.0, value=0.45, step=0.01,
                    key="sm_man_bal",
                    help="Front aero balance fraction. Leave at 0 to omit.")

                if st.button("➕ Add this point", key="sm_man_add"):
                    _rh_man = wt_mod.RideHeights(
                        front_mm=float(_man_front),
                        rear_mm=float(_man_rear),
                        speed_ms=float(_man_speed),
                        wheelbase_mm=float(_sm_wb))
                    _bal_val = float(_man_bal) if _man_bal > 0 else None
                    if "sm_manual_points" not in st.session_state:
                        st.session_state["sm_manual_points"] = []
                    st.session_state["sm_manual_points"].append({
                        "front_mm": float(_man_front),
                        "rear_mm": float(_man_rear),
                        "speed_ms": float(_man_speed),
                        "c_lift": float(_man_cl),
                        "c_drag": float(_man_cd),
                        "aero_balance_front": _bal_val,
                    })
                    st.rerun()

                # Replay stored manual points into the map
                for _mp in st.session_state.get("sm_manual_points", []):
                    _rh_mp = wt_mod.RideHeights(
                        front_mm=_mp["front_mm"], rear_mm=_mp["rear_mm"],
                        speed_ms=_mp["speed_ms"], wheelbase_mm=float(_sm_wb))
                    _phys_map.add_measurement(
                        _rh_mp, c_lift=_mp["c_lift"], c_drag=_mp["c_drag"],
                        aero_balance_front=_mp["aero_balance_front"])

                if st.session_state.get("sm_manual_points"):
                    _pts_display = [
                        {k: (f"{v:.3f}" if isinstance(v, float) and v is not None else v)
                         for k, v in p.items()}
                        for p in st.session_state["sm_manual_points"]]
                    st.dataframe(_pts_display, use_container_width=True)
                    if st.button("🗑 Clear all manual points", key="sm_man_clear"):
                        st.session_state["sm_manual_points"] = []
                        st.rerun()

            # Show summary of whatever map we have
            if len(_phys_map) > 0:
                st.success(
                    f"**Physical Aero Map ready** — {len(_phys_map)} point(s) · "
                    f"scale {_plan.model_scale():.0%} · Re={_plan.tunnel_reynolds():.2e} · "
                    f"combined C_L uncertainty ±{_plan.combined_cl_uncertainty_frac()*100:.1f}%")

                # Summary table of measured points
                with st.expander("Measured points", expanded=True):
                    _rows = []
                    for _pt in _phys_map.measured_points():
                        from suspension.aero.windtunnel import attitude_to_ride_heights
                        _rh_out = attitude_to_ride_heights(_pt.attitude, float(_sm_wb))
                        _rows.append({
                            "Front (mm)": f"{_rh_out.front_mm:.1f}",
                            "Rear (mm)": f"{_rh_out.rear_mm:.1f}",
                            "Speed (m/s)": f"{_rh_out.speed_ms:.1f}",
                            "C_lift": f"{_pt.c_lift:.4f}",
                            "C_drag": f"{_pt.c_drag:.4f}",
                            "Aero bal.": (
                                f"{_pt.aero_balance_front:.3f}"
                                if _pt.aero_balance_front is not None else "—"),
                        })
                    st.dataframe(_rows, use_container_width=True)

                # Store in session state so other tabs (e.g. Validation) can use it
                st.session_state["sm_physical_aero_map"] = _phys_map
                st.markdown(
                    '<p class="hint">This Physical Aero Map is now available in the '
                    '<b>Validation → Wind tunnel (CFD calibration)</b> tab for '
                    'correlation against your CFD runs.</p>',
                    unsafe_allow_html=True)
            else:
                st.info("Add measured points above to build the Physical Aero Map.")
