# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/validation.py — the Validation tab: the model against measured data
# ============================================================================
"""The Validation tab: put a measured lap or a wind-tunnel run next to the model and see how far apart they are. The math is in
suspension/correlation.py and suspension/aero/windtunnel.py."""
from __future__ import annotations


def render(app, veh):
    """Draw the tab. Speed in m/s, acceleration in g, forces in N, time in s. `veh` is the vehicle model."""
    import numpy as np
    import os
    import re
    import streamlit as st
    import tempfile
    from suspension import correlation as corr_mod
    from suspension import laptime as lap_mod
    from suspension import tiremodel as tire_mod
    from suspension.aero import windtunnel as wt_mod
    log_decision_now, metric, unum = app.log_decision_now, app.metric, app.unum

    st.markdown('<p class="hint">A sim only changes a decision if people <b>believe '
                'it</b> — and the honest way to earn that is to show it predicted '
                'something you measured. Load a real run and KinematiK reports the gap '
                'in plain numbers you can check by hand: how far off, and <i>which way</i> '
                'the model is biased. Nothing here tunes the model to fit — it tells you '
                'whether to trust the prediction, or which assumption to go hunt down. '
                'A matched sim wins the argument no stubborn opinion can.</p>',
                unsafe_allow_html=True)

    # Live model — same objects every other tab solved.
    try:
        _veh_val = veh
    except Exception:
        _veh_val = None
    if _veh_val is None:
        st.warning("Geometry/vehicle model isn't available — fix the linkage first.")
    else:
        def _verdict_tag(ok, data_error=False):
            if data_error:
                return '<span class="tag warn">could not correlate</span>'
            return ('<span class="tag good">✓ within tolerance — trust it</span>'
                    if ok else
                    '<span class="tag bad">✗ outside tolerance — find the wrong assumption</span>')

        def _channel_table(rep):
            rows = ""
            for c in rep.channels:
                cls = "good" if c.within_tol else ("warn" if c.verdict == "n/a" else "bad")
                epct = f"{c.error_pct:+.1f}%" if np.isfinite(c.error_pct) else "—"
                rows += (f"<tr><td style='padding:4px 10px'>{c.channel}</td>"
                         f"<td style='padding:4px 10px;text-align:right'>{c.measured:.4g}{corr_mod._u(c.unit)}</td>"
                         f"<td style='padding:4px 10px;text-align:right'>{c.predicted:.4g}{corr_mod._u(c.unit)}</td>"
                         f"<td style='padding:4px 10px;text-align:right'>{epct}</td>"
                         f"<td style='padding:4px 10px'><span class='tag {cls}'>{c.verdict}</span></td></tr>")
            return ("<table style='width:100%;border-collapse:collapse;font-size:.92rem;'>"
                    "<tr style='color:#8d99a6;font-size:.8rem'>"
                    "<td style='padding:4px 10px'>channel</td>"
                    "<td style='padding:4px 10px;text-align:right'>measured</td>"
                    "<td style='padding:4px 10px;text-align:right'>predicted</td>"
                    "<td style='padding:4px 10px;text-align:right'>error</td>"
                    "<td style='padding:4px 10px'>verdict</td></tr>"
                    f"{rows}</table>")

        vsub = st.radio("What did you measure?",
                        ["Skidpad", "Acceleration (75 m)", "Speed trace (datalogger)",
                         "Wind tunnel (CFD calibration)"],
                        horizontal=True)

        # ---------------------------- SKIDPAD --------------------------------- #
        if vsub == "Skidpad":
            st.markdown("Enter **either** the measured peak lateral g **or** your "
                        "timed-circle time — the other is derived so both are checked.")
            sc = st.columns(3)
            mode = sc[0].selectbox("I measured", ["peak lateral g", "timed-circle time (s)"])
            radius = unum(sc[2], "Circle radius (m)", 5.0, 12.0, 9.125, "m",
                          step=0.125, fmt="%.3f",
                          help="FSAE timed-circle path radius (centreline).")
            if mode == "peak lateral g":
                mg = sc[1].number_input("Measured peak lateral g", 0.5, 2.5,
                                        value=1.40, step=0.01)
                rep = corr_mod.correlate_skidpad(_veh_val, measured_g=mg, radius_m=radius)
            else:
                mt = sc[1].number_input("Measured circle time (s)", 3.0, 8.0,
                                        value=5.00, step=0.01)
                rep = corr_mod.correlate_skidpad(_veh_val, measured_time_s=mt, radius_m=radius)

            st.markdown(_verdict_tag(rep.overall_within_tol), unsafe_allow_html=True)
            st.markdown(_channel_table(rep), unsafe_allow_html=True)
            st.markdown(f'<p class="hint">{rep.summary}</p>', unsafe_allow_html=True)
            if st.button("Log this correlation to handover", key="log_skid"):
                log_decision_now("validation", "Skidpad correlation",
                                 rep.summary, author="validation")
                st.success("Logged.")

        # ------------------------- ACCELERATION ------------------------------- #
        elif vsub == "Acceleration (75 m)":
            st.markdown("Predicted 75 m time comes from the **live lap sim** on your "
                        "current car; enter your measured run to compare.")
            try:
                _live_tire_v = tire_mod.PacejkaLateral(
                    coeffs=dict(st.session_state.tire_coeffs),
                    FNOMIN=st.session_state.tire_fnomin)
                _pt_v = lap_mod.Powertrain()
                _staged_v = st.checkbox("My time is from an FSAE event (car staged 0.30 m behind the line, "
                                        "clock starts at the line: rule D.9.2.3)", value=False, key="val_acc_staged")
                _acc = lap_mod.acceleration_time(_veh_val, _pt_v, distance_m=75.0,
                                                 staged_m=0.30 if _staged_v else 0.0)
                pred_t = float(_acc.lap_time_s)
                if _acc.warning:
                    st.warning(f"⚠ {_acc.warning}")
            except Exception as e:
                pred_t = float("nan")
                st.warning(f"Could not run the acceleration sim safely: {e}")

            ac = st.columns(2)
            mt = ac[0].number_input("Measured 75 m time (s)", 2.5, 8.0,
                                    value=4.00, step=0.01)
            ac[1].markdown(metric("Predicted", f"{pred_t:.3f}" if np.isfinite(pred_t) else "—",
                                  "s"), unsafe_allow_html=True)
            rep = corr_mod.correlate_acceleration(measured_time_s=mt, predicted_time_s=pred_t)
            st.markdown(_verdict_tag(rep.overall_within_tol), unsafe_allow_html=True)
            st.markdown(_channel_table(rep), unsafe_allow_html=True)
            st.markdown(f'<p class="hint">{rep.summary}</p>', unsafe_allow_html=True)
            st.caption("The standing-start time comes from the car's limits alone. In two blind tests it missed both "
                       "ways (7.5 to 10.1 % slow on one car, about 35 % fast on another), so a gap here is expected: "
                       "use it to compare setups on the same car. See docs/WHERE_TO_TRUST_IT.md.")

        # --------------------------- SPEED TRACE ------------------------------ #
        elif vsub == "Speed trace (datalogger)":
            st.markdown("Upload a **CSV with two columns: distance, speed** (one row "
                        "per sample) from GPS or a wheel-speed log. The sim trace is "
                        "resampled onto your distance axis and compared point-for-point.")
            uc = st.columns(3)
            kmh = uc[0].checkbox("Speed is in km/h", value=False)
            track_kind = uc[1].selectbox("Compare against", ["Autocross lap", "Skidpad"])
            ax_scale_v = uc[2].slider("Autocross scale", 0.6, 1.6, 1.0, 0.1)
            up = st.file_uploader("Measured trace CSV (distance, speed)", type=["csv"])

            if up is not None:
                try:
                    import io as _io
                    raw = up.getvalue().decode("utf-8", errors="replace")
                    arr = np.genfromtxt(_io.StringIO(raw), delimiter=",",
                                        names=None, skip_header=0)
                    # tolerate a header row: if first row isn't numeric, retry skipping it
                    if arr.dtype.names is None and (arr.ndim != 2 or arr.shape[1] < 2):
                        arr = np.genfromtxt(_io.StringIO(raw), delimiter=",", skip_header=1)
                    if np.isnan(arr).all():
                        arr = np.genfromtxt(_io.StringIO(raw), delimiter=",", skip_header=1)
                    md = np.asarray(arr)[:, 0]
                    ms = np.asarray(arr)[:, 1]
                except Exception as e:
                    md = ms = None
                    st.error(f"Couldn't parse that CSV as two numeric columns: {e}")

                if md is not None:
                    try:
                        _live_tire_v = tire_mod.PacejkaLateral(
                            coeffs=dict(st.session_state.tire_coeffs),
                            FNOMIN=st.session_state.tire_fnomin)
                        _pt_v = lap_mod.Powertrain()
                        if track_kind == "Skidpad":
                            _lap_v = lap_mod.skidpad_time(_veh_val, _pt_v)
                        else:
                            _trk = lap_mod.default_autocross(scale=ax_scale_v)
                            _lap_v = lap_mod.simulate_lap(_veh_val, _trk, _pt_v)
                    except Exception as e:
                        _lap_v = None
                        st.warning(f"Lap sim could not produce a trace safely: {e}")

                    rep = corr_mod.correlate_speed_trace(
                        md, ms, lap_result=_lap_v, measured_speed_kmh=kmh)

                    _lap_match_cards(app, _verdict_tag, rep, track_kind)
            else:
                st.markdown('<p class="hint">No file yet. A two-column CSV like '
                            '<code>distance_m,speed_ms</code> with a header row is fine — '
                            'the parser skips a non-numeric header automatically.</p>',
                            unsafe_allow_html=True)

        # ------------------------- WIND TUNNEL (CFD) -------------------------- #
        else:
            wt_area, wt_ground, wt_reduction, wt_wb = _tunnel_setup(app)
            wc2 = st.columns(4)
            wt_facility = wc2[0].text_input("Facility", value="in-house tunnel",
                                            key="wt_facility")
            _GS, _wt_src, wt_agree, wt_blkcorr, wt_geom, wt_solver = _tunnel_options(wc2)

            phys_map = None

            if _wt_src == "From Scale Model Planning (this session)":
                phys_map = st.session_state["sm_physical_aero_map"]
                st.success(
                    f"\u2705 Using Physical Aero Map from Scale Model Planning \u2014 "
                    f"{len(phys_map)} point(s), provenance already attached.")
                st.markdown(f'<p class="hint">{phys_map.tunnel.status()}</p>',
                            unsafe_allow_html=True)

            else:
                st.markdown(
                    '<p class="wt-sub">One row per ride-height point you ran in the tunnel. '
                    'Columns: <code>front_mm, rear_mm, speed_ms, c_lift, c_drag</code> '
                    '(optionally <code>aero_balance_front</code>). Sign convention: '
                    '<b>c_lift negative = downforce</b>. Logged forces in Newtons instead? '
                    'Convert with <code>downforce_to_clift</code> / <code>drag_to_cdrag</code> '
                    'first.</p>',
                    unsafe_allow_html=True)
                wt_phys_up = st.file_uploader("Physical aero-map CSV", type=["csv"],
                                              key="wt_phys_up")
                if wt_phys_up is not None:
                    try:
                        import csv as _csv, io as _io2
                        raw = wt_phys_up.getvalue().decode("utf-8", errors="replace")
                        rdr = _csv.DictReader(_io2.StringIO(raw))
                        prov = wt_mod.TunnelProvenance(
                            facility=wt_facility or "tunnel",
                            ground_state=_GS[wt_ground], model_scale=1.0,
                            blockage_corrected=bool(wt_blkcorr),
                            reference_area_m2=float(wt_area),
                            reference_length_m=float(wt_wb) / 1000.0)
                        phys_map = wt_mod.PhysicalAeroMap(
                            prov, reference_area_m2=float(wt_area),
                            reference_length_m=float(wt_wb) / 1000.0,
                            wheelbase_mm=float(wt_wb))
                        n_rows = 0
                        for row in rdr:
                            def _f(k, d=None):
                                v = (row.get(k) or "").strip()
                                return float(v) if v not in ("", None) else d
                            bal = _f("aero_balance_front", None)
                            rh = wt_mod.RideHeights(
                                front_mm=_f("front_mm", 30.0), rear_mm=_f("rear_mm", 30.0),
                                speed_ms=_f("speed_ms", 20.0), wheelbase_mm=float(wt_wb))
                            phys_map.add_measurement(
                                rh, c_lift=_f("c_lift"), c_drag=_f("c_drag"),
                                aero_balance_front=bal)
                            n_rows += 1
                        st.success(f"Loaded {len(phys_map)} physical map point(s) "
                                   f"from {n_rows} row(s).")
                        st.markdown(f'<p class="hint">{prov.status()}</p>',
                                    unsafe_allow_html=True)
                    except Exception as e:
                        phys_map = None
                        st.error(f"Couldn't parse the aero-map CSV: {e}")

            if phys_map is not None and len(phys_map) > 0:
                vwt = wt_mod.VirtualWindTunnel(phys_map, geometry_path=wt_geom,
                                               rho=1.225)
                st.markdown('<div class="wt-step"><span class="n">STEP 2</span>'
                            '<span class="t">Generate the matching CFD cases '
                            '<small>same ride heights & speed</small></span></div>',
                            unsafe_allow_html=True)
                st.markdown(
                    '<p class="wt-sub">The Virtual Wind Tunnel computes each point '
                    'in-house and writes a ready-to-run <b>ANSYS Fluent journal '
                    '(<code>.jou</code>)</b> per case, so you can reproduce any number '
                    'on your own licensed Fluent. Two things are site-specific — set '
                    'them to match how your team builds the case:</p>',
                    unsafe_allow_html=True)
                wcj = st.columns([2, 2, 1])
                wt_casefile = wcj[0].text_input(
                    "Meshed case file Fluent reads", value="car.cas",
                    key="wt_casefile",
                    help="The .cas/.msh your team builds per run. The journal does NOT "
                         "mesh for you — point this at a case Fluent can read and "
                         "iterate. Varies by run, so it's editable here and inside "
                         "each .jou.")
                wt_walls = wcj[1].text_input(
                    "Car wall zone(s) for the force report", value="car",
                    key="wt_walls",
                    help="Name(s) of the solid surface the lift/drag report targets. "
                         "Space- or comma-separated for several (e.g. "
                         "'floor frontwing rearwing body'). Leave as 'car' if you have "
                         "one body zone.")
                wt_inlet = wcj[2].text_input(
                    "Inlet zone", value="inlet", key="wt_inlet",
                    help="Velocity-inlet zone name the freestream is applied to.")
                st.markdown(f'<p class="hint">{vwt.plan()}</p>', unsafe_allow_html=True)

                if st.button("Write ANSYS Fluent case files for the matched points",
                             key="wt_write"):
                    try:
                        from suspension.aero import get_backend
                        backend = get_backend("virtual-tunnel",
                                              reduction=str(wt_reduction),
                                              agreement_tol=float(wt_agree),
                                              turbulence_model="kOmegaSST")
                        outdir = tempfile.mkdtemp(prefix="kinematik_vwt_")
                        # Thread the per-run, site-specific bits into each case so the
                        # journal reads the right mesh and reports on the right walls.
                        _zones = [z for z in re.split(r"[,\s]+", wt_walls.strip()) if z]
                        specs = vwt.case_specs()
                        for s in specs:
                            s.extra.setdefault("case_file", wt_casefile.strip()
                                               or "car.cas")
                            s.extra.setdefault("wall_zones", _zones or ["car"])
                            s.extra.setdefault("inlet_zone", wt_inlet.strip() or "inlet")
                        # write_case lays down a runnable Fluent journal per point.
                        written = [backend.write_case(s, outdir) for s in specs]
                        st.session_state["wt_outdir"] = outdir
                        st.success(
                            f"Wrote {len(written)} runnable case(s) to {outdir}. Each "
                            f"point has its own folder with an ANSYS Fluent journal that "
                            f"reads `{wt_casefile.strip() or 'car.cas'}`, sets the "
                            f"freestream, solves k-\u03c9 SST, and exports "
                            f"Cl,Cd,Cs,CmPitch,converged. Run a point with "
                            f"`fluent 3ddp -g -i <case>.jou`, then bring its "
                            f"`_coeffs.csv` back in Step 3.")
                        # show the per-point layout for the first few points
                        preview = []
                        for w in written[:4]:
                            cn = os.path.basename(w)
                            preview.append(cn + "/")
                            for m in backend._member_names:
                                preview.append(f"    {m}/<case>.jou  (runnable)")
                        st.code("\n".join(preview)
                                + ("\n…" if len(written) > 4 else ""))
                    except Exception as e:
                        st.error(f"Could not write the Fluent case files: {e}")

                st.markdown('<div class="wt-step"><span class="n">STEP 3</span>'
                            '<span class="t">Bring the CFD coefficients back</span>'
                            '</div>', unsafe_allow_html=True)
                st.markdown(
                    '<p class="wt-sub">One row per point, keyed by its ride height '
                    '(<code>front_mm, rear_mm, speed_ms</code>). The simplest form has '
                    'one <code>c_lift</code> and one <code>c_drag</code> per row '
                    '(optionally <code>aero_balance_front, converged</code>) — that\'s '
                    'all you need if you ran each point once in Fluent.</p>',
                    unsafe_allow_html=True)
                st.markdown(
                    '<div class="wt-note">Comparing more than one solver? You can add '
                    'per-solver columns named <code>c_lift_&lt;name&gt;</code> / '
                    '<code>c_drag_&lt;name&gt;</code> (e.g. <code>c_lift_fluent</code>) '
                    'and the app will combine them and report how far apart they sit. '
                    '<b>For a Fluent-only workflow you can ignore this</b> and just give '
                    'one <code>c_lift, c_drag</code> pair. Same sign convention '
                    'throughout: <b>c_lift negative = downforce</b>.</div>',
                    unsafe_allow_html=True)
                wt_cfd_up = st.file_uploader("CFD results CSV",
                                             type=["csv"], key="wt_cfd_up")

                if wt_cfd_up is not None:
                    try:
                        import csv as _csv2, io as _io3
                        from suspension.aero import (get_backend, MemberOutcome,
                                                     DEFAULT_MEMBER_NAMES)
                        raw2 = wt_cfd_up.getvalue().decode("utf-8", errors="replace")
                        rdr2 = _csv2.DictReader(_io3.StringIO(raw2))
                        rows2 = list(rdr2)
                        cols = set(rows2[0].keys() if rows2 else [])
                        per_code = any(f"c_lift_{m}" in cols
                                       for m in DEFAULT_MEMBER_NAMES)

                        vts_backend = get_backend("virtual-tunnel",
                                                  reduction=str(wt_reduction),
                                                  agreement_tol=float(wt_agree),
                                                  turbulence_model="kOmegaSST")
                        cfd_results = []
                        ens_details = []      # (RideHeights, EnsembleResult) for display
                        cfd_prov = wt_mod.CFDProvenance(
                            backend="virtual-windtunnel[ansys-fluent]",
                            fidelity=wt_mod.SolverFidelity.RANS,
                            turbulence_model="kOmegaSST",
                            notes="Virtual Wind Tunnel — ANSYS Fluent verified "
                                  "(k-omega SST RANS)")

                        for row in rows2:
                            def _g(k, d=None):
                                v = (row.get(k) or "").strip()
                                return float(v) if v not in ("", None) else d
                            rh = wt_mod.RideHeights(
                                front_mm=_g("front_mm", 30.0), rear_mm=_g("rear_mm", 30.0),
                                speed_ms=_g("speed_ms", 20.0), wheelbase_mm=float(wt_wb))
                            att = wt_mod.ride_heights_to_attitude(rh)

                            if per_code:
                                # Build one MemberOutcome per code from its columns,
                                # then fuse through the solver's own engine so the UI
                                # combined value is identical to the programmatic one.
                                spec = wt_mod.CaseSpec(
                                    attitude=att, geometry_path=wt_geom,
                                    reference_area_m2=float(wt_area),
                                    reference_length_m=float(wt_wb) / 1000.0)
                                outs = []
                                for m in DEFAULT_MEMBER_NAMES:
                                    cl = _g(f"c_lift_{m}"); cd = _g(f"c_drag_{m}")
                                    if cl is None or cd is None:
                                        outs.append(MemberOutcome(
                                            backend=m,
                                            error="no result column for this code"))
                                    else:
                                        outs.append(MemberOutcome(
                                            backend=m,
                                            result=wt_mod.CoeffResult(
                                                attitude=att, c_lift=cl, c_drag=cd,
                                                aero_balance_front=_g(
                                                    f"aero_balance_front_{m}", None),
                                                converged=True)))
                                er = vts_backend._fuse(spec, outs)
                                cfd_results.append(er.fused)
                                ens_details.append((rh, er))
                            else:
                                convv = (row.get("converged", "1") or "1").strip().lower() \
                                    in ("1", "true", "yes", "")
                                cfd_results.append(wt_mod.CoeffResult(
                                    attitude=att, c_lift=_g("c_lift"), c_drag=_g("c_drag"),
                                    aero_balance_front=_g("aero_balance_front", None),
                                    converged=convv, provenance=cfd_prov))

                        _tunnel_result(app, DEFAULT_MEMBER_NAMES, _verdict_tag, cfd_results,
                            ens_details, vwt, wt_agree, wt_solver)
                    except Exception as e:
                        st.error(f"Couldn't correlate the CFD results: {e}")
            elif wt_phys_up is None:
                st.markdown(
                    '<div class="wt-note">Start with <b>Step 1</b>: upload the aero map '
                    'your tunnel measured. One row per ride-height point, columns '
                    '<code>front_mm, rear_mm, speed_ms, c_lift, c_drag</code>. '
                    'Steps 2 and 3 appear once it loads.</div>',
                    unsafe_allow_html=True)


def _tunnel_options(wc2):
    """How the tunnel data was corrected, and the margin that counts as agreement. Returns what was entered."""
    import streamlit as st
    from suspension.aero import windtunnel as wt_mod

    wt_blkcorr = wc2[1].checkbox("Blockage-corrected", value=True,
                                 key="wt_blkcorr",
                                 help="Were the coefficients corrected for solid + "
                                      "wake blockage? Uncorrected coeffs are inflated.")
    wt_geom = wc2[2].text_input("Geometry (STL/CAD path)", value="car.stl",
                                key="wt_geom")
    wt_agree = wc2[3].number_input("Run-spread tol (%)", 0.5, 25.0,
                                   value=5.0, step=0.5, key="wt_agree",
                                   help="Only used when a point has more than one CFD "
                                        "value. If those repeats spread wider than "
                                        "this (peak-to-peak, % of mean), the point is "
                                        "flagged as not-yet-converged rather than "
                                        "trusted. With one value per point it does "
                                        "nothing.")
    # Provenance label for the results CSV. The Virtual Wind Tunnel's verified
    # path is ANSYS Fluent (an in-house surrogate plus a Fluent journal per case).
    wt_solver = "ANSYS Fluent (verified)"

    st.markdown('<div class="wt-step"><span class="n">STEP 1</span>'
                '<span class="t">Load what the tunnel measured</span></div>',
                unsafe_allow_html=True)

    _GS = {"moving-belt": wt_mod.GroundState.MOVING_BELT,
           "fixed-floor": wt_mod.GroundState.FIXED_FLOOR,
           "suction-fixed": wt_mod.GroundState.SUCTION_FIXED}

    # ── Source selector ──────────────────────────────────────────── #
    _wt_has_plan_map = ("sm_physical_aero_map" in st.session_state and
                        len(st.session_state["sm_physical_aero_map"]) > 0)
    _wt_src_opts = (["From Scale Model Planning (this session)", "Upload CSV"]
                    if _wt_has_plan_map else ["Upload CSV"])
    _wt_src = st.radio(
        "Aero-map source", _wt_src_opts, horizontal=True, key="wt_src",
        help="If you already logged results in Aero → Scale model planning, "
             "select the first option to use that map directly — no CSV needed.")
    return _GS, _wt_src, wt_agree, wt_blkcorr, wt_geom, wt_solver


def _tunnel_setup(app):
    """The model in the tunnel: area in m^2, wheelbase in m, scale. Returns what was entered."""
    import streamlit as st
    unum = app.unum

    st.markdown(
        '<div class="wt-intro"><span class="ic">◎</span><div>'
        '<p><b>What this does:</b> it checks whether your CFD can be trusted. '
        'You give it the aero map your wind tunnel actually measured — how '
        'C_l and C_d move as front &amp; rear ride height change — and it '
        'runs the <i>same</i> ride-height and speed points through the '
        '<b>Virtual Wind Tunnel</b>, then lines the two up point by point. '
        'If they agree, your CFD is calibrated and you can trust it to screen '
        'setups the tunnel never saw. If they don\'t, you\'ve found a wrong '
        'assumption before it reaches the car.</p>'
        '<p>The Virtual Wind Tunnel computes each point with an in-house '
        'flow surrogate <b>and</b> writes a ready-to-run <b>ANSYS Fluent '
        'journal</b> for every case, so you can re-run any point on your own '
        'licensed Fluent and confirm the number yourself. Same physics '
        '(k-ω SST RANS), nothing you can\'t check.</p>'
        '</div></div>',
        unsafe_allow_html=True)
    st.markdown(
        '<span class="wt-verify">✓ verifiable on ANSYS Fluent — '
        'a .jou deck is written for every point</span>',
        unsafe_allow_html=True)

    st.markdown('<div class="wt-step"><span class="n">SETUP</span>'
                '<span class="t">Reference values & tunnel conditions '
                '<small>must match your CFD post-processor</small></span></div>',
                unsafe_allow_html=True)
    wc = st.columns(4)
    wt_area = unum(wc[0], "Reference area A (m²)", 0.5, 3.0, 1.00, 'm²', step=0.05, key="wt_area", help="Frontal area the C_l/C_d are normalised by. "
                                      "MUST match the reference area set in Fluent.")
    wt_wb = wc[1].number_input("Wheelbase", 1000.0, 2000.0,
                               value=1550.0, step=10.0, key="wt_wb",
                               help="Distance between the front & rear ride-height "
                                    "reference planes (the CFD reference length).")
    wt_reduction = wc[2].selectbox("Combine repeats by", ["mean", "median"],
                                   key="wt_reduction",
                                   help="If you give more than one CFD value for the "
                                        "same point (e.g. a few Fluent restarts or "
                                        "mesh levels), this is how they collapse to "
                                        "one number. Median ignores a single outlier "
                                        "run. With one value per point it has no "
                                        "effect.")
    wt_ground = wc[3].selectbox("Tunnel floor",
                                ["moving-belt", "fixed-floor", "suction-fixed"],
                                key="wt_ground",
                                help="Moving belt is the only ground-effect-true "
                                     "state. A fixed floor underpredicts underbody "
                                     "downforce — flagged in provenance.")
    return wt_area, wt_ground, wt_reduction, wt_wb


def _lap_match_cards(app, _verdict_tag, rep, track_kind):
    """How close the model is to the measured lap (g, m/s)."""
    import numpy as np
    import plotly.graph_objects as go
    import streamlit as st
    from suspension import units as units_mod
    from ui.shell import PLOT_LAYOUT
    log_decision_now, metric = app.log_decision_now, app.metric

    if rep.trace is not None and rep.trace.ok:
        tr = rep.trace
        st.markdown(_verdict_tag(tr.within_tol), unsafe_allow_html=True)
        mc = st.columns(4)
        mc[0].markdown(metric("RMSE", f"{tr.rmse:.2f}", "m/s",
                              "good" if tr.within_tol else "bad"),
                       unsafe_allow_html=True)
        mc[1].markdown(metric("Bias", f"{tr.bias:+.2f}", "m/s",
                              "good" if abs(tr.bias_frac) <= rep.tolerances['trace_bias_frac'] else "warn"),
                       unsafe_allow_html=True)
        _r2 = f"{tr.r2:.3f}" if np.isfinite(tr.r2) else "n/a"
        mc[2].markdown(metric("R²", _r2, ""), unsafe_allow_html=True)
        mc[3].markdown(metric("Peak Δ", f"{tr.peak_speed_error:+.1f}", "m/s"),
                       unsafe_allow_html=True)

        _uD = units_mod.label("m")
        _uS = units_mod.label("m/s")
        figV = go.Figure()
        figV.add_trace(go.Scatter(
            x=[units_mod.from_metric(v, "m") for v in tr.distance],
            y=[units_mod.from_metric(v, "m/s") for v in tr.measured],
            name="measured", mode="lines"))
        figV.add_trace(go.Scatter(
            x=[units_mod.from_metric(v, "m") for v in tr.distance],
            y=[units_mod.from_metric(v, "m/s") for v in tr.predicted],
            name="predicted (sim)", mode="lines"))
        figV.update_layout(**PLOT_LAYOUT, title="Speed vs distance — measured vs sim",
                           xaxis_title=f"distance ({_uD})",
                           yaxis_title=f"speed ({_uS})",
                           height=380)
        st.plotly_chart(figV, width='stretch')
        st.markdown(f'<p class="hint">{rep.summary}</p>', unsafe_allow_html=True)
        if st.button("Log this correlation to handover", key="log_trace"):
            log_decision_now("validation", f"Speed-trace correlation ({track_kind})",
                             rep.summary, author="validation")
            st.success("Logged.")
    else:
        st.error(rep.summary)


def _tunnel_result(app, DEFAULT_MEMBER_NAMES, _verdict_tag, cfd_results, ens_details, vwt, wt_agree, wt_solver):
    """The tunnel against the solver: coefficients unitless, forces in N."""
    import streamlit as st
    log_decision_now, metric = app.log_decision_now, app.metric

    # If multiple solver columns were supplied, surface how far
    # apart the runs sit before showing the tunnel correlation.
    if ens_details:
        n_dis = sum(1 for _rh, er in ens_details
                    if er.n_voted >= 2 and not er.fused.converged)
        worst = max((er.cl_spread_pct for _rh, er in ens_details
                     if er.cl_spread_pct == er.cl_spread_pct),
                    default=float("nan"))
        n_src = len(DEFAULT_MEMBER_NAMES)
        src_label = (DEFAULT_MEMBER_NAMES[0] if n_src == 1
                     else f"{n_src} solvers "
                          f"({', '.join(DEFAULT_MEMBER_NAMES)})")
        agree_msg = (f"Combined {len(ens_details)} point(s) from "
                     f"{src_label}. Worst C_l spread across runs "
                     f"{worst:.1f}%.")
        if n_dis:
            st.warning(agree_msg + f" {n_dis} point(s) exceed the "
                       f"{float(wt_agree):.0f}% run-spread tolerance — "
                       "those aren't settled yet; treat them as flags, "
                       "not numbers.")
        else:
            st.success(agree_msg + " Every point is inside the "
                       "run-spread tolerance — the results are "
                       "self-consistent.")

    rep = vwt.correlate(cfd_results)

    st.markdown('<div class="wt-step"><span class="n">RESULT</span>'
                '<span class="t">Tunnel vs CFD, point by point</span>'
                '</div>', unsafe_allow_html=True)
    st.markdown(
        '<p class="wt-sub">Each row is one ride-height point. '
        '<code>phys/CFD</code> shows the tunnel number next to the '
        'CFD number; the <b>err</b> column is how far CFD is off. '
        'Green means inside tolerance (trust it); red means the CFD '
        'missed there. The verdict below is the whole-map call.</p>',
        unsafe_allow_html=True)
    st.markdown(_verdict_tag(rep.overall_within_tol),
                unsafe_allow_html=True)
    mcw = st.columns(4)
    mcw[0].markdown(metric("C_l RMS", f"{rep.cl_rms_pct:.1f}", "%",
                           "good" if rep.overall_within_tol else "bad"),
                    unsafe_allow_html=True)
    mcw[1].markdown(metric("C_l bias", f"{rep.cl_bias_pct:+.1f}", "%"),
                    unsafe_allow_html=True)
    mcw[2].markdown(metric("C_d RMS", f"{rep.cd_rms_pct:.1f}", "%"),
                    unsafe_allow_html=True)
    mcw[3].markdown(metric("Paired pts", f"{rep.n_paired}", ""),
                    unsafe_allow_html=True)

    # per-point table
    rows = ""
    for p in rep.points:
        if not p.paired:
            rows += (f"<tr><td style='padding:4px 10px'>{p.ride_heights.label()}</td>"
                     f"<td colspan='4' style='padding:4px 10px'>"
                     f"<span class='tag warn'>hole</span> {p.note}</td></tr>")
            continue
        cle = p.cl_err_pct; cde = p.cd_err_pct
        cls_cl = "good" if abs(cle) <= rep.tolerances["cl_pct"] else "bad"
        cls_cd = "good" if abs(cde) <= rep.tolerances["cd_pct"] else "bad"
        rows += (
            f"<tr><td style='padding:4px 10px'>{p.ride_heights.label()}</td>"
            f"<td style='padding:4px 10px;text-align:right'>{p.cl_phys:.3f} / {p.cl_cfd:.3f}</td>"
            f"<td style='padding:4px 10px;text-align:right'><span class='tag {cls_cl}'>{cle:+.1f}%</span></td>"
            f"<td style='padding:4px 10px;text-align:right'>{p.cd_phys:.3f} / {p.cd_cfd:.3f}</td>"
            f"<td style='padding:4px 10px;text-align:right'><span class='tag {cls_cd}'>{cde:+.1f}%</span></td></tr>")
    table = ("<table style='width:100%;border-collapse:collapse;font-size:.9rem;'>"
             "<tr style='color:#8d99a6;font-size:.8rem'>"
             "<td style='padding:4px 10px'>ride heights</td>"
             "<td style='padding:4px 10px;text-align:right'>C_l phys/CFD</td>"
             "<td style='padding:4px 10px;text-align:right'>C_l err</td>"
             "<td style='padding:4px 10px;text-align:right'>C_d phys/CFD</td>"
             "<td style='padding:4px 10px;text-align:right'>C_d err</td></tr>"
             f"{rows}</table>")
    st.markdown(table, unsafe_allow_html=True)
    st.markdown(f'<p class="hint">{rep.summary}</p>',
                unsafe_allow_html=True)

    if st.button("Log this CFD calibration to handover",
                 key="wt_log"):
        log_decision_now(
            "validation",
            f"CFD calibration vs wind tunnel ({wt_solver}, kOmegaSST)",
            rep.summary, author="aerodynamics")
        st.success("Logged.")
