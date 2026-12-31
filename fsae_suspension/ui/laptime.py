# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/laptime.py — the lap time section of Track Testing
# ============================================================================
"""Lap time: the car as it is now, driven around the skidpad and an autocross, or around a track you upload. The math is in
suspension/laptime.py. Below it are the electrical check (ui/lap_electrical.py) and the EV database (ui/ev_database.py), which use
the same lap."""
from __future__ import annotations


def render(app, _pt, kin, rear_kin, veh, live_tire):
    """Draw the section. `_pt` is the powertrain set above it (power in kW, force in N, areas in m^2), `kin` and `rear_kin` the
    suspension solutions. `veh` and `live_tire` are the app's vehicle and tire models, None when they are not built yet."""
    import numpy as np
    import plotly.graph_objects as go
    import streamlit as st
    from suspension import analytics as _axn
    from suspension import laptime as lap_mod
    from suspension import tiremodel as tire_mod
    from suspension import units as units_mod
    from suspension.dynamics import VehicleDynamics, VehicleParams
    from ui.shell import CYAN, PLOT_LAYOUT
    unum = app.unum
    uval = app.uval
    uconv_series = app.uconv_series
    metric = app.metric
    log_decision_now = app.log_decision_now
    render_process_library = app.render_process_library

    try:
      render_process_library("powertrain", key_prefix="laptime_pl")
    except Exception:
      pass
    st.markdown("#### 🏁 Lap Time Sim")
    st.markdown('<p class="hint">Grip is a means; <b>lap time is the score.</b> This '
                'tab runs your <i>live</i> geometry, setup and tire around the FSAE '
                'skidpad and a representative autocross, so every change you make '
                'upstream reads out in <b>seconds</b> — the only currency at '
                'competition. A team that can\'t test rubber all year wins by knowing '
                'the lap-time consequence of a setup call <i>before</i> it freezes the '
                'build. Quasi-steady-state on the grip envelope you already trust.</p>',
                unsafe_allow_html=True)

    # Live dynamics model — same objects the rest of the app already solved.
    _veh_lap = veh

    # Make sure a tire-backed model exists even if the user never opened TIRE & GRIP.
    _live_tire_lap = live_tire
    if _live_tire_lap is None:
        _live_tire_lap = tire_mod.PacejkaLateral(
            coeffs=dict(st.session_state.tire_coeffs),
            FNOMIN=st.session_state.tire_fnomin)
    if _veh_lap is None:
        _veh_lap = VehicleDynamics(
            VehicleParams(**{k: v for k, v in st.session_state.vp.items()
                             if k in VehicleParams.__dataclass_fields__}),
            front_kin=kin, rear_kin=rear_kin, tire=_live_tire_lap)

    # ---- Powertrain / aero come from the shared Track Testing window (_pt is
    #      passed in). No local block here anymore.

    # ---- Track source: yardstick autocross, or YOUR GPS/cone layout ------- #
    track_src = st.radio("Run on", ["Representative autocross",
                                    "Import GPS / cone CSV"], horizontal=True)
    ax_scale = 1.0
    _imported_xy = None
    if track_src == "Representative autocross":
        ax_scale = st.slider("Autocross lap scale (stretches the yardstick lap)",
                             0.6, 1.6, 1.0, 0.1)
    else:
        st.markdown('<p class="hint">Upload your actual layout — no more manual '
                    'segment entry. Centreline <code>x,y</code> (metres) or GPS '
                    '<code>lat,lon</code>; or cone rows '
                    '<code>left_x,left_y,right_x,right_y</code>. The lap then runs your '
                    'real course.</p>', unsafe_allow_html=True)
        tcol = st.columns(3)
        fmt = tcol[0].selectbox("CSV format", ["centreline x,y (m)",
                                               "GPS lat,lon", "cones L/R x,y"])
        width_m = unum(tcol[1], "Track width (m)", 2.0, 6.0, 3.5, "m", step=0.5)
        do_line = tcol[2].checkbox("Optimise racing line", value=True,
                                   help="Use the track width to straighten corners — "
                                        "reports the time gained vs the centreline.")
        tup = st.file_uploader("Track CSV", type=["csv"], key="track_csv")
        if tup is not None:
            try:
                import io as _io2
                raw = tup.getvalue().decode("utf-8", errors="replace")
                arr = np.genfromtxt(_io2.StringIO(raw), delimiter=",")
                if arr.ndim == 1:
                    arr = arr.reshape(1, -1)
                if arr.size and np.isnan(arr[0]).any():        # header row
                    arr = arr[1:]
                if fmt == "cones L/R x,y" and arr.shape[1] >= 4:
                    cx, cy = lap_mod.cones_to_centerline(arr[:, 0], arr[:, 1],
                                                         arr[:, 2], arr[:, 3])
                elif fmt == "GPS lat,lon" and arr.shape[1] >= 2:
                    cx, cy = lap_mod.latlon_to_xy(arr[:, 0], arr[:, 1])
                else:
                    cx, cy = arr[:, 0], arr[:, 1]
                _imported_xy = (np.asarray(cx, float), np.asarray(cy, float),
                                width_m, do_line)
                st.success(f"Loaded {len(cx)} points "
                           f"({np.hypot(np.diff(cx), np.diff(cy)).sum():.0f} m path).")
            except Exception as e:
                st.error(f"Couldn't parse that track CSV: {e}")

    if st.button("▶ Run lap-time sim", width='stretch'):
        st.session_state._run_lap = True
        try:
            _axn.engage("laptime", "run_sim")
        except Exception:
            pass

    if st.session_state.get("_run_lap"):
        with st.spinner("Driving your car around on the live tire…"):
            skid = lap_mod.skidpad_time(_veh_lap, _pt)
            if _imported_xy is not None:
                ix, iy, iw, iline = _imported_xy
                if iline:
                    _cmp = lap_mod.compare_line_vs_centerline(_veh_lap, ix, iy,
                                                              track_width_m=iw, pt=_pt)
                    track = _cmp["line_track"]
                    lap = _cmp["line_result"]
                    st.session_state._line_cmp = dict(
                        gained=_cmp["time_gained_s"],
                        center_t=_cmp["centerline_result"].lap_time_s,
                        line_t=_cmp["line_result"].lap_time_s,
                        lx=_cmp["line_x"], ly=_cmp["line_y"], cx=ix, cy=iy)
                else:
                    track = lap_mod.track_from_path(ix, iy, name="Imported", ds=1.0)
                    lap = lap_mod.simulate_lap(_veh_lap, track, _pt)
                    st.session_state.pop("_line_cmp", None)
            else:
                track = lap_mod.default_autocross(scale=ax_scale)
                lap = lap_mod.simulate_lap(_veh_lap, track, _pt)
                st.session_state.pop("_line_cmp", None)

        # Surface any safe-default warnings rather than hiding a bad data point.
        for r in (skid, lap):
            if r.warning:
                st.warning(f"⚠ {r.warning}")

        if lap.ok:
            try:
                _axn.complete("laptime", "run_sim")
            except Exception:
                pass
        else:
            try:
                _axn.error("laptime", kind="lap_sim_not_ok")
            except Exception:
                pass

        # ---- Skidpad ---- #
        st.markdown("###### FSAE skidpad (one timed circle)")
        skc = st.columns(3)
        _skt = f"{skid.lap_time_s:.3f}" if skid.ok and np.isfinite(skid.lap_time_s) else "—"
        skc[0].markdown(metric("Skidpad time", _skt, "s",
                               "good" if skid.ok else "bad"), unsafe_allow_html=True)
        skc[1].markdown(metric("Corner speed", f"{skid.avg_speed_ms:.1f}", "m/s"),
                        unsafe_allow_html=True)
        _sk_lat = (skid.avg_speed_ms ** 2) / (lap_mod.SKIDPAD_RADIUS_M * 9.81) \
            if skid.ok else 0.0
        skc[2].markdown(metric("Lateral", f"{_sk_lat:.2f}", "g"), unsafe_allow_html=True)

        # ---- Autocross / imported lap ---- #
        _lap_title = track.name if getattr(track, "name", "") else "Representative autocross"
        st.markdown(f"###### {_lap_title}")
        axc = st.columns(4)
        _axt = f"{lap.lap_time_s:.2f}" if lap.ok and np.isfinite(lap.lap_time_s) else "—"
        axc[0].markdown(metric("Lap time", _axt, "s",
                               "good" if lap.ok else "bad"), unsafe_allow_html=True)
        axc[1].markdown(metric("Avg speed", f"{lap.avg_speed_ms:.1f}", "m/s"),
                        unsafe_allow_html=True)
        axc[2].markdown(metric("Top speed", f"{lap.top_speed_ms:.1f}", "m/s"),
                        unsafe_allow_html=True)
        axc[3].markdown(metric("Min speed", f"{lap.min_speed_ms:.1f}", "m/s"),
                        unsafe_allow_html=True)

        # ---- Racing line vs centreline (only when an imported track was optimised) ---- #
        _lc = st.session_state.get("_line_cmp")
        if _lc and np.isfinite(_lc.get("gained", float("nan"))):
            st.markdown(metric("Racing line vs centreline",
                               f"{_lc['gained']:+.2f}", "s gained",
                               "good" if _lc["gained"] >= 0 else "warn"),
                        unsafe_allow_html=True)
            figRL = go.Figure()
            figRL.add_trace(go.Scatter(x=uconv_series(_lc["cx"], "m"), y=uconv_series(_lc["cy"], "m"), mode="lines",
                                       line=dict(color="#8d99a6", width=1.5, dash="dot"),
                                       name="centreline"))
            figRL.add_trace(go.Scatter(x=uconv_series(_lc["lx"], "m"), y=uconv_series(_lc["ly"], "m"), mode="lines",
                                       line=dict(color=CYAN, width=2.5),
                                       name="racing line"))
            figRL.update_layout(**PLOT_LAYOUT, title="Racing line (uses track width)",
                                xaxis_title=units_mod.ulabel("x (m)"),
                                yaxis_title=units_mod.ulabel("y (m)"), height=360)
            figRL.update_yaxes(scaleanchor="x", scaleratio=1)
            st.plotly_chart(figRL, width='stretch')
            st.markdown('<p class="hint">Curvature-optimal line within the track '
                        'width — straightens corners to raise minimum radius, hence '
                        'speed. It is a curvature-optimal (not fully-coupled '
                        'minimum-time) line; honest about the difference.</p>',
                        unsafe_allow_html=True)
        if _pt.uses_real_motor_map():
            st.markdown('<span class="tag good">motor map active (representative '
                        'curve)</span>', unsafe_allow_html=True)

        # Speed-vs-distance trace
        if lap.ok and lap.s and lap.v:
            _uDist = units_mod.label("m")
            _uSp = units_mod.label("m/s")
            figL = go.Figure()
            figL.add_trace(go.Scatter(
                x=[units_mod.from_metric(v, "m") for v in lap.s],
                y=[units_mod.from_metric(v, "m/s") for v in lap.v], mode="lines",
                line=dict(color=CYAN, width=2.5), name="speed"))
            figL.update_layout(**PLOT_LAYOUT, title="Speed around the lap",
                               xaxis_title=f"distance ({_uDist})",
                               yaxis_title=f"speed ({_uSp})",
                               height=320)
            st.plotly_chart(figL, width='stretch')

        # Store last skidpad time so a delta can be shown after the next change.
        if skid.ok and np.isfinite(skid.lap_time_s):
            prev = st.session_state.get("_last_skidpad")
            if prev is not None and abs(prev - skid.lap_time_s) > 1e-4:
                d = skid.lap_time_s - prev
                _cls = "good" if d < 0 else "bad"
                st.markdown(
                    f"<span class='tag {_cls}'>Δ skidpad vs last run: "
                    f"{d:+.3f} s</span>", unsafe_allow_html=True)
            st.session_state._last_skidpad = skid.lap_time_s

        # Store lap speed/distance profile so the ⚡ electrical check below can access it
        if lap.ok and lap.v and lap.s:
            st.session_state._last_lap_v = list(lap.v)
            st.session_state._last_lap_s = list(lap.s)

        # Log it to the handover record so the reasoning survives.
        if lap.ok and np.isfinite(lap.lap_time_s):
            lc1, lc2 = st.columns([1, 2])
            if lc1.button("Log these times", width='stretch'):
                log_decision_now(
                    "suspension", "Lap-time prediction",
                    f"Skidpad {_skt}s, autocross {_axt}s on "
                    f"{'TTC tire' if not st.session_state.get('tire_is_default', True) else 'generic tire'} "
                    f"(power {uval(_pt.power_kw, 'kW')}, ClA {_pt.cla:.2f}).")
                st.success("Logged to handover record.")
            lc2.markdown('<p class="hint">Tip: change a hardpoint or a setup lever, '
                         're-run, and watch the skidpad delta. That delta — in seconds '
                         '— is the number to defend a design decision with.</p>',
                         unsafe_allow_html=True)

        if st.session_state.get("tire_is_default", True):
            st.markdown('<p class="hint" style="border-left:2px solid #5a4317;'
                        'padding-left:10px;">Running on the <b>generic default tire</b>. '
                        'Times are the right shape and rank setups correctly, but load '
                        'your TTC-fitted tire in TIRE &amp; GRIP before trusting the '
                        'absolute seconds.</p>', unsafe_allow_html=True)
        st.markdown('<p class="hint">Model: quasi-steady-state point mass on the live '
                    'grip envelope. Good for ranking and for skidpad (near closed-form); '
                    'on autocross it lands within a few percent — enough to choose '
                    'between setups, not to predict the absolute clock to the tenth.</p>',
                    unsafe_allow_html=True)

    from ui import ev_database
    from ui import lap_electrical
    _road_load = lap_electrical.render(app)
    ev_database.render(app, *_road_load)
