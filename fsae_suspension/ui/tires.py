# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/tires.py — the Tire tab: grip from your tire data, and what heat does to it
# ============================================================================
"""The Tire tab: fit a tire model to test data, see its grip over load and camber, and what temperature and damping do to it. The
math is in suspension/tiremodel.py, suspension/tire_thermal.py and suspension/damper.py."""
from __future__ import annotations


def render(app, kin, veh):
    """Draw the tab. Loads in N, camber and slip in deg, temperatures in C, pressure in kPa. Returns the tire model that is set, None
    when the tab did not run."""
    import os
    import plotly.graph_objects as go
    import streamlit as st
    from suspension import damper as damper_mod
    from suspension import tiremodel as tire_mod
    from suspension import units as units_mod
    from suspension._num import json_finite as _json_finite
    from ui.shell import AMBER, CYAN, PLOT_LAYOUT
    _tab_should_run = app.tab_should_run
    log_decision_now = app.log_decision_now
    metric = app.metric
    render_process_library = app.render_process_library
    unum = app.unum

    live_tire = None
    if _tab_should_run("tire", seeds=('tire_coeffs', 'tire_fnomin', 'tire_source', 'tire_is_default')):
      _is_default, live_tire = _current_tire(app, veh)
      with st.expander("🟢 Load YOUR fitted tire (from TTC data)", expanded=True):
        st.markdown('<p class="hint">Two ways in: upload an already-fitted '
                    '<code>my_tire.json</code> below, or drop a raw '
                    '<code>.mat</code>/<code>.csv</code> cornering file in the '
                    '<b>"Fit from raw TTC data"</b> section beneath and let the app fit it '
                    'for you. (The JSON is what <code>python process_ttc.py your_cornering.mat '
                    'my_tire.json</code> produces — the in-app fitter runs the same chain.) '
                    'Either way it loads into the live engine immediately. '
                    '<b>Both are TTC-derived — keep them out of git.</b></p>',
                    unsafe_allow_html=True)
        up = st.file_uploader("Fitted tire JSON, or an MF-Tyre .tir (MF5.2, 6.1 or 6.2)",
                              type=["json", "tir"], key="tire_json",
                              help="A .tir from a TTC fit or a tyre supplier: its lateral coefficients, scaling "
                                   "factors and MF version are read; MF6.1/6.2 camber and pressure terms are used.")
        lc1, lc2 = st.columns([1, 1])
        if up is not None:
            try:
                if up.name.lower().endswith(".tir"):
                    import tempfile as _tf
                    with _tf.NamedTemporaryFile("wb", suffix=".tir", delete=False) as _fh:
                        _fh.write(up.getvalue())
                    try:
                        _tt = tire_mod.load_tir(_fh.name)
                    finally:
                        os.unlink(_fh.name)
                    new_coeffs, new_fnom = dict(_tt.coeffs), float(_tt.FNOMIN)
                    st.markdown(f"<p class='hint'>Read as Magic Formula {_tt.mf_version} "
                                f"(FITTYP {int(_tt.coeffs['FITTYP'])}), FNOMIN {new_fnom:g} N.</p>",
                                unsafe_allow_html=True)
                else:
                    d = _json_finite(up)
                    new_coeffs = d["coeffs"]
                    new_fnom = float(d.get("FNOMIN", 1100.0))
                # validate it builds
                _t = tire_mod.PacejkaLateral(coeffs=new_coeffs, FNOMIN=new_fnom)
                _t.mu_peak(new_fnom)
                if lc1.button("✓ Use this tire", width='stretch'):
                    st.session_state.tire_coeffs = dict(new_coeffs)
                    st.session_state.tire_fnomin = new_fnom
                    st.session_state.tire_source = f"TTC-fitted ({up.name})"
                    st.session_state.tire_is_default = False
                    log_decision_now("suspension", f"Loaded fitted tire {up.name}",
                                     "Grip/balance now run on measured TTC tire data.")
                    st.rerun()
            except Exception as e:
                st.markdown(f"<p class='hint'>Couldn't read that tire file: {e}</p>",
                            unsafe_allow_html=True)
        if not _is_default:
            if lc2.button("↺ Revert to generic default", width='stretch'):
                dt = tire_mod.default_tire()
                st.session_state.tire_coeffs = dict(dt.coeffs)
                st.session_state.tire_fnomin = dt.FNOMIN
                st.session_state.tire_source = "Generic FSAE default (not your tire)"
                st.session_state.tire_is_default = True
                st.rerun()

        st.markdown('<p class="hint" style="border-left:2px solid #5a4317;padding-left:10px;">'
                    'The generic default is hand-built to behave sensibly (load sensitivity, '
                    'a camber optimum) but it is <b>not your tire</b> — use it for relative '
                    'comparisons until you fit yours. Absolute grip numbers only become '
                    'trustworthy once the tire above says "TTC-fitted".</p>',
                    unsafe_allow_html=True)

        # ---- Fit straight from RAW TTC data (.mat / .csv) in-app -------------- #
        # Same fit chain as process_ttc.py, but no terminal round-trip: drop the raw
        # cornering file here, the app cleans it, fits the MF5.2 lateral model, and
        # lets you apply it live and/or download the private JSON to keep locally.
        with st.expander("Fit from raw TTC data (.mat / .csv) — no terminal needed",
                         expanded=False):
            st.markdown(
                '<p class="hint">Upload a raw <b>cornering</b> file straight from the rig. '
                'Needs lateral force, vertical load and slip angle — channel names <code>FY '
                '/ FZ / SA</code> (camber <code>IA</code> optional). For CSV, the first row '
                'must be the channel headers. The app trims warmup, drops airborne samples, '
                'and fits a full Magic Formula here. '
                '<b>The fit is TTC-derived — download it and keep it out of git.</b></p>',
                unsafe_allow_html=True)

            raw_up = st.file_uploader("Raw TTC cornering file",
                                      type=["mat", "csv"], key="tire_raw")

            _channels_from_csv, _channels_from_mat, _clean_channels = _channel_readers()

            if raw_up is not None:
                try:
                    if raw_up.name.lower().endswith(".mat"):
                        chans, raw_keys = _channels_from_mat(raw_up)
                    else:
                        chans, raw_keys = _channels_from_csv(raw_up)
                except Exception as e:
                    chans, raw_keys = {}, []
                    st.markdown(f"<p class='hint'>Couldn't read that file: {e}</p>",
                                unsafe_allow_html=True)

                found = sorted(chans.keys())
                missing = [c for c in ("FY", "FZ", "SA") if c not in chans]
                st.markdown(
                    f"<p class='hint'>Channels found: <code>{', '.join(found) or '—'}</code>"
                    + (f" &nbsp;·&nbsp; raw columns: <code>"
                       f"{', '.join(str(k) for k in raw_keys[:12])}</code>"
                       if raw_keys else "")
                    + "</p>", unsafe_allow_html=True)

                if missing:
                    st.warning(
                        "⚠ Missing essential channel(s) " + ", ".join(missing)
                        + ". A lateral fit needs FY, FZ and SA. If this is a drive/brake "
                        "file, load a cornering sweep instead; if the names differ, rename "
                        "the columns to FY / FZ / SA (and optionally IA).")
                else:
                    cln = _clean_channels(chans)
                    npts = len(cln.get("FZ", []))
                    st.markdown(f"<p class='hint'>Usable samples after cleanup: "
                                f"<b>{npts}</b></p>", unsafe_allow_html=True)
                    if st.button("⚙ Fit Magic Formula to this data",
                                 key="tire_raw_fit_btn"):
                        with st.spinner("Fitting MF5.2 lateral model…"):
                            try:
                                from suspension.tirefit import fit_from_ttc_channels
                                res = fit_from_ttc_channels(cln, verbose=False)
                                st.session_state["_tire_raw_fit"] = res
                                st.session_state["_tire_raw_name"] = raw_up.name
                            except Exception as e:
                                st.session_state.pop("_tire_raw_fit", None)
                                st.error(f"Fit failed: {e}")

            # Show the fit result + apply / download controls (persists across reruns).
            _fit = st.session_state.get("_tire_raw_fit")
            if _fit is not None:
                _fit_quality(app, _fit)

      # ---- Combined slip (friction ellipse) -------------------------------- #
      with st.expander("⚙️ Combined slip", expanded=False):
        st.markdown('<p class="hint">How much lateral grip is left while you brake or put '
                    'power down. Built on the lateral tire above with friction-ellipse '
                    'coupling. <b>Uncalibrated</b> until you fit it to drive/brake TTC data '
                    '— the coupling shape is real physics; the exact exponents need your '
                    'Fx data to be quantitative.</p>', unsafe_allow_html=True)
        try:
            _live_tire_cs = tire_mod.PacejkaLateral(
                coeffs=dict(st.session_state.tire_coeffs),
                FNOMIN=st.session_state.tire_fnomin)
            _ct = tire_mod.CombinedSlipTire(lateral=_live_tire_cs)
            _Fz_demo = float(st.session_state.tire_fnomin)
            fx_e, fy_e = _ct.friction_circle(_Fz_demo)
            _uFc = units_mod.label("N")
            figFE = go.Figure()
            figFE.add_trace(go.Scatter(
                x=[units_mod.from_metric(v, "N") for v in fx_e],
                y=[units_mod.from_metric(v, "N") for v in fy_e], mode="lines",
                line=dict(color=CYAN, width=2.5),
                name="grip limit"))
            figFE.update_layout(**PLOT_LAYOUT,
                                title=f"Combined grip envelope at Fz="
                                f"{units_mod.from_metric(_Fz_demo, 'N'):.0f} {_uFc}",
                                xaxis_title=f"longitudinal force Fx ({_uFc})",
                                yaxis_title=f"lateral force Fy ({_uFc})", height=340)
            figFE.update_yaxes(scaleanchor="x", scaleratio=1)
            st.plotly_chart(figFE, width='stretch')
            st.markdown(f'<span class="tag warn">{_ct.status()}</span>',
                        unsafe_allow_html=True)
        except Exception as e:
            st.info(f"Combined-slip preview unavailable: {e}")

      # ---- Tire thermal channel (lumped tread/carcass/gas network) --------- #
      with st.expander("⚙️ Tire thermal channel", expanded=False):
        st.markdown('<p class="hint">A true tire temperature cannot be computed without '
                    '<b>empirical, temperature-swept tire data</b> — so this channel is '
                    'built honestly: a 3-node lumped energy balance (tread / carcass / '
                    'inflation gas) heated by frictional sliding and rolling hysteresis, '
                    'cooled by convection to air and conduction to the track. The '
                    '<b>equations are textbook physics</b>; the masses, heat-transfer '
                    'coefficients and the grip-vs-temperature law are '
                    '<b>representative defaults, NOT your tire</b>. Read the shape — '
                    'warm-up time, the front/rear and across-width split, the pressure '
                    'rise — not the absolute degrees. Every temperature here is flagged '
                    'synthesized until you calibrate it to swept data.</p>',
                    unsafe_allow_html=True)
        try:
            _warmup_section(app)
        except Exception as e:
            st.info(f"Thermal channel unavailable: {e}")

      # ---- Damper force-velocity ------------------------------------------- #
      with st.expander("⚙️ Damper force–velocity (transient building block)", expanded=False):
        st.markdown('<p class="hint">Real bilinear-digressive damper law. <b>Uncalibrated</b> '
                    'representative magnitudes until you load your dyno curve; the force law '
                    'and the damping-ratio diagnostic are real. This is the primitive the '
                    'transient (turn-in / pitch) model on the roadmap is built on.</p>',
                    unsafe_allow_html=True)
        dmp_cols = st.columns(4)
        _cbl = unum(dmp_cols[0], "Bump low (N·s/m)", 0.0, 30000.0, 6000.0, "N·s/m", step=250.0)
        _crl = unum(dmp_cols[1], "Rebound low (N·s/m)", 0.0, 30000.0, 9000.0, "N·s/m", step=250.0)
        _cbh = unum(dmp_cols[2], "Bump high (N·s/m)", 0.0, 15000.0, 2000.0, "N·s/m", step=100.0)
        _crh = unum(dmp_cols[3], "Rebound high (N·s/m)", 0.0, 15000.0, 3000.0, "N·s/m", step=100.0)
        _dc = damper_mod.DamperCurve(c_bump_low=_cbl, c_reb_low=_crl,
                                     c_bump_high=_cbh, c_reb_high=_crh)
        _vv, _ff = _dc.curve_points(v_max=0.4)
        figD = go.Figure()
        figD.add_trace(go.Scatter(
            x=[units_mod.from_metric(v, "m/s") for v in _vv],
            y=[units_mod.from_metric(v, "N") for v in _ff], mode="lines",
            line=dict(color=AMBER, width=2.5), name="damper"))
        figD.update_layout(**PLOT_LAYOUT, title="Damper force vs shaft velocity",
                           xaxis_title=units_mod.ulabel("shaft velocity (m/s)  +bump / −rebound"),
                           yaxis_title=units_mod.ulabel("force (N)"), height=320)
        st.plotly_chart(figD, width='stretch')
        try:
            _mr_demo = kin.motion_ratio() if kin.motion_ratio_is_real() else 1.0
            _corner_m = float(st.session_state.vp.get("mass", 300)) * 0.25
            _wr_demo = kin.wheel_rate(float(st.session_state.vp.get("spring_rate_front", 35.0))) \
                if kin.motion_ratio_is_real() else 30.0
            _zb = damper_mod.damping_ratio(_dc, _corner_m, _wr_demo, _mr_demo, "bump")
            _zr = damper_mod.damping_ratio(_dc, _corner_m, _wr_demo, _mr_demo, "rebound")
            zc = st.columns(2)
            zc[0].markdown(metric("Damping ratio ζ (bump)", f"{_zb:.2f}", "",
                                  "good" if 0.5 <= _zb <= 0.8 else "warn"),
                           unsafe_allow_html=True)
            zc[1].markdown(metric("Damping ratio ζ (rebound)", f"{_zr:.2f}", "",
                                  "good" if 0.6 <= _zr <= 1.1 else "warn"),
                           unsafe_allow_html=True)
            st.markdown(f'<span class="tag warn">{_dc.status()}</span>',
                        unsafe_allow_html=True)
        except Exception as e:
            st.info(f"Damping-ratio diagnostic unavailable: {e}")
    return live_tire


def _fit_quality(app, _fit):
    """How well the model follows the test data (N)."""
    import streamlit as st
    log_decision_now, metric = app.log_decision_now, app.metric

    r2 = float(_fit.get("r2", float("nan")))
    _q = "good" if r2 >= 0.9 else "warn"
    fcols = st.columns(3)
    fcols[0].markdown(metric("Fit R²", f"{r2:.3f}", "", _q),
                      unsafe_allow_html=True)
    fcols[1].markdown(metric("RMSE", f"{_fit['rmse_N']:.0f}", "N"),
                      unsafe_allow_html=True)
    fcols[2].markdown(metric("Points fit", f"{_fit['n']}", ""),
                      unsafe_allow_html=True)
    for _w in _fit.get("warnings", []):
        st.warning(_w)
    if r2 < 0.9:
        st.markdown(
            '<p class="hint">R² below 0.9 — the fit is loose. Check the file is '
            'a clean cornering sweep with a good spread of load and slip, and '
            'that warmup was trimmed. A loose fit means loose grip numbers '
            'downstream.</p>', unsafe_allow_html=True)

    import json as _json
    _payload = _json.dumps(
        {"coeffs": _fit["coeffs"], "FNOMIN": _fit["FNOMIN"]}, indent=2)
    ac1, ac2 = st.columns([1, 1])
    if ac1.button("✓ Use this fitted tire", key="tire_raw_use_btn",
                  width='stretch'):
        st.session_state.tire_coeffs = dict(_fit["coeffs"])
        st.session_state.tire_fnomin = float(_fit["FNOMIN"])
        _src = st.session_state.get("_tire_raw_name", "raw TTC")
        st.session_state.tire_source = f"TTC-fitted (in-app: {_src})"
        st.session_state.tire_is_default = False
        log_decision_now("suspension",
                         f"Fitted tire in-app from {_src}",
                         "Grip/balance now run on a Magic Formula fitted to "
                         "raw TTC data inside the app.")
        st.rerun()
    ac2.download_button(
        "⬇ Download fitted tire JSON", data=_payload,
        file_name="my_tire.json", mime="application/json",
        key="tire_raw_dl_btn", width='stretch',
        help="TTC-derived — store privately, keep it out of git.")


def _current_tire(app, veh):
    """The tire model that is set, and what it says (N, deg). Returns it."""
    import numpy as np
    import plotly.graph_objects as go
    import streamlit as st
    from suspension import tiremodel as tire_mod, units as units_mod
    from ui.shell import AMBER, CYAN, PLOT_LAYOUT
    metric, render_process_library = app.metric, app.render_process_library

    try:
      render_process_library("suspension", key_prefix="tire_pl")
    except Exception:
      pass
    st.markdown('<p class="hint"><b>Maximize the use of your tires</b>. The way '
                'you beat a team that can test rubber all year is to make every '
                'geometry and setup call against <b>your actual tire</b> before you '
                'commit it. This tab is where your tire lives — load a TTC-fitted '
                'model and the GRIP BALANCE and SETUP OPTIMISER tabs run on measured '
                'data, not a placeholder.</p>', unsafe_allow_html=True)

    _is_default = st.session_state.get("tire_is_default", True)
    badge_cls = "warn" if _is_default else "good"
    st.markdown(
        f"<div style='margin:.2rem 0 .8rem;'><span class='tag {badge_cls}'>"
        f"Active tire: {st.session_state.tire_source}</span></div>",
        unsafe_allow_html=True)

    live_tire = tire_mod.PacejkaLateral(coeffs=dict(st.session_state.tire_coeffs),
                                        FNOMIN=st.session_state.tire_fnomin)
    desc = tire_mod.describe(live_tire)
    m = st.columns(5)
    m[0].markdown(metric("μ @ nominal", f"{desc['mu_at_nominal']:.2f}", ""), unsafe_allow_html=True)
    m[1].markdown(metric("μ light load", f"{desc['mu_light_load']:.2f}", ""), unsafe_allow_html=True)
    m[2].markdown(metric("μ heavy load", f"{desc['mu_heavy_load']:.2f}", ""), unsafe_allow_html=True)
    m[3].markdown(metric("Peak slip", f"{desc['alpha_peak_deg']:.1f}", "°"), unsafe_allow_html=True)
    m[4].markdown(metric("Best camber", f"{desc['optimal_camber_deg']:.1f}", "°"), unsafe_allow_html=True)

    # ---- grip curves ----------------------------------------------------- #
    cc1, cc2 = st.columns(2)
    Fz = np.linspace(150, 2200, 60)
    mu = [live_tire.mu_peak(f) for f in Fz]
    figG = go.Figure()
    figG.add_trace(go.Scatter(x=[units_mod.from_metric(f, "N") for f in Fz],
                              y=mu, mode="lines", line=dict(color=CYAN, width=3)))
    figG.update_layout(**PLOT_LAYOUT, title="Load sensitivity — peak μ vs vertical load",
                       xaxis_title=units_mod.ulabel("vertical load (N)"),
                       yaxis_title="peak μ", height=320)
    cc1.plotly_chart(figG, width='stretch')

    cam = np.linspace(0, 5, 40)
    mu_c = [live_tire.mu_peak(live_tire.FNOMIN, np.radians(c)) for c in cam]
    figC = go.Figure()
    figC.add_trace(go.Scatter(x=cam, y=mu_c, mode="lines", line=dict(color=AMBER, width=3)))
    figC.update_layout(**PLOT_LAYOUT, title="Camber sensitivity — peak μ vs inclination",
                       xaxis_title="inclination (°)", yaxis_title="peak μ @ nominal load",
                       height=320)
    cc2.plotly_chart(figC, width='stretch')
    st.markdown('<p class="hint">Left: how fast grip falls as the tire is loaded — '
                'this is what makes load transfer cost you grip, and why a lower CG and '
                'softer springs help. Right: the camber the tire wants. The peak of '
                'this curve is free grip you set with geometry, not money — target it '
                'with your static camber and camber-gain.</p>', unsafe_allow_html=True)

    # Grip Balance — merged in from its old standalone tab. It reads the live tire
    # loaded on this tab, so the balance/limit-grip numbers move with your rubber.
    with st.expander("🪀 Grip balance — limit grip & understeer/oversteer",
                     expanded=False):
      render_grip_balance(app, veh)

    st.markdown("---")
    return _is_default, live_tire


def _channel_readers():
    """The functions that read the channels of a tire test file (N, deg)."""
    import numpy as np

    # Channel-name aliases, matching process_ttc.py so .mat files behave the same.
    _ALIASES = {
        "FY": ["FY", "Fy", "fy"], "FZ": ["FZ", "Fz", "fz"],
        "SA": ["SA", "Sa", "sa", "slip_angle", "SLIP_ANGLE"],
        "IA": ["IA", "Ia", "ia", "camber", "CAMBER", "inclination"],
        "P":  ["P", "PRESS", "pressure"], "V": ["V", "speed"],
        "FX": ["FX", "Fx", "fx"],
    }

    def _channels_from_mat(file_obj):
        import scipy.io as _sio
        raw = _sio.loadmat(file_obj)
        raw = {k: v for k, v in raw.items() if not k.startswith("__")}
        chans = {}
        for canon, names in _ALIASES.items():
            for nm in names:
                if nm in raw:
                    chans[canon] = np.asarray(raw[nm], float).ravel()
                    break
        return chans, sorted(raw.keys())

    def _channels_from_csv(file_obj):
        import pandas as _pd
        df = _pd.read_csv(file_obj)
        # Some TTC CSV exports carry a units row directly under the header;
        # coerce to numeric and drop rows that won't parse.
        df = df.apply(_pd.to_numeric, errors="coerce")
        cols = {c.strip(): c for c in df.columns}
        chans = {}
        for canon, names in _ALIASES.items():
            for nm in names:
                if nm in cols:
                    chans[canon] = df[cols[nm]].to_numpy(float).ravel()
                    break
        return chans, list(df.columns)

    def _clean_channels(chans, drop_warmup_frac=0.05):
        if "FZ" not in chans:
            return chans
        n = len(chans["FZ"])
        start = int(n * drop_warmup_frac)
        out = {k: v[start:] for k, v in chans.items()}
        fz_mag = np.abs(out["FZ"])
        good = np.isfinite(fz_mag) & (fz_mag > 100.0)
        m = len(good)
        for k in list(out):
            v = out[k]
            if len(v) == m:
                out[k] = v[good]
        # truncate to common length (rig files can differ by a sample or two)
        ln = min(len(v) for v in out.values()) if out else 0
        return {k: v[:ln] for k, v in out.items()}
    return _channels_from_csv, _channels_from_mat, _clean_channels


def _warmup_section(app):
    """Tire temperature (C) and pressure (kPa) over time (s)."""
    import numpy as np
    import plotly.graph_objects as go
    import streamlit as st
    from suspension import tire_thermal as thermal_mod, units as units_mod
    from ui.shell import AMBER, CYAN, DIM, PLOT_LAYOUT, RED
    metric, unum = app.metric, app.unum

    tcol = st.columns(4)
    _t_alpha = tcol[0].number_input("Slip angle (°)", 0.0, 12.0, value=4.0,
                                    step=0.5, key="therm_alpha")
    _t_fz = tcol[1].number_input("Vertical load", 200.0, 3000.0,
                                 value=1300.0, step=50.0, key="therm_fz")
    _t_v = tcol[2].number_input("Speed", 3.0, 45.0, value=20.0,
                                step=1.0, key="therm_v")
    _t_dur = tcol[3].number_input("Run length (s)", 20.0, 600.0, value=150.0,
                                  step=10.0, key="therm_dur")
    tcol2 = st.columns(4)
    _t_cam = tcol2[0].number_input("Camber (°)", 0.0, 6.0, value=1.5,
                                   step=0.5, key="therm_cam")
    _t_amb = tcol2[1].number_input("Ambient", -5.0, 50.0, value=25.0,
                                   step=1.0, key="therm_amb")
    _t_trk = tcol2[2].number_input("Track surface", 0.0, 70.0, value=34.0,
                                   step=1.0, key="therm_trk")
    _t_mu = tcol2[3].checkbox("Couple grip to temp (μ(T))", value=False,
                              key="therm_mu",
                              help="Let the modelled tread temperature scale "
                                   "Pacejka grip. OFF by default — the μ(T) curve "
                                   "is the most data-hungry part and is flagged "
                                   "synthesized when on.")

    _t_cold_bar = unum(tcol[0], "Cold set pressure (bar)",
                       6.0 / 14.503773773, 35.0 / 14.503773773,
                       12.0 / 14.503773773, "bar", step=0.5 / 14.503773773,
                       fmt="%.2f", key="therm_psi")
    _t_cold_psi = _t_cold_bar * 14.503773773

    _trun = _cached_thermal_warmup(
        coeffs=tuple(sorted(dict(st.session_state.tire_coeffs).items())),
        fnomin=st.session_state.tire_fnomin,
        enable_mu=bool(_t_mu),
        cold_pa=float(_t_cold_psi) * 6894.757,
        alpha_deg=float(_t_alpha), Fz=float(_t_fz), v_x=float(_t_v),
        gamma_deg=float(_t_cam), ambient_c=float(_t_amb), track_c=float(_t_trk),
        duration_s=float(_t_dur), dt=5.0e-3)

    _mean = _trun.tread_mean_c()
    tm_cols = st.columns(4)
    tm_cols[0].markdown(metric("Tread (plateau)", f"{_mean[-1]:.0f}", "°C"),
                        unsafe_allow_html=True)
    tm_cols[1].markdown(metric("Carcass", f"{_trun.carcass_c[-1]:.0f}", "°C"),
                        unsafe_allow_html=True)
    tm_cols[2].markdown(metric("Hot pressure", f"{thermal_mod.psi(_trun.pressure_pa[-1]):.1f}", "psi"),
                        unsafe_allow_html=True)
    # time to reach 90% of the plateau rise — a "warm-up time" proxy
    _rise = _mean - _mean[0]
    _target = 0.9 * _rise[-1] if abs(_rise[-1]) > 1e-6 else 0.0
    _idx = int(np.argmax(_rise >= _target)) if _target > 0 else 0
    _warm_s = _trun.t[_idx] if _target > 0 else 0.0
    tm_cols[3].markdown(metric("Warm-up (90%)", f"{_warm_s:.0f}", "s"),
                        unsafe_allow_html=True)

    # temperature traces
    _cT = lambda arr: [units_mod.from_metric(float(v), "°C") for v in arr]
    figT = go.Figure()
    figT.add_trace(go.Scatter(x=_trun.t, y=_cT(_mean), mode="lines",
                              line=dict(color=CYAN, width=3), name="tread (mean)"))
    figT.add_trace(go.Scatter(x=_trun.t, y=_cT(_trun.carcass_c), mode="lines",
                              line=dict(color=AMBER, width=2), name="carcass"))
    figT.add_trace(go.Scatter(x=_trun.t, y=_cT(_trun.gas_c), mode="lines",
                              line=dict(color=DIM, width=2, dash="dot"), name="gas"))
    # across-width band spread (inner/mid/outer) at the plateau
    if _trun.tread_c.shape[1] > 1:
        figT.add_trace(go.Scatter(x=_trun.t, y=_cT(_trun.tread_c[:, 0]), mode="lines",
                                  line=dict(color=CYAN, width=1, dash="dot"),
                                  name="tread inner", opacity=0.5))
        figT.add_trace(go.Scatter(x=_trun.t, y=_cT(_trun.tread_c[:, -1]), mode="lines",
                                  line=dict(color=RED, width=1, dash="dot"),
                                  name="tread outer", opacity=0.5))
    figT.update_layout(**PLOT_LAYOUT, title="Tire warm-up — lumped thermal network",
                       xaxis_title="time (s)",
                       yaxis_title=units_mod.ulabel("temperature (°C)"),
                       height=360)
    st.plotly_chart(figT, width='stretch')

    if bool(_t_mu):
        figMu = go.Figure()
        figMu.add_trace(go.Scatter(x=_trun.t, y=_trun.mu_scale, mode="lines",
                                   line=dict(color=RED, width=2.5)))
        figMu.update_layout(**PLOT_LAYOUT,
                            title="Grip multiplier μ(T) over the run "
                                  "(SYNTHESIZED — needs swept data)",
                            xaxis_title="time (s)",
                            yaxis_title="grip scale vs optimum", height=260)
        st.plotly_chart(figMu, width='stretch')

    st.markdown(f'<span class="tag warn">{_trun.status}</span>',
                unsafe_allow_html=True)
    st.markdown('<p class="hint" style="border-left:2px solid #5a4317;'
                'padding-left:10px;">The across-width split (inner vs outer band) '
                'is the same thing a tire pyrometer reads after a run — use it to '
                'reason about camber, and the front/rear plateau split to reason '
                'about balance late in a stint. The numbers are a physically-'
                'shaped guess until the active tire above is calibrated to '
                'temperature-swept data; then set <code>ThermalParams.calibrated'
                '</code> and they stop being flagged.</p>',
                unsafe_allow_html=True)


def _cached_thermal_warmup(coeffs, fnomin, enable_mu, cold_pa, alpha_deg, Fz, v_x, gamma_deg, ambient_c, track_c, duration_s, dt):
    import streamlit as st

    @st.cache_data(show_spinner=False, ttl=120, max_entries=5)
    def run(coeffs, fnomin, enable_mu, cold_pa, alpha_deg, Fz, v_x, gamma_deg, ambient_c, track_c, duration_s, dt):
        from suspension import tire_thermal as thermal_mod
        from suspension import tiremodel as tire_mod
        _lt = tire_mod.PacejkaLateral(coeffs=dict(coeffs), FNOMIN=fnomin)
        _tp = thermal_mod.ThermalParams(enable_mu_feedback=bool(enable_mu),
                                        cold_pressure_pa=float(cold_pa))
        _tm = thermal_mod.ThermalTireModel(lateral=_lt, params=_tp)
        return thermal_mod.simulate_warmup(
            model=_tm, alpha_deg=float(alpha_deg), Fz=float(Fz), v_x=float(v_x),
            gamma_deg=float(gamma_deg), ambient_c=float(ambient_c),
            track_c=float(track_c), duration_s=float(duration_s), dt=float(dt))

    return run(coeffs, fnomin, enable_mu, cold_pa, alpha_deg, Fz, v_x, gamma_deg, ambient_c, track_c, duration_s, dt)


# ------------------ GRIP BALANCE (now nested in Tire & Grip) --------------- #
# Grip Balance used to be its own top-level tab (tab3). It has been merged into
# the Tire & Grip tab as a collapsible window, since the balance numbers are only
# as trustworthy as the tire they run on — keeping them beside the tire model
# makes that dependency obvious. The body is unchanged; it's just wrapped in a
# function so the Tire & Grip tab can drop it into an expander.
def render_grip_balance(app, veh):
    import numpy as np
    import plotly.graph_objects as go
    import streamlit as st
    from ui.shell import AMBER, DIM, PLOT_LAYOUT
    metric, render_process_library = app.metric, app.render_process_library

    try:
      render_process_library("suspension", key_prefix="grip_pl")
    except Exception:
      pass
    max_g = veh.max_lateral_g()
    bal, uf, ur = veh.balance_index(min(1.2, max_g))
    verdict = ("NEUTRAL", "good") if abs(bal) < 0.03 else \
              (("UNDERSTEER", "warn") if bal > 0 else ("OVERSTEER", "bad"))

    c1, c2, c3 = st.columns(3)
    c1.markdown(metric("Max lateral grip", f"{max_g:.2f}", "g"), unsafe_allow_html=True)
    c2.markdown(metric("Balance", verdict[0], "", verdict[1]), unsafe_allow_html=True)
    c3.markdown(metric("Front/rear util", f"{uf:.2f}/{ur:.2f}", ""), unsafe_allow_html=True)

    _model = veh.grip_model_name()
    _is_default = st.session_state.get("tire_is_default", True)
    if _model == "Pacejka MF5.2" and not _is_default:
        st.markdown(f'<p class="hint" style="border-left:2px solid #2c6b3f;'
                    f'padding-left:10px;">Grip is running on the <b>Pacejka MF5.2</b> '
                    f'model fitted to <b>your tire</b> ({st.session_state.tire_source}). '
                    f'These absolute grip numbers reflect measured rubber.</p>',
                    unsafe_allow_html=True)
    elif _model == "Pacejka MF5.2":
        st.markdown('<p class="hint" style="border-left:2px solid #5a4317;'
                    'padding-left:10px;">Grip is running on the <b>Pacejka MF5.2</b> '
                    'model with the <b>generic default tire</b>. Good for comparing '
                    'setups; load your TTC-fitted tire above for '
                    'absolute numbers you can trust.</p>', unsafe_allow_html=True)

    gs = np.linspace(0.3, max(max_g + 0.2, 1.0), 30)
    bidx = []
    for g in gs:
        b, _, _ = veh.balance_index(g)
        bidx.append(b)
    figB = go.Figure()
    figB.add_trace(go.Scatter(x=gs, y=bidx, line=dict(color=AMBER, width=3),
                              fill="tozeroy", fillcolor="rgba(255,176,46,.08)"))
    figB.add_hline(y=0, line_color=DIM, line_dash="dash")
    figB.update_layout(**PLOT_LAYOUT,
                       title="Handling balance vs lateral g  (+ understeer / − oversteer)",
                       xaxis_title="lateral acceleration (g)", yaxis_title="balance index",
                       height=380)
    st.plotly_chart(figB, width='stretch')
    st.markdown('<p class="hint">Balance index compares how hard each axle is working. '
                'Positive means the front saturates first (push/understeer), negative '
                'means the rear lets go first (oversteer). Shift it with roll-stiffness '
                'distribution, RC heights, and weight distribution (🚗 Car basics and 🔩 Springs at the top of Roll & Load Transfer).</p>',
                unsafe_allow_html=True)
    st.markdown('<p class="hint" style="border-left:2px solid #5a4317;padding-left:10px;">'
                '<b>Steady-state.</b> Balance is computed at sustained cornering with '
                'the Pacejka load-sensitive, camber-aware grip model — good for '
                'comparing setups and predicting limit balance, but not transient '
                'response (turn-in, trail-braking, kerbs, dampers). The grip number is '
                'only as trustworthy as the tire it runs on — fit yours from TTC data '
                'above.</p>',
                unsafe_allow_html=True)
