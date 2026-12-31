# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/ev_powertrain.py — motor layout, energy and the powertrain panels of an electric car
# ============================================================================
"""The electric half of the Powertrain tab: the same lap with one, two or four motors, whether the pack finishes endurance, and six
panels that turn the choice into numbers for the other subteams. The math is in suspension/ev_powertrain.py and
suspension/pt_integration.py."""
from __future__ import annotations


def render(app, _veh_ev):
    """Draw the panels. `_veh_ev` is the app's vehicle model (mass in kg, lengths in mm)."""
    import streamlit as st
    from suspension import ev_powertrain as ev_mod
    from suspension import interfaces as interfaces_mod
    from suspension import lapsim as lapsim_mod
    unum, publish_export_geometry, get_store = app.unum, app.publish_export_geometry, app.get_store

    ec = st.columns(4)
    _arch_labels = {
        "Single motor + diff": ev_mod.Powertrain.SINGLE_DIFF,
        "Two motors (axle split)": ev_mod.Powertrain.TWO_AXLE,
        "Four motors (torque vectoring)": ev_mod.Powertrain.FOUR_TV,
    }
    _picked = ec[0].multiselect(
        "Architectures to compare", list(_arch_labels.keys()),
        default=list(_arch_labels.keys()),
        help="The three EV architectures an FSAE team realistically chooses between.")
    _event = ec[1].selectbox(
        "Event", ["Autocross (1 lap)", "Endurance (22 km)", "Acceleration (75 m)"],
        help="Endurance is the energy-limited event — where the pack size bites.")
    _pack_kwh = ec[2].number_input(
        "Pack energy (kWh)", 1.0, 12.0, value=6.5, step=0.25,
        help="Usable pack is this × usable fraction. FSAE-EV packs are ~5–8 kWh.")
    _power_kw = unum(ec[3], "Power cap (kW)", 20, 80, 60, "kW", step=5.0,
                     help="FS rules cap tractive power at 80 kW; many EV cars run lower to save energy.")

    ec2 = st.columns(4)
    _regen_on = ec2[0].checkbox("Regen", value=True,
                                help="Capture braking energy back into the pack.")
    _regen_eff = ec2[1].slider("Regen capture %", 0, 80, 55, 5,
                               help="Round-trip efficiency of braking energy recovered.") / 100.0
    _usable_frac = ec2[2].slider("Pack usable %", 80, 98, 92, 1,
                                 help="Fraction of nameplate energy actually usable.") / 100.0
    _use_aero = ec2[3].checkbox("Use declared aero", value=True,
                                help="Fold the aerodynamics tab's declared downforce/drag "
                                     "into the lap (cl_a / cd_a). Otherwise no aero.")

    # ---- build params + track --------------------------------------- #
    _ev_params = ev_mod.EVParams(
        pack_energy_kwh=float(_pack_kwh), pack_usable_frac=float(_usable_frac),
        regen_enabled=bool(_regen_on), regen_eff=float(_regen_eff))
    _base = lapsim_mod.LapSimParams(power_w=float(_power_kw) * 1000.0)
    # fold declared aero into the lap if asked and present
    if _use_aero:
        try:
            _led_ev = interfaces_mod.IntegrationLedger.from_dict(st.session_state.ledger)
            _ait = _led_ev.get("aerodynamics")
            _area_ev = float(st.session_state.vp.get("frontal_area_m2", 0.0) or 1.0)
            _rho = 1.225
            if _ait is not None and getattr(_ait, "downforce_n_at_v", None):
                _dN, _dV = _ait.downforce_n_at_v
                if _dV and _dV > 0:
                    _base.cl_a = (2.0 * float(_dN)) / (_rho * _dV * _dV)
            if _ait is not None and getattr(_ait, "drag_n_at_v", None):
                _gN, _gV = _ait.drag_n_at_v
                if _gV and _gV > 0:
                    _base.cd_a = (2.0 * float(_gN)) / (_rho * _gV * _gV)
        except Exception:
            # The user ASKED for their declared aero. Running the lap on
            # default coefficients while the toggle says "aero: on" is a
            # wrong number wearing a right label — say so, loudly.
            st.warning(
                "⚠ Couldn't read the declared aero from the Integration "
                "ledger — this lap is running WITHOUT your downforce/drag "
                "(default Cl·A / Cd·A). Re-declare aero in Integration, "
                "then re-run.")

    if _event.startswith("Autocross"):
        _track = lapsim_mod.autocross_track(laps=1)
    elif _event.startswith("Endurance"):
        # ~22 km endurance over a ~1 km lap → ~22 laps on the same layout.
        _track = lapsim_mod.autocross_track(laps=1)
        try:
            _track.laps = 22
        except Exception:
            pass
    else:
        _track = lapsim_mod.acceleration_track()

    _archs = [_arch_labels[p] for p in _picked] or list(ev_mod.Powertrain)
    _sim = ev_mod.EVLapSimulator(_veh_ev, base_params=_base, ev=_ev_params)
    _cmp = _sim.compare(_track, architectures=_archs)
    _best = _cmp.best_on_time()

    _ranked_table(app, _base, _best, _cmp, _pack_kwh, _power_kw, _usable_frac)

    # =================================================================== #
    #  POWERTRAIN INTEGRATION  —  retire the Excel/screenshot workflow.    #
    # =================================================================== #
    # Everything below replaces a specific artifact the powertrain sub-team
    # still keeps in Excel or as a slide screenshot, and — crucially — wires
    # the result into the INTEGRATION ledger so the cross-team checks
    # (driveline torque, HV voltage, thermal, mount loads) finally include
    # powertrain. This is what makes their traditional, siloed flow obsolete.
    st.markdown("---")
    st.markdown("### 🔗 Make it the single source of truth")
    st.markdown(
        '<p class="hint" style="margin:0 0 6px;">The powertrain numbers you '
        'commit here flow straight into the car-wide <b>INTEGRATION</b> ledger, '
        'so every other sub-team reads the same truth — no more re-keying '
        'the spreadsheet, screenshotting a spec sheet, or finding out at '
        'assembly that the motor torque overloads the driveline. Each panel '
        'below replaces something the team still does by hand.</p>',
        unsafe_allow_html=True)

    # representative motor numbers for the integration tools; defaults are
    # FSAE-EV-typical and clearly editable.
    _arch_best_label = (_best.architecture.label() if _best
                        else "Single motor + diff")
    _n_motors = (_best.architecture.n_motors() if _best else 1)

    _pt_tabs = st.tabs([
        "📈 Power & RPM explained",
        "⚙️ Gear ratio & sprocket",
        "🌡️ Cooling rig & fan",
        "📤 Publish to ledger",
        "🔀 Cross-team checks",
        "📋 Live spec sheet",
    ])

    # ---------- shared motor inputs (used across the panels) ----------- #
    # Pull stored Excel params if the team already imported their workbook,
    # so this is pre-filled from their own data when available.
    try:
        _ev_store = getattr(get_store(), "ev_excel_params", {}) or {}
    except Exception:
        _ev_store = {}
    _motor_store = _ev_store.get("motor", {}) if isinstance(_ev_store, dict) else {}
    _pack_store = _ev_store.get("pack", {}) if isinstance(_ev_store, dict) else {}
    _def_peak_tq = float(_motor_store.get("motor_peak_torque_nm", 230.0) or 230.0)
    _def_peak_pw = float(_motor_store.get("motor_peak_power_kw", float(_power_kw)) or _power_kw)
    _def_redline = float(_motor_store.get("motor_max_rpm", 6000.0) or 6000.0)
    _def_redline = min(max(_def_redline, 3000.0), 30000.0)
    _def_hv_v = float(_pack_store.get("pack_voltage_v", 400.0) or 400.0)
    _def_wheel_r = float(_motor_store.get("wheel_diam_in", 18.0) or 18.0) * 0.0254 / 2.0
    if not (0.15 <= _def_wheel_r <= 0.30):
        _def_wheel_r = 0.228

    with _pt_tabs[0]:
        _power_and_rpm(app, _def_peak_pw, _def_peak_tq, _def_redline, _def_wheel_r)
    with _pt_tabs[1]:
        _gm_pw = _gear_ratio(app, _best, _def_hv_v, _def_peak_pw, _def_peak_tq, _def_redline, _def_wheel_r, _veh_ev)
    with _pt_tabs[2]:
        _cooling_rig(app, _gm_pw)
    with _pt_tabs[3]:
        _publish(app, _def_hv_v, _def_peak_pw, _def_peak_tq, _n_motors)
    with _pt_tabs[4]:
        _cross_team(app)
    with _pt_tabs[5]:
        _spec_sheet(app, _arch_best_label, _def_hv_v, _def_peak_tq, _pack_kwh, _power_kw)


def _ranked_table(app, _base, _best, _cmp, _pack_kwh, _power_kw, _usable_frac):
    """The architectures ranked by event time (s) and energy (kWh), power in kW."""
    import numpy as np
    import plotly.graph_objects as go
    import streamlit as st
    from suspension import units as units_mod
    get_store, publish_export_geometry, unum = app.get_store, app.publish_export_geometry, app.unum

    # ---- ranked comparison table ------------------------------------ #
    st.markdown('<p class="hint" style="margin:8px 0 2px;"><b>Architecture '
                'comparison</b> on the same car & track:</p>', unsafe_allow_html=True)
    _rows = []
    _base_t = (_best.event_time if _best else float("nan"))
    for r in sorted(_cmp.results, key=lambda r: (not r.ok, r.event_time if r.ok else 9e9)):
        if not r.ok or not np.isfinite(r.event_time):
            _rows.append(dict(Architecture=r.architecture.label(), **{
                "Lap (s)": "—", "Event (s)": "run failed", "Δ": "—",
                "Energy (kWh)": "—", "Pack": "—", "Mass (kg)": "—",
                "TV yaw (s/lap)": "—"}))
            continue
        _delta = r.event_time - _base_t
        _fin = ("✓ finishes" if r.finishes_event
                else f"✗ empty @ {r.laps_until_empty:.1f} laps")
        _rows.append(dict(
            Architecture=r.architecture.label() + (" ★" if r is _best else ""),
            **{"Lap (s)": f"{r.lap_time:.2f}",
               "Event (s)": f"{r.event_time:.2f}",
               "Δ": ("best" if abs(_delta) < 1e-6 else f"+{_delta:.2f}"),
               "Energy (kWh)": f"{r.energy_full_event_kwh:.2f}",
               "Pack": _fin, "Mass (kg)": f"{r.effective_mass_kg:.1f}",
               "TV yaw (s/lap)": (f"−{r.tv_yaw_benefit_s:.2f}*"
                                  if r.tv_yaw_benefit_s > 0 else "—")}))
    import pandas as _pd_ev
    st.dataframe(_pd_ev.DataFrame(_rows), hide_index=True, width='stretch')
    if _best:
        st.success(f"Fastest that finishes: **{_best.architecture.label()}** — "
                   f"{_best.event_time:.2f} s event, {_best.energy_full_event_kwh:.2f} kWh "
                   f"of a {_pack_kwh*_usable_frac:.2f} kWh usable pack.")
    st.caption("★ = fastest event time. * the TV-yaw column is an UPPER-BOUND benefit "
               "from left/right torque vectoring, shown separately because a "
               "quasi-steady lap can't resolve closed-loop yaw control — never added "
               "into the lap time above.")

    # ---- energy vs laps: does the pack last? ------------------------ #
    gcol = st.columns(2)
    fe = go.Figure()
    _usable_kwh = _pack_kwh * _usable_frac
    _colors = {"single_diff": "#37e0d0", "two_axle": "#ffb02e", "four_tv": "#ff5a52"}
    _maxlaps = 1
    for r in _cmp.results:
        if not r.ok or not np.isfinite(r.energy_per_lap_kwh) or r.energy_per_lap_kwh <= 0:
            continue
        _nl = int(max(2, min(40, np.ceil(_usable_kwh / r.energy_per_lap_kwh) + 2)))
        _maxlaps = max(_maxlaps, _nl)
        xs = list(range(0, _nl + 1))
        ys = [r.energy_per_lap_kwh * x for x in xs]
        fe.add_trace(go.Scatter(
            x=xs, y=ys, name=r.architecture.label(),
            line=dict(color=_colors.get(r.architecture.value, "#9b8cff"), width=3)))
    fe.add_hline(y=_usable_kwh, line=dict(color="#e7ecf1", dash="dash"),
                 annotation_text="usable pack", annotation_position="top left")
    fe.update_layout(
        title="Cumulative energy vs laps — where each pack runs dry",
        xaxis_title="laps", yaxis_title="energy used (kWh)", height=360,
        paper_bgcolor="rgba(0,0,0,0)", plot_bgcolor="rgba(0,0,0,0)",
        font=dict(color="#cdd6df", size=11), margin=dict(l=0, r=0, t=36, b=0),
        legend=dict(bgcolor="rgba(0,0,0,0)"))
    gcol[0].plotly_chart(fe, width='stretch', key="ev_energy")

    # ---- motor torque/power curve (illustrative deployment) --------- #
    # A representative constant-power envelope: torque falls as 1/wheelspeed
    # above base speed, capped by a traction-limited torque at low speed.
    _v = np.linspace(1, 30, 60)  # m/s
    _wheel_r = 0.228
    _P = float(_power_kw) * 1000.0
    _F_power = _P / np.maximum(_v, 0.5)             # tractive force from power
    _F_tract = float(getattr(_base, "mass", 230.0)) * 9.81 * 1.4  # ~grip-limited
    _F = np.minimum(_F_power, _F_tract)
    _uSpd = units_mod.label("km/h")
    _uF = units_mod.label("N")
    _uPw = units_mod.label("kW")
    _v_kmh = _v * 3.6
    fp = go.Figure()
    fp.add_trace(go.Scatter(
        x=[units_mod.from_metric(v, "km/h") for v in _v_kmh],
        y=[units_mod.from_metric(float(f), "N") for f in _F],
        name="Deployable tractive force",
        line=dict(color="#5ad17a", width=3),
        fill="tozeroy", fillcolor="rgba(90,209,122,0.10)"))
    fp.add_trace(go.Scatter(
        x=[units_mod.from_metric(v, "km/h") for v in _v_kmh],
        y=[units_mod.from_metric(float(f), "N") for f in _F_power],
        name="Power-limited",
        line=dict(color="#6f7d8c", width=1, dash="dot")))
    fp.add_hline(y=units_mod.from_metric(float(_F_tract), "N"),
                 line=dict(color="#ff9f43", dash="dot"),
                 annotation_text="grip limit", annotation_position="top right")
    fp.update_layout(
        title="Tractive force envelope @ {:.1f} {}".format(
            units_mod.from_metric(_power_kw, "kW"), _uPw),
        xaxis_title=f"speed ({_uSpd})",
        yaxis_title=f"force at the tyres ({_uF})", height=360,
        paper_bgcolor="rgba(0,0,0,0)", plot_bgcolor="rgba(0,0,0,0)",
        font=dict(color="#cdd6df", size=11), margin=dict(l=0, r=0, t=36, b=0),
        legend=dict(bgcolor="rgba(0,0,0,0)"))
    gcol[1].plotly_chart(fp, width='stretch', key="ev_torque")

    st.markdown(
        '<p class="hint">The energy plot is the endurance decision: any line that '
        'crosses the dashed pack line before the event distance <b>does not finish</b> '
        'without derating (shedding power, which costs lap time). More motors buy '
        'corner-exit grip and yaw control but carry weight and can draw more energy — '
        'this is exactly the trade your powertrain lead defends to the design judges. '
        'To push further, the same architectures run through the <b>TRANSIENT</b> solver '
        'and correlate in <b>VALIDATION</b> against a real acceleration run.</p>',
        unsafe_allow_html=True)

    if _cmp.warnings or any(r.warnings for r in _cmp.results):
        with st.expander("Notes & honesty flags from the run", expanded=False):
            for w in _cmp.warnings:
                st.caption("• " + w)
            for r in _cmp.results:
                for w in (r.warnings or []):
                    st.caption(f"• [{r.architecture.label()}] {w}")

    # =================================================================== #
    #  MOTOR FACE — DXF EXPORT INPUTS                                      #
    # =================================================================== #
    # These three numbers are what the Mesh & DXF tab needs to draw the
    # motor-mount flange. They live here so the user can see and fill them
    # in the same tab where they do the rest of their powertrain work.
    # publish_export_geometry() is called immediately on every rerun so the
    # DXF tab always has fresh values — no button to press.
    st.markdown("---")
    st.markdown("### 📐 Motor face — DXF export inputs")
    st.markdown(
        '<p class="hint" style="margin:0 0 8px;">The <b>Mesh &amp; DXF</b> panel '
        'draws your motor-mount flange from these three numbers. Fill them in '
        'here and the export unlocks automatically — no separate step.</p>',
        unsafe_allow_html=True)
    # Local default for peak torque — the shared _def_peak_tq is defined
    # later (inside the _pt_tabs block), so read the same store directly
    # here to stay self-contained and avoid a forward reference.
    try:
        _mf_store = getattr(get_store(), "ev_excel_params", {}) or {}
        _mf_motor = _mf_store.get("motor", {}) if isinstance(_mf_store, dict) else {}
        _mf_def_tq = float(_mf_motor.get("motor_peak_torque_nm", 230.0) or 230.0)
    except Exception:
        _mf_def_tq = 230.0
    with st.expander("📐 Enter motor face dimensions", expanded=True):
        _mf_cols = st.columns(4)
        _mf_bore = unum(_mf_cols[0], "Motor bore ⌀ (mm)", 10.0, 500.0, float(st.session_state.get("_mf_bore_mm", 80.0)), 'mm', step=1.0, key="mf_bore_mm", help="Inner bore diameter of the motor face — the central clearance "
                 "hole the shaft passes through. From your motor datasheet.")
        _mf_pcd = unum(_mf_cols[1], "Bolt PCD (mm)", 20.0, 800.0, float(st.session_state.get("_mf_pcd_mm", 160.0)), 'mm', step=1.0, key="mf_pcd_mm", help="Pitch-circle diameter of the motor-face bolt pattern. "
                 "From the motor datasheet or measured face-to-face.")
        _mf_nbolts = int(_mf_cols[2].number_input(
            "Number of bolts",
            min_value=2, max_value=12,
            value=int(st.session_state.get("_mf_n_bolts", 4)),
            step=1, key="mf_n_bolts",
            help="Bolt count on the motor-face flange — typically 4 for FSAE motors."))
        _mf_tq = unum(_mf_cols[3], "Peak torque (N·m)", 1.0, 2000.0, float(st.session_state.get("_mf_peak_tq", _mf_def_tq)), 'N·m', step=5.0, key="mf_peak_tq", help="Motor peak torque used to size the flange wall thickness. "
                 "Matches the value on your motor datasheet.")
        # Cache the values so they survive reruns without the expander open
        st.session_state["_mf_bore_mm"] = _mf_bore
        st.session_state["_mf_pcd_mm"]  = _mf_pcd
        st.session_state["_mf_n_bolts"] = _mf_nbolts
        st.session_state["_mf_peak_tq"] = _mf_tq
        # Publish immediately — the DXF tab reads this every rerun
        if _mf_bore > 0 and _mf_pcd > 0:
            try:
                publish_export_geometry("powertrain", {
                    "bore_d_mm":      round(float(_mf_bore), 1),
                    "pcd_mm":         round(float(_mf_pcd), 1),
                    "n_bolts":        int(_mf_nbolts),
                    "hole_d_mm":      9.0,
                    "peak_torque_nm": float(_mf_tq) if _mf_tq > 0 else None,
                    "source":         "EV Powertrain tab — motor face inputs",
                })
                st.success(
                    f"✓ Motor face locked in: ⌀{_mf_bore:g} mm bore, "
                    f"{_mf_pcd:g} mm PCD, {_mf_nbolts} bolts, "
                    f"{_mf_tq:g} N·m — the Mesh & DXF panel will now draw "
                    "the flange.")
            except Exception as _mf_err:
                st.warning(f"Couldn't publish motor face geometry: {_mf_err}")
        else:
            st.info("Enter bore diameter and bolt PCD above to unlock the DXF export.")


def _power_and_rpm(app, _def_peak_pw, _def_peak_tq, _def_redline, _def_wheel_r):
    """What limits what: power, torque and engine-style speed limits on one curve. Torque in N*m, power in kW, speed in rpm,
    wheel radius in m."""
    import streamlit as st
    from suspension import pt_integration as pti_mod
    unum, record_activity, metric = app.unum, app.record_activity, app.metric

    #  PANEL 0 — Power & RPM explained  (kills the chat-thread confusion) #
    # Resolves the exact misunderstanding between the chassis and powertrain
    # leads: "are we limiting rpm to 7k because power can't exceed 80 kW?" and
    # "peak 80 kW AND 80 kW continuous, not sure how that works." Both are
    # answered here with the team's own numbers, on one curve, so nobody has
    # to litigate it in Discord again.
    st.markdown(
        '<p class="hint" style="margin:0 0 6px;">A motor\u2019s <b>power cap and '
        'its RPM limit are two different things</b>, and that trips teams up '
        'constantly. Set your three datasheet numbers and KinematiK draws the '
        'real envelope: where peak power is reached (<b>base speed</b>), how '
        'torque falls while power stays flat to redline, and what '
        '<b>peak vs continuous</b> actually means under the FSAE 80 kW cap.</p>',
        unsafe_allow_html=True)

    mcol = st.columns(4)
    _me_tq = unum(mcol[0], "Peak torque (N·m)", 20.0, 600.0,
                  _def_peak_tq, "N·m", step=5.0, key="pti_me_tq")
    _me_pw = unum(mcol[1], "Peak power (kW)", 10.0, 200.0,
                  _def_peak_pw, "kW", step=5.0, key="pti_me_pw")
    _me_rl = mcol[2].number_input("Redline (rpm)", 3000.0, 30000.0,
                                  value=_def_redline, step=500.0, key="pti_me_rl")
    _me_cont = mcol[3].slider("Continuous power (% of peak)", 30, 100, 70, 5,
                              key="pti_me_cont",
                              help="What cooling lets you sustain. Always ≤ peak "
                                   "— this is the thermal limit, set by the "
                                   "cooling rig, not a separate higher number.")

    try:
        _env = pti_mod.motor_envelope(
            _me_tq, _me_pw, _me_rl,
            continuous_frac=_me_cont / 100.0)
        _envelope_plot(app, _env)

        # --- the two plain-language answers ----------------------- #
        st.markdown("##### Does capping power cap RPM?")
        st.info(_env.explanation())
        st.markdown("##### What does 'peak vs continuous' mean?")
        st.info(_env.peak_vs_continuous_note())
        if _env.over_cap:
            for _nt in _env.notes:
                if "exceeds the FSAE" in _nt:
                    st.error(_nt)

        # --- myth buster: user types their assumption, math checks it --- #
        st.markdown("##### Myth buster")
        st.markdown(
            '<p class="hint" style="margin:0 0 8px;">Type any assumption '
            'about this motor \u2014 RPM limits, power caps, torque at a speed, '
            'top speed, continuous power \u2014 and the math will tell you '
            'whether it holds against these numbers. No AI.</p>',
            unsafe_allow_html=True)

        _fd_ctx = float(st.session_state.get("_pti_final_drive", 3.5))

        _mb_col1, _mb_col2 = st.columns([5, 1])
        _mb_input = _mb_col1.text_input(
            "Your assumption",
            placeholder='e.g. "80 kW cap means we limit RPM to 7000" '
                        'or "torque at 5000 rpm is 150 Nm"',
            label_visibility="collapsed",
            key="pti_myth_input")
        _mb_check = _mb_col2.button(
            "Check it \u2192", key="pti_myth_btn", width='stretch')

        _vcfg_mb = {
            "myth":    dict(label="\u274c Myth",    bg="#1f1214", border="#5a2422",
                           accent="#ff5a52", badge_bg="#3d1a18"),
            "depends": dict(label="\u26a0\ufe0f Depends", bg="#171510", border="#5a4317",
                           accent="#ffb02e", badge_bg="#3a2c10"),
            "true":    dict(label="\u2705 True",    bg="#0f1c1a", border="#1f4d49",
                           accent="#37e0d0", badge_bg="#0e2a27"),
            "unknown": dict(label="\u2753 Unknown",  bg="#131318", border="#303050",
                           accent="#9b8cff", badge_bg="#1a1a2e"),
        }

        def _render_verdict_card(claim_text, result):
            _v = _vcfg_mb.get(result.verdict, _vcfg_mb["unknown"])
            import re as _re2
            _hl = _re2.sub(
                r'(\b\d[\d\s,.]*(?:kW|rpm|km/h|N\u00b7m|%|:\d)?)',
                lambda m: (
                    '<span style="font-family:\'JetBrains Mono\',monospace;'
                    'font-weight:600;color:' + _v["accent"] + ';">'
                    + m.group() + '</span>'),
                result.explanation)
            st.markdown(
                f'<div style="background:{_v["bg"]};border:1px solid {_v["border"]};'
                f'border-left:3px solid {_v["accent"]};border-radius:12px;'
                f'padding:.85rem 1.1rem;margin:.4rem 0;">'
                f'<div style="display:flex;align-items:center;gap:.6rem;margin-bottom:.45rem;">'
                f'<span style="font-family:\'JetBrains Mono\',monospace;font-size:.68rem;'
                f'font-weight:700;letter-spacing:.1em;text-transform:uppercase;'
                f'background:{_v["badge_bg"]};color:{_v["accent"]};'
                f'border:1px solid {_v["border"]};border-radius:6px;'
                f'padding:.15rem .5rem;white-space:nowrap;flex:0 0 auto;">{_v["label"]}</span>'
                f'<span style="font-size:.85rem;font-style:italic;color:#8d99a6;">'
                f'\u201c{claim_text}\u201d</span></div>'
                f'<p style="margin:0;font-size:.83rem;line-height:1.65;color:#c4cdd6;">{_hl}</p>'
                f'</div>',
                unsafe_allow_html=True)

        # show result for the current input
        _checked_input = st.session_state.get("pti_myth_checked_input", "")
        _checked_result = st.session_state.get("pti_myth_checked_result", None)

        if _mb_check and _mb_input.strip():
            _result = pti_mod.check_assumption(
                _mb_input, _env,
                gear_final_drive=_fd_ctx,
                wheel_r_m=_def_wheel_r)
            st.session_state["pti_myth_checked_input"] = _mb_input
            st.session_state["pti_myth_checked_result"] = _result
            _checked_input = _mb_input
            _checked_result = _result
        elif _mb_check and not _mb_input.strip():
            st.caption("Type an assumption first.")

        if _checked_result is not None:
            _render_verdict_card(_checked_input, _checked_result)

        # reference myths (collapsed)
        with st.expander("Reference — known myths for these numbers", expanded=False):
            _ref_checks = pti_mod.power_rpm_myth_checks(
                _env, gear_final_drive=_fd_ctx, wheel_r_m=_def_wheel_r)
            for _rc in _ref_checks:
                _rv = _vcfg_mb.get(_rc.verdict, _vcfg_mb["unknown"])
                import re as _re3
                _rhl = _re3.sub(
                    r'(\b\d[\d\s,.]*(?:kW|rpm|km/h|N\u00b7m|%|:\d)?)',
                    lambda m: (
                        '<span style="font-family:\'JetBrains Mono\',monospace;'
                        'font-weight:600;color:' + _rv["accent"] + ';">'
                        + m.group() + '</span>'),
                    _rc.correction)
                st.markdown(
                    f'<div style="background:{_rv["bg"]};border:1px solid {_rv["border"]};'
                    f'border-left:3px solid {_rv["accent"]};border-radius:10px;'
                    f'padding:.75rem 1rem;margin:.35rem 0;">'
                    f'<div style="display:flex;align-items:center;gap:.5rem;margin-bottom:.35rem;">'
                    f'<span style="font-family:\'JetBrains Mono\',monospace;font-size:.65rem;'
                    f'font-weight:700;letter-spacing:.1em;text-transform:uppercase;'
                    f'background:{_rv["badge_bg"]};color:{_rv["accent"]};'
                    f'border:1px solid {_rv["border"]};border-radius:5px;'
                    f'padding:.12rem .45rem;white-space:nowrap;flex:0 0 auto;">{_rv["label"]}</span>'
                    f'<span style="font-size:.84rem;font-weight:600;color:#e7ecf1;">{_rc.claim}</span></div>'
                    f'<p style="margin:0;font-size:.8rem;line-height:1.6;color:#a8b4bf;">{_rhl}</p>'
                    f'</div>',
                    unsafe_allow_html=True)
        st.caption("Share this tab in the channel instead of re-explaining: it "
                   "answers the power-vs-rpm and peak-vs-continuous questions "
                   "with the actual motor numbers, so the thread doesn\u2019t "
                   "happen twice.")
    except Exception as _mee:
        st.warning(f"Motor envelope unavailable: {_mee}")


def _envelope_plot(app, _env):
    """Torque (N*m) and power (kW) over motor speed (rpm)."""
    import streamlit as st
    from suspension import units as units_mod
    metric, record_activity = app.metric, app.record_activity

    # Make the live envelope available to the cross-discipline
    # myth-buster (Integration tab) so powertrain claims typed there
    # check against the same numbers shown here.
    st.session_state["pti_last_envelope"] = _env

    # --- dual-axis torque + power vs RPM ---------------------- #
    # Torque axis respects the active unit system (N·m or lbf·ft).
    _tq_label = units_mod.label("N·m")        # "N·m" or "lbf·ft"
    _pw_label = units_mod.label("kW")          # "kW"  or "hp"
    _tq_values = [units_mod.from_metric(float(v), "N·m")
                   for v in _env.torque_nm]
    _pw_values = list(_env.power_kw)           # kW stays on right axis
    import plotly.graph_objects as _go_m
    fm = _go_m.Figure()
    fm.add_trace(_go_m.Scatter(
        x=_env.rpm, y=_tq_values,
        name=f"Torque ({_tq_label})",
        line=dict(color="#37e0d0", width=3)))
    fm.add_trace(_go_m.Scatter(
        x=_env.rpm, y=_pw_values, name=f"Power ({_pw_label})", yaxis="y2",
        line=dict(color="#ff9f43", width=3)))
    # FSAE cap line on the power axis
    fm.add_trace(_go_m.Scatter(
        x=[_env.rpm.min(), _env.rpm.max()],
        y=[_env.rule_cap_kw, _env.rule_cap_kw], yaxis="y2",
        name=f"FSAE {_env.rule_cap_kw:.0f} kW cap", mode="lines",
        line=dict(color="#ff5a52", width=1.5, dash="dash")))
    # continuous power band
    fm.add_trace(_go_m.Scatter(
        x=[_env.rpm.min(), _env.rpm.max()],
        y=[_env.continuous_power_kw, _env.continuous_power_kw], yaxis="y2",
        name=f"Continuous {_env.continuous_power_kw:.0f} kW", mode="lines",
        line=dict(color="#9b8cff", width=1.5, dash="dot")))
    # base-speed marker
    fm.add_vline(x=_env.base_speed_rpm,
                 line=dict(color="#e7ecf1", width=1.2, dash="dot"),
                 annotation_text=f"base speed {_env.base_speed_rpm:.0f} rpm",
                 annotation_position="top")
    fm.update_layout(
        title="Motor envelope — power flat to redline, torque falls; "
              "power ≠ rpm limit",
        xaxis_title="motor speed (rpm)",
        yaxis=dict(title=f"torque ({_tq_label})", color="#37e0d0"),
        yaxis2=dict(title=f"power ({_pw_label})", color="#ff9f43",
                    overlaying="y", side="right"),
        height=380, paper_bgcolor="rgba(0,0,0,0)",
        plot_bgcolor="rgba(0,0,0,0)", font=dict(color="#cdd6df", size=11),
        margin=dict(l=0, r=0, t=80, b=0),
        legend=dict(bgcolor="rgba(0,0,0,0)", orientation="h",
                    yanchor="bottom", y=1.02))
    st.plotly_chart(fm, width='stretch', key="pti_envelope")

    _em = st.columns(4)
    _em[0].markdown(metric("Base speed",
        f"{_env.base_speed_rpm:.0f}", "rpm"), unsafe_allow_html=True)
    _em[1].markdown(metric("Power @ redline",
        f"{_env.power_at_redline_kw():.0f}", "kW"), unsafe_allow_html=True)
    _em[2].markdown(metric("Peak (usable)",
        f"{_env.peak_power_kw:.0f}", "kW"), unsafe_allow_html=True)
    _em[3].markdown(metric("Continuous",
        f"{_env.continuous_power_kw:.0f}", "kW"), unsafe_allow_html=True)

    try:
        record_activity(
            "powertrain", "calculation",
            f"Motor envelope: base speed {_env.base_speed_rpm:.0f} rpm, "
            f"peak {_env.peak_power_kw:.0f} kW, continuous "
            f"{_env.continuous_power_kw:.0f} kW vs "
            f"{_env.rule_cap_kw:.0f} kW FSAE cap"
            f"{' (OVER CAP)' if getattr(_env,'over_cap',False) else ''}")
    except Exception:
        pass


def _gear_ratio(app, _best, _def_hv_v, _def_peak_pw, _def_peak_tq, _def_redline, _def_wheel_r, _veh_ev):
    """Gear ratio and sprockets. Torque in N*m, power in kW, speed in rpm, wheel radius in m, voltage in V. Returns the motor's
    peak power in kW, which the cooling panel starts from."""
    import numpy as np
    import streamlit as st
    from suspension import laptime as lap_mod
    from suspension import pt_integration as pti_mod
    unum, metric = app.unum, app.metric

    #  PANEL 1 — Gear-ratio solver + sprocket                             #
    st.markdown(
        '<p class="hint" style="margin:0 0 6px;">The <b>gear-ratio '
        'solver</b> sweeps final-drive ratios against '
        'your real motor curve and the actual car mass, then picks the optimum '
        'for what you\u2019re chasing. Pick the objective, set the motor, and read '
        'the winner \u2014 then size the output-shaft sprocket and get the tooth '
        'force your FEA has to clear (the slide-4 task).</p>',
        unsafe_allow_html=True)

    gcol = st.columns(4)
    _gm_tq = unum(gcol[0], "Motor peak torque (N·m)", 20.0, 600.0,
                  _def_peak_tq, "N·m", step=5.0, key="pti_gm_tq")
    _gm_pw = unum(gcol[1], "Motor peak power (kW)", 10.0, 200.0,
                  _def_peak_pw, "kW", step=5.0, key="pti_gm_pw")
    _gm_rl = gcol[2].number_input("Redline (rpm)", 3000.0, 30000.0,
                                  value=_def_redline, step=500.0,
                                  key="pti_gm_rl")
    _gm_wr = unum(gcol[3], "Loaded wheel radius (m)", 0.15, 0.30,
                  _def_wheel_r, "m", step=0.005, fmt="%.3f", key="pti_gm_wr")

    gcol2 = st.columns(4)
    _g_obj_label = gcol2[0].selectbox(
        "Optimise for", [o.label() for o in pti_mod.GearObjective],
        index=2, key="pti_g_obj",
        help="Acceleration wants a shorter (numerically larger) ratio; top "
             "speed a taller one; balanced is the autocross/endurance pick.")
    _g_obj = next(o for o in pti_mod.GearObjective
                  if o.label() == _g_obj_label)
    _g_lo = gcol2[1].number_input("Sweep from", 1.5, 8.0, value=2.5,
                                  step=0.25, key="pti_g_lo")
    _g_hi = gcol2[2].number_input("Sweep to", 1.5, 10.0, value=5.0,
                                  step=0.25, key="pti_g_hi")
    _g_n = int(gcol2[3].number_input("Steps", 4, 30, value=11, step=1,
                                     key="pti_g_n"))

    try:
        _mmap = lap_mod.MotorMap.from_peak(
            _gm_tq, _gm_pw, _gm_rl, final_drive=3.5, wheel_radius_m=_gm_wr)
        _veh_mass = float(getattr(_veh_ev, "mass_kg", None)
                          or st.session_state.vp.get("mass_kg", 230.0) or 230.0)
        # add the architecture mass delta so the gear choice is on the
        # actual car the user is comparing
        if _best is not None:
            _veh_mass = float(_best.effective_mass_kg)
        _solver = pti_mod.GearRatioSolver(
            _mmap, mass_kg=_veh_mass, wheel_r_m=_gm_wr,
            drivetrain_eff=0.90, mu=1.4)
        _ratios = list(np.linspace(min(_g_lo, _g_hi), max(_g_lo, _g_hi), _g_n))
        _sweep = _solver.sweep(_ratios, _g_obj)

        import pandas as _pd_g
        st.dataframe(_pd_g.DataFrame(_sweep.as_table()),
                     hide_index=True, width='stretch')
        if _sweep.best is not None:
            _b = _sweep.best
            st.success(
                f"Best final drive for **{_g_obj.label()}**: "
                f"**{_b.final_drive:.2f}:1** — 0–75 m in {_b.accel_0_75_s:.2f} s, "
                f"top speed {_b.top_speed_kmh:.0f} km/h "
                f"({'redline-limited' if _b.redline_limited else 'power/drag-limited'}).")
            for _nt in _b.notes:
                st.caption("• " + _nt)
            # stash the chosen ratio for the other panels / ledger
            st.session_state["_pti_final_drive"] = float(_b.final_drive)
            st.session_state["_pti_peak_tq"] = float(_gm_tq)
            st.session_state["_pti_peak_pw"] = float(_gm_pw)
            st.session_state["_pti_hv_v"] = float(_def_hv_v)

        # --- sprocket / output-shaft design (slide 4) ------------- #
        st.markdown("##### Output-shaft sprocket")
        scol = st.columns(3)
        _chain_label = scol[0].selectbox(
            "Chain", list(pti_mod.CHAIN_PITCH_MM.keys()), index=1,
            key="pti_chain")
        _motor_teeth = int(scol[1].number_input(
            "Motor pinion teeth", 9, 30, value=14, step=1, key="pti_pinion"))
        _fd_for_sprk = float(st.session_state.get(
            "_pti_final_drive", _sweep.best.final_drive if _sweep.best else 3.5))
        scol[2].metric("Designing for ratio", f"{_fd_for_sprk:.2f}:1")

        _sd = pti_mod.sprocket_design(
            _fd_for_sprk, _gm_tq, _chain_label, motor_sprocket_teeth=_motor_teeth)
        _sm = st.columns(4)
        _sm[0].markdown(metric("Driven teeth",
            f"{_sd.driven_sprocket_teeth}", ""), unsafe_allow_html=True)
        _sm[1].markdown(metric("Driven pitch Ø",
            f"{_sd.driven_pitch_dia_mm:.0f}", "mm"), unsafe_allow_html=True)
        _sm[2].markdown(metric("Chain tension",
            f"{_sd.chain_tension_n:.0f}", "N"), unsafe_allow_html=True)
        _sm[3].markdown(metric("Tooth force (FEA)",
            f"{_sd.tooth_force_n:.0f}", "N"), unsafe_allow_html=True)
        _out_tq = pti_mod.driveline_peak_torque_nm(_fd_for_sprk, _gm_tq)
        st.caption(
            f"Actual integer-tooth ratio {_sd.actual_ratio:.2f}:1 "
            f"({_motor_teeth}→{_sd.driven_sprocket_teeth} teeth). "
            f"Output-shaft peak torque ≈ **{_out_tq:.0f} N·m** — that\u2019s the "
            f"load the sprocket FEA and the driveline rating must clear. "
            f"The **{_sd.tooth_force_n:.0f} N** tooth force is your FEA input.")
        for _w in _sd.warnings:
            st.warning(_w)
        st.session_state["_pti_out_torque"] = float(_out_tq)
        st.session_state["_pti_sprocket"] = dict(
            motor=_motor_teeth, driven=_sd.driven_sprocket_teeth,
            tension=float(_sd.chain_tension_n))
    except Exception as _ge:
        st.warning(f"Gear solver unavailable: {_ge}")
    return _gm_pw


def _cooling_rig(app, _gm_pw):
    """Heat to get rid of on a cooling rig, and the fan for it: motor and pack power in kW."""
    import numpy as np
    import streamlit as st
    from suspension import pt_integration as pti_mod
    unum = app.unum
    publish_export_geometry = app.publish_export_geometry
    record_activity = app.record_activity
    metric = app.metric
    uslider = app.uslider

    #  PANEL 2 — Cooling test rig + SPAL fan operating point             #
    st.markdown(
        '<p class="hint" style="margin:0 0 6px;">The <b>cooling test rig</b> '
        'exists to pin down one number: how much the coolant '
        'loop resists flow. KinematiK takes the rig\u2019s <b>SPAL VA14-AP11/C-34A</b> '
        'fan curve, crosses it with that loop restriction to find the real '
        'operating airflow, and checks it against the heat your motor and pack '
        'actually reject. The placeholder radiator CAD stops being a guess.</p>',
        unsafe_allow_html=True)

    ccol = st.columns(4)
    _heat_default = pti_mod.estimate_motor_heat_w(
        float(_gm_pw))
    _heat_w = unum(ccol[0], "Heat to reject — motor+inverter (W)", 200.0, 20000.0, float(round(_heat_default, 0)), 'W', step=100.0, key="pti_heat", help="Estimated from (1−efficiency) over an endurance duty cycle; "
             "replace with a measured dyno/thermal number when you have it.")
    _pack_heat_w = unum(ccol[1], "Pack heat add (W)", 0.0, 10000.0, 600.0, 'W', step=100.0, key="pti_packheat", help="Accumulator joule heating that shares the loop, if any.")
    _rig_flow = unum(ccol[2], "Rig measured flow (m³/h)", 50.0, 700.0, 400.0, 'm³/h', step=10.0, key="pti_rigflow", help="A point you read off the cooling test rig: airflow…")
    _rig_dp = unum(ccol[3], "…at static pressure (Pa)", 10.0, 349.0, 150.0, 'Pa', step=10.0, key="pti_rigdp", help="…and the static pressure at that flow. "
        "KinematiK backs out the loop restriction k = Δp/Q².")

    ccol2 = st.columns(2)
    _air_dt = uslider(ccol2[0], "Design air-side ΔT (°C)", 5, 40, 20, '°C', step=1, is_delta=True, key="pti_airdt", help="Temperature rise of the air through the "
                                   "radiator core at the design point.")
    try:
        _fan = pti_mod.FanCurve.spal_default()
        _k = pti_mod.system_k_from_point(_rig_flow, _rig_dp)
        _op = pti_mod.cooling_operating_point(
            _fan, _k, heat_to_reject_w=float(_heat_w + _pack_heat_w),
            air_delta_t_c=float(_air_dt))

        # fan curve + system curve + operating point plot
        import plotly.graph_objects as _go_c
        _qs = np.linspace(0, _fan.flow_m3h.max(), 200)
        fc = _go_c.Figure()
        fc.add_trace(_go_c.Scatter(
            x=_fan.flow_m3h, y=_fan.dp_pa, name="SPAL fan curve",
            line=dict(color="#37e0d0", width=3)))
        fc.add_trace(_go_c.Scatter(
            x=_qs, y=_k * _qs * _qs, name="System resistance (your loop)",
            line=dict(color="#ff9f43", width=2, dash="dot")))
        fc.add_trace(_go_c.Scatter(
            x=[_op.flow_m3h], y=[_op.static_pressure_pa],
            name="Operating point", mode="markers",
            marker=dict(color="#ff5a52", size=12, symbol="x")))
        fc.update_layout(
            title="Fan vs loop — where the cooling actually runs",
            xaxis_title="airflow (m³/h)", yaxis_title="static pressure (Pa)",
            height=340, paper_bgcolor="rgba(0,0,0,0)",
            plot_bgcolor="rgba(0,0,0,0)", font=dict(color="#cdd6df", size=11),
            margin=dict(l=0, r=0, t=36, b=0),
            legend=dict(bgcolor="rgba(0,0,0,0)"))
        ccol2[1].plotly_chart(fc, width='stretch', key="pti_fan")

        _om = st.columns(4)
        _om[0].markdown(metric("Operating airflow",
            f"{_op.flow_m3h:.0f}", "m³/h"), unsafe_allow_html=True)
        _om[1].markdown(metric("= airflow",
            f"{_op.flow_cms:.3f}", "m³/s"), unsafe_allow_html=True)
        _om[2].markdown(metric("Cooling capacity",
            f"{_op.cooling_capacity_w:.0f}", "W"), unsafe_allow_html=True)
        _om[3].markdown(metric("Margin",
            f"{_op.margin_w:+.0f}", "W"), unsafe_allow_html=True)

        try:
            record_activity(
                "cooling", "condition",
                f"Heat load {(_heat_w+_pack_heat_w):.0f} W "
                f"(motor+inverter {_heat_w:.0f} W, pack {_pack_heat_w:.0f} W), "
                f"air-side ΔT {_air_dt:g}°C, rig point "
                f"{_rig_flow:g} m³/h @ {_rig_dp:g} Pa")
            record_activity(
                "cooling", "calculation",
                f"Cooling operating point: {_op.flow_m3h:.0f} m³/h, "
                f"capacity {_op.cooling_capacity_w:.0f} W, margin "
                f"{_op.margin_w:+.0f} W "
                f"({'adequate' if _op.adequate else 'UNDER-COOLED'})")
        except Exception:
            pass

        if _op.adequate:
            st.success(
                f"At {_op.flow_m3h:.0f} m³/h the fan carries "
                f"{_op.cooling_capacity_w:.0f} W vs {_heat_w+_pack_heat_w:.0f} W "
                f"needed — **adequate** with {_op.margin_w:.0f} W to spare.")
        else:
            st.error(
                f"**Under-cooled by {-_op.margin_w:.0f} W.** The loop is too "
                "restrictive for this fan at the design ΔT.")
        for _w in _op.warnings:
            st.caption("• " + _w)
        # stash cooling airflow requirement for the ledger publish
        st.session_state["_pti_cooling_cms"] = float(_op.flow_cms)
        st.session_state["_pti_heat_w"] = float(_heat_w)
        st.caption("This airflow is what powertrain *requires*; publishing it "
                   "to the ledger lets the cross-team thermal check confirm "
                   "the cooling package can actually move it.")
    except Exception as _ce:
        st.warning(f"Cooling operating point unavailable: {_ce}")

    # ---- Radiator core face — DXF export inputs ------------------- #
    # The Cooling Mesh & DXF tab draws the radiator core face from
    # these two numbers. They live here alongside the rig inputs so the
    # user enters all cooling geometry in one place.
    st.markdown("---")
    st.markdown("#### 📐 Radiator core face — DXF export inputs")
    st.markdown(
        '<p class="hint" style="margin:0 0 8px;">The <b>Mesh &amp; DXF</b> panel '
        'draws your radiator core face from these dimensions. Fill them in '
        'once and the export unlocks automatically.</p>',
        unsafe_allow_html=True)
    _rc_cols = st.columns(3)
    _rc_w = unum(_rc_cols[0], "Core width (mm)", 50.0, 1000.0, float(st.session_state.get("_rc_w_mm", 280.0)), 'mm', step=5.0, key="rc_w_mm", help="Width of the radiator core face — the dimension across the "
             "car. From your radiator datasheet or sizing calculation.")
    _rc_h = unum(_rc_cols[1], "Core height (mm)", 50.0, 1000.0, float(st.session_state.get("_rc_h_mm", 200.0)), 'mm', step=5.0, key="rc_h_mm", help="Height of the radiator core face. Together with width this "
             "defines the cross-section the DXF will draw.")
    _rc_depth = unum(_rc_cols[2], "Core depth (mm)", 0.0, 200.0, float(st.session_state.get("_rc_depth_mm", 32.0)), 'mm', step=1.0, key="rc_depth_mm", help="Radiator core depth (thickness). Used for notes on the DXF "
             "— does not change the 2D face outline.")
    st.session_state["_rc_w_mm"]     = _rc_w
    st.session_state["_rc_h_mm"]     = _rc_h
    st.session_state["_rc_depth_mm"] = _rc_depth
    if _rc_w > 0 and _rc_h > 0:
        try:
            publish_export_geometry("cooling", {
                "core_w_mm":    round(float(_rc_w), 1),
                "core_h_mm":    round(float(_rc_h), 1),
                "core_depth_mm": round(float(_rc_depth), 1) or None,
                "source": "Cooling rig tab — core face inputs",
            })
            st.success(
                f"✓ Radiator core face locked in: {_rc_w:g} × {_rc_h:g} mm "
                f"({_rc_depth:g} mm deep) — the Mesh & DXF panel will now draw "
                "the core face.")
        except Exception as _rc_err:
            st.warning(f"Couldn't publish radiator core geometry: {_rc_err}")
    else:
        st.info("Enter core width and height above to unlock the cooling DXF export.")


def _publish(app, _def_hv_v, _def_peak_pw, _def_peak_tq, _n_motors):
    """Send the powertrain's numbers to the integration ledger: torque in N*m, power in kW, voltage in V."""
    import streamlit as st
    from suspension import interfaces as interfaces_mod
    from suspension import pt_integration as pti_mod
    unum, publish_ledger = app.unum, app.publish_ledger

    #  PANEL 3 — Publish powertrain to the integration ledger           #
    st.markdown(
        '<p class="hint" style="margin:0 0 6px;">This is the step the team '
        'has been missing. <b>Every other sub-team publishes their numbers to '
        'the ledger; powertrain didn\u2019t</b> — which is exactly why the '
        'miscommunication happens. Press the button and powertrain\u2019s torque, '
        'power, HV voltage, mass, heat and mount loads become visible to the '
        'whole car, and the cross-team checks start including you.</p>',
        unsafe_allow_html=True)

    pcol = st.columns(4)
    _pub_tq = unum(pcol[0], "Peak motor torque (N·m)", 20.0, 600.0,
                   float(st.session_state.get("_pti_peak_tq", _def_peak_tq)),
                   "N·m", step=5.0, key="pti_pub_tq")
    _pub_out_tq = unum(pcol[1], "Output-shaft torque (N·m)", 20.0, 3000.0,
                       float(st.session_state.get("_pti_out_torque",
                             pti_mod.driveline_peak_torque_nm(3.5, _pub_tq))),
                       "N·m", step=10.0, key="pti_pub_outtq",
                       help="Peak torque after the gear reduction — what the "
                            "driveline must survive. From the gear panel.")
    _pub_pw = unum(pcol[2], "Peak power (kW)", 10.0, 200.0,
                   float(st.session_state.get("_pti_peak_pw", _def_peak_pw)),
                   "kW", step=5.0, key="pti_pub_pw",
                   help="Motor's declared peak. May exceed the FSAE 80 kW "
                        "tractive cap — the car must electronically limit to "
                        "80 kW, which the envelope and rules checks enforce.")
    _pub_hv = unum(pcol[3], "HV voltage (V)", 60.0, 600.0,
                   float(st.session_state.get("_pti_hv_v", _def_hv_v)),
                   "V", step=4.0, key="pti_pub_hv")

    pcol2 = st.columns(4)
    _pub_mass = unum(pcol2[0], "Motor+drivetrain mass (kg)", 5.0, 80.0,
                     18.0 + 6.0 * (_n_motors - 1), "kg", step=0.5,
                     key="pti_pub_mass")
    _pub_heat = unum(pcol2[1], "Heat reject (W)", 100.0, 20000.0,
                     float(st.session_state.get("_pti_heat_w",
                           pti_mod.estimate_motor_heat_w(_pub_pw))),
                     "W", step=100.0, key="pti_pub_heat")
    _pub_cool = unum(pcol2[2], "Cooling airflow req (m³/s)", 0.0, 2.0, float(st.session_state.get("_pti_cooling_cms", 0.10)), 'm³/s', step=0.01, fmt="%.3f", key="pti_pub_cool")
    _pub_mounts = int(pcol2[3].number_input(
        "Mount points", 2, 8, value=4, step=1, key="pti_pub_mounts"))

    pcol3 = st.columns(3)
    _pub_mount_load = unum(pcol3[0], "Peak mount load (N)", 100.0, 20000.0,
                           float(round(_pub_out_tq / 0.15, 0)), "N", step=100.0,
                           key="pti_pub_mountload",
                           help="Peak reaction the motor/diff mount feeds into "
                                "the chassis (≈ torque / mount arm). The chassis "
                                "check compares this to what they designed for.")
    _pub_owner = pcol3[1].text_input("Owner", value="", key="pti_pub_owner",
                                     placeholder="who owns these numbers")
    _pub_est = pcol3[2].checkbox("These are estimates", value=True,
                                 key="pti_pub_est",
                                 help="Leave on until the numbers come from CAD "
                                      "/ measurement. The board flags estimates "
                                      "so nothing looks more certain than it is.")
    _pub_rationale = st.text_input(
        "Rationale (the 'why' judges ask for)", value="", key="pti_pub_why",
        placeholder="e.g. torque from motor datasheet peak; mass from CAD; "
                    "heat from endurance duty estimate")

    if st.button("📤 Publish powertrain to the INTEGRATION ledger",
                 key="pti_publish", type="primary"):
        try:
            _led_pt = interfaces_mod.IntegrationLedger.from_dict(
                st.session_state.ledger)
            _it = (_led_pt.get("powertrain")
                   or interfaces_mod.SubsystemInterface(name="powertrain"))
            _it.peak_torque_nm = float(_pub_tq)
            _it.peak_power_kw = float(_pub_pw)
            _it.voltage_v = float(_pub_hv)
            _it.mass_kg = float(_pub_mass)
            _it.heat_reject_w = float(_pub_heat)
            _it.cooling_airflow_cms = float(_pub_cool)
            _it.mount_load_n = float(_pub_mount_load)
            _it.mount_points = int(_pub_mounts)
            _it.mounts_on = "chassis"
            _it.is_estimate = bool(_pub_est)
            _it.owner = _pub_owner
            _it.rationale = _pub_rationale
            import datetime as _dt_pt
            _it.updated_on = _dt_pt.date.today().isoformat()
            _led_pt.set(_it)
            # also record the driveline torque limit so the check has a
            # rating to compare the output torque against
            _led_pt.driveline_torque_limit_nm = float(_pub_out_tq)
            publish_ledger(_led_pt.as_dict())
            if float(_pub_pw) > pti_mod.FSAE_TRACTIVE_POWER_CAP_KW + 1e-6:
                st.error(
                    f"⚠️ Declared peak power {_pub_pw:.0f} kW exceeds the FSAE "
                    f"{pti_mod.FSAE_TRACTIVE_POWER_CAP_KW:.0f} kW tractive cap. "
                    "The controller must limit tractive power to 80 kW — "
                    "publish the capped figure so the whole team plans to the "
                    "real ceiling.")
            st.success(
                f"Published. Powertrain now declares {_pub_tq:.0f} N·m motor "
                f"torque, {_pub_pw:.0f} kW, {_pub_hv:.0f} V, {_pub_mass:.1f} kg, "
                f"{_pub_heat:.0f} W heat. The driveline-torque, HV-voltage, "
                "thermal and mount-load checks now include powertrain — see the "
                "Cross-team checks tab and the INTEGRATION tab.")
            st.rerun()
        except Exception as _pe:
            st.warning(f"Couldn't publish: {_pe}")


def _cross_team(app):
    """What the powertrain does to the other subteams, from the ledger (each finding carries its own units)."""
    import streamlit as st
    from suspension import interfaces as interfaces_mod

    #  PANEL 4 — Cross-team checks (powertrain's findings, live)         #
    st.markdown(
        '<p class="hint" style="margin:0 0 6px;">The cross-team physics checks '
        'that touch powertrain, run live against whatever\u2019s in the ledger right '
        'now. Red is a real conflict to resolve <i>before</i> assembly; this is '
        'the miscommunication, made visible.</p>',
        unsafe_allow_html=True)
    try:
        _led_chk = interfaces_mod.IntegrationLedger.from_dict(
            st.session_state.ledger)
        _all_find = _led_chk.check_all()
        _pt_find = interfaces_mod.findings_for(_all_find, "powertrain")
        if not _led_chk.get("powertrain") or not _led_chk.get("powertrain").declared_fields():
            st.info("Powertrain hasn\u2019t published anything yet — use the "
                    "**Publish to ledger** tab first, then these checks light up.")
        elif not _pt_find:
            st.success("No powertrain-related findings — nothing flagged.")
        else:
            _sev_icon = {"fail": "🔴", "warn": "🟠", "missing": "🟡",
                         "info": "🔵", "ok": "🟢"}
            for _f in sorted(_pt_find,
                             key=lambda f: {"fail": 0, "warn": 1, "missing": 2,
                                            "info": 3, "ok": 4}.get(
                                            str(getattr(f.severity, "value",
                                                f.severity)), 5)):
                _sv = str(getattr(_f.severity, "value", _f.severity))
                _ic = _sev_icon.get(_sv, "•")
                _who = ", ".join(_f.subsystems) if _f.subsystems else "—"
                st.markdown(f"{_ic} **{_f.check}** ({_who}) — {_f.message}")
        st.caption("Full car-wide view, including non-powertrain rules, lives "
                   "in the INTEGRATION tab.")
    except Exception as _ke:
        st.warning(f"Couldn't run cross-team checks: {_ke}")


def _spec_sheet(app, _arch_best_label, _def_hv_v, _def_peak_tq, _pack_kwh, _power_kw):
    """One page with the numbers: energy in kWh, power in kW, voltage in V, torque in N*m."""
    import streamlit as st
    from suspension import dfmea as dfmea_mod
    from suspension import interfaces as interfaces_mod
    from suspension import pt_integration as pti_mod

    #  PANEL 5 — Live spec sheet (replaces the screenshot)              #
    st.markdown(
        '<p class="hint" style="margin:0 0 6px;">The <b>Design EV Spec Sheet</b>, '
        'generated from the numbers you\u2019ve committed instead of a screenshot '
        'that goes stale the moment anything changes. Export it for a design '
        'review; it always reflects the current ledger.</p>',
        unsafe_allow_html=True)
    try:
        _led_spec = interfaces_mod.IntegrationLedger.from_dict(
            st.session_state.ledger)
        _pt_iface = _led_spec.get("powertrain")
        _spr = st.session_state.get("_pti_sprocket", {})
        _spec_rows = pti_mod.powertrain_spec_sheet(
            architecture=_arch_best_label,
            power_kw=float(getattr(_pt_iface, "peak_power_kw", None)
                           or _power_kw),
            peak_torque_nm=float(getattr(_pt_iface, "peak_torque_nm", None)
                                 or st.session_state.get("_pti_peak_tq", _def_peak_tq)),
            hv_voltage_v=float(getattr(_pt_iface, "voltage_v", None)
                               or _def_hv_v),
            pack_kwh=float(_pack_kwh),
            final_drive=float(st.session_state.get("_pti_final_drive", 3.5)),
            motor_teeth=_spr.get("motor"),
            driven_teeth=_spr.get("driven"),
            chain_tension_n=_spr.get("tension"),
            driveline_torque_nm=st.session_state.get("_pti_out_torque"),
            motor_mass_kg=float(getattr(_pt_iface, "mass_kg", None) or 0) or None,
            heat_reject_w=float(getattr(_pt_iface, "heat_reject_w", None) or 0) or None,
            cooling_flow_cms=float(getattr(_pt_iface, "cooling_airflow_cms", None) or 0) or None,
            is_estimate=bool(getattr(_pt_iface, "is_estimate", True)),
        )
        import pandas as _pd_s
        _spec_df = _pd_s.DataFrame(_spec_rows)
        st.dataframe(_spec_df, hide_index=True, width='stretch')
        st.download_button(
            "⬇️ Download spec sheet (CSV)",
            data=_spec_df.to_csv(index=False).encode("utf-8"),
            file_name="FSAE_EV_Powertrain_Spec_Sheet.csv",
            mime="text/csv", key="pti_spec_dl")
        if _pt_iface is None or not _pt_iface.declared_fields():
            st.info("Publish to the ledger first for a fully-populated, "
                    "single-source-of-truth spec sheet.")

        # --- answer slide 9: auto-fill the DFMEA from this analysis --- #
        st.markdown("##### Stop hand-writing the DFMEA")
        st.markdown(
            '<p class="hint" style="margin:0 0 6px;">The team\u2019s open question '
            'is whether DFMEAs are worth the time. They are when the tool fills '
            'them: KinematiK turns the analysis above \u2014 chain tension, cooling '
            'margin, mount load \u2014 into ready-to-edit DFMEA rows with the real '
            'numbers already in the cause and evidence fields. You edit real '
            'rows on the <b>DFMEA</b> tab instead of starting from blank.</p>',
            unsafe_allow_html=True)
        if st.button("➕ Auto-fill DFMEA rows from this analysis",
                     key="pti_dfmea_gen"):
            try:
                _spr2 = st.session_state.get("_pti_sprocket", {})
                _sd_obj = None
                if _spr2:
                    _sd_obj = pti_mod.sprocket_design(
                        float(st.session_state.get("_pti_final_drive", 3.5)),
                        float(st.session_state.get("_pti_peak_tq", _def_peak_tq)),
                        motor_sprocket_teeth=int(_spr2.get("motor", 14)))
                _cool_obj = None
                try:
                    _fan2 = pti_mod.FanCurve.spal_default()
                    _k2 = pti_mod.system_k_from_point(
                        float(st.session_state.get("pti_rigflow", 400.0)),
                        float(st.session_state.get("pti_rigdp", 150.0)))
                    _cool_obj = pti_mod.cooling_operating_point(
                        _fan2, _k2,
                        heat_to_reject_w=float(st.session_state.get("_pti_heat_w", 2000.0)),
                        air_delta_t_c=float(st.session_state.get("pti_airdt", 20)))
                except Exception as _ce:
                    st.warning(f"No cooling rows were added: the fan operating point could not be worked out ({_ce}).")
                _new_rows = pti_mod.dfmea_rows_from_analysis(
                    sprocket=_sd_obj, cooling=_cool_obj,
                    output_torque_nm=st.session_state.get("_pti_out_torque"),
                    mount_load_n=(float(getattr(_pt_iface, "mount_load_n", 0) or 0)
                                  or None),
                    owner=str(getattr(_pt_iface, "owner", "") or ""))
                if "dfmea_rows" not in st.session_state:
                    st.session_state.dfmea_rows = dfmea_mod.seed_rows()
                st.session_state.dfmea_rows = (
                    st.session_state.dfmea_rows + _new_rows)
                st.success(
                    f"Added {len(_new_rows)} evidence-backed rows to the DFMEA "
                    "tab — open it to review and assign owners/dates.")
            except Exception as _de:
                st.warning(f"Couldn't generate DFMEA rows: {_de}")
    except Exception as _se:
        st.warning(f"Couldn't build the spec sheet: {_se}")
