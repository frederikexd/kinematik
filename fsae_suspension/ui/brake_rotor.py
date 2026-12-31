# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/brake_rotor.py — rotor temperature, rotor choice and export, in the Brakes tab
# ============================================================================
"""Brakes view: how hot the rotor gets in one stop and over a run, which rotor to pick, and the mesh and DXF export. The math is in
suspension/brake_thermal.py."""
from __future__ import annotations


def render(app, _bt, _mass, kin):
    """The Brakes ▸ Rotor thermal view. `_bt` is the imported brake_thermal
    module (already verified present by the caller), `_mass` the live car mass,
    `kin` the current kinematics object for the optional lap-sim coupling."""
    import streamlit as st
    from suspension import lapsim as lapsim_mod
    from suspension import units as units_mod
    from suspension.dynamics import VehicleDynamics, VehicleParams
    unum = app.unum
    umetric = app.umetric
    uval = app.uval
    uconv_series = app.uconv_series
    record_activity = app.record_activity
    _kk_frame_tag = app.kk_frame_tag

    _bt_mod_le = _bt.lap_brake_energy
    st.markdown(
        '<p class="hint"><b>Triage your Ansys runs.</b> This is a fast 0-D '
        'energy balance — single-mass rotor, the same lumped-thermal approach '
        'as the tyre model — so you can sweep dozens of rotor geometries here '
        'in milliseconds and only mesh the 2–3 survivors. It is <b>not</b> an '
        'FEA: no temperature field, no coning, no vane flow, no stress. Use it '
        'to <b>narrow the design space</b>, then take the short-list to Ansys.</p>',
        unsafe_allow_html=True)

    _tc = st.columns(4)
    _uSpd = units_mod.label("km/h")
    _uLen = units_mod.label("mm")
    _tk_v0_disp = _tc[0].number_input(
        f"Stop from ({_uSpd})", units_mod.from_metric(40.0, "km/h"),
        units_mod.from_metric(140.0, "km/h"),
        value=units_mod.from_metric(100.0, "km/h"),
        step=units_mod.from_metric_delta(5.0, "km/h"),
        help="Top speed of the hardest single stop on track.")
    _tk_v0 = units_mod.to_metric(_tk_v0_disp, "km/h")   # km/h (model takes km/h→/3.6)
    _tk_bias = _tc[1].slider("Front bias (%)", 50, 80,
                             int(st.session_state.get("brake_front_bias_pct", 62)),
                             1, help="Front axle's share of braking energy — from "
                             "the Bias & lock-up view.") / 100.0
    _tk_dia_disp = _tc[2].number_input(
        f"Rotor ⌀ ({_uLen})", units_mod.from_metric(180.0, "mm"),
        units_mod.from_metric(320.0, "mm"), value=units_mod.from_metric(220.0, "mm"),
        step=units_mod.from_metric_delta(5.0, "mm"), key="bt_dia")
    _tk_dia = units_mod.to_metric(_tk_dia_disp, "mm")
    _tk_th_disp = _tc[3].number_input(
        f"Rotor thickness ({_uLen})", units_mod.from_metric(3.0, "mm"),
        units_mod.from_metric(12.0, "mm"), value=units_mod.from_metric(5.0, "mm"),
        step=units_mod.from_metric_delta(0.5, "mm"),
        format="%.2f" if units_mod.is_us() else "%.1f", key="bt_th")
    _tk_th = units_mod.to_metric(_tk_th_disp, "mm")

    _tc2 = st.columns(4)
    _tk_vent = _tc2[0].slider("Vented fraction", 0.0, 0.6, 0.0, 0.05,
                              help="0 = solid disc. Raise to approximate the "
                              "material removed by cooling vanes/slots.")
    _tk_area = _tc2[1].slider("Cooling-area factor", 1.5, 10.0, 2.4, 0.1,
                              help="≈2 = both faces of a solid disc; the vented car discs "
                              "checked so far came out 6 to 9. Work it out in 'Rotor wetted area from "
                              "measurements' below.")
    from ui import rotor_area as _ra_ui
    _ra_ui.render(_tk_dia, float(_tk_area))
    from ui import brake_options as _bo_ui
    _bo_mat = st.session_state.get("bt_mat", "grey_cast_iron")
    _rotor_share = _bo_ui.heat_split(_tk_dia, _bo_mat)
    _pad_share = 0.10 if _rotor_share is None else 1.0 - _rotor_share
    _rotor_share = 0.90 if _rotor_share is None else _rotor_share
    # If the lap-sim button ran on the previous rerun, it parked results in
    # staging keys. Apply them to the widget keys HERE — before the widgets are
    # instantiated — which is the only point Streamlit allows writing a widget's
    # state key. Then clear the staging flag so manual edits aren't overwritten.
    if st.session_state.pop("brake_lap_apply", False):
        if "brake_lap_pwr" in st.session_state:
            st.session_state["bt_pwr"] = st.session_state["brake_lap_pwr"]
        if "brake_lap_air" in st.session_state:
            st.session_state["bt_air"] = units_mod.from_metric(
                st.session_state["brake_lap_air"], "km/h")
    st.session_state.setdefault("bt_pwr", 1200.0)
    st.session_state.setdefault("bt_air", units_mod.from_metric(55.0, "km/h"))
    _tk_pwr = _tc2[2].number_input("Avg brake power / front rotor",
                                   200.0, 8000.0, step=100.0, key="bt_pwr",
                                   help="Time-averaged power into ONE front rotor "
                                   "over the stint. Type it, or pull it from a lap "
                                   "sim below.")
    _uAir = units_mod.label("km/h")
    _tk_air_disp = _tc2[3].number_input(
        f"Airflow speed ({_uAir})",
        units_mod.from_metric(20.0, "km/h"),
        units_mod.from_metric(120.0, "km/h"),
        step=units_mod.from_metric_delta(5.0, "km/h"),
        key="bt_air",
        help="Representative car speed during braking — "
        "sets convection. Auto-filled from the lap sim's "
        "mean braking speed.")
    _tk_air = units_mod.to_metric(_tk_air_disp, "km/h")   # km/h (model takes km/h→/3.6)

    # ---- pull the average braking power straight from a lap sim -----------
    st.markdown('<p class="hint" style="margin:6px 0 2px;border-top:1px solid '
                'var(--line);padding-top:8px;"><b>Or compute it from a real lap</b> '
                '— the velocity trace already implies exactly how much energy the '
                'brakes dump per lap.</p>', unsafe_allow_html=True)
    if st.button("Run lap sim → average braking power", key="bt_runlap"):
        try:
            _vd_b = VehicleDynamics(
                VehicleParams(**{k: v for k, v in st.session_state.vp.items()
                                 if k in VehicleParams.__dataclass_fields__}),
                front_kin=kin, rear_kin=globals().get("rear_kin", kin),
                tire=globals().get("_live_tire_lap"))
            _lp = lapsim_mod.LapSimParams(mass=float(_mass))
            _sim_b = lapsim_mod.LapSimulator(_vd_b, params=_lp)
            _res_b = _sim_b.simulate(lapsim_mod.autocross_track(laps=1))
            if _res_b.ok:
                _lbe = _bt_mod_le(
                    _res_b.distance, _res_b.speed, mass_kg=float(_mass),
                    front_bias=_tk_bias, lap_time_s=_res_b.lap_time,
                    long_g=_res_b.long_g, heat_to_rotor=_rotor_share)
                st.session_state["brake_lap_pwr"] = float(min(max(
                    round(_lbe.p_front_avg_w, 0), 200.0), 8000.0))
                st.session_state["brake_lap_air"] = float(min(max(
                    round(_lbe.v_brake_mean_ms * 3.6, 0), 20.0), 120.0))
                st.session_state["brake_lap_apply"] = True
                st.session_state["brake_lap_meta"] = (
                    f"{_res_b.lap_time:.1f} s lap · {uval(_lbe.q_lap_j/1000, 'kJ')} "
                    f"braking/lap · {_lbe.n_brake_samples} brake samples · peak "
                    f"{uval(_lbe.p_front_peak_w/1000, 'kW')}/rotor")
                st.rerun()
            else:
                st.warning("Lap sim couldn't run on the default autocross with "
                           "this car — type the average power instead.")
        except Exception as _le:
            st.warning(f"Couldn't run the lap sim ({_le}). Type the average power "
                       "instead.")
    _lap_heat_trace(app, _bt, _mass, _pad_share, _rotor_share, _tk_air, _tk_area, _tk_bias, _tk_dia, _tk_pwr,
        _tk_th, _tk_v0, _tk_vent)


def _lap_heat_trace(app, _bt, _mass, _pad_share, _rotor_share, _tk_air, _tk_area, _tk_bias, _tk_dia, _tk_pwr, _tk_th,
                    _tk_v0, _tk_vent):
    """Rotor and pad temperature over a lap (C), from mass in kg, speed in m/s and power in kW."""
    import streamlit as st
    from suspension import units as units_mod
    from ui import brake_options as _bo_ui
    record_activity, uconv_series, umetric = app.record_activity, app.uconv_series, app.umetric

    if st.session_state.get("brake_lap_meta"):
        st.caption("From lap sim: " + st.session_state["brake_lap_meta"]
                   + ". Power & airflow above are filled from this lap.")

    _bt_params = _bt.BrakeThermalParams(area_factor=float(_tk_area), heat_to_rotor=_rotor_share)
    _bt_model = _bt.BrakeThermalModel(_bt_params)

    _single = _bt_model.single_stop(
        mass_kg=_mass, v0_ms=_tk_v0 / 3.6, front_bias=_tk_bias,
        diameter_mm=_tk_dia, thickness_mm=_tk_th, vented_fraction=_tk_vent)
    _equil = _bt_model.equilibrium(
        p_brake_avg_w=_tk_pwr, v_work_ms=_tk_air / 3.6, diameter_mm=_tk_dia)

    _mt = st.columns(4)
    umetric(_mt[0], "Energy / front rotor", _single.q_per_rotor_j / 1000, "kJ",
            help="Kinetic energy this one rotor absorbs in the stop.")
    umetric(_mt[1], "Rotor mass (est)", _single.rotor_mass_kg, "kg", fmt="{:.2f}",
            help="First-order friction-ring mass from ⌀, thickness and vented "
            "fraction — a thermal-capacity estimate, not a CAD mass.")
    umetric(_mt[2], "Single-stop peak", _single.T_peak_c, "°C",
            help="Bulk temperature after one stop from a cold rotor.")
    umetric(_mt[3], "Endurance equilibrium", _equil.T_equilibrium_c, "°C",
            help="Steady-state temp where convection+radiation balance the "
            "average braking power. This is the fade-relevant number.")

    _eq_disp = units_mod.from_metric(_equil.T_equilibrium_c, "°C")
    _eq_u = units_mod.label("°C")
    if _equil.T_equilibrium_c > 650:
        st.error(f"Equilibrium ~{_eq_disp:.0f} {_eq_u} — grey iron "
                 "fades/glazes hard here. Bigger ⌀, more vent area, or a higher-"
                 "temp rotor material; this geometry likely needs Ansys to confirm "
                 "it survives a stint.")
    elif _equil.T_equilibrium_c > 500:
        st.warning(f"Equilibrium ~{_eq_disp:.0f} {_eq_u} — into the fade-"
                   "risk band for an iron rotor. Worth meshing to check the "
                   "hot-spot, not just the bulk.")
    else:
        st.success(f"Equilibrium ~{_eq_disp:.0f} {_eq_u} — bulk thermal "
                   "load looks manageable. Mesh to confirm the hot-spot and "
                   "coning, but this geometry is a sensible candidate.")

    _sweep = _bt_model.mass_temp_sweep(
        mass_kg=_mass, v0_ms=_tk_v0 / 3.6, front_bias=_tk_bias,
        thickness_mm=_tk_th, dia_min_mm=180.0, dia_max_mm=300.0, n=25,
        vented_fraction=_tk_vent)
    _is_us = units_mod.is_us()
    _mass_disp = _sweep_plot(_is_us, _single, _sweep)
    _ft = st.columns(4)
    _ft_mat = _ft[0].selectbox("Rotor material",
                               list(_bt.ROTOR_MATERIALS.keys()),
                               format_func=lambda k: _bt.ROTOR_MATERIALS[k].name,
                               key="bt_mat")
    _ft_n = _ft[1].number_input("Stops in the test", 3, 30, value=10, step=1,
                                key="bt_nstops")
    _ft_gap = _ft[2].number_input("Cooling gap (s)", 2.0, 20.0, value=6.0,
                                  step=1.0, key="bt_gap",
                                  help="Seconds of cruise-cooling between stops.")
    _ft_duct = _ft[3].slider("Brake-duct airflow gain", 1.0, 3.0, 1.0, 0.1,
                             key="bt_duct", help="1.0 = no duct. A good cooling "
                             "duct raises local airflow 2–3×.")

    # Capture the material + test conditions for the Documentation report.
    try:
        record_activity("brakes", "material",
                        f"Rotor material: {_bt.ROTOR_MATERIALS[_ft_mat].name}")
        record_activity("brakes", "condition",
                        f"Fade test: {int(_ft_n)} stops, {_ft_gap:g}s cooling gap, "
                        f"{_ft_duct:g}× duct airflow")
    except Exception:
        pass

    _tn = _bt.TwoNodeParams(
        rotor_mat=_ft_mat, diameter_mm=_tk_dia, thickness_mm=_tk_th,
        vented_fraction=_tk_vent, area_factor=float(_tk_area),
        duct_gain=float(_ft_duct), pad_heat_fraction=_pad_share)
    _pw, _vs, _dt = _bt.fade_test_power_series(
        mass_kg=_mass, v0_ms=_tk_v0 / 3.6, front_bias=_tk_bias,
        n_stops=int(_ft_n), gap_s=float(_ft_gap))
    _trace = _fade_trace(app, _bt, _dt, _ft_mat, _pw, _tn, _vs)

    _bo_ui.render(_tk_dia, _tk_th, _tk_v0 / 3.6, _single.q_per_rotor_j, _trace.rotor_mass_kg, float(_tk_area),
                  _ft_mat)

    # ---- Material comparison: same test, every material ---------------------
    with st.expander("Compare rotor materials on this exact fade test"):
        _rows = []
        _mc_uT = units_mod.label("°C")
        _mc_uM = "lb" if units_mod.is_us() else "g"
        for _mk in _bt.ROTOR_MATERIALS:
            _tt = _bt.TwoNodeRotorPad(_bt.TwoNodeParams(
                rotor_mat=_mk, diameter_mm=_tk_dia, thickness_mm=_tk_th,
                vented_fraction=_tk_vent, area_factor=float(_tk_area),
                duct_gain=float(_ft_duct), pad_heat_fraction=_pad_share)).simulate(_pw, _dt, v_series=_vs)
            _m = _bt.ROTOR_MATERIALS[_mk]
            _mass_disp = (round(units_mod.from_metric(_tt.rotor_mass_kg, "kg"), 2)
                          if units_mod.is_us() else round(_tt.rotor_mass_kg * 1000))
            _rows.append({
                "Material": _m.name,
                f"Rotor mass ({_mc_uM})": _mass_disp,
                f"Peak rotor ({_mc_uT})": round(
                    units_mod.from_metric(_tt.T_rotor_peak_c, "°C")),
                f"Ceiling ({_mc_uT})": round(
                    units_mod.from_metric(_m.T_max_c, "°C")),
                "Verdict": "⚠ over limit" if _tt.over_material_limit else "ok",
            })
        st.dataframe(_rows, width="stretch", hide_index=True)
        st.caption("Lighter isn't free: carbon-carbon and Al-MMC cut mass hard "
                   "but Al-MMC's low ceiling can be exceeded under heavy braking, "
                   "and carbon only works once it's hot. Read mass AND verdict "
                   "together.")

    # ---- Cooling-duct spec: invert the equilibrium --------------------------
    with st.expander("What cooling duct do I need?"):
        _dt_c = st.columns(2)
        _duct_uT = units_mod.label("°C")
        # Input shows/accepts the active unit; we store the metric value.
        _tgt_default = units_mod.from_metric(500.0, "°C")
        _tgt_lo = units_mod.from_metric(200.0, "°C")
        _tgt_hi = units_mod.from_metric(700.0, "°C")
        _tgt_step = units_mod.from_metric_delta(25.0, "°C")
        _T_tgt_disp = _dt_c[0].number_input(
            f"Target rotor temp ({_duct_uT})", _tgt_lo, _tgt_hi,
            value=_tgt_default, step=_tgt_step, key="bt_ttgt",
            help="Keep the rotor at/below this over the stint.")
        _T_tgt = units_mod.to_metric(_T_tgt_disp, "°C")   # back to °C for the model
        _req = _bt.required_duct_gain(
            p_brake_avg_w=_tk_pwr, v_work_ms=_tk_air / 3.6, diameter_mm=_tk_dia,
            T_target_c=float(_T_tgt))
        if _req["achievable_unducted"]:
            _dt_c[1].success(f"No duct needed — the bare rotor holds "
                             f"{_T_tgt_disp:.0f} {_duct_uT} at this power.")
        else:
            _dt_c[1].warning(f"Need a duct raising airflow ≈"
                             f"{_req['required_duct_gain']:.1f}× "
                             f"(h {_req['h_unducted_w_m2K']:.0f}→"
                             f"{_req['h_needed_w_m2K']:.0f} W/m²K) to hold "
                             f"{_T_tgt_disp:.0f} {_duct_uT}.")

    _rotor_tools(app, _bt, _mass, _pad_share, _rows, _tk_area, _tk_bias, _tk_v0)

    if _single.synthesized:
        st.caption("⚠ Synthesized: equations are exact energy balances, but "
                   "material c_p/density, convection h and the heat-split are "
                   "representative (uncalibrated) values. Right shape, invented "
                   "magnitudes — triage with these, confirm absolute temperatures "
                   "in Ansys.")


def _sweep_plot(_is_us, _single, _sweep):
    """Rotor mass (kg) against peak temperature (C) for every size tried."""
    import plotly.graph_objects as go
    import streamlit as st
    from suspension import units as units_mod
    from ui.shell import AMBER, CYAN, PLOT_LAYOUT

    # mass axis: g in metric, lb in US; temp axis: °C / °F
    _mass_unit_lbl = "lb" if _is_us else "g"
    _tmp_unit_lbl = units_mod.label("°C")
    _dia_unit_lbl = units_mod.label("mm")

    def _mass_disp(kg):
        return units_mod.from_metric(kg, "kg") if _is_us else kg * 1000.0

    def _dia_disp(mm):
        return units_mod.from_metric(mm, "mm")

    _fig_mt = go.Figure()
    _fig_mt.add_trace(go.Scatter(
        x=[_mass_disp(r["rotor_mass_kg"]) for r in _sweep],
        y=[units_mod.from_metric(r["T_peak_c"], "°C") for r in _sweep],
        mode="lines+markers", line=dict(color=AMBER, width=3),
        text=[f"⌀{_dia_disp(r['diameter_mm']):.1f} {_dia_unit_lbl}"
              for r in _sweep],
        hovertemplate="%{text}<br>%{x:.1f} " + _mass_unit_lbl
        + "<br>%{y:.0f} " + _tmp_unit_lbl + "<extra></extra>",
        name="single-stop peak"))
    _fig_mt.add_trace(go.Scatter(
        x=[_mass_disp(_single.rotor_mass_kg)],
        y=[units_mod.from_metric(_single.T_peak_c, "°C")],
        mode="markers", marker=dict(color=CYAN, size=13, symbol="diamond"),
        name="your rotor", hovertemplate="your rotor<extra></extra>"))
    _fig_mt.update_layout(**PLOT_LAYOUT,
                          title="Mass ↔ peak-temp frontier (single stop) — pick "
                          "the knee, mesh those",
                          xaxis_title=f"rotor mass ({_mass_unit_lbl})",
                          yaxis_title=f"single-stop peak temp ({_tmp_unit_lbl})",
                          height=360)
    st.plotly_chart(_fig_mt, width="stretch")

    # ---- Transient: temperature trace through a repeated-stop fade test -----
    st.markdown('<p class="hint" style="margin:10px 0 2px;border-top:1px solid '
                'var(--line);padding-top:10px;"><b>Fade test — does it cook over a '
                'stint?</b> Repeated hard stops with cooling between them. The '
                'single-stop number misses thermal <i>accumulation</i>; this '
                'shows the rotor (and pad) climbing run to run.</p>',
                unsafe_allow_html=True)
    return _mass_disp


def _fade_trace(app, _bt, _dt, _ft_mat, _pw, _tn, _vs):
    """Pad fade over the lap: temperature in C, time step in s."""
    import plotly.graph_objects as go
    import streamlit as st
    from suspension import units as units_mod
    from ui.shell import AMBER, CYAN, PLOT_LAYOUT, RED
    record_activity, uconv_series, umetric = app.record_activity, app.uconv_series, app.umetric

    _trace = _bt.TwoNodeRotorPad(_tn).simulate(_pw, _dt, v_series=_vs)

    _ftm = st.columns(3)
    umetric(_ftm[0], "Rotor peak (fade)", _trace.T_rotor_peak_c, "°C")
    umetric(_ftm[1], "Pad peak (fade)", _trace.T_pad_peak_c, "°C",
            help="Pads fade on THEIR temperature — track this, not just the "
            "rotor.")
    umetric(_ftm[2], "Material ceiling", _trace.material_T_max_c, "°C",
            delta=("OVER" if _trace.over_material_limit else "ok"),
            delta_color=("inverse" if _trace.over_material_limit else "normal"))

    try:
        record_activity(
            "brakes", "calculation",
            f"Fade test result: rotor peak {_trace.T_rotor_peak_c:.0f}°C, "
            f"pad peak {_trace.T_pad_peak_c:.0f}°C vs "
            f"{_bt.ROTOR_MATERIALS[_ft_mat].name} limit "
            f"{_trace.material_T_max_c:.0f}°C "
            f"({'OVER LIMIT' if _trace.over_material_limit else 'within limit'})")
    except Exception:
        pass

    _fig_ft = go.Figure()
    _fig_ft.add_trace(go.Scatter(x=_trace.t_s,
                                 y=uconv_series(_trace.T_rotor_c, "°C"),
                                 mode="lines",
                                 line=dict(color=RED, width=2.5), name="rotor"))
    _fig_ft.add_trace(go.Scatter(x=_trace.t_s,
                                 y=uconv_series(_trace.T_pad_c, "°C"),
                                 mode="lines",
                                 line=dict(color=AMBER, width=2), name="pad"))
    _fig_ft.add_hline(y=units_mod.from_metric(_trace.material_T_max_c, "°C"),
                      line_dash="dot", line_color="#ff5a52",
                      annotation_text=f"{_bt.ROTOR_MATERIALS[_ft_mat].name} limit")
    _fig_ft.update_layout(**PLOT_LAYOUT, title="Fade test — rotor & pad temperature",
                          xaxis_title="time (s)",
                          yaxis_title=units_mod.ulabel("temperature (°C)"),
                          height=340)
    st.plotly_chart(_fig_ft, width="stretch")
    st.caption("How the cooling is set, and how far to trust it (BENCHMARK.md, Brakes). From 4.5 m/s up: the line "
               "measured on an FSAE car's rotor (Auburn), which predicted held-out speeds within 25 %. Standing still: "
               "still-air convection measured on stationary brake discs, within 30 % on discs it was not fitted to and "
               "reading slightly warm. In between: a straight blend nothing has measured, worth about ±10 °C at a "
               "3-minute stop. On a real car the hub, wheel and any wind also cool a parked rotor, so read parked "
               "temperatures as an upper bound.")
    if _trace.over_material_limit:
        st.error(f"Rotor exceeds the {_bt.ROTOR_MATERIALS[_ft_mat].name} service "
                 f"limit ({units_mod.from_metric(_trace.material_T_max_c, '°C'):.0f} "
                 f"{units_mod.label('°C')}) during the test — this "
                 "material/geometry won't survive the stint. Bigger ⌀, vent it, "
                 "add duct airflow, or change material.")

    # ---- 1-D through-thickness: surface spike + crack-risk screen -----------
    with st.expander("🔬 Surface-vs-core gradient & thermal-crack screen "
                     "(1-D through-thickness)"):
        st.markdown('<p class="hint">The lumped trace above is the rotor\'s '
                    '<i>average</i>. In a hard stop the friction <b>surface</b> '
                    'spikes far hotter than the core — and that gradient is what '
                    'cracks rotors. This resolves temperature through the '
                    'thickness (1-D) and screens crack risk from the surface-to-'
                    'core ΔT. Still 1-D: no hot-spot location or vane-root '
                    'stress — that\'s Ansys. A screening number, flagged '
                    'synthesized.</p>', unsafe_allow_html=True)
        _od = _bt.OneDRotor(_tn, n_nodes=12).simulate(_pw, _dt, v_series=_vs)
        _odm = st.columns(4)
        _surf_delta = units_mod.from_metric_delta(
            _od.T_surface_peak_c - _trace.T_rotor_peak_c, "°C")
        #  SIGNED delta, not a hardcoded "+". The friction face must run hotter
        #  than the bulk — that is the whole reason this panel exists. While the
        #  1-D model was shedding heat twice it came out 79 C COLDER, and this
        #  line rendered it as "+-79 vs bulk" directly beneath a help string
        #  promising the face was hotter. A visible contradiction that nobody
        #  caught, because the hardcoded plus made it read as a formatting
        #  oddity rather than a physics failure. Now it prints its own sign, and
        #  says so out loud if it ever goes negative again.
        _surf_warn = "" if _surf_delta >= 0 else "  ⚠ cooler than bulk — check the model"
        umetric(_odm[0], "Surface peak", _od.T_surface_peak_c, "°C",
                delta=f"{_surf_delta:+.0f} vs bulk{_surf_warn}",
                help="The friction face runs this much hotter than the average "
                "the lumped model reports. A NEGATIVE value here is not "
                "physical: heat enters at the face, so it cannot be cooler "
                "than the through-thickness mean.")
        # Peak gradient is a temperature DIFFERENCE — convert factor-only.
        _grad_disp = units_mod.from_metric_delta(_od.dT_gradient_peak_c, "°C")
        _odm[1].metric("Peak gradient", f"{_grad_disp:.0f} {units_mod.label('°C')}",
                       help="Surface minus core — the driver of thermal cracking.")
        umetric(_odm[2], "Thermal stress", _od.sigma_peak_mpa, "MPa",
                help=f"Screening estimate vs ~"
                f"{units_mod.from_metric(_od.sigma_limit_mpa, 'MPa'):.0f} "
                f"{units_mod.label('MPa')} for this material.")
        _risk_color = {"low": "normal", "elevated": "off", "high": "inverse"}
        _odm[3].metric("Crack risk", _od.crack_risk.upper(),
                       delta=("watch" if _od.crack_risk != "low" else "ok"),
                       delta_color=_risk_color.get(_od.crack_risk, "normal"))

        _fig_1d = go.Figure()
        _fig_1d.add_trace(go.Scatter(x=_od.t_s,
                                     y=uconv_series(_od.T_surface_c, "°C"),
                                     mode="lines",
                                     line=dict(color=RED, width=2.5),
                                     name="surface"))
        _fig_1d.add_trace(go.Scatter(x=_od.t_s,
                                     y=uconv_series(_od.T_core_c, "°C"),
                                     mode="lines",
                                     line=dict(color=CYAN, width=2),
                                     name="core"))
        _fig_1d.update_layout(**PLOT_LAYOUT,
                              title="Through-thickness: surface vs core temperature",
                              xaxis_title="time (s)",
                              yaxis_title=units_mod.ulabel("temperature (°C)"),
                              height=320)
        st.plotly_chart(_fig_1d, width="stretch")
        if _od.crack_risk == "high":
            st.error("HIGH thermal-crack risk: the surface-to-core gradient drives "
                     "stress near this material's limit. Thinner section, higher-"
                     "conductivity material, or gentler duty — and definitely mesh "
                     "this one in Ansys before committing.")
        elif _od.crack_risk == "elevated":
            st.warning("Elevated crack risk — worth meshing to check the surface "
                       "stress, not just the bulk temperature.")
    return _trace


def _rotor_tools(app, _bt, _mass, _pad_share, _rows, _tk_area, _tk_bias, _tk_v0):
    """The fade check, the rotor comparison and the optimizer (temperature in C, sizes in mm)."""
    import streamlit as st
    from suspension import analytics as _axn, units as units_mod
    _kk_frame_tag, unum = app.kk_frame_tag, app.unum

    # ---- ROTOR OPTIMISER: own the loop, mesh only the winners ---------------
    st.markdown('<p class="hint" style="margin:12px 0 2px;border-top:2px solid '
                'var(--accent);padding-top:10px;"><b>🎯 Optimise the rotor — '
                'instead of forty Ansys runs.</b> Searches diameter × thickness × '
                'vent × material for the <b>lightest rotor that still survives</b> '
                'your fade test, runs the whole space in ~1 s, and hands you the '
                'winner plus the mass-vs-temp Pareto front. Mesh the 2–3 knee '
                'points — not the whole sweep.</p>', unsafe_allow_html=True)

    _oc = st.columns(4)
    _opt_uT = units_mod.label("°C")
    _opt_Tcon_disp = _oc[0].number_input(
        f"Max allowed rotor temp ({_opt_uT})",
        units_mod.from_metric(300.0, "°C"), units_mod.from_metric(1000.0, "°C"),
        value=units_mod.from_metric(600.0, "°C"),
        step=units_mod.from_metric_delta(25.0, "°C"), key="bt_opt_tcon",
        help="The constraint: peak rotor temp over the fade test must stay "
        "below this.")
    _opt_Tcon = units_mod.to_metric(_opt_Tcon_disp, "°C")
    _opt_mats = _oc[1].multiselect("Materials to search",
                                   list(_bt.ROTOR_MATERIALS.keys()),
                                   default=["grey_cast_iron", "steel"],
                                   format_func=lambda k: _bt.ROTOR_MATERIALS[k].name,
                                   key="bt_opt_mats")
    _opt_nstops = _oc[2].number_input("Fade-test stops", 4, 20, value=8, step=1,
                                      key="bt_opt_nstops")
    _opt_fine = _oc[3].checkbox("Fine grid", value=False, key="bt_opt_fine",
                                help="Denser search (slower, ~3–4 s) for a "
                                "smoother Pareto front.")
    _opt_crack = st.checkbox("Also screen thermal-crack risk (1-D, slower ~8 s)",
                             value=False, key="bt_opt_crack",
                             help="Runs the through-thickness model on every "
                             "candidate too, and rejects HIGH crack-risk "
                             "geometries — narrows the mesh short-list further.")

    # ---- Pin dimensions: optimise material + vent at a KNOWN disc size ------
    # If the team already knows the rotor diameter and thickness (common once the
    # upright/caliper package is frozen), they don't want the lightest disc in the
    # whole space — they want the lightest material + vent combination AT THEIR
    # dimensions. Pinning collapses the diameter and thickness sweeps to a single
    # value each (steps=1), so the optimiser searches only material × vent.
    _opt_pin = st.checkbox(
        "Pin disc dimensions (optimise material + vent only)",
        value=False, key="bt_opt_pin",
        help="Hold diameter and thickness fixed at known values and search only "
             "material and vent fraction. Use this once the disc size is frozen "
             "and you just need to pick material and how much to vent/slot it.")
    _opt_dia_fix = None
    _opt_th_fix = None
    if _opt_pin:
        _pc = st.columns(2)
        _opt_dia_fix = unum(_pc[0], "Rotor diameter (mm)", 180.0, 320.0,
                            float(st.session_state.get("bt_opt_dia_fix", 240.0)),
                            "mm", step=2.0, key="bt_opt_dia_fix",
                            help="Your known outer diameter. Held fixed; the "
                                 "optimiser won't sweep it.")
        _opt_th_fix = unum(_pc[1], "Rotor thickness (mm)", 3.0, 12.0,
                           float(st.session_state.get("bt_opt_th_fix", 5.0)),
                           "mm", step=0.5, key="bt_opt_th_fix",
                           help="Your known disc thickness. Held fixed; the "
                                "optimiser won't sweep it.")
        _opt_vent_steps = st.slider(
            "Vent fractions to search", 2, 9, 6, 1, key="bt_opt_vent_steps",
            help="How many vent fractions (0 → 50%) to evaluate at your fixed "
                 "size. More steps = finer resolution on how much to vent/slot.")

    if st.button("🎯 Optimise rotor", key="bt_opt_run", type="primary"):
        if not _opt_mats:
            st.warning("Pick at least one material to search.")
        else:
            try:
                _axn.engage("brakes", "optimise_rotor")
            except Exception:
                pass
            _spin = ("Searching the design space (with crack screen)…"
                     if _opt_crack else "Searching the design space…")
            with st.spinner(_spin):
                _steps = ((14, 8) if _opt_fine else (10, 6))
                if _opt_pin:
                    # Collapse diameter & thickness to the fixed values (steps=1)
                    # and sweep only vent fraction across the chosen resolution.
                    _opt_kwargs = dict(
                        dia_range=(float(_opt_dia_fix), float(_opt_dia_fix)),
                        dia_steps=1,
                        th_range=(float(_opt_th_fix), float(_opt_th_fix)),
                        th_steps=1,
                        vent_steps=int(_opt_vent_steps),
                    )
                else:
                    _opt_kwargs = dict(dia_steps=_steps[0], th_steps=_steps[1])
                try:
                    _optres = _bt.optimise_rotor(
                        mass_kg=_mass, v0_ms=_tk_v0 / 3.6, front_bias=_tk_bias,
                        T_constraint_c=float(_opt_Tcon), materials=_opt_mats,
                        n_stops=int(_opt_nstops), area_factor=float(_tk_area),
                        duct_gain=float(st.session_state.get("bt_duct", 1.0)),
                        screen_cracks=bool(_opt_crack), pad_heat_fraction=_pad_share, **_opt_kwargs)
                except Exception as _opt_e:
                    try:
                        _axn.error("brakes", _opt_e, kind="optimise_rotor_failed")
                    except Exception:
                        pass
                    raise
            st.session_state["bt_opt_result"] = _optres
            st.session_state["bt_opt_had_crack"] = bool(_opt_crack)
            try:
                _axn.complete("brakes", "optimise_rotor")
            except Exception:
                pass

    _optres = st.session_state.get("bt_opt_result")
    if _optres is not None:
        _uT = units_mod.label("°C")
        _uL = units_mod.label("mm")
        _uM = "lb" if units_mod.is_us() else "g"

        def _T(c):  # absolute temperature
            return units_mod.from_metric(c, "°C")

        _optimizer_result(app, _T, _bt, _opt_nstops, _optres, _rows, _uL, _uM, _uT)


def _optimizer_result(app, _T, _bt, _opt_nstops, _optres, _rows, _uL, _uM, _uT):
    """The rotors the optimizer kept: mass in kg, temperature in C, sizes in mm."""
    import plotly.graph_objects as go
    import streamlit as st
    from suspension import units as units_mod
    from ui.shell import AMBER, CYAN, DIM, PLOT_LAYOUT, RED
    _kk_frame_tag = app.kk_frame_tag

    def _Td(c):  # temperature difference (margin)
        return units_mod.from_metric_delta(c, "°C")

    def _L(mm):
        return units_mod.from_metric(mm, "mm")

    def _M(kg):
        return units_mod.from_metric(kg, "kg") if units_mod.is_us() else kg * 1000.0

    if _optres.best is None:
        st.error(f"No rotor in the searched space stays under "
                 f"{_T(_optres.constraint_c):.0f} {_uT} over {int(_opt_nstops)} "
                 f"stops ({_optres.n_evaluated} candidates checked). Raise the "
                 "temp limit, add brake-duct airflow, vent the rotor, or accept "
                 "a bigger/heavier disc — then re-optimise.")
    else:
        _b = _optres.best
        _bm = _bt.ROTOR_MATERIALS[_b.material]
        st.success(
            f"**Lightest rotor that survives:** {_bm.name}, "
            f"⌀{_L(_b.diameter_mm):.1f} × {_L(_b.thickness_mm):.2f} {_uL}, "
            f"vent {_b.vented_fraction:.0%} → "
            f"**{_M(_b.rotor_mass_kg):.{1 if units_mod.is_us() else 0}f} {_uM}**, "
            f"peak {_T(_b.T_rotor_peak_c):.0f} {_uT} "
            f"({_Td(_b.margin_c):.0f} {_uT} under the {_T(_b.T_limit_c):.0f} "
            f"{_uT} limit). Searched {_optres.n_evaluated} geometries; "
            f"{len(_optres.feasible)} feasible.")

        # Pareto scatter: every candidate, feasible vs not, Pareto front, winner
        _fig_op = go.Figure()
        _infeas = [c for c in _optres.candidates if not c.feasible]
        _feas = _optres.feasible
        if _infeas:
            _fig_op.add_trace(go.Scatter(
                x=[_M(c.rotor_mass_kg) for c in _infeas],
                y=[_T(c.T_rotor_peak_c) for c in _infeas], mode="markers",
                marker=dict(color=DIM, size=5, opacity=0.4),
                name="over limit", hoverinfo="skip"))
        if _feas:
            _fig_op.add_trace(go.Scatter(
                x=[_M(c.rotor_mass_kg) for c in _feas],
                y=[_T(c.T_rotor_peak_c) for c in _feas], mode="markers",
                marker=dict(color=CYAN, size=6, opacity=0.55),
                name="feasible", hoverinfo="skip"))
        _fig_op.add_trace(go.Scatter(
            x=[_M(c.rotor_mass_kg) for c in _optres.pareto],
            y=[_T(c.T_rotor_peak_c) for c in _optres.pareto],
            mode="lines+markers", line=dict(color=AMBER, width=3),
            marker=dict(size=7),
            text=[f"{_bt.ROTOR_MATERIALS[c.material].name} "
                  f"⌀{_L(c.diameter_mm):.1f} {_L(c.thickness_mm):.2f}{_uL} "
                  f"vent{c.vented_fraction:.0%}"
                  for c in _optres.pareto],
            hovertemplate="%{text}<br>%{x:.1f} " + _uM + "<br>%{y:.0f} " + _uT
            + "<extra></extra>",
            name="Pareto front (mesh these)"))
        _fig_op.add_trace(go.Scatter(
            x=[_M(_b.rotor_mass_kg)], y=[_T(_b.T_rotor_peak_c)],
            mode="markers", marker=dict(color=RED, size=15, symbol="star"),
            name="lightest feasible", hovertemplate="winner<extra></extra>"))
        _fig_op.add_hline(y=_T(_optres.constraint_c), line_dash="dash",
                          line_color="#ff5a52",
                          annotation_text=f"limit {_T(_optres.constraint_c):.0f}{_uT}")
        _fig_op.update_layout(**PLOT_LAYOUT,
                              title="Design space — every rotor, the Pareto "
                              "front, and the winner",
                              xaxis_title=f"rotor mass ({_uM})",
                              yaxis_title=f"peak rotor temp over fade test ({_uT})",
                              height=420)
        st.plotly_chart(_fig_op, width="stretch")

        # the handful worth meshing: knee of the feasible Pareto front
        _had_crack = st.session_state.get("bt_opt_had_crack", False)
        _knee = _optres.pareto[:6]
        _uT = units_mod.label("°C")       # °C or °F
        _uL = units_mod.label("mm")       # mm or in
        _uM = units_mod.label("kg")       # kg or lb
        _uS = units_mod.label("MPa")      # MPa or ksi

        def _cT(c_celsius):
            return round(units_mod.from_metric(c_celsius, "°C"))

        def _cL(mm):
            return round(units_mod.from_metric(mm, "mm"), 1)

        _rows = []
        for c in _knee:
            _row = {
                "Material": _bt.ROTOR_MATERIALS[c.material].name,
                f"⌀ ({_uL})": _cL(c.diameter_mm),
                f"Thick ({_uL})": _cL(c.thickness_mm),
                "Vent": f"{c.vented_fraction:.0%}",
                f"Mass ({_uM})": round(
                    units_mod.from_metric(c.rotor_mass_kg, "kg"), 2),
                f"Peak ({_uT})": _cT(c.T_rotor_peak_c),
                # margin is a temperature DIFFERENCE: factor only, no +32 offset
                f"Margin ({_uT})": round(
                    units_mod.from_metric_delta(c.margin_c, "°C")),
            }
            if _had_crack:
                _row[f"Surface ({_uT})"] = _cT(c.T_surface_peak_c)
                _row[f"Stress ({_uS})"] = round(
                    units_mod.from_metric(c.sigma_peak_mpa, "MPa"), 1)
                _row["Crack"] = c.crack_risk
            _rows.append(_row)
        st.markdown("**Short-list to mesh in Ansys** (lightest feasible "
                    "geometries):")
        st.dataframe(_rows, width="stretch", hide_index=True)
        _extra = (" Crack-risk was screened too, so these survivors are clear "
                  "on both bulk temperature AND surface-gradient stress."
                  if _had_crack else "")
        st.caption("These are 0-D/transient survivors — confirm the hot-spot, "
                   "coning and stress in Ansys on this short-list. The model "
                   "found them; the FEA verifies them." + _extra)

        # ---- EXPORT TO CAD (DXF) --------------------------------------- #
        st.markdown("---")
        st.markdown("##### 📐 Export to CAD")
        st.markdown(
            '<p class="hint">Generate a 2-D DXF profile for each short-list '
            'rotor. Drop the file straight into SolidWorks / Fusion 360 / FreeCAD '
            'as a sketch, revolve it to get the 3-D solid, then mesh in Ansys — '
            'zero manual geometry entry.</p>',
            unsafe_allow_html=True)

        _dxf_sel_labels = {
            i: (f"{_bt.ROTOR_MATERIALS[c.material].name} "
                f"⌀{_cL(c.diameter_mm):.1f} × {_cL(c.thickness_mm):.2f} {_uL} "
                f"vent {c.vented_fraction:.0%}")
            for i, c in enumerate(_knee)
        }
        _dxf_pick = st.selectbox(
            "Rotor to export",
            options=list(_dxf_sel_labels.keys()),
            format_func=lambda i: _dxf_sel_labels[i],
            key="bt_dxf_pick",
            help="Pick one of the short-listed geometries; the DXF will contain "
                 "the half-section profile ready for revolution.")

        _rotor_dxf_export(app, _bt, _dxf_pick, _knee)


def _rotor_dxf_export(app, _bt, _dxf_pick, _knee):
    """The chosen rotor as a DXF half section (mm)."""
    import streamlit as st
    from suspension import mem_utils as _mem, units as units_mod
    _kk_frame_tag = app.kk_frame_tag

    def _make_rotor_dxf(cand) -> bytes:
        """Build a minimal DXF R12 with the rotor half-section profile."""
        _dxf_is_us = units_mod.is_us()
        _r_mm   = cand.diameter_mm / 2.0
        _h_mm   = cand.thickness_mm
        _hub_mm = _r_mm * 0.25
        _vnt_mm = _r_mm * cand.vented_fraction

        def _cv(mm_val):
            return units_mod.from_metric(mm_val, "mm")

        r      = _cv(_r_mm)
        h      = _cv(_h_mm)
        hub_r  = _cv(_hub_mm)
        vent_r = _cv(_vnt_mm)
        _gap   = _cv(5.0)
        _th    = _cv(4.0)
        _ts    = _cv(5.5)
        _insunits = "1" if _dxf_is_us else "4"
        _unit_lbl = "in" if _dxf_is_us else "mm"
        mat_name  = _bt.ROTOR_MATERIALS[cand.material].name

        lines = []
        def L(*parts):
            lines.append("".join(str(p) for p in parts))

        L("  0\nSECTION")
        L("  2\nHEADER")
        L("  9\n$ACADVER")
        L("  1\nAC1009")
        L("  9\n$INSUNITS")
        L(" 70\n", _insunits)
        L("  0\nENDSEC")
        L("  0\nSECTION")
        L("  2\nTABLES")
        L("  0\nTABLE")
        L("  2\nLAYER")
        L(" 70\n3")
        for lyr, col in (("PROFILE", 7), ("CENTRELINE", 1), ("ANNOTATION", 3)):
            L("  0\nLAYER")
            L("  2\n", lyr)
            L(" 70\n0")
            L(" 62\n", col)
            L("  6\nCONTINUOUS")
        L("  0\nENDTAB")
        L("  0\nENDSEC")
        L("  0\nSECTION")
        L("  2\nENTITIES")
        profile_pts = [(hub_r, 0.0), (r, 0.0), (r, h), (hub_r, h)]
        L("  0\nPOLYLINE")
        L("  8\nPROFILE")
        L(" 66\n1")
        L(" 70\n1")
        L(" 10\n0.0")
        L(" 20\n0.0")
        L(" 30\n0.0")
        for px, py in profile_pts:
            L("  0\nVERTEX")
            L("  8\nPROFILE")
            L(" 10\n", f"{px:.5f}")
            L(" 20\n", f"{py:.5f}")
            L(" 30\n0.0")
        L("  0\nSEQEND")
        L("  8\nPROFILE")
        L("  0\nLINE")
        L("  8\nCENTRELINE")
        L(" 10\n0.0")
        L(" 20\n", f"{-_gap:.5f}")
        L(" 30\n0.0")
        L(" 11\n", f"{r * 1.1:.5f}")
        L(" 21\n", f"{-_gap:.5f}")
        L(" 31\n0.0")
        if cand.vented_fraction > 0:
            L("  0\nLINE")
            L("  8\nANNOTATION")
            L(" 10\n", f"{vent_r:.5f}")
            L(" 20\n0.0")
            L(" 30\n0.0")
            L(" 11\n", f"{vent_r:.5f}")
            L(" 21\n", f"{h:.5f}")
            L(" 31\n0.0")
        if _dxf_is_us:
            _od_str  = f"OD {r*2:.4f} in  thick {h:.4f} in  vent {cand.vented_fraction:.0%}"
            _hub_str = f"hub bore ~{hub_r*2:.4f} in (25% OD, adjust to PCD)"
            _ax_str  = f"Units: in  |  Revolve about centre-line (Y={-_gap:.4f})"
        else:
            _od_str  = f"OD {r*2:.1f} mm  thick {h:.2f} mm  vent {cand.vented_fraction:.0%}"
            _hub_str = f"hub bore ~{hub_r*2:.1f} mm (25% OD, adjust to PCD)"
            _ax_str  = f"Units: mm  |  Revolve about centre-line (Y={-_gap:.1f})"
        _rotor_ann = [f"KinematiK Rotor - {mat_name}", _od_str, _hub_str, _ax_str]
        _rtag = _kk_frame_tag()
        if _rtag:
            _rotor_ann.append(_rtag)
        for ti, txt in enumerate(_rotor_ann):
            L("  0\nTEXT")
            L("  8\nANNOTATION")
            L(" 10\n0.0")
            L(" 20\n", f"{h + _gap + ti * _ts:.5f}")
            L(" 30\n0.0")
            L(" 40\n", f"{_th:.5f}")
            L("  1\n", txt)
        L("  0\nENDSEC")
        L("  0\nEOF")
        return "\n".join(lines).encode("ascii", errors="replace")

    _dxf_cand = _knee[_dxf_pick]
    _dxf_is_us = units_mod.is_us()
    if _dxf_is_us:
        _fn_d = units_mod.from_metric(_dxf_cand.diameter_mm, "mm")
        _fn_t = units_mod.from_metric(_dxf_cand.thickness_mm, "mm")
        _fn_unit = "in"
    else:
        _fn_d = _dxf_cand.diameter_mm
        _fn_t = _dxf_cand.thickness_mm
        _fn_unit = "mm"
    _dxf_fname = (
        f"rotor_{_bt.ROTOR_MATERIALS[_dxf_cand.material].name}"
        f"_D{_fn_d:.{'3f' if _dxf_is_us else '0f'}}"
        f"_T{_fn_t:.{'4f' if _dxf_is_us else '1f'}}"
        f"_{_fn_unit}"
        f"_V{int(_dxf_cand.vented_fraction*100)}pct.dxf"
    )
    _dxf_bytes = _make_rotor_dxf(_dxf_cand)
    _dxf_col_a, _dxf_col_b = st.columns([2, 3])
    _dxf_col_a.download_button(
        "⬇ Download DXF",
        data=_dxf_bytes,
        file_name=_dxf_fname,
        mime="application/dxf",
        key="bt_dxf_download",
        help=(
            "DXF R12 in inches ($INSUNITS=1) — open in SolidWorks, "
            "Fusion 360, FreeCAD, or AutoCAD. Revolve the profile "
            "around the centre-line to get the 3-D solid."
            if _dxf_is_us else
            "DXF R12 in millimetres ($INSUNITS=4) — open in SolidWorks, "
            "Fusion 360, FreeCAD, or AutoCAD. Revolve the profile "
            "around the centre-line to get the 3-D solid."
        ))
    # Immediately free up the memory holding those DXF text blocks. The
    # del frees it now; the collection is throttled to avoid a per-rerun
    # stall (st.tabs executes this code on every interaction).
    del _dxf_bytes
    _mem.maybe_collect()
    if _dxf_is_us:
        _od_in  = units_mod.from_metric(_dxf_cand.diameter_mm, "mm")
        _th_in  = units_mod.from_metric(_dxf_cand.thickness_mm, "mm")
        _hub_in = units_mod.from_metric(_dxf_cand.diameter_mm * 0.25, "mm")
        _mass_lb = units_mod.from_metric(_dxf_cand.rotor_mass_kg, "kg")
        _Tpk_f  = units_mod.from_metric(_dxf_cand.T_rotor_peak_c, "°C")
        _mg_f   = units_mod.from_metric_delta(_dxf_cand.margin_c, "°C")
        _cfg_lines = [
            "# KinematiK rotor configuration script (imperial)",
            "# Paste into your CAD macro / Python-OCC / FreeCAD script.",
            f"material      = '{_bt.ROTOR_MATERIALS[_dxf_cand.material].name}'",
            f"outer_dia_in  = {_od_in:.5f}   # {_dxf_cand.diameter_mm:.2f} mm",
            f"thickness_in  = {_th_in:.5f}   # {_dxf_cand.thickness_mm:.3f} mm",
            f"vented_frac   = {_dxf_cand.vented_fraction:.3f}",
            f"hub_dia_in    = {_hub_in:.5f}   # ~25% OD, set to actual PCD",
            f"mass_est_lb   = {_mass_lb:.4f}   # {_dxf_cand.rotor_mass_kg:.4f} kg",
            f"T_peak_f      = {_Tpk_f:.1f}   # {_dxf_cand.T_rotor_peak_c:.1f} °C",
            f"margin_f      = {_mg_f:.1f}   # {_dxf_cand.margin_c:.1f} °C",
        ]
    else:
        _cfg_lines = [
            "# KinematiK rotor configuration script (metric)",
            "# Paste into your CAD macro / Python-OCC / FreeCAD script.",
            f"material     = '{_bt.ROTOR_MATERIALS[_dxf_cand.material].name}'",
            f"outer_dia_mm = {_dxf_cand.diameter_mm:.2f}",
            f"thickness_mm = {_dxf_cand.thickness_mm:.3f}",
            f"vented_frac  = {_dxf_cand.vented_fraction:.3f}",
            f"hub_dia_mm   = {_dxf_cand.diameter_mm * 0.25:.2f}  # ~25% OD, set to actual PCD",
            f"mass_est_kg  = {_dxf_cand.rotor_mass_kg:.4f}",
            f"T_peak_c     = {_dxf_cand.T_rotor_peak_c:.1f}",
            f"margin_c     = {_dxf_cand.margin_c:.1f}",
        ]
    _dxf_col_b.download_button(
        "⬇ Download config (.py)",
        data="\n".join(_cfg_lines).encode(),
        file_name=_dxf_fname.replace(".dxf", "_config.py"),
        mime="text/x-python",
        key="bt_dxf_cfg_download",
        help="Drop into your SolidWorks / FreeCAD Python macro or "
             "store alongside the DXF as a record of the design intent.")
