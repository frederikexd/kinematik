# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/lap_electrical.py — can the battery and motor do this lap? In the lap time section
# ============================================================================
"""The electrical check of a lap: does it ask for more than the fuse, the pack or a single cell can give? It reads the electrics
lead's workbook. The math is in suspension/ev_electrical_check.py."""
from __future__ import annotations


def render(app):
    """Draw the check. Returns the road-load inputs for the EV database: car mass in kg, CdA in m^2, rolling resistance and
    drivetrain efficiency (both unitless)."""
    import streamlit as st
    from suspension import ev_electrical_check as elec_check_mod
    from suspension import units as units_mod
    unum, uconv_series, metric, log_decision_now = app.unum, app.uconv_series, app.metric, app.log_decision_now

    with st.expander("⚡ Electrical Feasibility Check", expanded=False):
      st.markdown(
          '<p class="hint">The lap-time sim finds the <i>mechanically</i> fastest lap. '
          'This check tells you whether the <b>electrical system can actually deliver it</b>. '
          'Upload the electrics lead\'s Excel workbook (the pack sheet may be named '
          'Battery Pack Calcs or BatteryPackConfig \u2014 either works, and it is also '
          'found by its row labels if renamed) and the checker will flag any fuse '
          'violations, cell overcurrent, or energy deficits — in plain English, '
          'before you freeze the build.</p>',
          unsafe_allow_html=True)

      _elec_file = st.file_uploader(
          "Upload FSAE_EV_Power_Draw.xlsx (electrics lead's workbook)",
          type=["xlsx"],
          key="elec_check_xlsx",
          help="Needs a pack sheet ('Battery Pack Calcs' or 'BatteryPackConfig'), "
               "plus 'ElecPropulsion' and 'SpeedVsTime'. Sheets are matched by name "
               "or by their row labels, so a renamed tab still resolves. "
               "This is the same file the electrics lead maintains.")

      _elec_col1, _elec_col2 = st.columns(2)
      _elec_mass = unum(_elec_col1, "Vehicle mass incl. driver (kg)", 150.0, 400.0, 230.0, 'kg', step=5.0, key="elec_mass", help="Used to compute acceleration power demand along the lap.")
      _elec_driveff = _elec_col2.slider(
          "Drivetrain efficiency (%)", 70, 98, 90, 1,
          key="elec_driveff",
          help="Combined inverter + motor + gearbox efficiency (%). "
               "Use 90% if unsure.") / 100.0

      _elec_cda = unum(_elec_col1, "Drag CdA (m\u00b2)", 0.0, 3.0, 1.10, 'm²', step=0.05, key="elec_cda", help="Aerodynamic drag area. Match the value used in the lap sim above.")
      _elec_crr = _elec_col2.number_input(
          "Rolling resistance crr", 0.005, 0.05, 0.018, 0.002,
          format="%.3f",
          key="elec_crr",
          help="Tyre rolling resistance coefficient.")

      if _elec_file is not None:
          try:
              _elec_bytes  = _elec_file.read()
              _elec_params = elec_check_mod.ElecParams.from_excel_bytes(_elec_bytes)

              _pc = st.columns(4)
              _pc[0].markdown(metric("Pack voltage",
                  f"{_elec_params.pack_voltage_v:.0f}", "V"), unsafe_allow_html=True)
              _pc[1].markdown(metric("Pack capacity",
                  f"{_elec_params.pack_capacity_ah:.1f}", "Ah"), unsafe_allow_html=True)
              _pc[2].markdown(metric("Fuse rating",
                  f"{_elec_params.fuse_max_a:.0f}", "A"), unsafe_allow_html=True)
              _pc[3].markdown(metric("Usable energy",
                  f"{_elec_params.usable_energy_kwh:.3f}", "kWh"), unsafe_allow_html=True)
              _pc2 = st.columns(4)
              _pc2[0].markdown(metric("Parallel strings",
                  f"{_elec_params.n_parallel}", ""), unsafe_allow_html=True)
              _pc2[1].markdown(metric("Series cells",
                  f"{_elec_params.n_series}", ""), unsafe_allow_html=True)
              _pc2[2].markdown(metric("Cell rating",
                  f"{_elec_params.nominal_cell_current_a:.1f}", "A"), unsafe_allow_html=True)
              _pc2[3].markdown(metric("Fuse power ceiling",
                  f"{_elec_params.max_power_from_fuse_kw:.1f}", "kW"), unsafe_allow_html=True)

              _elec_src = st.radio(
                  "Speed profile to check",
                  ["Use the lap sim result above (if run)",
                   "Use Speed vs Time data from the uploaded Excel"],
                  horizontal=True,
                  key="elec_src_radio",
                  help="The lap sim gives a track-specific profile. "
                       "The Excel SpeedVsTime sheet is the electrics lead's measured/modelled run.")

              _elec_result = None

              if _elec_src.startswith("Use the lap sim"):
                  if st.session_state.get("_run_lap"):
                      try:
                          _lap_v_check = st.session_state.get("_last_lap_v")
                          _lap_s_check = st.session_state.get("_last_lap_s")
                          if _lap_v_check is not None and _lap_s_check is not None:
                              _elec_result = elec_check_mod.check_lap_electrical(
                                  _lap_v_check, _lap_s_check,
                                  _elec_params,
                                  drivetrain_eff=float(_elec_driveff),
                                  vehicle_mass_kg=float(_elec_mass),
                                  drag_cda=float(_elec_cda),
                                  crr=float(_elec_crr),
                              )
                          else:
                              st.info("Run the lap sim first (\u25b6 Run lap-time sim above), "
                                      "then re-open this file uploader to run the electrical check.")
                      except Exception as _ee:
                          st.warning(f"Could not extract lap profile: {_ee}")
                  else:
                      st.info("Run the lap sim first (\u25b6 Run lap-time sim above).")
              else:
                  try:
                      _t_arr, _v_arr = elec_check_mod.load_speed_vs_time_from_bytes(_elec_bytes)
                      # _t_arr = time (s), _v_arr = speed (mph) — already validated ≥2 rows
                      _elec_result = elec_check_mod.check_lap_from_speed_csv(
                          _v_arr, _t_arr, _elec_params,
                          drivetrain_eff=float(_elec_driveff),
                          vehicle_mass_kg=float(_elec_mass),
                          drag_cda=float(_elec_cda),
                          crr=float(_elec_crr),
                      )
                      st.caption(
                          f"SpeedVsTime: {len(_t_arr)} pts, "
                          f"{_t_arr[-1]:.1f} s total, "
                          f"{min(_v_arr):.0f}\u2013{max(_v_arr):.0f} mph.")
                  except ValueError as _ee2:
                      st.error(
                          f"\u274c SpeedVsTime data problem: {_ee2}\n\n"
                          f"Add a sheet named **SpeedVsTime** with **column A = time (s)** "
                          f"and **column B = speed (mph)**, starting from row 2 (row 1 = header)."
                      )
                  except Exception as _ee2:
                      st.warning(f"Could not read SpeedVsTime: {_ee2}")

              if _elec_result is not None:
                  if _elec_result.ok:
                      st.success(_elec_result.summary)
                  else:
                      st.error(_elec_result.summary)

                  _cc = st.columns(3)
                  _fuse_cls = "bad" if _elec_result.fuse_blown else "good"
                  _cc[0].markdown(
                      metric("Peak pack current", f"{_elec_result.peak_current_a:.1f}", "A",
                             _fuse_cls), unsafe_allow_html=True)
                  _cc[0].markdown(
                      f'<span class="tag {_fuse_cls}">'
                      f'{"\U0001f6a8 FUSE LIMIT EXCEEDED" if _elec_result.fuse_blown else "\u2705 Fuse OK"} '
                      f'(limit {_elec_result.fuse_max_a:.0f} A)</span>',
                      unsafe_allow_html=True)

                  _cell_cls = "bad" if _elec_result.cell_overcurrent else "good"
                  _cc[1].markdown(
                      metric("Peak cell current", f"{_elec_result.peak_cell_current_a:.1f}", "A",
                             _cell_cls), unsafe_allow_html=True)
                  _cc[1].markdown(
                      f'<span class="tag {_cell_cls}">'
                      f'{"\u26a0\ufe0f CELL OVERCURRENT" if _elec_result.cell_overcurrent else "\u2705 Cell OK"} '
                      f'(limit {_elec_result.cell_current_limit_a:.1f} A/cell)</span>',
                      unsafe_allow_html=True)

                  _nrg_cls = "bad" if _elec_result.energy_empty else "good"
                  _cc[2].markdown(
                      metric("Lap energy draw", f"{_elec_result.energy_used_kwh:.3f}", "kWh",
                             _nrg_cls), unsafe_allow_html=True)
                  _cc[2].markdown(
                      f'<span class="tag {_nrg_cls}">'
                      f'{"\U0001f6a8 PACK RUNS DRY" if _elec_result.energy_empty else "\u2705 Energy OK"} '
                      f'(usable {_elec_result.usable_energy_kwh:.3f} kWh)</span>',
                      unsafe_allow_html=True)

                  st.write("")
                  _ceil_kmh = _elec_result.max_safe_speed_ms * 3.6
                  _ceil_mph = _ceil_kmh / 1.60934
                  st.markdown(
                      f'<p class="hint" style="border-left:3px solid '
                      f'{"#e74c3c" if _elec_result.fuse_blown else "#37e0d0"};'
                      f'padding-left:10px;">'
                      f'\u26a1 <b>Fuse-limited speed ceiling:</b> '
                      f'{_ceil_kmh:.1f} km/h ({_ceil_mph:.1f} mph) continuous. '
                      f'Above this the {_elec_result.fuse_max_a:.0f} A fuse '
                      f'({_elec_result.max_safe_power_kw:.1f} kW at '
                      f'{_elec_params.pack_voltage_v:.0f} V) is the hard constraint — '
                      f'not the tyres, not the motor.</p>',
                      unsafe_allow_html=True)

                  st.markdown(f"**Fuse:** {_elec_result.fuse_message}")
                  st.markdown(f"**Cells:** {_elec_result.cell_message}")
                  st.markdown(f"**Energy:** {_elec_result.energy_message}")
                  if _elec_result.warnings:
                      for _w in _elec_result.warnings:
                          st.caption(f"\u26a0\ufe0f {_w}")
                  st.markdown(
                      f"Average pack current (traction): "
                      f"**{_elec_result.avg_current_a:.1f} A**")

                  if len(_elec_result.current_profile_a) > 2:
                      import plotly.graph_objects as _go_ec
                      _fig_ec = _go_ec.Figure()
                      _x_ec   = list(range(len(_elec_result.current_profile_a)))
                      _fig_ec.add_trace(_go_ec.Scatter(
                          x=_x_ec, y=list(_elec_result.current_profile_a),
                          name="Pack current (A)",
                          line=dict(color="#3b7cff", width=2),
                          fill="tozeroy", fillcolor="rgba(59,124,255,0.10)"))
                      _fig_ec.add_hline(
                          y=float(_elec_result.fuse_max_a),
                          line=dict(color="#e74c3c", dash="dash", width=2),
                          annotation_text=f"Fuse {_elec_result.fuse_max_a:.0f} A",
                          annotation_position="top right")
                      _fig_ec.add_trace(_go_ec.Scatter(
                          x=_x_ec,
                          y=uconv_series(list(_elec_result.power_profile_kw), "kW"),
                          name=units_mod.ulabel("Electrical power (kW)"), yaxis="y2",
                          line=dict(color="#37e0d0", width=1.5, dash="dot")))
                      _fig_ec.update_layout(
                          title="Pack current & electrical power demand along the lap",
                          xaxis_title="sample (distance proxy)",
                          yaxis=dict(title="current (A)", color="#3b7cff"),
                          yaxis2=dict(title=units_mod.ulabel("power (kW)"), overlaying="y",
                                      side="right", color="#37e0d0"),
                          height=320,
                          paper_bgcolor="rgba(0,0,0,0)", plot_bgcolor="rgba(0,0,0,0)",
                          font=dict(color="#cdd6df", size=11),
                          margin=dict(l=0, r=0, t=36, b=0),
                          legend=dict(bgcolor="rgba(0,0,0,0)"))
                      st.plotly_chart(_fig_ec, width='stretch', key="elec_current_chart")

                  if st.button("Log electrical check to handover", key="log_elec_check"):
                      log_decision_now(
                          "electrics", "Electrical feasibility check",
                          f"'PASS' if _elec_result.ok else 'FAIL': "
                          f"peak {_elec_result.peak_current_a:.1f} A / "
                          f"{_elec_result.fuse_max_a:.0f} A fuse, "
                          f"{_elec_result.energy_used_kwh:.3f} kWh / "
                          f"{_elec_result.usable_energy_kwh:.3f} kWh usable. "
                          f"Ceiling {_elec_result.max_safe_speed_ms * 3.6:.1f} km/h.")
                      st.success("Logged to handover record.")

          except Exception as _elec_err:
              st.error(f"Could not run the electrical check: {_elec_err}")
      else:
          st.markdown(
              '<p class="hint" style="border-left:2px solid #3b7cff; padding-left:10px;">'
              '\U0001f4c2 Upload the electrics lead\'s Excel workbook above to activate this check. '
              'Until then the lap-time number is the <i>mechanical</i> limit only — '
              'the electrical system may not be able to sustain it.</p>',
              unsafe_allow_html=True)
    return _elec_mass, _elec_cda, _elec_crr, _elec_driveff
