# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/ev_database.py — the EV numbers stored in the project, and the lap round trip
# ============================================================================
"""The battery and motor numbers from the electrics lead's workbook, stored in the project, and what this lap asks of them. The math
is in suspension/ev_excel_roundtrip.py."""
from __future__ import annotations


def render(app, _elec_mass, _elec_cda, _elec_crr, _elec_driveff):
    """Draw the section. Car mass in kg, CdA in m^2, rolling resistance and drivetrain efficiency unitless, the same values the
    electrical check uses."""
    import streamlit as st
    from suspension import ev_excel_roundtrip as roundtrip_mod
    from suspension import interfaces as interfaces_mod
    from suspension import units as units_mod
    unum = app.unum
    uconv_series = app.uconv_series
    publish_ledger = app.publish_ledger
    metric = app.metric
    get_store = app.get_store
    get_shared_store = app.get_shared_store
    save_store = app.save_store
    log_decision_now = app.log_decision_now

    with st.expander("🔋 EV Electrical Database & Lap Round-Trip", expanded=False):
      st.markdown(
          '<p class="hint">'
          'Battery pack and motor constants are read once from your '
          '<code>FSAE_EV_Power_Draw.xlsx</code> and stored in the project — '
          'they stay there across sessions, restarts, and team members. '
          'The round-trip calculation uses the stored values instantly; '
          'upload a new workbook only when the electrics lead updates the numbers. '
          'Pack current comes from the road load of this lap (vehicle mass, CdA, '
          'Crr and drivetrain efficiency from the Electrical Feasibility Check '
          'above); motor speed and torque are checked in the gear the workbook '
          'selects (ThermalLoad!B2).'
          '</p>',
          unsafe_allow_html=True)
      # The same vehicle inputs the Electrical Feasibility Check uses, so the two
      # checks cannot disagree about the road load.
      _rt_vehicle = dict(vehicle_mass_kg=float(_elec_mass), drag_cda=float(_elec_cda),
                         crr=float(_elec_crr), drivetrain_eff=float(_elec_driveff))

      # ── Load / display / edit the stored EV params ─────────────────────
      _store_rt = get_store()
      _ev_db: dict = getattr(_store_rt, "ev_excel_params", {}) or {}
      _pack_db: dict  = _ev_db.get("pack",  {})
      _motor_db: dict = _ev_db.get("motor", {})
      _gr_db: list    = _ev_db.get("gear_ratios", [])

      _db_has_data = bool(_pack_db or _motor_db)

      # ── Update-from-xlsx expander ───────────────────────────────────────
      if _db_has_data:
          st.markdown(
              '<p class="hint" style="margin:0 0 8px 0">'
              'The project already has electrical parameters stored. '
              'Upload a new workbook only if the electrics lead has changed the numbers.</p>',
              unsafe_allow_html=True)
      _rt_up = st.file_uploader(
          "FSAE_EV_Power_Draw.xlsx",
          type=["xlsx"],
          key="rt_db_uploader",
          help="Upload once. KinematiK extracts all pack and motor constants and saves "
               "them to the project so you never have to re-upload.")
      if _rt_up is not None:
          _rt_raw = _rt_up.read()
          _extracted = roundtrip_mod.extract_params_from_excel(_rt_raw)
          if "_error" in _extracted:
              st.error(f"Could not read workbook: {_extracted['_error']}")
          else:
              _store_rt.ev_excel_params = _extracted
              # Cache the raw bytes too so Download still works this session
              st.session_state["_rt_excel_bytes"] = _rt_raw
              save_store(_store_rt)
              _ev_db    = _extracted
              _pack_db  = _ev_db.get("pack", {})
              _motor_db = _ev_db.get("motor", {})
              _gr_db    = _ev_db.get("gear_ratios", [])
              _db_has_data = True
              _gr_rec  = _ev_db.get("gear_ratios_recovered", []) or []
              _gr_bad  = _ev_db.get("gear_ratios_unreadable", []) or []
              _gr_good = len(_gr_db) - len(_gr_bad)
              st.success(
                  f"✅ Imported and saved — "
                  f"pack voltage {_pack_db.get('pack_voltage_v', 0):.0f} V, "
                  f"fuse {_pack_db.get('fuse_max_a', 0):.0f} A, "
                  f"{_gr_good} of {len(_gr_db)} gear ratios usable. "
                  f"These values are now stored in the project.")
              # Reporting these matters: a gear ratio that silently defaults to
              # 1.0 is indistinguishable from a real direct-drive column.
              for _n in (_ev_db.get("gear_ratio_notes") or []):
                  st.info(_n)
              if _gr_bad:
                  st.warning(
                      f"Gear ratio(s) {', '.join(str(g) for g in _gr_bad)} could "
                      f"not be read and are set to 1.0. Any result for those "
                      f"columns is a direct-drive result, not a reduction.")

      # ── Manual param editor (always visible when data exists) ──────────
      if _db_has_data:
          st.markdown(
              '<p class="hint">Changes here update the project database immediately. '
              'No Excel upload needed to tweak a single value.</p>',
              unsafe_allow_html=True)
          _ed_cols = st.columns(4)
          _pack_db["pack_voltage_v"]   = _ed_cols[0].number_input(
              "Pack voltage (V)", 100.0, 1000.0,
              float(_pack_db.get("pack_voltage_v", 504.0) or 504.0), 1.0,
              key="ev_db_pack_v")
          _pack_db["fuse_max_a"]       = _ed_cols[1].number_input(
              "Fuse max (A)", 10.0, 500.0,
              float(_pack_db.get("fuse_max_a", 50.0) or 50.0), 1.0,
              key="ev_db_fuse")
          _pack_db["pack_capacity_ah"] = _ed_cols[2].number_input(
              "Pack capacity (Ah)", 1.0, 100.0,
              float(_pack_db.get("pack_capacity_ah", 15.0) or 15.0), 0.5,
              key="ev_db_cap_ah")
          _pack_db["pack_energy_wh"]   = _ed_cols[3].number_input(
              "Pack energy (Wh)", 100.0, 20000.0,
              float(_pack_db.get("pack_energy_wh", 7560.0) or 7560.0), 10.0,
              key="ev_db_energy_wh")
          _ed_cols2 = st.columns(4)
          _motor_db["wheel_diam_in"]     = _ed_cols2[0].number_input(
              "Wheel diameter (in)", 10.0, 30.0,
              float(_motor_db.get("wheel_diam_in", 18.0) or 18.0), 0.5,
              key="ev_db_whl")
          _motor_db["motor_pf"]          = _ed_cols2[1].number_input(
              "Motor power factor", 0.5, 1.0,
              float(_motor_db.get("motor_pf", 0.95) or 0.95), 0.01,
              key="ev_db_pf")
          _motor_db["motor_efficiency"]  = _ed_cols2[2].number_input(
              "Motor efficiency", 0.5, 1.0,
              float(_motor_db.get("motor_efficiency", 0.9545) or 0.9545), 0.005,
              key="ev_db_eff")
          _motor_db["pack_voltage_ep_v"] = _ed_cols2[3].number_input(
              "Pack voltage (ElecProp sheet, V)", 100.0, 1000.0,
              float(_motor_db.get("pack_voltage_ep_v", 504.0) or 504.0), 1.0,
              key="ev_db_pack_v_ep")
          if st.button("💾 Save edited parameters", key="ev_db_save_edits"):
              _store_rt.ev_excel_params["pack"]  = _pack_db
              _store_rt.ev_excel_params["motor"] = _motor_db
              save_store(_store_rt)
              st.success("Saved to project.")

      # ── Stored params summary card ──────────────────────────────────────
      if _db_has_data:
          st.markdown("###### 📋 Stored electrical parameters")
          _sc = st.columns(5)
          _sc[0].markdown(metric("Pack voltage",
              f"{_pack_db.get('pack_voltage_v', 0):.0f}", "V"), unsafe_allow_html=True)
          _sc[1].markdown(metric("Fuse max",
              f"{_pack_db.get('fuse_max_a', 0):.0f}", "A"), unsafe_allow_html=True)
          _sc[2].markdown(metric("Pack capacity",
              f"{_pack_db.get('pack_capacity_ah', 0):.1f}", "Ah"), unsafe_allow_html=True)
          _sc[3].markdown(metric("Pack energy",
              f"{(_pack_db.get('pack_energy_wh', 0) or 0)/1000:.3f}", "kWh"),
              unsafe_allow_html=True)
          _sc[4].markdown(metric("Gear ratios",
              f"{len(_gr_db)}", ""), unsafe_allow_html=True)

          # ── Erick's feedback (Discord 26-06): make the workbook the cross-team
          #    source of truth, surface a feasible-pack sheet if present, and
          #    visualise the raw data straight from the file. ──────────────────
          _rt_raw_bytes = st.session_state.get("_rt_excel_bytes")

          # (A) Declare the pulled stats into the INTEGRATION ledger, the same way
          #     the Accumulator tab declares numbers — so his Excel feeds the whole
          #     car, not just this tab.
          st.markdown("###### 🔗 Push these numbers into the integration ledger")
          st.markdown(
              '<p class="hint" style="margin:0 0 8px 0">Joule heat and the key '
              'propulsion stats from your workbook become the cross-team source of '
              'truth — powertrain peak power/torque/voltage, electrics peak current '
              'and the heat the cooling team has to reject. Declared numbers flow '
              'into the feasibility checks and the 3D heatmap automatically.</p>',
              unsafe_allow_html=True)
          try:
              _decl = roundtrip_mod.ledger_declarations_from_ev_params(_ev_db)
              _decl_pt = _decl.get("powertrain", {})
              _decl_el = _decl.get("electrics", {})
              _dcols = st.columns(4)
              _dcols[0].markdown(metric("PT peak power",
                  f"{_decl_pt.get('peak_power_kw', 0):.0f}", "kW"), unsafe_allow_html=True)
              _dcols[1].markdown(metric("PT peak torque",
                  f"{_decl_pt.get('peak_torque_nm', 0):.0f}", "N·m"), unsafe_allow_html=True)
              _dcols[2].markdown(metric("Elec peak current",
                  f"{_decl_el.get('peak_current_a', 0):.0f}", "A"), unsafe_allow_html=True)
              _dcols[3].markdown(metric("Heat to reject",
                  f"{_decl_el.get('heat_reject_w', 0):.0f}", "W"), unsafe_allow_html=True)
              if _decl.get("_notes"):
                  st.caption("ℹ️ " + " ".join(_decl["_notes"]))
              if st.button("📌 Declare into integration ledger", key="ev_db_declare_ledger"):
                  try:
                      _led_ev = interfaces_mod.IntegrationLedger.from_dict(
                          st.session_state.ledger)
                      for _subsys, _fields in (("powertrain", _decl_pt),
                                               ("electrics", _decl_el)):
                          if not _fields:
                              continue
                          _it = (_led_ev.get(_subsys)
                                 or interfaces_mod.SubsystemInterface(name=_subsys))
                          for _k, _v in _fields.items():
                              setattr(_it, _k, _v)
                          # workbook-sourced numbers are real measurements, not
                          # placeholders, so is_estimate stays False — but provenance
                          # is recorded so the board shows where they came from.
                          _it.is_estimate = False
                          _it.updated_by = "electrics (from Excel)"
                          _led_ev.set(_it)
                      publish_ledger(_led_ev.as_dict())
                      # Belt-and-braces re-save targets the SHARED store — the
                      # ledger is cross-workspace, so it must never be stamped
                      # into a single workspace's row.
                      _save_target = get_shared_store()
                      if hasattr(_save_target, "ledger"):
                          _save_target.ledger = _led_ev.as_dict()
                          save_store(_save_target)
                      st.success(
                          "Declared powertrain + electrics numbers from the workbook "
                          "into the ledger. Open 🔗 Integration to see them checked "
                          "against the rest of the car.")
                  except Exception as _de:
                      st.warning(f"Couldn't declare into ledger: {_de}")
          except Exception as _decl_e:
              st.caption(f"Ledger declaration unavailable: {_decl_e}")

          # (B) "What pack would you actually need" — surface the team's own sheet
          #     if they authored one in the file.
          if _rt_raw_bytes:
              try:
                  _fp_sheet = roundtrip_mod.find_feasible_pack_sheet(_rt_raw_bytes)
              except Exception:
                  _fp_sheet = {"found": False}
              if _fp_sheet.get("found"):
                  st.markdown("###### 🎯 Your “what pack would you need” sheet")
                  st.markdown(
                      f'<p class="hint" style="margin:0 0 8px 0">Read directly from '
                      f'the <code>{_fp_sheet["sheet"]}</code> sheet in your workbook. '
                      f'KinematiK surfaces it as-is alongside its own minimum-feasible '
                      f'pack estimate below.</p>',
                      unsafe_allow_html=True)
                  _fp_rows = _fp_sheet.get("rows", [])
                  if _fp_rows:
                      import pandas as _pd_fp
                      _hdr = _fp_rows[0]
                      _body = _fp_rows[1:] if len(_fp_rows) > 1 else []
                      try:
                          _df_fp = _pd_fp.DataFrame(_body, columns=_hdr)
                          st.dataframe(_df_fp, width="stretch", hide_index=True)
                      except Exception:
                          st.table(_fp_rows)

          # (C) Visualise the raw data straight from the sheet — Erick's
          #     "take that raw data from my sheet and visualise it".
          if _rt_raw_bytes:
              st.markdown(
                  '<p class="hint" style="margin:0 0 8px 0">Plot any numeric '
                  'columns straight from your file — cell voltages, currents, '
                  'temperatures, whatever you logged. This reads your sheets '
                  'verbatim; nothing is recomputed or invented.</p>',
                  unsafe_allow_html=True)
              try:
                  _raw = roundtrip_mod.read_raw_sheets(_rt_raw_bytes)
              except Exception as _re:
                  _raw = {"sheets": [], "_error": str(_re)}
              if _raw.get("_error"):
                  st.caption(f"Couldn't read raw data: {_raw['_error']}")
              _raw_sheets = _raw.get("sheets", [])
              if not _raw_sheets:
                  st.caption("No numeric data columns found to plot.")
              else:
                  _sheet_names = [s["name"] for s in _raw_sheets]
                  _pick_sheet = st.selectbox(
                      "Sheet", _sheet_names, key="rt_raw_sheet_pick")
                  _sheet_obj = next(s for s in _raw_sheets if s["name"] == _pick_sheet)
                  _col_headers = [c["header"] for c in _sheet_obj["columns"]]
                  _rc1, _rc2 = st.columns(2)
                  _x_col = _rc1.selectbox(
                      "X axis", ["(row index)"] + _col_headers,
                      key="rt_raw_x")
                  _y_cols = _rc2.multiselect(
                      "Y axis (one or more)", _col_headers,
                      default=_col_headers[1:3] if len(_col_headers) > 1
                      else _col_headers[:1],
                      key="rt_raw_y")
                  if _y_cols:
                      import plotly.graph_objects as _go_raw
                      _by_header = {c["header"]: c["values"]
                                    for c in _sheet_obj["columns"]}
                      _fig_raw = _go_raw.Figure()
                      if _x_col == "(row index)":
                          _xvals = None
                      else:
                          _xvals = _by_header.get(_x_col)
                      for _yh in _y_cols:
                          _yv = _by_header.get(_yh, [])
                          _xx = (list(range(len(_yv))) if _xvals is None
                                 else _xvals[:len(_yv)])
                          _fig_raw.add_trace(_go_raw.Scatter(
                              x=_xx, y=_yv, mode="lines", name=_yh))
                      _fig_raw.update_layout(
                          height=360, margin=dict(l=10, r=10, t=30, b=10),
                          paper_bgcolor="rgba(0,0,0,0)",
                          plot_bgcolor="rgba(0,0,0,0)",
                          font=dict(color="#cdd6df"),
                          xaxis=dict(title=_x_col, gridcolor="#2a2f3a"),
                          yaxis=dict(gridcolor="#2a2f3a"),
                          legend=dict(bgcolor="rgba(0,0,0,0)"))
                      st.plotly_chart(_fig_raw, width="stretch",
                                      key="rt_raw_chart")
                  else:
                      st.caption("Pick at least one Y column to plot.")

      # ── Round-trip calculation ──────────────────────────────────────────
      if _db_has_data:
          st.markdown("---")
          st.markdown("##### 🔄 Lap round-trip (using stored parameters)")

          _rt_source2 = st.radio(
              "Speed profile source",
              ["Lap sim result (run the sim above first)",
               "Custom: paste avg speed + lap time (quick estimate)"],
              key="rt_source_radio",
              horizontal=True)

          if _rt_source2.startswith("Custom"):
              _rt_c1, _rt_c2 = st.columns(2)
              _rt_avg_ms2 = unum(_rt_c1, "Average lap speed (m/s)", 0.0, 50.0, 15.0, 'm/s', step=0.5, key="rt_avg_ms2")
              _rt_laptime2 = _rt_c2.number_input(
                  "Lap time (s)", 10.0, 300.0, 75.0, 1.0, key="rt_laptime2")
              import numpy as _np_rt2
              _rt_t2      = _np_rt2.linspace(0, _rt_laptime2, 200)
              _ramp2      = min(5.0, _rt_laptime2 * 0.15)
              _v2         = _np_rt2.ones(200) * _rt_avg_ms2
              for _i2, _t2 in enumerate(_rt_t2):
                  if _t2 < _ramp2:
                      _v2[_i2] = _rt_avg_ms2 * (_t2 / _ramp2)
                  elif _t2 > _rt_laptime2 - _ramp2:
                      _v2[_i2] = _rt_avg_ms2 * ((_rt_laptime2 - _t2) / _ramp2)
              _rt_v_ms2, _rt_t_ms2 = _v2, _rt_t2
              _rt_laptime_in2 = float(_rt_laptime2)
              _rt_topspd_in2  = float(_np_rt2.max(_v2))
              _rt_avgspd_in2  = float(_rt_avg_ms2)
          else:
              _rt_v_ms2   = st.session_state.get("_last_lap_v")
              _rt_t_raw2  = st.session_state.get("_last_lap_s")
              _rt_laptime_in2 = 0.0
              _rt_topspd_in2  = 0.0
              _rt_avgspd_in2  = 0.0
              _rt_t_ms2 = None
              if _rt_v_ms2 is not None and _rt_t_raw2 is not None:
                  import numpy as _np_rt2
                  _v_arr_rt2 = _np_rt2.array(_rt_v_ms2, dtype=float)
                  _s_arr_rt2 = _np_rt2.array(_rt_t_raw2, dtype=float)
                  _rt_t_ms2  = roundtrip_mod.lap_result_to_time_axis(_v_arr_rt2, _s_arr_rt2)
                  _rt_laptime_in2 = float(_rt_t_ms2[-1]) if len(_rt_t_ms2) else 0.0
                  _rt_topspd_in2  = float(_np_rt2.max(_v_arr_rt2))
                  _rt_avgspd_in2  = float(_np_rt2.mean(_v_arr_rt2))
              else:
                  st.info("▶ Run the lap sim above first, then come back here.")
                  _rt_v_ms2 = None

          if _rt_v_ms2 is not None:
              _rt_btn_col2, _rt_info_col2 = st.columns([1, 3])
              _go_rt2 = _rt_btn_col2.button(
                  "⚡ Run electrical check", width="stretch", key="rt_go_db_btn")
              _rt_info_col2.markdown(
                  f'<p class="hint" style="margin-top:8px">'
                  f'{len(_rt_v_ms2)} speed points, '
                  f't = {_rt_laptime_in2:.1f} s, '
                  f'v_max = {_rt_topspd_in2 * 3.6:.1f} km/h — '
                  f'parameters from project database</p>',
                  unsafe_allow_html=True)

              if _go_rt2:
                  import numpy as _np_rt3
                  with st.spinner("Running electrical calculations from stored parameters…"):
                      _rt_result2 = roundtrip_mod.lap_to_excel_roundtrip_from_db(
                          speed_ms     = _np_rt3.array(_rt_v_ms2, dtype=float),
                          time_s       = _np_rt3.array(_rt_t_ms2, dtype=float),
                          ev_params    = _ev_db,
                          lap_time_s   = _rt_laptime_in2,
                          top_speed_ms = _rt_topspd_in2,
                          avg_speed_ms = _rt_avgspd_in2,
                          vehicle      = _rt_vehicle,
                      )
                  st.session_state["_rt_result"] = _rt_result2

          # ── Display results ─────────────────────────────────────────────
          _rt_res = st.session_state.get("_rt_result")
          if _rt_res is not None:
              if not _rt_res.ok:
                  st.error(f"Calculation failed: {_rt_res.error}")
              else:
                  for _w in _rt_res.warnings:
                      st.warning(f"⚠ {_w}")

                  _verdict_colour = "#37e0d0" if _rt_res.feasible else "#e74c3c"
                  st.markdown(
                      f'<div style="border-left:3px solid {_verdict_colour};'
                      f'padding:6px 12px;margin:8px 0;border-radius:4px;">'
                      f'{_rt_res.verdict}</div>',
                      unsafe_allow_html=True)

                  st.markdown("###### 📊 Recalculated electrical results")

                  # Pack summary
                  _pk = _rt_res.pack
                  _pkcols = st.columns(4)
                  _pkcols[0].markdown(metric("Pack voltage",
                      f"{_pk.get('pack_voltage_v', 0):.0f}", "V"), unsafe_allow_html=True)
                  _pkcols[1].markdown(metric("Fuse max",
                      f"{_pk.get('fuse_max_a', 0):.0f}", "A"), unsafe_allow_html=True)
                  _pkcols[2].markdown(metric("Pack capacity",
                      f"{_pk.get('pack_capacity_ah', 0):.1f}", "Ah"), unsafe_allow_html=True)
                  _pkcols[3].markdown(metric("Pack energy",
                      f"{(_pk.get('pack_energy_wh', 0) or 0)/1000:.3f}", "kWh"),
                      unsafe_allow_html=True)
                  _pkcols2 = st.columns(4)
                  _pkcols2[0].markdown(metric("Cell current",
                      f"{_pk.get('cell_current_a', 0):.2f}", "A"), unsafe_allow_html=True)
                  _pkcols2[1].markdown(metric("Power draw",
                      f"{_pk.get('power_draw_kw', 0):.2f}", "kW"), unsafe_allow_html=True)
                  _pkcols2[2].markdown(metric("Joule heating",
                      f"{_pk.get('joule_heating_kwh', 0):.3f}", "kWh"), unsafe_allow_html=True)
                  _pkcols2[3].markdown(metric("Pack cells",
                      f"{int(_pk.get('pack_cell_count', 0) or 0)}", ""),
                      unsafe_allow_html=True)

                  # Lap electrical results
                  st.markdown("###### ⚡ Electrical results from this lap profile")
                  _rc = st.columns(4)
                  _fuse_limit2 = _rt_res.pack.get("fuse_max_a") or 50.0
                  _peak_cls2   = "bad" if _rt_res.peak_current_a > _fuse_limit2 else "good"
                  _rc[0].markdown(metric("Peak current",
                      f"{_rt_res.peak_current_a:.1f}", "A", _peak_cls2), unsafe_allow_html=True)
                  _rc[1].markdown(metric("Avg current",
                      f"{_rt_res.avg_current_a:.1f}", "A"), unsafe_allow_html=True)
                  _rc[2].markdown(metric("Peak power",
                      f"{_rt_res.peak_power_kw:.1f}", "kW"), unsafe_allow_html=True)
                  _rc[3].markdown(metric("Total energy",
                      f"{_rt_res.total_energy_kwh:.3f}", "kWh"), unsafe_allow_html=True)
                  _rc2 = st.columns(3)
                  _rc2[0].markdown(metric("Max speed",
                      f"{_rt_res.max_speed_mph:.1f}", "mph"), unsafe_allow_html=True)
                  _rc2[1].markdown(metric(f"Max motor RPM (gear {_rt_res.gear})",
                      f"{float(_rt_res.motor_rpm.max()):.0f}" if len(_rt_res.motor_rpm) else "—",
                      "rpm", "good" if _rt_res.motor_ok else "bad"), unsafe_allow_html=True)
                  _fuse_headroom2 = _fuse_limit2 - _rt_res.peak_current_a
                  _rc2[2].markdown(metric("Fuse headroom",
                      f"{_fuse_headroom2:.1f}", "A",
                      "good" if _fuse_headroom2 > 0 else "bad"), unsafe_allow_html=True)

                  # Current + RPM charts
                  if len(_rt_res.current_draw_a) > 2 and len(_rt_res.motor_rpm) > 2:
                      import plotly.graph_objects as _go_rt2
                      _t_axis = list(_rt_res.time_s)
                      _fig_rt = _go_rt2.Figure()
                      _fig_rt.add_trace(_go_rt2.Scatter(
                          x=_t_axis, y=list(_rt_res.current_draw_a),
                          name="Pack current (A)", yaxis="y1",
                          line=dict(color="#3b7cff", width=2),
                          fill="tozeroy", fillcolor="rgba(59,124,255,0.08)"))
                      _fig_rt.add_hline(
                          y=float(_fuse_limit2),
                          line=dict(color="#e74c3c", dash="dash", width=1.5),
                          annotation_text=f"Fuse {_fuse_limit2:.0f} A",
                          annotation_position="top right")
                      _fig_rt.add_trace(_go_rt2.Scatter(
                          x=_t_axis, y=list(_rt_res.motor_rpm),
                          name=f"Motor RPM (gear {_rt_res.gear})", yaxis="y2",
                          line=dict(color="#f0a500", width=1.5, dash="dot")))
                      _fig_rt.add_trace(_go_rt2.Scatter(
                          x=_t_axis, y=list(_rt_res.workbook_current_a),
                          name="Workbook current formula (speed only)", yaxis="y1",
                          line=dict(color="#8d99a6", width=1, dash="dash")))
                      _fig_rt.update_layout(
                          title="Pack current (road load) & motor RPM vs lap time",
                          xaxis_title="time (s)",
                          yaxis=dict(title="current (A)", color="#3b7cff"),
                          yaxis2=dict(title="RPM", overlaying="y",
                                      side="right", color="#f0a500"),
                          height=320,
                          paper_bgcolor="rgba(0,0,0,0)", plot_bgcolor="rgba(0,0,0,0)",
                          font=dict(color="#cdd6df", size=11),
                          margin=dict(l=0, r=0, t=36, b=0),
                          legend=dict(bgcolor="rgba(0,0,0,0)"))
                      st.plotly_chart(_fig_rt, width="stretch", key="rt_main_chart")

                  # Speed + power chart
                  if len(_rt_res.speed_ms) > 2:
                      import plotly.graph_objects as _go_rt3
                      _fig_spd = _go_rt3.Figure()
                      _fig_spd.add_trace(_go_rt3.Scatter(
                          x=list(_rt_res.time_s),
                          y=uconv_series([v * 3.6 for v in _rt_res.speed_ms], "km/h"),
                          name=units_mod.ulabel("Speed (km/h)"),
                          line=dict(color="#37e0d0", width=2)))
                      _fig_spd.add_trace(_go_rt3.Scatter(
                          x=list(_rt_res.time_s),
                          y=uconv_series(list(_rt_res.power_kw), "kW"),
                          name=units_mod.ulabel("Electrical power (kW)"), yaxis="y2",
                          line=dict(color="#a855f7", width=1.5, dash="dot")))
                      _fig_spd.update_layout(
                          title="Speed & electrical power over lap time",
                          xaxis_title="time (s)",
                          yaxis=dict(title=units_mod.ulabel("speed (km/h)"),
                                     color="#37e0d0"),
                          yaxis2=dict(title=units_mod.ulabel("power (kW)"),
                                      overlaying="y",
                                      side="right", color="#a855f7"),
                          height=260,
                          paper_bgcolor="rgba(0,0,0,0)", plot_bgcolor="rgba(0,0,0,0)",
                          font=dict(color="#cdd6df", size=11),
                          margin=dict(l=0, r=0, t=36, b=0),
                          legend=dict(bgcolor="rgba(0,0,0,0)"))
                      st.plotly_chart(_fig_spd, width="stretch", key="rt_spd_chart")

                  # Download updated workbook (only if we have raw bytes from this session)
                  st.markdown("---")
                  _dl_col1, _dl_col2 = st.columns([1, 2])
                  _cached_bytes = st.session_state.get("_rt_excel_bytes")
                  if _cached_bytes:
                      # Re-run the full roundtrip write to produce updated xlsx
                      import numpy as _np_dl
                      _rt_write = roundtrip_mod.lap_to_excel_roundtrip(
                          speed_ms    = _np_dl.array(_rt_res.speed_ms, dtype=float),
                          time_s      = _np_dl.array(_rt_res.time_s,   dtype=float),
                          excel_bytes = _cached_bytes,
                          lap_time_s  = _rt_laptime_in2 if "_rt_laptime_in2" in dir() else 0.0,
                          top_speed_ms= _rt_topspd_in2  if "_rt_topspd_in2"  in dir() else 0.0,
                          avg_speed_ms= _rt_avgspd_in2  if "_rt_avgspd_in2"  in dir() else 0.0,
                          vehicle     = _rt_vehicle,
                      )
                      if _rt_write.ok and _rt_write.excel_bytes:
                          _dl_col1.download_button(
                              label="⬇ Download recalculated Excel",
                              data=_rt_write.excel_bytes,
                              file_name="FSAE_EV_PowerDraw_LapSim.xlsx",
                              mime="application/vnd.openxmlformats-officedocument.spreadsheetml.sheet",
                              key="rt_download_btn",
                              help="Workbook with SpeedVsTime updated and the audited "
                                   "formula defects corrected.")
                          _dl_col2.markdown(
                              '<p class="hint" style="margin-top:10px;">'
                              f'SpeedVsTime updated with the lap sim trace, and '
                              f'{len(_rt_write.corrections)} workbook corrections made: '
                              'pack current and power now come from a live road-load '
                              'sheet (KX_RoadLoad), the gear reduction is applied the '
                              'right way round, and every change is listed with its '
                              'before and after on the KX_Corrections sheet. Excel '
                              'recalculates on open. '
                              'Re-upload a new workbook to refresh the stored parameters.</p>',
                              unsafe_allow_html=True)
                  else:
                      _dl_col1.markdown(
                          '<p class="hint" style="margin-top:10px;">'
                          '💡 Re-upload the workbook (above) to enable the download — '
                          'the raw file isn\'t stored between sessions for size reasons; '
                          'only the extracted parameters are.</p>',
                          unsafe_allow_html=True)

                  # ── Extended analysis: thermals, SoC, feasible pack ────────
                  _thermals = roundtrip_mod.compute_cell_thermals(
                      current_draw_a=_rt_res.current_draw_a,
                      time_s=_rt_res.time_s,
                      pack=_rt_res.pack,
                  )
                  _soc_data = roundtrip_mod.compute_soc_and_stop(
                      power_kw=_rt_res.power_kw,
                      time_s=_rt_res.time_s,
                      pack=_rt_res.pack,
                      motor=_rt_res.motor,
                  )
                  _min_pack = roundtrip_mod.compute_minimum_feasible_pack(
                      power_kw=_rt_res.power_kw,
                      time_s=_rt_res.time_s,
                      current_draw_a=_rt_res.current_draw_a,
                      pack=_rt_res.pack,
                      motor=_rt_res.motor,
                  )

                  # ── 🔥 Pack thermal heatmap ─────────────────────────────────
                  st.markdown("---")
                  st.markdown("##### 🔥 Pack Thermal Heatmap")
                  st.markdown(
                      '<p class="hint">Each square is one physical cell. '
                      'Colour maps estimated surface temperature from the Joule '
                      'heat model (I²R per cell, with convective cooling). '
                      'Series position runs left to right, with the bottom of '
                      'the stack — the hottest end — at the right. The three '
                      'parallel strings in a series group share a node and are '
                      'modelled at the same temperature, so the rows are '
                      'deliberately identical: variation here is along the series '
                      'axis only.</p>',
                      unsafe_allow_html=True)

                  _n_s = max(int(_rt_res.pack.get("n_series",   1) or 1), 1)
                  _n_p = max(int(_rt_res.pack.get("n_parallel", 1) or 1), 1)
                  # Cell temperatures along the series stack.
                  #
                  # The previous form was `_t_lo + (_t_hi - _t_lo) * grad` with
                  # grad = 0.85..1.15 — a MULTIPLIER applied to the whole
                  # ambient-to-peak span. That pushed the hottest cell to 76.2 degC
                  # while the title reported the model's 69.5, left half the cells
                  # above zmax clipped to identical solid red, and wasted 85% of
                  # the colour bar on a range no cell ever occupied. Hence a chart
                  # that was uniformly red regardless of the data.
                  #
                  # Here the spread is applied to the temperature RISE, so the
                  # hottest row equals the model's peak exactly and the coolest
                  # sees 85% of the rise. zmin/zmax then come from the data.
                  _t_lo = 25.0
                  _t_hi = max(_thermals["peak_temp_c"], _t_lo + 5.0)
                  _rise = _t_hi - _t_lo
                  _spread = 0.15
                  _row_t = [
                      _t_lo + _rise * (1.0 - _spread
                                       + _spread * (_si / max(_n_s - 1, 1)))
                      for _si in range(_n_s)
                  ]

                  # Display temperatures follow the active unit system: the
                  # model computes °C, but the plotted z-values, cell labels,
                  # colour-scale bounds and colorbar title all switch to °F in
                  # US mode so the whole heatmap stays consistent with the toggle.
                  _t_unit = units_mod.label("°C")

                  # Orientation: a 140x3 matrix drawn tall gives every row about
                  # 3 px inside a 520 px plot, and a 2 px gap then eats most of
                  # that — which is why it rendered as hairlines. Long axis goes
                  # horizontal instead, where there is room.
                  _hm_flip = _n_s >= 3 * _n_p

                  _cells_disp = [units_mod.from_metric(t, "°C") for t in _row_t]
                  if _hm_flip:
                      # rows = parallel strings, columns = series position
                      _hm_z = [[_cells_disp[_si] for _si in range(_n_s)]
                               for _pi in range(_n_p)]
                      _hm_text = [[f"S{_si+1}/P{_pi+1}<br>"
                                   f"{_cells_disp[_si]:.1f}{_t_unit}"
                                   for _si in range(_n_s)]
                                  for _pi in range(_n_p)]
                  else:
                      _hm_z = [[_cells_disp[_si]] * _n_p for _si in range(_n_s)]
                      _hm_text = [[f"S{_si+1}/P{_pi+1}<br>"
                                   f"{_cells_disp[_si]:.1f}{_t_unit}"
                                   for _pi in range(_n_p)]
                                  for _si in range(_n_s)]

                  # Bounds from the data, so the whole colour bar is used and
                  # nothing clips.
                  _z_lo = min(_cells_disp)
                  _z_hi = max(_cells_disp)
                  if abs(_z_hi - _z_lo) < 1e-6:      # degenerate: 1S pack
                      _z_lo, _z_hi = _z_lo - 0.5, _z_hi + 0.5

                  # Thinned tick labels. Forcing all 140 produced an unreadable
                  # smear; ~14 labels at round intervals is legible and still
                  # locates any row.
                  _s_step  = max(1, _n_s // 14)
                  _s_ticks = list(range(0, _n_s, _s_step))
                  _s_text  = [f"S{i+1}" for i in _s_ticks]
                  _p_ticks = list(range(_n_p))
                  _p_text  = [f"P{p+1}" for p in range(_n_p)]

                  # Gaps only when cells are big enough to keep some fill.
                  _n_cols = _n_s if _hm_flip else _n_p
                  _n_rows = _n_p if _hm_flip else _n_s
                  _xgap = 1 if _n_cols > 40 else 2
                  _ygap = 1 if _n_rows > 40 else 2

                  import plotly.graph_objects as _go_hm
                  _fig_hm = _go_hm.Figure(data=_go_hm.Heatmap(
                      z=_hm_z,
                      text=_hm_text,
                      hovertemplate="%{text}<extra></extra>",
                      colorscale=[[0,"#37E0D0"],[0.5,"#F0A500"],[1,"#E74C3C"]],
                      zmin=_z_lo, zmax=_z_hi,
                      colorbar=dict(
                          title=dict(text=_t_unit, font=dict(color="#cdd6df")),
                          tickfont=dict(color="#cdd6df"),
                          bgcolor="rgba(0,0,0,0)"),
                      xgap=_xgap, ygap=_ygap,
                  ))
                  _fig_hm.update_layout(
                      title=dict(
                          text=f"Battery pack — {_n_s}S × {_n_p}P "
                               f"({_n_s*_n_p} cells) | "
                               f"Peak {max(_cells_disp):.1f}{_t_unit} | "
                               f"Joule: {_thermals['total_joule_kwh']*1000:.1f} Wh/cell",
                          font=dict(color="#cdd6df", size=12)),
                      xaxis=dict(
                          title=("Series position (S) — bottom of stack at right"
                                 if _hm_flip else "Parallel string (P)"),
                          showgrid=False, tickfont=dict(color="#8899aa"),
                          tickmode="array",
                          tickvals=(_s_ticks if _hm_flip else _p_ticks),
                          ticktext=(_s_text if _hm_flip else _p_text)),
                      yaxis=dict(
                          title=("Parallel string (P)" if _hm_flip
                                 else "Series row (S)"),
                          showgrid=False, tickfont=dict(color="#8899aa"),
                          tickmode="array",
                          tickvals=(_p_ticks if _hm_flip else _s_ticks),
                          ticktext=(_p_text if _hm_flip else _s_text),
                          autorange=(None if _hm_flip else "reversed")),
                      paper_bgcolor="rgba(0,0,0,0)",
                      plot_bgcolor="rgba(0,0,0,0)",
                      height=(max(190, _n_p * 46 + 130) if _hm_flip
                              else max(220, min(_n_s * 30 + 110, 560))),
                      margin=dict(l=0, r=60, t=48, b=0),
                  )
                  st.plotly_chart(_fig_hm, width="stretch", key="rt_heatmap")

                  _hm_c = st.columns(4)
                  _hm_c[0].markdown(metric("Peak cell temp",
                      f"{_thermals['peak_temp_c']:.1f}", "°C",
                      "bad" if _thermals["peak_temp_c"] > 60 else "good"),
                      unsafe_allow_html=True)
                  _hm_c[1].markdown(metric("Peak Joule power",
                      f"{_thermals['peak_joule_w']:.2f}", "W/cell"),
                      unsafe_allow_html=True)
                  _hm_c[2].markdown(metric("Total Joule heat",
                      f"{_thermals['total_joule_kwh']*1000:.2f}", "Wh/cell"),
                      unsafe_allow_html=True)
                  _hm_c[3].markdown(metric("Pack topology",
                      f"{_n_s}S×{_n_p}P", ""),
                      unsafe_allow_html=True)

                  # Cell temperature over lap time
                  import plotly.graph_objects as _go_ct
                  _fig_ct = _go_ct.Figure()
                  _fig_ct.add_trace(_go_ct.Scatter(
                      x=list(_rt_res.time_s),
                      y=uconv_series(list(_thermals["temp_c"]), "°C"),
                      name=units_mod.ulabel("Cell surface temp (°C)"),
                      line=dict(color="#E74C3C", width=2),
                      fill="tozeroy",
                      fillcolor="rgba(231,76,60,0.12)"))
                  _fig_ct.add_trace(_go_ct.Scatter(
                      x=list(_rt_res.time_s),
                      y=uconv_series(list(_thermals["joule_w"]), "W"),
                      name=units_mod.ulabel("Joule power/cell (W)"),
                      yaxis="y2",
                      line=dict(color="#F0A500", width=1.5, dash="dot")))
                  _fig_ct.add_hline(y=units_mod.from_metric(60.0, "°C"),
                      line=dict(color="#E74C3C", dash="dash", width=1),
                      annotation_text=units_mod.ulabel("60°C warn"),
                      annotation_position="top right")
                  _fig_ct.update_layout(
                      title="Cell temperature & Joule power over lap",
                      xaxis_title="time (s)",
                      yaxis=dict(title=units_mod.ulabel("cell temp (°C)"),
                                 color="#E74C3C"),
                      yaxis2=dict(title=units_mod.ulabel("Joule W/cell"),
                                  overlaying="y",
                                  side="right", color="#F0A500"),
                      height=260,
                      paper_bgcolor="rgba(0,0,0,0)",
                      plot_bgcolor="rgba(0,0,0,0)",
                      font=dict(color="#cdd6df", size=11),
                      margin=dict(l=0, r=0, t=36, b=0),
                      legend=dict(bgcolor="rgba(0,0,0,0)"))
                  st.plotly_chart(_fig_ct, width="stretch", key="rt_celltemp")

                  # ── 🛑 Lap stop predictor ───────────────────────────────────
                  st.markdown("---")
                  st.markdown("##### 🛑 Lap Stop Predictor")
                  if _soc_data["finishes"]:
                      st.markdown(
                          f'<div style="border-left:3px solid #37e0d0;padding:8px 14px;'
                          f'border-radius:4px;margin:6px 0;">'
                          f'✅ <b>Car finishes the lap</b> — '
                          f'{_soc_data["usable_kwh"]:.3f} kWh usable, '
                          f'{_rt_res.total_energy_kwh:.3f} kWh drawn, '
                          f'{(_soc_data["usable_kwh"] - _rt_res.total_energy_kwh)*1000:.0f} Wh remaining</div>',
                          unsafe_allow_html=True)
                  else:
                      _stop_pct = _soc_data["pct_lap_done"] * 100
                      _stop_t   = _soc_data["stop_time_s"]
                      _lap_t    = float(_rt_res.time_s[-1])
                      st.markdown(
                          f'<div style="border-left:3px solid #e74c3c;padding:8px 14px;'
                          f'border-radius:4px;margin:6px 0;">'
                          f'🛑 <b>Car stops at {_stop_t:.1f} s '
                          f'({_stop_pct:.1f}% through the lap)</b> — '
                          f'{_soc_data["deficit_kwh"]*1000:.0f} Wh short. '
                          f'{_lap_t - _stop_t:.1f} s of lap remaining.</div>',
                          unsafe_allow_html=True)

                  import plotly.graph_objects as _go_soc
                  _fig_soc = _go_soc.Figure()
                  _fig_soc.add_trace(_go_soc.Scatter(
                      x=list(_rt_res.time_s),
                      y=list(_soc_data["soc_pct"]),
                      name="State of charge (%)",
                      line=dict(color="#3b7cff", width=2.5),
                      fill="tozeroy",
                      fillcolor="rgba(59,124,255,0.12)"))
                  _fig_soc.add_trace(_go_soc.Scatter(
                      x=list(_rt_res.time_s),
                      y=uconv_series(list(_rt_res.power_kw), "kW"),
                      name=units_mod.ulabel("Power draw (kW)"),
                      yaxis="y2",
                      line=dict(color="#a855f7", width=1.5, dash="dot")))
                  _fig_soc.add_hline(y=20.0,
                      line=dict(color="#F0A500", dash="dash", width=1),
                      annotation_text="20% SoC warn",
                      annotation_position="bottom right")
                  _fig_soc.add_hline(y=0.0,
                      line=dict(color="#E74C3C", dash="solid", width=1.5),
                      annotation_text="Empty",
                      annotation_position="bottom right")
                  if not _soc_data["finishes"] and _soc_data["stop_time_s"]:
                      _fig_soc.add_vline(
                          x=_soc_data["stop_time_s"],
                          line=dict(color="#E74C3C", dash="dash", width=2),
                          annotation_text=f"🛑 Stop {_soc_data['stop_time_s']:.0f}s",
                          annotation_position="top left")
                  _fig_soc.update_layout(
                      title="State of charge & power draw over lap",
                      xaxis_title="time (s)",
                      yaxis=dict(title="SoC (%)", color="#3b7cff",
                                 range=[-5, 105]),
                      yaxis2=dict(title=units_mod.ulabel("power (kW)"), overlaying="y",
                                  side="right", color="#a855f7"),
                      height=300,
                      paper_bgcolor="rgba(0,0,0,0)",
                      plot_bgcolor="rgba(0,0,0,0)",
                      font=dict(color="#cdd6df", size=11),
                      margin=dict(l=0, r=0, t=36, b=0),
                      legend=dict(bgcolor="rgba(0,0,0,0)"))
                  st.plotly_chart(_fig_soc, width="stretch", key="rt_soc_chart")

                  # ── 📐 Minimum feasible pack ────────────────────────────────
                  st.markdown("---")
                  st.markdown("##### 📐 Minimum Feasible Pack")
                  st.markdown(
                      '<p class="hint">Based on this lap\'s energy draw. '
                      'Recommended adds 10% safety margin. '
                      'Cell count assumes the same series string, adding parallel '
                      'strings to hit the required capacity.</p>',
                      unsafe_allow_html=True)

                  _fp_ok = _min_pack["energy_shortfall_kwh"] == 0
                  _fp_col = st.columns(4)
                  _fp_col[0].markdown(metric("Current pack energy",
                      f"{_min_pack['current_usable_kwh']:.3f}", "kWh",
                      "good" if _fp_ok else "bad"), unsafe_allow_html=True)
                  _fp_col[1].markdown(metric("Minimum needed",
                      f"{_min_pack['min_energy_kwh']:.3f}", "kWh"),
                      unsafe_allow_html=True)
                  _fp_col[2].markdown(metric("Recommended (+10%)",
                      f"{_min_pack['rec_energy_kwh']:.3f}", "kWh"),
                      unsafe_allow_html=True)
                  _fp_col[3].markdown(metric("Energy shortfall",
                      f"{_min_pack['energy_shortfall_kwh']*1000:.0f}", "Wh",
                      "good" if _fp_ok else "bad"), unsafe_allow_html=True)

                  _fp_col2 = st.columns(4)
                  _fp_col2[0].markdown(metric("Min capacity",
                      f"{_min_pack['min_capacity_ah']:.1f}", "Ah"),
                      unsafe_allow_html=True)
                  _fp_col2[1].markdown(metric("Rec. capacity",
                      f"{_min_pack['rec_capacity_ah']:.1f}", "Ah"),
                      unsafe_allow_html=True)
                  _fp_col2[2].markdown(metric("Rec. cell count",
                      f"{_min_pack['rec_total_cells']}", "cells"),
                      unsafe_allow_html=True)
                  _fp_col2[3].markdown(metric("Rec. pack mass",
                      f"{_min_pack['rec_pack_mass_kg']:.1f}", "kg"),
                      unsafe_allow_html=True)

                  # What-if bar chart: capacity vs laps
                  _wif_caps  = [5, 8, 10, 12, 15, 18, 20, 25, 30]
                  _wif_e     = [c * _min_pack["pack_voltage_v"] * 0.92 / 1000.0
                                for c in _wif_caps]
                  _wif_laps  = [e / max(_rt_res.total_energy_kwh, 0.001)
                                for e in _wif_e]
                  _wif_ok    = [e >= _rt_res.total_energy_kwh for e in _wif_e]
                  import plotly.graph_objects as _go_fp
                  _fig_fp = _go_fp.Figure()
                  _fig_fp.add_trace(_go_fp.Bar(
                      x=[f"{c} Ah" for c in _wif_caps],
                      y=_wif_laps,
                      marker_color=["#37E0D0" if ok else "#E74C3C" for ok in _wif_ok],
                      text=[f"{v:.1f}×" for v in _wif_laps],
                      textposition="outside",
                      textfont=dict(color="#cdd6df", size=9),
                      name="Laps per charge"))
                  _fig_fp.add_hline(y=1.0,
                      line=dict(color="#F0A500", dash="dash", width=1.5),
                      annotation_text="1 lap minimum",
                      annotation_position="top right")
                  _fig_fp.add_hline(y=22.0,
                      line=dict(color="#a855f7", dash="dash", width=1),
                      annotation_text="22 laps (endurance)",
                      annotation_position="top right")
                  _fig_fp.update_layout(
                      title="Pack capacity → laps per charge (green = clears 1 lap)",
                      xaxis_title="Pack capacity (Ah)",
                      yaxis_title="Laps per charge",
                      height=280,
                      paper_bgcolor="rgba(0,0,0,0)",
                      plot_bgcolor="rgba(0,0,0,0)",
                      font=dict(color="#cdd6df", size=11),
                      margin=dict(l=0, r=0, t=36, b=0),
                      showlegend=False)
                  st.plotly_chart(_fig_fp, width="stretch", key="rt_feaspack_chart")

                  # ── Enhanced Excel download ─────────────────────────────────
                  st.markdown("---")
                  _enh_col1, _enh_col2 = st.columns([1, 2])
                  _cached_b2 = st.session_state.get("_rt_excel_bytes")
                  if _cached_b2:
                      import numpy as _np_enh
                      from suspension import track_sim_export as _tse_mod
                      with st.spinner("Building corrected track-sim workbook "
                                      "(live formulas, recalculated)…"):
                          _kx_bytes, _kx_res = _tse_mod.export_track_sim_bytes(
                              excel_bytes = _cached_b2,
                              speed_ms    = _np_enh.array(_rt_res.speed_ms, dtype=float),
                              time_s      = _np_enh.array(_rt_res.time_s,   dtype=float),
                              lap_time_s  = _rt_laptime_in2 if "_rt_laptime_in2" in dir() else None,
                          )
                      _enh_col1.download_button(
                          label="⬇ Download track-sim workbook (corrected)",
                          data=_kx_bytes,
                          file_name="FSAE_EV_KinematiK_TrackSim.xlsx",
                          mime="application/vnd.openxmlformats-officedocument.spreadsheetml.sheet",
                          key="rt_kx_download_btn")
                      _enh_col2.markdown(
                          '<p class="hint" style="margin-top:10px;">'
                          'Adds seven <b>KX</b> sheets and changes none of yours. '
                          'Every derived cell is a live formula, so editing '
                          '<b>KX Inputs</b> updates the dashboard, the gear study '
                          'and the pack advice. Start at <b>KX Dashboard</b>; the '
                          'yellow cells on <b>KX Inputs</b> are assumptions not in '
                          'the original workbook and every current figure depends '
                          'on them.</p>', unsafe_allow_html=True)
                      if not _kx_res.recalculated:
                          st.warning(
                              f"Formula cache not populated: {_kx_res.recalc_message}. "
                              f"Correct in Excel, but open and save it once before "
                              f"any script reads it.")
                      for _w in _kx_res.warnings:
                          st.info(_w)
                      if _kx_res.formula_errors:
                          st.error("Formula errors in the export: "
                                   + ", ".join(f"{k} x{len(v)}"
                                               for k, v in _kx_res.formula_errors.items()))

                      with st.expander("Legacy enhanced workbook (superseded)",
                                       expanded=False):
                          _rt_base = roundtrip_mod.lap_to_excel_roundtrip(
                              speed_ms    = _np_enh.array(_rt_res.speed_ms, dtype=float),
                              time_s      = _np_enh.array(_rt_res.time_s,   dtype=float),
                              excel_bytes = _cached_b2,
                              lap_time_s  = _rt_laptime_in2 if "_rt_laptime_in2" in dir() else 0.0,
                              top_speed_ms= _rt_topspd_in2  if "_rt_topspd_in2" in dir() else 0.0,
                              avg_speed_ms= _rt_avgspd_in2  if "_rt_avgspd_in2" in dir() else 0.0,
                              vehicle     = _rt_vehicle,
                          )
                          if _rt_base.ok and _rt_base.excel_bytes:
                              _enh_bytes = roundtrip_mod.build_enhanced_excel(
                                  result      = _rt_res,
                                  excel_bytes = _rt_base.excel_bytes,
                                  thermals    = _thermals,
                                  soc_data    = _soc_data,
                                  min_pack    = _min_pack,
                                  lap_time_s  = _rt_laptime_in2 if "_rt_laptime_in2" in dir() else 0.0,
                                  top_speed_ms= _rt_topspd_in2  if "_rt_topspd_in2" in dir() else 0.0,
                                  avg_speed_ms= _rt_avgspd_in2  if "_rt_avgspd_in2" in dir() else 0.0,
                              )
                              _enh_col1.download_button(
                                  label="⬇ Download enhanced Excel (+3 sheets)",
                                  data=_enh_bytes,
                                  file_name="FSAE_EV_KinematiK_Enhanced.xlsx",
                                  mime="application/vnd.openxmlformats-officedocument.spreadsheetml.sheet",
                                  key="rt_enh_download_btn")
                              st.markdown(
                                  '<p class="hint" style="margin-top:10px;">'
                                  'Includes all original sheets plus: '
                                  '<b>PackHeatmap</b> (cell grid with thermal colours + '
                                  'Python xlwings macro stub to regenerate the chart), '
                                  '<b>LapEnergy</b> (SoC depletion curve, stop marker, '
                                  'energy timeline + chart), '
                                  '<b>FeasiblePack</b> (minimum pack advisor + what-if '
                                  'capacity table).</p>',
                                  unsafe_allow_html=True)
                  else:
                      _enh_col1.markdown(
                          '<p class="hint">'
                          '💡 Re-upload the workbook above to enable the enhanced Excel download.</p>',
                          unsafe_allow_html=True)

                  # Log
                  if st.button("Log round-trip to handover", key="rt_log_btn"):
                      _stop_note = (
                          f"Car stops at {_soc_data['stop_time_s']:.1f}s "
                          f"({_soc_data['pct_lap_done']*100:.1f}% lap done). "
                          if not _soc_data["finishes"] else "Car finishes lap. "
                      )
                      log_decision_now(
                          "electrics", "Excel round-trip",
                          f"Lap sim data ({len(_rt_res.speed_ms)} pts) — "
                          f"Peak current: {_rt_res.peak_current_a:.1f} A / "
                          f"{_fuse_limit2:.0f} A fuse. "
                          f"Total energy: {_rt_res.total_energy_kwh:.3f} kWh. "
                          f"Max motor RPM (gear {_rt_res.gear}): {float(_rt_res.motor_rpm.max()):.0f}. "
                          f"{_stop_note}"
                          f"Min pack needed: {_min_pack['rec_capacity_ah']:.1f} Ah / "
                          f"{_min_pack['rec_energy_kwh']:.3f} kWh. "
                          f"Peak cell temp: {_thermals['peak_temp_c']:.1f}°C. "
                          f"Verdict: {_rt_res.verdict}")
                      st.success("Logged to handover record.")
      else:
          st.markdown(
              '<p class="hint" style="border-left:2px solid #a855f7; padding-left:10px;">'
              '📂 Import <code>FSAE_EV_Power_Draw.xlsx</code> once using the uploader above. '
              'KinematiK extracts all pack and motor constants and stores them in the project — '
              'you won\'t need to re-upload it next session.</p>',
              unsafe_allow_html=True)
