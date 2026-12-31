# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/dfmea.py — the DFMEA tab: what can fail, how bad it is and who fixes it
# ============================================================================
"""The DFMEA tab: the table of failure modes with severity, occurrence and detection. The math is in suspension/dfmea.py."""
from __future__ import annotations


def render(app):
    """Draw the tab. Scores from 1 to 10, the risk number (RPN) unitless."""
    import streamlit as st
    from suspension import analytics as _axn
    from suspension import dfmea as dfmea_mod
    feature_menu, render_process_library = app.feature_menu, app.render_process_library

    try:
      render_process_library("general", key_prefix="dfmea_pl")
    except Exception:
      pass
    try:
      import pandas as _pd_d

      st.header("🧯 DFMEA — Design Failure Mode & Effects Analysis")
      st.caption("Your living Powertrain risk log, in the app next to the FEA, "
                 "lap-sim, cooling and tractive-safety tools that close the rows. "
                 "RPN, risk bands and the dashboard recompute as you type — no "
                 "spreadsheet formulas to babysit.")

      # ---- seed on first open --------------------------------------------- #
      if "dfmea_rows" not in st.session_state:
          st.session_state.dfmea_rows = dfmea_mod.seed_rows()

      _help = st.columns([3, 1, 1])
      _help[0].markdown(
          '<p class="hint" style="margin:2px 0 6px;">Pre-loaded with the User-Guide '
          'failure modes <b>plus active projects</b> (cooling test rig, gear '
          'ratio / sprocket, motor &amp; diff mount, accumulator cooling). Edit '
          'any cell; add rows with the <b>＋</b> at the bottom of the table. One '
          'failure mode per row — keep leak, crack and blockage separate.</p>',
          unsafe_allow_html=True)
      if _help[1].button("↻ Re-seed starter log", key="dfmea_reseed",
                         help="Rebuild the example log from the User Guide + active "
                              "projects. Your manual edits are replaced."):
          st.session_state.dfmea_rows = dfmea_mod.seed_rows()
          st.rerun()
      if _help[2].button("🗑 Clear all rows", key="dfmea_clear",
                         help="Empty the log to start from scratch."):
          st.session_state.dfmea_rows = []
          st.rerun()

      # ---- import an existing workbook ------------------------------------ #
      with st.expander("📥 Import an existing DFMEA (.xlsx / .csv) — column names "
                       "are matched automatically", expanded=False):
          _up = st.file_uploader("Spreadsheet with DFMEA rows", type=["xlsx", "csv"],
                                 key="dfmea_upload",
                                 help="Columns are matched case-insensitively to the "
                                      "User-Guide names; RPN is recomputed. Extra "
                                      "columns are ignored.")
          _imode = st.radio("On import", ["Append to current log", "Replace current log"],
                            horizontal=True, key="dfmea_import_mode")
          if _up is not None and st.button("Import rows", key="dfmea_do_import"):
              try:
                  _axn.engage("dfmea", "import_rows")
              except Exception:
                  pass
              try:
                  if _up.name.lower().endswith(".csv"):
                      _idf = _pd_d.read_csv(_up)
                  else:
                      _idf = _pd_d.read_excel(_up)
                  _recs = [dfmea_mod.row_from_mapping(r).to_record()
                           for r in _idf.to_dict("records")]
                  if _imode.startswith("Replace"):
                      st.session_state.dfmea_rows = _recs
                  else:
                      st.session_state.dfmea_rows = (
                          st.session_state.dfmea_rows + _recs)
                  st.success(f"Imported {len(_recs)} row(s).")
                  try:
                      _axn.complete("dfmea", "import_rows")
                  except Exception:
                      pass
                  st.rerun()
              except Exception as _e:
                  st.error(f"Couldn't read that file: {_e}")
                  try:
                      _axn.error("dfmea", _e, kind="import_failed")
                  except Exception:
                      pass

      # ---- rating-scale reference (the consistency anchor) ---------------- #
      with st.expander("📊 Rating scales — Severity · Occurrence · Detection (1–10)",
                       expanded=False):
          st.caption("Score on evidence, not optimism. Severity reflects the "
                     "consequence and never drops just because detection is good.")
          _sc1, _sc2, _sc3 = st.columns(3)
          _sc1.markdown("**Severity (S)** — how bad if it reaches the car")
          _sc1.table(_pd_d.DataFrame(
              [(k, v) for k, v in dfmea_mod.SEVERITY_SCALE.items()],
              columns=["S", "Meaning"]).set_index("S"))
          _sc2.markdown("**Occurrence (O)** — likelihood with current controls")
          _sc2.table(_pd_d.DataFrame(
              [(k, v) for k, v in dfmea_mod.OCCURRENCE_SCALE.items()],
              columns=["O", "Meaning"]).set_index("O"))
          _sc3.markdown("**Detection (D)** — chance a check catches it first")
          _sc3.table(_pd_d.DataFrame(
              [(k, v) for k, v in dfmea_mod.DETECTION_SCALE.items()],
              columns=["D", "Meaning"]).set_index("D"))

      _recompute = _risk_log(app, _pd_d)

      # ---- export (always available, all views) --------------------------- #
      st.markdown('<p class="hint" style="margin:10px 0 2px;border-top:1px solid '
                  'var(--grid);padding-top:8px;">Export the full log in the same '
                  'column layout as your workbook — drop it straight into the team '
                  'sheet or the design-review packet.</p>', unsafe_allow_html=True)
      _outdf = _recompute(_pd_d.DataFrame(st.session_state.dfmea_rows,
                                          columns=dfmea_mod.COLUMNS)) \
          if st.session_state.dfmea_rows else _pd_d.DataFrame(columns=dfmea_mod.COLUMNS)
      _ecols = st.columns(2)
      _full_csv = _outdf.to_csv(index=False)
      _ecols[0].download_button("⬇ Export DFMEA (.csv)", _full_csv,
                                file_name="FSAE_Powertrain_DFMEA.csv",
                                mime="text/csv", key="dfmea_csv_export")
      # Excel export (best-effort; falls back to a caption if no engine).
      try:
          import io as _io_d
          _buf = _io_d.BytesIO()
          with _pd_d.ExcelWriter(_buf, engine="openpyxl") as _xw:
              _outdf.to_excel(_xw, index=False, sheet_name="DFMEA")
          _ecols[1].download_button(
              "⬇ Export DFMEA (.xlsx)", _buf.getvalue(),
              file_name="FSAE_Powertrain_DFMEA.xlsx",
              mime="application/vnd.openxmlformats-officedocument.spreadsheetml.sheet",
              key="dfmea_xlsx_export")
      except Exception:
          _ecols[1].caption("Install `openpyxl` for .xlsx export (CSV works now).")

      st.caption("DFMEA is a living document — update it whenever the design "
                 "changes or a test reveals something new, and re-score "
                 "Occurrence/Detection once an action truly reduces the risk.")
    except Exception as _e:
      st.error(f"The DFMEA workbench hit an error: {_e}")
      with st.expander("Details"):
          st.exception(_e)


def _risk_log(app, _pd_d):
    """The risk table to edit, its dashboard and the open actions (scores 1 to 10)."""
    import gc
    import plotly.graph_objects as go
    import streamlit as st
    from suspension import dfmea as dfmea_mod
    feature_menu = app.feature_menu

    # ---- the editable risk log ------------------------------------------ #
    _view = feature_menu("dfmea",
                         ["📝 Risk log", "📈 Dashboard", "✅ Action tracker"],
                         title="DFMEA tools",
                         descriptions={
                             "📝 Risk log": "The editable failure-mode table (RPN, risk band)",
                             "📈 Dashboard": "Risk distribution & top items",
                             "✅ Action tracker": "Open mitigations and owners"})

    # Build the working DataFrame with a live RPN + Risk Band for display.
    _df = _pd_d.DataFrame(st.session_state.dfmea_rows,
                          columns=dfmea_mod.COLUMNS) if st.session_state.dfmea_rows \
        else _pd_d.DataFrame(columns=dfmea_mod.COLUMNS)

    def _recompute(df):
        if df.empty:
            df["RPN"] = []
            df["Risk Band"] = []
            return df
        df = df.copy()
        df["RPN"] = [dfmea_mod.compute_rpn(s, o, d) for s, o, d in
                     zip(df["Severity"], df["Occurrence"], df["Detection"])]
        df["Risk Band"] = [dfmea_mod.classify_risk(s, r).value for s, r in
                           zip(df["Severity"], df["RPN"])]
        return df

    if _view == "📝 Risk log":
        st.markdown(
            '<p class="hint" style="margin:6px 0 2px;"><b>RPN = S × O × D</b>, '
            'recomputed live. A high-Severity row is flagged even at moderate RPN '
            '— review those first. <b>Closed</b> needs evidence in the last '
            'column.</p>', unsafe_allow_html=True)

        _num = st.column_config.NumberColumn  # alias
        _edited = st.data_editor(
            _df, width="stretch", num_rows="dynamic", key="dfmea_editor",
            column_config={
                "Subsystem": st.column_config.SelectboxColumn(
                    "Subsystem", options=dfmea_mod.SUBSYSTEM_OPTIONS, required=True,
                    width="small"),
                "Item / Component": st.column_config.TextColumn(
                    "Item / Component", width="medium"),
                "Function / Requirement": st.column_config.TextColumn(
                    "Function / Requirement", width="medium"),
                "Failure Mode": st.column_config.TextColumn(
                    "Failure Mode", width="medium"),
                "Effect of Failure": st.column_config.TextColumn(
                    "Effect of Failure", width="medium"),
                "Severity": _num("S", min_value=1, max_value=10, step=1,
                                 help="Consequence if it reaches the car (1–10)."),
                "Potential Cause / Mechanism": st.column_config.TextColumn(
                    "Potential Cause / Mechanism", width="medium"),
                "Occurrence": _num("O", min_value=1, max_value=10, step=1,
                                   help="Likelihood with current prevention (1–10)."),
                "Prevention Controls": st.column_config.TextColumn(
                    "Prevention Controls", width="medium"),
                "Detection Controls": st.column_config.TextColumn(
                    "Detection Controls", width="medium"),
                "Detection": _num("D", min_value=1, max_value=10, step=1,
                                  help="Chance current checks catch it first (1–10)."),
                "RPN": _num("RPN", disabled=True, help="S × O × D — auto."),
                "Recommended Action": st.column_config.TextColumn(
                    "Recommended Action", width="medium"),
                "Owner": st.column_config.TextColumn("Owner", width="small",
                                                     help="One accountable person."),
                "Due Date": st.column_config.TextColumn("Due Date", width="small"),
                "Status": st.column_config.SelectboxColumn(
                    "Status", options=dfmea_mod.STATUS_OPTIONS, required=True,
                    width="small"),
                "Evidence / Notes": st.column_config.TextColumn(
                    "Evidence / Notes", width="medium"),
            })

        # Persist edits (store the canonical columns only; RPN is derived).
        _clean = _edited[dfmea_mod.COLUMNS].copy() if not _edited.empty \
            else _pd_d.DataFrame(columns=dfmea_mod.COLUMNS)
        st.session_state.dfmea_rows = _clean.to_dict("records")

        # Live data-quality nudges from the User-Guide "definition of done".
        _stats = dfmea_mod.dashboard_stats(st.session_state.dfmea_rows)
        _flags = []
        if _stats.actions_without_owner:
            _flags.append(f"{_stats.actions_without_owner} open action(s) have "
                          f"**no owner** — assign one accountable person each.")
        if _stats.closed_without_evidence:
            _flags.append(f"{_stats.closed_without_evidence} row(s) marked "
                          f"**Closed** with no evidence — a row isn't closed until "
                          f"it has objective proof.")
        if _flags:
            st.warning("  \n".join("• " + f for f in _flags))
        else:
            st.success("No data-quality flags — every open action has an owner and "
                       "every Closed row has evidence.")

    elif _view == "📈 Dashboard":
        _stats = dfmea_mod.dashboard_stats(st.session_state.dfmea_rows)
        if _stats.total == 0:
            st.info("No rows yet. Add some in the Risk log view (or re-seed the "
                    "starter log).")
        else:
            mc = st.columns(4)
            mc[0].metric("Risks logged", f"{_stats.total}")
            mc[1].metric("Open high-risk", f"{_stats.open_high_risk}",
                         help="Critical/High band rows not yet Closed or Accepted.")
            mc[2].metric("Open high-severity", f"{_stats.high_sev_open}",
                         help="Severity ≥ 7 and not resolved — review separately "
                              "from RPN.")
            mc[3].metric("Closed w/o evidence", f"{_stats.closed_without_evidence}",
                         delta=None,
                         delta_color="inverse")

            gc = st.columns([2, 3])
            # risk-band donut
            _band_order = ["Critical", "High", "Medium", "Low"]
            _band_col = {"Critical": "#ff5a52", "High": "#ffb02e",
                         "Medium": "#37e0d0", "Low": "#5ad17a"}
            _bvals = [_stats.by_band.get(b, 0) for b in _band_order]
            _fb = go.Figure(go.Pie(
                labels=_band_order, values=_bvals, hole=0.55,
                marker=dict(colors=[_band_col[b] for b in _band_order]),
                sort=False))
            _fb.update_layout(
                title="Risk by priority band", height=320,
                paper_bgcolor="rgba(0,0,0,0)", font=dict(color="#cdd6df", size=11),
                margin=dict(l=0, r=0, t=36, b=0),
                legend=dict(bgcolor="rgba(0,0,0,0)"))
            gc[0].plotly_chart(_fb, width="stretch", key="dfmea_band_pie")

            # risk concentration by subsystem (User-Guide §7)
            _bysub = sorted(_stats.by_subsystem.items(),
                            key=lambda kv: kv[1], reverse=True)
            _fs = go.Figure(go.Bar(
                x=[v for _, v in _bysub], y=[k for k, _ in _bysub],
                orientation="h", marker_color="#37e0d0",
                text=[v for _, v in _bysub], textposition="auto"))
            _fs.update_layout(
                title="Risk concentration by subsystem", height=320,
                xaxis_title="rows", paper_bgcolor="rgba(0,0,0,0)",
                plot_bgcolor="rgba(0,0,0,0)", font=dict(color="#cdd6df", size=11),
                margin=dict(l=0, r=0, t=36, b=0))
            _fs.update_yaxes(autorange="reversed")
            gc[1].plotly_chart(_fs, width="stretch", key="dfmea_sub_bar")

            st.markdown("**Top risks — review these first**")
            _topdf = _pd_d.DataFrame(_stats.top_rows)
            if not _topdf.empty:
                _show = _topdf[["Risk Band", "RPN", "Subsystem", "Item / Component",
                                "Failure Mode", "Severity", "Status"]]
                st.dataframe(_show, width="stretch", hide_index=True)

            if _stats.open_high_risk:
                st.warning(f"{_stats.open_high_risk} high-risk item(s) are still "
                           "open. Before competition, every high-severity / "
                           "high-RPN row should have an action, owner and closure "
                           "evidence.")
            else:
                st.success("No open high-risk items — nice. Keep re-scoring after "
                           "each test as real data comes in.")

    else:  # Action tracker
        _items = dfmea_mod.action_items(st.session_state.dfmea_rows)
        st.markdown(
            '<p class="hint" style="margin:2px 0 8px;">Every open row with a '
            'recommended action, sorted by risk. This is the execution list — a '
            'risk is closed when the action has objective evidence, not when the '
            'cell says “done”.</p>', unsafe_allow_html=True)
        if not _items:
            st.success("No open actions — every recommended action is on a Closed "
                       "or Accepted row, or there are no actions yet.")
        else:
            _adf = _pd_d.DataFrame(_items)
            st.dataframe(_adf, width="stretch", hide_index=True,
                         column_config={
                             "RPN": st.column_config.NumberColumn("RPN", disabled=True),
                         })
            _acsv = _adf.to_csv(index=False)
            st.download_button("⬇ Export action tracker (.csv)", _acsv,
                               file_name="powertrain_dfmea_actions.csv",
                               mime="text/csv", key="dfmea_action_export")
    return _recompute
