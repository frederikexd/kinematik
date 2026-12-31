# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/weight.py — the Weight tab: the mass list, the decision log and the project report
# ============================================================================
"""The Weight tab: every part with its mass against the target, the decisions of the team, and the report. The math is in
suspension/project.py."""
from __future__ import annotations


def render(app, kin, mid, veh):
    """Draw the tab. Masses in kg. `kin` and `veh` are the suspension solution and the vehicle model, `mid` the corner at ride height."""
    import os
    import streamlit as st
    import tempfile
    from suspension import project as project_mod
    _hashlib_sig = app.hashlib_sig
    _kk_frame_tag = app.kk_frame_tag
    _report_org_name = app.report_org_name
    _report_slug = app.report_slug
    collect_report_figures = app.collect_report_figures
    get_store = app.get_store
    metric = app.metric
    render_car_basics = app.render_car_basics
    uval = app.uval

    render_car_basics("weight")
    store = get_store()

    _mass_and_log(app, store)
    with st.expander("⚙️ Export handover report", expanded=False):
      # Re-derive the static state locally so this export never depends on a module
      # variable that another tab may have shadowed; read every field defensively so
      # an exotic topology or an unconverged solve degrades gracefully instead of
      # taking down the whole app.
      try:
          _s_h = kin.static
      except Exception:
          _s_h = None

      def _gf(obj, attr, default=None):
          """Read a float, or None if it genuinely isn't available.

          This used to default to 0.0, which meant an unconverged solve or a
          missing attribute became a confident "0.00" in a document handed to
          next year's team. A real zero and a failed read are not the same
          claim; build_handover_markdown() prints None as "not available".
          """
          try:
              v = getattr(obj, attr, None)
              return float(v) if v is not None else default
          except Exception:
              return default

      def _mid(key):
          v = mid.get(key) if isinstance(mid, dict) else None
          try:
              return float(v) if v is not None else None
          except Exception:
              return None

      def _lat():
          try:
              return float(veh.max_lateral_g()) if hasattr(veh, "max_lateral_g") \
                  else None
          except Exception:
              return None

      geo = {
          "static_camber_deg": _gf(_s_h, "camber"),
          "static_toe_deg": _gf(_s_h, "toe"),
          "caster_deg": _gf(_s_h, "caster"),
          "kpi_deg": _gf(_s_h, "kpi"),
          "scrub_radius_mm": _gf(_s_h, "scrub_radius"),
          "roll_centre_front_mm": _mid("rc_front"),
          "roll_centre_rear_mm": _mid("rc_rear"),
          "max_lateral_g": _lat(),
      }
      md = project_mod.build_handover_markdown(store, geometry=geo,
                                               frame_tag=_kk_frame_tag(long=True))
      ec = st.columns(3)
      ec[0].download_button("⬇ Handover (.md)", md, file_name=f"{_report_slug()}_handover.md",
                            mime="text/markdown", width='stretch')
      ec[1].download_button("⬇ Project data (.json)", store.as_json(),
                            file_name="project.json", mime="application/json",
                            width='stretch')
      # BUILD ON DEMAND, NOT ON EVERY RUN. This is a module-scope tab body, so
      # it executes on every Streamlit script-run — and it used to render the
      # whole handover PDF, figures included, before anyone asked for it. That
      # single call was what pulled reportlab and matplotlib into the process.
      # The .md and .json exports above are free and stay eager; only the PDF
      # waits for a click. Cached against a hash of the markdown so a rerun
      # reuses the bytes and an edited handover invalidates them.
      _hv_sig = _hashlib_sig(md.encode("utf-8"))
      _hv_cached = st.session_state.get("_handover_pdf")
      _hv_bytes = (_hv_cached[1] if _hv_cached and _hv_cached[0] == _hv_sig
                   else None)
      if _hv_bytes is None:
          if ec[2].button("🖨 Build handover PDF", width='stretch',
                          key="handover_pdf_build",
                          help="Renders the captured charts into the PDF. "
                               "The download appears here when it's ready."):
              try:
                  pdf_path = os.path.join(tempfile.gettempdir(),
                                          f"{_report_slug()}_handover.pdf")
                  # The fourth export path. The feature, subsystem and
                  # Integration exports were wired to the captured charts; this
                  # one was missed, so the handover — the document that
                  # outlives everyone who wrote it — was the only PDF still
                  # shipping without its figures.
                  with st.spinner("Rendering charts into the handover PDF…"):
                      project_mod.render_pdf(md, pdf_path,
                                             figures=collect_report_figures())
                  with open(pdf_path, "rb") as f:
                      st.session_state["_handover_pdf"] = (_hv_sig, f.read())
                  _hv_bytes = st.session_state["_handover_pdf"][1]
                  ec[2].download_button(
                      "⬇ Handover (.pdf)", _hv_bytes,
                      file_name=f"{_report_slug()}_handover.pdf",
                      mime="application/pdf", width='stretch',
                      key="handover_pdf_now")
                  #  NO RERUN. Building the PDF used to end with st.rerun() so the download
                  #  button would appear on the next pass. That pass re-executes the WHOLE
                  #  script — every tab body, every solve — which on this app is seconds of work
                  #  and, for the aero solvers, wipes results that were gated on a button press.
                  #  Asking for a PDF should not cost a full re-render. Streamlit repaints after
                  #  the callback anyway, so the bytes are simply used in this same run.
              except Exception as e:
                  ec[2].markdown(f"<p class='hint'>PDF unavailable: {e}</p>",
                                 unsafe_allow_html=True)
      else:
          ec[2].download_button("⬇ Handover (.pdf)", _hv_bytes,
                                file_name=f"{_report_slug()}_handover.pdf",
                                mime="application/pdf", width='stretch')


def _mass_and_log(app, store):
    """The mass list (kg), the decision log and the report."""
    import plotly.graph_objects as go
    import streamlit as st
    from suspension import integration as integ_mod, project as project_mod, units as units_mod
    from ui.shell import PLOT_LAYOUT
    _report_org_name, metric, uval = app.report_org_name, app.metric, app.uval

    _mass_list(app, store)

    if store.mass_by_team():
        _uMs = units_mod.label("kg")
        figW = go.Figure()
        teams = list(store.mass_by_team().keys())
        masses = [units_mod.from_metric(v, "kg")
                  for v in store.mass_by_team().values()]
        colors = [integ_mod.TEAMS.get(t, {}).get("color", "#888") for t in teams]
        figW.add_trace(go.Bar(x=masses, y=teams, orientation="h",
                              marker_color=colors))
        figW.update_layout(**PLOT_LAYOUT, title=f"Mass by subteam ({_uMs})",
                           height=max(220, 40 * len(teams)), xaxis_title=_uMs,
                           yaxis_title="")
        st.plotly_chart(figW, width='stretch')

    with st.expander("🟢 Log a part's mass", expanded=True):
      wc = st.columns([1.2, 1.4, 0.7, 1, 1.4, 1])
      w_team = wc[0].selectbox("Team", list(integ_mod.TEAMS.keys()),
                               format_func=lambda k: integ_mod.TEAMS[k]["label"], key="w_team")
      w_name = wc[1].text_input("Part name", key="w_name")
      w_qty = wc[2].number_input("Qty", value=1, min_value=1, step=1, key="w_qty")
      w_mass = wc[3].number_input("Mass each (g)", value=0.0, step=10.0, key="w_mass")
      w_mat = wc[4].selectbox("Material", list(project_mod.MATERIALS.keys()), key="w_mat")
      w_src = wc[5].selectbox("Source", ["manual", "cad_estimate"], key="w_src")
      if st.button("+ Add part", width='content'):
          if w_name and w_mass > 0:
              store.add_weight(project_mod.WeightItem(
                  team=w_team, name=w_name, mass_g=float(w_mass), qty=int(w_qty),
                  material=w_mat, source=w_src))
              store.save()
              st.rerun()
          else:
              st.warning("Enter a part name and a mass above zero.")

      if store.weights:
          st.markdown("###### Logged parts")
          for i, w in enumerate(store.weights):
              cc = st.columns([2, 3, 1, 1.5, 1.5, 0.8])
              cc[0].markdown(f"<span class='tag'>{integ_mod.TEAMS.get(w.team,{}).get('label',w.team)}</span>",
                             unsafe_allow_html=True)
              cc[1].write(w.name)
              cc[2].write(f"×{w.qty}")
              cc[3].write(uval(w.mass_g, "g_mass"))
              cc[4].write("= " + uval(w.total_g/1000, "kg", fmt="{:.2f}"))
              if cc[5].button("✕", key=f"del_{i}"):
                  store.remove_weight(i)
                  store.save()
                  st.rerun()

      st.markdown("---")
    with st.expander("⚙️ Log a design decision", expanded=False):
      st.markdown('<p class="hint">This is the section next year\'s team thanks you for. '
                  'Write down <i>why</i>, not just what — the reasoning is what gets lost.</p>',
                  unsafe_allow_html=True)

      # ---- Quick-add: one-tap templates to kill logging friction ----------
      QUICK_TEMPLATES = {
          "⚙ Geometry change": ("Geometry change", "changed-geometry",
                                "Changed [what] from [old] to [new] because [reason]. "
                                "Trade-off: [what it costs]."),
          "🔧 Material / part choice": ("Material choice", "material",
                                "Chose [material/part] for [component] because [reason]. "
                                "Considered [alternative] but [why not]."),
          "⚠ Interference found": ("Interference found", "interference",
                                "[Part] interferes with [what] at [condition]. "
                                "Resolved by [action] / flagged for [who]."),
          "🧪 Test result": ("Test result", "test",
                                "Tested [what]. Result: [outcome]. "
                                "Means we should [implication]."),
          "❌ Didn't work": ("Didn't work", "rejected",
                                "Tried [approach] for [goal]. Didn't work because [reason]. "
                                "Avoid repeating — instead [what to do]."),
      }
      st.markdown('<p class="hint" style="margin-bottom:.2rem;">Quick start — tap a '
                  'template, then just fill in the brackets:</p>', unsafe_allow_html=True)
      qcols = st.columns(len(QUICK_TEMPLATES))
      for i, (label, (title, tag, body)) in enumerate(QUICK_TEMPLATES.items()):
          if qcols[i].button(label, key=f"qt_{i}", width='stretch'):
              # Seed the widget keys directly, before the widgets are created below.
              st.session_state["d_title"] = title
              st.session_state["d_tags"] = tag
              st.session_state["d_rationale"] = body
              st.rerun()

      dc = st.columns([1.2, 2, 1.2])
      d_team = dc[0].selectbox("Team", list(integ_mod.TEAMS.keys()),
                               format_func=lambda k: integ_mod.TEAMS[k]["label"], key="d_team")
      d_title = dc[1].text_input("Decision", key="d_title")
      d_author = dc[2].text_input("Author", key="d_author")
      d_rationale = st.text_area("Rationale — why this choice, what were the trade-offs",
                                 key="d_rationale", height=90)
      tc = st.columns([1.4, 1.4])
      d_part = tc[0].text_input("Part / system (e.g. front upright, radiator)", key="d_part",
                                placeholder="what this decision is about")
      d_tags = tc[1].text_input("Tags (comma-separated)", key="d_tags",
                                placeholder="roll-centre, front, packaging…")
      if st.button("+ Log decision"):
          if d_title and d_rationale:
              store.add_decision(project_mod.Decision(
                  team=d_team, title=d_title, rationale=d_rationale, author=d_author,
                  tags=d_tags, part=d_part))
              store.save()
              for k in ("d_title", "d_tags", "d_rationale", "d_part"):
                  st.session_state.pop(k, None)
              st.rerun()
          else:
              st.warning("Enter a decision title and rationale.")

      if store.decisions:
          st.markdown("###### Search the decision log")
          sc = st.columns([2.2, 1.2, 1.2, 1.2])
          d_query = sc[0].text_input("Search", key="dec_search",
                                     placeholder="search title, rationale, author, tags, part…",
                                     label_visibility="collapsed")
          team_opts = ["all teams"] + list(integ_mod.TEAMS.keys())
          d_fteam = sc[1].selectbox("Team", team_opts, key="dec_fteam",
                                    format_func=lambda k: "All teams" if k == "all teams"
                                    else integ_mod.TEAMS[k]["label"], label_visibility="collapsed")
          tag_opts = ["all tags"] + store.all_decision_tags()
          d_ftag = sc[2].selectbox("Tag", tag_opts, key="dec_ftag",
                                   format_func=lambda k: "All tags" if k == "all tags" else k,
                                   label_visibility="collapsed")
          part_opts = ["all parts"] + store.all_decision_parts()
          d_fpart = sc[3].selectbox("Part", part_opts, key="dec_fpart",
                                    format_func=lambda k: "All parts" if k == "all parts" else k,
                                    label_visibility="collapsed")

          results = store.search_decisions(
              query=d_query,
              team=None if d_fteam == "all teams" else d_fteam,
              tag=None if d_ftag == "all tags" else d_ftag,
              part=None if d_fpart == "all parts" else d_fpart)

          st.markdown(f"<p class='hint'>{len(results)} of {len(store.decisions)} "
                      f"decisions</p>", unsafe_allow_html=True)

          for d in results:
              meta = f"{integ_mod.TEAMS.get(d.team,{}).get('label',d.team)} · {d.date}"
              if d.author:
                  meta += f" · {d.author}"
              dpart = getattr(d, "part", "") or ""
              if dpart:
                  meta += f" · ⛭ {dpart}"
              auto = "<span class='tag good' style='margin-left:6px;'>auto-captured</span>" \
                  if "auto" in (d.tags or "") else ""
              # render user tags as chips (excluding the internal auto-captured marker)
              chips = ""
              for t in (d.tags or "").split(","):
                  t = t.strip()
                  if t and t != "auto-captured":
                      chips += f"<span class='tag' style='margin-right:4px;'>{t}</span>"
              chip_row = f"<div style='margin-top:.3rem;'>{chips}</div>" if chips else ""
              st.markdown(f"<div class='card' style='margin:.3rem 0;'>"
                          f"<b>{d.title}</b>{auto}<br><span class='hint'>{meta}</span><br>"
                          f"<span style='font-size:.9rem;'>{d.rationale}</span>{chip_row}</div>",
                          unsafe_allow_html=True)
          if not results:
              st.markdown("<p class='hint'>No decisions match — try a broader search or "
                          "clear the filters.</p>", unsafe_allow_html=True)

      st.markdown("---")


def _mass_list(app, store):
    """The parts with their mass against the target (kg)."""
    import streamlit as st
    _report_org_name, metric = app.report_org_name, app.metric

    # Surface storage problems instead of silently losing data.
    _degraded = getattr(store.backend, "degraded_reason", None)
    if _degraded:
        st.error(f"⚠ {_degraded}")
    if getattr(store, "load_error", None):
        st.error(f"⚠ {store.load_error}")

    # Tell the user whether their data is persisting or session-only.
    _is_persistent = type(store.backend).__name__ in ("SupabaseBackend", "WorkspaceScopedSupabaseBackend")
    if _is_persistent:
        st.markdown('<span class="tag good">● persistent storage — data survives '
                    'restarts</span>', unsafe_allow_html=True)
    else:
        st.markdown('<span class="tag warn">● local/session storage — set up Supabase '
                    'for permanent team data (see README)</span>', unsafe_allow_html=True)

    st.markdown('<p class="hint">The lightest reliable car is the advantage money '
                'can\'t buy — and the reasoning behind your design is the thing a team '
                'loses every graduation. This page is the persistent record: it saves '
                'to <code>project.json</code> in the project folder, so commit that file '
                'to the repo and the knowledge survives the handover.</p>',
                unsafe_allow_html=True)

    # ---------------- Project history: who changed what, and restore -------- #
    # The database keeps the last 20 versions of the project (server-side
    # trigger — see docs/sql/project_history.sql). This panel turns that
    # into the audit trail: a timeline of "what changed between saves", and a
    # one-click restore that goes through the optimistic lock (so it can't
    # clobber a teammate's newer work, and is itself undoable).
    with st.expander("🕘 Project history — who changed what, restore old versions",
                     expanded=False):
        try:
            from suspension import history as _hist_mod
            _hcols = st.columns([3, 1])
            _hcols[0].markdown(
                '<p class="hint">Every save keeps the previous version. The '
                'timeline below shows what changed between versions; restoring '
                'snapshots the version it replaces, so a wrong restore is one '
                'more restore away from undone.</p>', unsafe_allow_html=True)
            # Loaded on request only: Streamlit runs a collapsed expander's body
            # on every rerun, and each saved version is a full copy of the
            # project (CAD library included), so fetching here on every visit
            # was the bulk of the database egress.
            if _hcols[1].button("↻ Load / refresh", key="hist_refresh"):
                st.session_state["_hist_cache"] = _hist_mod.fetch_history(
                    store.backend, limit=20)
            _snaps, _hreason = st.session_state.get("_hist_cache", (None, None))
            if _snaps is None:
                st.caption("History is loaded on request, because every saved "
                           "version is a full copy of the project. Press "
                           "Load / refresh to see it.")
            elif _hreason:
                st.info(_hreason)
            elif not _snaps:
                st.caption("No history yet — it starts accumulating from the "
                           "project's next save.")
            else:
                # Row 0: current live state vs the most recently replaced version
                _cur = store._payload()
                _rows = [("current", "Current (unsaved view of this session)",
                          _snaps[0].data, _cur)] + [
                    (f"v{s.hist_id}",
                     (f"Version until {s.replaced_at[:19].replace('T', ' ')}"
                      + (f" — saved by {s.data.get('saved_by')}"
                         if s.data.get('saved_by') else "")),
                     (_snaps[i + 1].data if i + 1 < len(_snaps) else None),
                     s.data)
                    for i, s in enumerate(_snaps)]
                for _rk, _rlabel, _older, _newer in _rows:
                    if _older is None:
                        st.markdown(f"**{_rlabel}** — earliest recorded version")
                        _chg = []
                    else:
                        _chg = _hist_mod.diff_project(_older, _newer)
                        st.markdown(f"**{_rlabel}** — "
                                    f"{_hist_mod.summarize_changes(_chg)}")
                    if _chg:
                        with st.container():
                            for _c in _chg[:30]:
                                st.caption(str(_c))
                            if len(_chg) > 30:
                                st.caption(f"… and {len(_chg) - 30} more")
                    if _rk != "current":
                        _rc = st.columns([2.4, 1])
                        _sure = _rc[0].checkbox(
                            "I understand this replaces the current project "
                            "(the replaced version stays restorable)",
                            key=f"hist_sure_{_rk}")
                        if _rc[1].button("⤺ Restore this version",
                                         key=f"hist_go_{_rk}",
                                         disabled=not _sure):
                            _blob_src = next(s.data for s in _snaps
                                             if f"v{s.hist_id}" == _rk)
                            _ok, _msg = _hist_mod.restore(store, _blob_src)
                            if _ok:
                                st.session_state.pop("_hist_cache", None)
                                st.success(_msg)
                                st.rerun()
                            else:
                                st.error(f"Not restored: {_msg}")
                    st.divider()
        except Exception as _hist_e:
            # Audit convention: a panel that puts verdicts/numbers in front of
            # a user never fails silently.
            st.warning(f"Project history panel unavailable: "
                       f"{type(_hist_e).__name__}: {_hist_e}")

    hcol1, hcol2, hcol3 = st.columns(3)
    # Seed from the active workspace so a new team's documents are correctly
    # headed before anyone configures anything. Only ever a SEED: once the
    # field holds a value it is the team's to edit, and this must not overwrite
    # it on the next rerun.
    _seed_team = store.team_name or _report_org_name()
    store.team_name = hcol1.text_input(
        "Team", value=_seed_team,
        placeholder="e.g. Long Beach Racing",
        help="Heads every exported PDF. Defaults to your workspace name.")
    store.season = hcol2.text_input("Season", value=store.season)
    store.target_mass_kg = hcol3.number_input("Target mass",
                                              value=float(store.target_mass_kg), step=5.0)

    b = store.budget_status()
    bcol = st.columns(3)
    bcol[0].markdown(metric("Current mass", f"{b['total_kg']:.1f}", "kg"), unsafe_allow_html=True)
    bcol[1].markdown(metric("Target", f"{b['target_kg']:.0f}", "kg"), unsafe_allow_html=True)
    bcol[2].markdown(metric("Delta", f"{b['delta_kg']:+.1f}", "kg",
                            "bad" if b["over_budget"] else "good"), unsafe_allow_html=True)
