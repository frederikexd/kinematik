# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/integration.py — the Integration tab: do the subsystems fit together?
# ============================================================================
"""The Integration tab: a menu of whole-car questions, and the ledger where each subteam declares its numbers. The checks are in
suspension/interfaces.py."""
from __future__ import annotations


def render(app, hp, kin):
    """Draw the tab. Masses in kg, sizes in mm, power in kW. `hp` and `kin` are the hardpoints (mm) and the suspension solution."""
    import streamlit as st
    from ui import chassis_fit as chassis_fit_ui
    from ui import integration_document as integration_document_ui
    from ui import mount_clash as mount_clash_ui
    from ui import mythbuster as mythbuster_ui
    from ui import verdict_center as verdict_center_ui
    _kk_frame_tag, feature_menu = app.kk_frame_tag, app.feature_menu
    from suspension import interfaces as interfaces_mod
    _make_store = app.make_store
    log_decision_now = app.log_decision_now
    metric = app.metric
    publish_ledger = app.publish_ledger
    unum = app.unum
    uval = app.uval

    # Every interface number declared below implicitly assumes a coordinate
    # convention — surface which one, right where the numbers are declared.
    _itag = _kk_frame_tag()
    if _itag:
        st.caption(f"🧭 {_itag} — every number declared here carries this frame tag.")
    else:
        st.caption("🧭 No coordinate convention declared yet — set one in "
                   "**Checks → Frames & Datums** so x/y/z mean the same thing "
                   "to every subteam reading this ledger.")
    from ui import rules_quick as _rules_quick
    _rules_quick.render(st.session_state.get("vp"))
    _iview = feature_menu("integration",
        ["Verdict Center", "Cross-subsystem ledger",
         "Integration Document",
         "Subsystem ↔ chassis (CAD fit)", "Mount-point clash",
         # Wired in Aug 2026. These four panels were complete, tested and
         # unreachable — built, then never given a home in any menu. The
         # Integration tab is where they belong: each one answers a
         # whole-car question rather than a single-subsystem one.
         "Worthwhile once assembled?", "Architecture synthesis",
         "Transient degradation", "Calculation report"],
        title="Integration tools",
        descriptions={
            "Verdict Center": "Whole-car verdict, per-subsystem boxes, sanity-check",
            "Cross-subsystem ledger": "Declare each subsystem's interface numbers",
            "Integration Document": "The one combined doc — every committed feature, "
                                    "grouped by subsystem",
            "Subsystem ↔ chassis (CAD fit)": "Does it fit the chassis envelope?",
            "Mount-point clash": "Mount-point clearance & clash check",
            "Worthwhile once assembled?": "No-go gate + paper-vs-real lap sim — the "
                                          "points you lose when estimates meet reality",
            "Architecture synthesis": "Mixed-variable NSGA-II co-optimizer over "
                                      "discrete switches and continuous geometry",
            "Transient degradation": "Corner drift over a long run under heat, "
                                     "bushing compliance and grip decay",
            "Calculation report": "Stamped calculation-report PDF, with Drive "
                                  "export when credentials are configured"})

    _show_ledger = (_iview == "Cross-subsystem ledger")
    if _iview == "Verdict Center":
        try:
            verdict_center_ui.render(app)
        except Exception as _vce:
            st.warning(f"Verdict Center unavailable: {_vce}")
            mythbuster_ui.render(app)
    elif _iview == "Integration Document":
        try:
            integration_document_ui.render(app)
        except Exception as _ide:
            st.warning(f"Integration Document unavailable: {_ide}")
    elif _iview == "Subsystem ↔ chassis (CAD fit)":
        chassis_fit_ui.render(app, hp, kin)
    elif _iview == "Mount-point clash":
        mount_clash_ui.render(app)
    elif _iview == "Worthwhile once assembled?":
        try:
            from ui import worthwhile as _worthwhile_mod
            _worthwhile_mod.render()
        except Exception as _wwe:
            st.warning(f"Worthwhileness panel unavailable: {_wwe}")
    elif _iview == "Architecture synthesis":
        try:
            from ui import arch_synth as _arch_mod
            _arch_mod.render()
        except Exception as _ase:
            st.warning(f"Architecture synthesis unavailable: {_ase}")
    elif _iview == "Transient degradation":
        try:
            from ui import degradation as _degr_mod
            _degr_mod.render()
        except Exception as _dge:
            st.warning(f"Transient degradation unavailable: {_dge}")
    elif _iview == "Calculation report":
        try:
            from ui import report as _report_mod
            _report_mod.render()
        except Exception as _rpe:
            st.warning(f"Calculation report unavailable: {_rpe}")

    if _show_ledger:
      st.markdown('<p class="hint">OptimumK, ANSYS and SolidWorks each go deep in '
                  '<b>one</b> domain. What no team has is this: a place where the '
                  '<b>interfaces between</b> subsystems are owned and checked. Each team '
                  'enters what it <i>needs from</i> the car and what it <i>provides to</i> '
                  'it; KinematiK flags the conflicts — the radiator that won\'t fit the '
                  'duct, the motor torque that exceeds the driveline, the eight "~12 kg" '
                  'estimates that blow the budget — <b>while they\'re still cheap to fix</b>. '
                  'It does not simulate your subsystem (your own tool does that better); '
                  'it owns the channels between them, and flags every placeholder number '
                  'so a green board never means more than the data behind it. The '
                  '<i>Suspension ↔ chassis</i> view above checks the geometric fit of '
                  'any physical subsystem against the chassis CAD — suspension by swept '
                  'clearance through travel, the rest by static envelope fit.</p>',
                  unsafe_allow_html=True)

      _IF = interfaces_mod
      led = _IF.IntegrationLedger.from_dict(st.session_state.ledger)

      _car_limits(app, _IF, led)

      # ---- documentation export ---- #
      with st.expander("⚙️ Documentation export", expanded=False):
        st.markdown('<p class="hint">The ledger doubles as living documentation. As each '
                    'team locks numbers and writes the <b>why</b>, it\'s captured with owner '
                    'and date; changes are batched into the pending log above and committed '
                    'to the handover record on demand. Export the whole interface contract, '
                    'rationale included, as a design-event-ready document — no write-up '
                    'scramble before the report deadline, and no dependency on the backend '
                    'being online.</p>',
                    unsafe_allow_html=True)
        try:
            _team = _make_store().team_name or "FSAE Team"
        except Exception:
            _team = "FSAE Team"
        _report_md = _IF.build_interface_markdown(led, team_name=_team)
        ec = st.columns([1, 1, 2])
        ec[0].download_button("📄 Download interface report (.md)", _report_md,
                              file_name="interface_contract.md", mime="text/markdown",
                              width='stretch')
        with ec[1]:
            if st.button("👁 Preview report", width='stretch'):
                st.session_state._show_iface_report = not st.session_state.get("_show_iface_report", False)
        if st.session_state.get("_show_iface_report"):
            st.markdown(_report_md)

        st.markdown('<p class="hint" style="border-left:2px solid #2a3340;padding-left:10px;">'
                    'This is the edge OptimumK / ANSYS / SolidWorks don\'t give you: not '
                    'deeper single-domain physics, but a live, checkable contract <i>between</i> '
                    'domains — with mass and CG wired into the real vehicle model, every '
                    'placeholder number flagged, and the whole thing exportable as the '
                    'design justification judges ask for.</p>',
                    unsafe_allow_html=True)


def _car_limits(app, _IF, led):
    """The limits of the whole car that the checks use (kg, V, A)."""
    import streamlit as st
    unum = app.unum

    # ---- car-level shared limits the checks validate against -------------- #
    with st.expander("Car-level budgets & limits (the shared contract)", expanded=False):
        lc = st.columns(3)
        led.target_mass_kg = unum(lc[0], "Mass target (kg, incl. driver)",
                                   100.0, 400.0, float(led.target_mass_kg), "kg", step=5.0)
        led.includes_driver_kg = unum(lc[1], "of which driver (kg)",
                                      0.0, 120.0, float(led.includes_driver_kg), "kg", step=5.0)
        led.driveline_torque_limit_nm = unum(lc[2], "Driveline torque rating (N·m)",
                                             0.0, 1000.0,
                                             float(led.driveline_torque_limit_nm or 0.0), "N·m", step=10.0) or None
        lc2 = st.columns(3)
        led.lv_voltage_v = lc2[0].number_input("LV bus (V)", 6.0, 60.0, value=float(led.lv_voltage_v), step=1.0)
        led.lv_supply_capacity_w = unum(lc2[1], "LV supply capacity (W)", 0.0, 5000.0, float(led.lv_supply_capacity_w), 'W', step=50.0)
        led.accumulator_voltage_v = lc2[2].number_input("Accumulator (V)", 0.0, 600.0,
                                                         value=float(led.accumulator_voltage_v), step=10.0)
        lc3 = st.columns(4)
        ex = unum(lc3[0], "Chassis interior X (mm)", 0.0, 3000.0,
                  float((led.chassis_envelope_mm or (0, 0, 0))[0]), "mm", step=10.0)
        ey = unum(lc3[1], "interior Y (mm)", 0.0, 2000.0,
                  float((led.chassis_envelope_mm or (0, 0, 0))[1]), "mm", step=10.0)
        ez = unum(lc3[2], "interior Z (mm)", 0.0, 2000.0,
                  float((led.chassis_envelope_mm or (0, 0, 0))[2]), "mm", step=10.0)
        led.chassis_envelope_mm = (ex, ey, ez) if (ex and ey and ez) else None
        led.total_cooling_airflow_cms = unum(lc3[3], "Cooling airflow (m³/s)", 0.0, 5.0,
                                             float(led.total_cooling_airflow_cms), "m³/s", step=0.05)

    # Which fields each subsystem typically declares — keeps each editor focused.
    # Every physical subsystem that the "Subsystem ↔ chassis (CAD fit)" view can
    # check against the chassis must be able to declare an envelope here — the fit
    # reads env_x/y/z straight from this ledger. Suspension is the only exception
    # (it gets a swept-clearance check, not a static box), and data-acquisition is
    # excluded from the CAD fit entirely, so neither needs env fields.
    # peak_current_a must be declarable by ANY subsystem that can put a load on a
    # board trace — the pre-fab board check sums these onto a trace for the
    # worst-case simultaneous load ("brake light + both fans at once"). Restricting
    # it to electrics meant cooling/brakes/etc. had no current field, so they could
    # never contribute, and the board check could never compute a current.
    FIELDSETS = {
        "common": ["mass_kg", "cg_x_mm", "cg_y_mm", "cg_z_mm"],
        "aerodynamics": ["env_x_mm", "env_y_mm", "env_z_mm"],
        "brakes": ["brake_torque_nm", "mount_load_n", "mount_points",
                   "peak_current_a",
                   "env_x_mm", "env_y_mm", "env_z_mm"],
        "chassis": ["env_x_mm", "env_y_mm", "env_z_mm"],
        "cooling": ["cooling_airflow_cms", "peak_current_a",
                    "env_x_mm", "env_y_mm", "env_z_mm"],
        "data-acquisition": ["power_draw_w", "voltage_v", "peak_current_a"],
        "electrics": ["power_draw_w", "voltage_v", "peak_current_a",
                      "env_x_mm", "env_y_mm", "env_z_mm"],
        "powertrain": ["peak_torque_nm", "peak_power_kw", "voltage_v",
                       "peak_current_a",
                       "cooling_airflow_cms", "heat_reject_w",
                       "env_x_mm", "env_y_mm", "env_z_mm"],
        "suspension": ["mount_load_n", "mount_points"],
    }
    FIELD_META = {
        "mass_kg": ("Mass (kg)", 0.0, 200.0, 0.5),
        "cg_x_mm": ("CG x — rearward (mm)", 0.0, 3000.0, 10.0),
        "cg_y_mm": ("CG y — right (mm)", -500.0, 500.0, 5.0),
        "cg_z_mm": ("CG z — up (mm)", 0.0, 1000.0, 5.0),
        "env_x_mm": ("Envelope X (mm)", 0.0, 3000.0, 10.0),
        "env_y_mm": ("Envelope Y (mm)", 0.0, 2000.0, 10.0),
        "env_z_mm": ("Envelope Z (mm)", 0.0, 2000.0, 10.0),
        "mount_load_n": ("Peak mount load (N)", 0.0, 50000.0, 100.0),
        "mount_points": ("# mount points", 0.0, 12.0, 1.0),
        "power_draw_w": ("Power draw (W)", 0.0, 5000.0, 10.0),
        "voltage_v": ("Voltage (V)", 0.0, 600.0, 1.0),
        "peak_current_a": ("Peak current (A)", 0.0, 600.0, 5.0),
        "heat_reject_w": ("Heat rejected (W)", 0.0, 50000.0, 100.0),
        "cooling_airflow_cms": ("Cooling airflow req (m³/s)", 0.0, 5.0, 0.05),
        "peak_torque_nm": ("Peak torque (N·m)", 0.0, 1000.0, 10.0),
        "peak_power_kw": ("Peak power (kW)", 0.0, 200.0, 5.0),
        "brake_torque_nm": ("Brake torque/corner (N·m)", 0.0, 5000.0, 50.0),
    }
    EMOJI = {"aerodynamics": "💛", "brakes": "🧡", "chassis": "💜", "cooling": "🩵",
             "data-acquisition": "💚", "electrics": "💙", "powertrain": "❤️",
             "suspension": "🩷"}

    _ledger(app, EMOJI, FIELDSETS, FIELD_META, _IF, led)


def _ledger(app, EMOJI, FIELDSETS, FIELD_META, _IF, led):
    """Every subsystem's declared numbers, and what does not match (kg, mm, kW, A)."""
    import streamlit as st
    from suspension import analytics as _axn, units as units_mod
    log_decision_now = app.log_decision_now
    metric = app.metric
    publish_ledger = app.publish_ledger
    uval = app.uval

    roll = _subsystem_forms(app, EMOJI, FIELDSETS, FIELD_META, _IF, led)

    # ---- close the loop with the real physics ---- #
    with st.expander("⚙️ Feed the build back into the physics", expanded=False):
      if roll["cg_mm"]:
          cgz = roll["cg_mm"][2]
          total_with_driver = roll["total_kg"] + (led.includes_driver_kg or 0.0)
          cc = st.columns([2, 1])
          _uM = units_mod.label("kg")
          _uL = units_mod.label("mm")
          _tot = units_mod.from_metric(roll["total_kg"], "kg")
          _drv = units_mod.from_metric(led.includes_driver_kg or 0.0, "kg")
          _twd = units_mod.from_metric(total_with_driver, "kg")
          _cgz = units_mod.from_metric(cgz, "mm")
          cc[0].markdown(f'<p class="hint">The declared build gives a combined mass of '
                         f'<b>{_tot:.1f} {_uM}</b> (+{_drv:.0f} {_uM} '
                         f'driver = {_twd:.1f} {_uM}) and a CG height of '
                         f'<b>{_cgz:.0f} {_uL}</b>. This is the number suspension\'s load-transfer '
                         f'and the lap sim should be using — push it through so every other '
                         f'tab reflects the real car, not an assumption.</p>',
                         unsafe_allow_html=True)
          if cc[1].button("→ Use this mass & CG in the vehicle model",
                          width='stretch'):
              _axn.auto_engage("integration", action="mass_cg_push")
              st.session_state.vp["mass"] = float(total_with_driver)
              st.session_state.vp["cg_height"] = float(cgz)
              _logged = log_decision_now(
                  "integration", "Build mass/CG pushed to vehicle model",
                  f"Subsystem ledger: {uval(total_with_driver, 'kg', fmt='{:.1f}')} total, "
                  f"CG height {uval(cgz, 'mm')}. Now driving load transfer & lap sim.",
                  author="integration")
              _axn.auto_complete("integration", action="mass_cg_push")
              st.success(f"Vehicle model updated: {_twd:.1f} {_uM}, "
                         f"CG {_cgz:.0f} {_uL}. Other tabs now use it."
                         + ("" if _logged else " (note: couldn't write to the handover "
                            "log — backend unavailable; the model change still applied.)"))
              st.rerun()
      else:
          st.markdown('<p class="hint">Once enough subsystems declare mass AND CG '
                      'location, the combined CG can be pushed straight into the vehicle '
                      'model here — closing the loop between the integration ledger and '
                      'the load-transfer/lap-time physics.</p>', unsafe_allow_html=True)

      # ---- pending change log (batched, committed on demand) ---- #
      _pending = st.session_state.get("_iface_changelog", [])
      if _pending:
          st.markdown("###### Pending change log")
          st.markdown(f'<p class="hint">{len(_pending)} interface change(s) captured this '
                      'session. They\'re held locally and written to the handover record '
                      'only when you commit — so editing never depends on the backend '
                      'being up.</p>', unsafe_allow_html=True)
          for e in _pending[-8:]:
              why = f" — <i>{e['why']}</i>" if e.get("why") else ""
              st.markdown(f'<div style="font-size:.86rem;color:#c9d3dd;padding:2px 0;">'
                          f'<b>{EMOJI.get(e["subsystem"],"")}{e["subsystem"]}</b> '
                          f'<span style="color:#8d99a6">{e["when"]} · {e["by"]}</span>: '
                          f'{"; ".join(e["changes"])}{why}</div>', unsafe_allow_html=True)
          pcols = st.columns([1, 1, 2])
          if pcols[0].button("✓ Commit to handover record", width='stretch'):
              ok = 0
              for e in _pending:
                  body = "; ".join(e["changes"]) + (f"  [why: {e['why']}]" if e["why"] else "")
                  if log_decision_now("integration", f"{e['subsystem']} interface updated",
                                      body, author=e["by"]):
                      ok += 1
              if ok == len(_pending):
                  st.session_state["_iface_changelog"] = []
                  # Re-baseline: committed values are the new "old" for future edits.
                  st.session_state["_iface_pre_edit"] = {}
                  st.success(f"Committed {ok} change(s) to the handover record.")
              else:
                  st.warning(f"Committed {ok} of {len(_pending)}. The handover backend "
                             "rejected the rest (it may be misconfigured or offline) — "
                             "your edits are safe; try again or export the report instead.")
          if pcols[1].button("Discard pending", width='stretch'):
              st.session_state["_iface_changelog"] = []
              st.session_state["_iface_pre_edit"] = {}
              st.rerun()

      # surface any backend logging errors quietly, without having crashed
      if st.session_state.get("_log_errors"):
          with st.expander(f"⚠ {len(st.session_state['_log_errors'])} handover-log "
                           "write(s) failed this session", expanded=False):
              st.caption("The handover/decision store couldn't be written. This is a "
                         "backend/storage issue (e.g. Supabase credentials or table), "
                         "not a problem with your design data — everything on screen is "
                         "intact and the report export below still works.")
              st.code("\n".join(st.session_state["_log_errors"][-5:]))


def _subsystem_forms(app, EMOJI, FIELDSETS, FIELD_META, _IF, led):
    """One form per subsystem (each field shows its own unit). Returns the mass roll-up in kg."""
    import datetime as _datetime
    import streamlit as st
    metric, publish_ledger = app.metric, app.publish_ledger

    with st.expander("⚙️ Each subsystem's interface", expanded=False):
      st.caption("Fill what's relevant. Blank = not declared yet (reported as MISSING, "
                 "not a silent pass). Untick “estimate” once a value is CAD/measured.")
      for s in _IF.SUBSYSTEMS:
          it = led.get(s) or _IF.SubsystemInterface(name=s)
          # Snapshot the PRE-edit interface so risk propagation below can diff
          # old→new and report real directions (not blank→new, which would read
          # every delta-based coupling as neutral and hide risk — a false green).
          _pre_edit = st.session_state.setdefault("_iface_pre_edit", {})
          if s not in _pre_edit:
              _pre_edit[s] = it.as_dict()
          with st.expander(f"{EMOJI.get(s,'•')}  {s}", expanded=False):
              fields = FIELDSETS["common"] + [f for f in FIELDSETS.get(s, [])
                                              if f not in FIELDSETS["common"]]
              vals = {}
              cols = st.columns(4)
              for i, fld in enumerate(fields):
                  label = FIELD_META[fld][0]
                  cur = getattr(it, fld)
                  # Blank-able text input: empty string == not declared (None), which is
                  # distinct from a real 0. Robust for negative-valued fields (CG y) too.
                  raw = cols[i % 4].text_input(
                      label, value=("" if cur is None else f"{cur:g}"),
                      key=f"if_{s}_{fld}", placeholder="—")
                  raw = raw.strip()
                  if raw == "":
                      vals[fld] = None
                  else:
                      try:
                          vals[fld] = float(raw)
                      except ValueError:
                          vals[fld] = None
                          cols[i % 4].caption("⚠ not a number — ignored")
              est = st.checkbox("These are estimates / placeholders", value=bool(it.is_estimate),
                                key=f"if_{s}_est")
              rationale = st.text_area(
                  "Why — design justification (this is what design-event judges ask for, "
                  "and it goes straight into the interface report)",
                  value=getattr(it, "rationale", "") or "", key=f"if_{s}_why", height=68)
              oc = st.columns(2)
              owner = oc[0].text_input("Owner", value=getattr(it, "owner", "") or "",
                                       key=f"if_{s}_owner",
                                       placeholder="who owns this interface")
              note = oc[1].text_input("Note (optional)", value=getattr(it, "notes", "") or "",
                                      key=f"if_{s}_note")
              new_it = _IF.SubsystemInterface(
                  name=s, is_estimate=est, notes=note, rationale=rationale, owner=owner,
                  updated_by=owner or getattr(it, "updated_by", ""),
                  updated_on=getattr(it, "updated_on", ""),
                  **{k: v for k, v in vals.items()})
              new_it.mounts_on = getattr(it, "mounts_on", None) or (
                  "suspension" if s in ("brakes",) else "chassis")
              # Capture any change into an in-SESSION change log. We deliberately do
              # NOT write to the persistent backend on every edit: that fired a remote
              # DB round-trip inside the render loop (and a backend hiccup could crash
              # the app). Changes are batched and committed on demand below.
              # Diff against the PERSISTED pre-edit snapshot (captured once per
              # session above), NOT against `it` — which is the live ledger value
              # and on every rerun already equals the edited text-input values, so
              # the diff would always come back empty and the cross-discipline risk
              # section below (gated on this changelog) would never appear.
              try:
                  _changes = _IF.diff_interfaces(_pre_edit.get(s), new_it)
              except Exception:
                  _changes = []
              if _changes:
                  new_it.updated_on = _datetime.date.today().isoformat()
                  entry = dict(
                      subsystem=s, when=new_it.updated_on, by=(owner or "—"),
                      changes=_changes,
                      why=rationale.strip() if rationale.strip() else "")
                  pending = st.session_state.setdefault("_iface_changelog", [])
                  sig = (s, tuple(_changes))
                  if not any((e["subsystem"], tuple(e["changes"])) == sig for e in pending):
                      pending.append(entry)
              led.set(new_it)

      # persist edits back to session
      publish_ledger(led.as_dict())

      # ---- run the checks ---- #
      findings = led.check_all()
      summary = _IF.summarize(findings)
      roll = led.mass_rollup()

      # board-level badge
      worst = summary["worst"]
      badge = {"fail": ("bad", "✗ INTEGRATION CONFLICTS"),
               "warning": ("warn", "⚠ WARNINGS"),
               "missing": ("warn", "◴ DATA MISSING"),
               "info": ("good", "ℹ INFO ONLY"),
               "ok": ("good", "✓ ALL CHECKS PASS")}.get(worst, ("warn", worst))
    with st.expander("⚙️ Integration board", expanded=False):
      bc = st.columns(5)
      cnt = summary["counts"]
      bc[0].markdown(metric("Status", badge[1].split(' ', 1)[1] if ' ' in badge[1] else badge[1],
                            "", badge[0]), unsafe_allow_html=True)
      bc[1].markdown(metric("Conflicts", str(cnt["fail"]), "fail",
                            "bad" if cnt["fail"] else "good"), unsafe_allow_html=True)
      bc[2].markdown(metric("Warnings", str(cnt["warning"]), "", "warn" if cnt["warning"] else "good"),
                     unsafe_allow_html=True)
      bc[3].markdown(metric("Missing", str(cnt["missing"]), "", "warn" if cnt["missing"] else "good"),
                     unsafe_allow_html=True)
      _massbadge = "bad" if (roll["declared"] and roll["delta_kg"] - led.includes_driver_kg > 0) else "good"
      bc[4].markdown(metric("Declared mass", f"{roll['total_kg']:.0f}", "kg"),
                     unsafe_allow_html=True)

      # findings list
      _SEV_CLS = {"fail": "bad", "warning": "warn", "missing": "warn",
                  "info": "", "ok": "good"}
      for f in sorted(findings, key=lambda x: ["fail", "warning", "missing", "info", "ok"].index(x.severity.value)):
          cls = _SEV_CLS.get(f.severity.value, "")
          who = " ↔ ".join(f"{EMOJI.get(x,'')}{x}" for x in f.subsystems) if f.subsystems else ""
          st.markdown(
              f'<div style="border-left:3px solid var(--line);padding:6px 12px;margin:4px 0;">'
              f'<span class="tag {cls}">{f.severity.value.upper()}</span> '
              f'<b>{f.check}</b> &nbsp;<span style="color:#8d99a6;font-size:.8rem">{who}</span><br>'
              f'<span style="font-size:.92rem">{f.message}</span></div>',
              unsafe_allow_html=True)

      _risk_and_release(app, EMOJI, findings, led)
    return roll


def _risk_and_release(app, EMOJI, findings, led):
    """What your edits touched, and the gate before a part is made (no units)."""
    import streamlit as st
    from suspension import risk_propagation as riskprop_mod
    log_decision_now = app.log_decision_now

    # ---- cross-discipline risk propagation + manufacturing-release gate ---- #
    # When a sub-team edits an interface, KinematiK already diffed it above. Here
    # we walk those changes through the coupling graph so the DOWNSTREAM risk on
    # every other subsystem shows up unprompted — the whole point being that a
    # freshman who bumps the motor map sees it just loaded the upright and heated
    # the cooling loop, before anyone has to think to ask.
    _rp_changed = sorted({e["subsystem"] for e in
                          st.session_state.get("_iface_changelog", [])})
    if _rp_changed:
        st.markdown("###### Cross-discipline risk — what your edits just touched")
        st.markdown('<p class="hint">Every interface change, walked through the '
                    'coupling graph. Each effect names both disciplines and carries an '
                    'honest confidence tag: <b>measured</b> (a KinematiK solver ran), '
                    '<b>coupled</b> (a modelled edge), or <b>judgement</b> '
                    '(engineering judgement, no backing physics).</p>',
                    unsafe_allow_html=True)
        _all_effects = []
        _pre = st.session_state.get("_iface_pre_edit", {})
        for _sub in _rp_changed:
            _new_iface = led.get(_sub)
            if _new_iface is None:
                continue
            # Diff against the captured PRE-edit snapshot so delta-based couplings
            # report real directions. Falling back to a blank baseline only when
            # no snapshot exists (first-ever edit) — and in that case the values
            # are genuinely new, so reporting their loads is still correct.
            _old_iface = (riskprop_mod.SubsystemInterface.from_dict(_pre[_sub])
                          if _sub in _pre else
                          riskprop_mod.SubsystemInterface(name=_sub))
            _rep = riskprop_mod.propagate_interface_edit(led, _old_iface, _new_iface)
            _all_effects.extend(_rep.effects)

        _DIR = {"worse": ("bad", "↑ risk"), "better": ("good", "↓ risk"),
                "neutral": ("", "→")}
        _CONF = {"measured": "good", "coupled": "warn", "judgement": "warn"}
        if _all_effects:
            for _e in sorted(_all_effects,
                             key=lambda x: {"worse": 0, "neutral": 1, "better": 2}[x.direction.value]):
                _dcls, _dlbl = _DIR[_e.direction.value]
                _q = (f"&nbsp;<b>{_e.delta_value:+g} {_e.delta_unit}</b>"
                      if _e.delta_value is not None else "")
                st.markdown(
                    f'<div style="border-left:3px solid var(--line);padding:6px 12px;margin:4px 0;">'
                    f'<span class="tag {_dcls}">{_dlbl}</span> '
                    f'<span class="tag {_CONF.get(_e.confidence.value,"")}">{_e.confidence.value}</span> '
                    f'<b>{EMOJI.get(_e.source_subsystem,"")}{_e.source_subsystem}</b> '
                    f'<span style="color:#8d99a6">→</span> '
                    f'<b>{EMOJI.get(_e.target_subsystem,"")}{_e.target_subsystem}</b>{_q}<br>'
                    f'<span style="font-size:.9rem">{_e.mechanism}</span></div>',
                    unsafe_allow_html=True)

            # roll the effects onto the team's LIVE DFMEA log (their wording)
            _rep_all = riskprop_mod.PropagationReport(effects=_all_effects)
            _sugg = riskprop_mod.dfmea_deltas(
                _rep_all, st.session_state.get("dfmea_rows", []))
            if _sugg:
                st.markdown('<p class="hint">These edits make existing DFMEA rows '
                            'more or less likely. Suggested Occurrence nudges (RPN '
                            'recomputed by the DFMEA engine — you still own the log):</p>',
                            unsafe_allow_html=True)
                for _s in _sugg:
                    _up = _s["rpn_suggested"] > _s["rpn_old"]
                    st.markdown(
                        f'<div style="font-size:.86rem;padding:2px 0;">'
                        f'<span class="tag {"bad" if _up else "good"}">'
                        f'RPN {_s["rpn_old"]}→{_s["rpn_suggested"]}</span> '
                        f'<b>{_s["failure_mode"]}</b> '
                        f'<span style="color:#8d99a6">(Occ {_s["occurrence_old"]}→'
                        f'{_s["occurrence_suggested"]}, via {_s["source"]})</span></div>',
                        unsafe_allow_html=True)

    _release_gate(app, findings, led)


def _release_gate(app, findings, led):
    """Clear a part before it is cut: which numbers are still estimates (no units)."""
    import datetime as _datetime
    import streamlit as st
    from suspension import analytics as _axn, interfaces as interfaces_mod, risk_propagation as riskprop_mod
    log_decision_now = app.log_decision_now

    # ---- MANUFACTURING-RELEASE GATE ---------------------------------------- #
    # One manufacturing shot: the failure that ends a season is a part cut to a
    # number that was still an estimate, or designed against a load that was only
    # an engineering-judgement coupling. This gate is a literal go/no-go per
    # subsystem about to be made: is every interface feeding it CONFIRMED (not an
    # estimate), and does every coupling into it rest on real physics?
    with st.expander("🔒 Manufacturing-release gate — clear a part before you cut it",
                     expanded=False):
        st.markdown(
            '<div style="border:1px solid #e0b000;background:rgba(224,176,0,.08);'
            'border-radius:6px;padding:10px 14px;margin-bottom:10px;">'
            '<b style="color:#e0b000">⚠ Always confirm with your subsystem lead before '
            'cutting.</b><br><span style="font-size:.9rem;color:#c9d3dd">'
            'This gate checks the data you entered against KinematiK\'s built-in coupling '
            'graph — it is a safety net, not a sign-off. The coupling edges are a sensible '
            'starting set, not gospel for <i>your</i> car: a real load path may be missing, '
            'and a "clear" verdict only means the numbers you declared are self-consistent. '
            'Have the lead sanity-check the approach and the edges loading this part before '
            'committing anything to manufacture.</span></div>',
            unsafe_allow_html=True)
        st.markdown('<p class="hint">Pick the subsystem whose parts are going to '
                    'manufacture. The gate passes only if its interface is marked '
                    '<b>confirmed</b> (not an estimate) and the cross-discipline '
                    'couplings loading it are solver-backed — because metal you cut '
                    'wrong, you cut once.</p>', unsafe_allow_html=True)
        _gate_sub = st.selectbox("Subsystem releasing to manufacture",
                                 interfaces_mod.SUBSYSTEMS, key="_mfg_gate_sub")
        if st.button("Run release gate", key="_mfg_gate_run"):
            try:
                _axn.engage("integration", "release_gate")
                _axn.complete("integration", "release_gate")
            except Exception:
                pass
            _blocks, _warns, _oks = [], [], []
            _gi = led.get(_gate_sub)
            # 1) is the subsystem's own interface confirmed and populated?
            if _gi is None or not _gi.declared_fields():
                _blocks.append("This subsystem hasn't declared an interface yet — "
                               "nothing to check the part against.")
            else:
                if _gi.is_estimate:
                    _blocks.append("Interface is still flagged ESTIMATE. Confirm the "
                                   "numbers before committing geometry to manufacture.")
                else:
                    _oks.append("Interface is confirmed (not an estimate).")
                if not (getattr(_gi, "rationale", "") or "").strip():
                    _warns.append("No design rationale recorded — judges ask for the "
                                  "‘why’, and so should you before cutting.")

            # 2) any unresolved hard conflict / missing data involving this part?
            for _f in findings:
                if _gate_sub in getattr(_f, "subsystems", []):
                    if _f.severity.value == "fail":
                        _blocks.append(f"Open integration conflict: {_f.message}")
                    elif _f.severity.value == "missing":
                        _warns.append(f"Missing data: {_f.message}")

            # 3) couplings that LOAD this part — are they solver-backed?
            for _c in riskprop_mod.COUPLINGS:
                if _c.target_subsystem != _gate_sub:
                    continue
                _src = led.get(_c.source_subsystem)
                _src_declared = _src is not None and bool(_src.declared_fields())
                if not _src_declared:
                    continue  # nothing flowing in on this edge yet
                if _c.confidence.value == "judgement":
                    _warns.append(
                        f"Load from {_c.source_subsystem} rests on engineering "
                        f"judgement, not physics ({_c.mechanism.split('.')[0]}).")
                if _src is not None and _src.is_estimate and _c.severity_hint.value in ("fail", "warning"):
                    _blocks.append(
                        f"{_c.source_subsystem} feeds a load into this part but its "
                        f"interface is still an ESTIMATE — confirm it before cutting.")

            # Persist the result so the sign-off interlock below survives the
            # checkbox/button reruns (a verdict computed only inside this button
            # block would vanish the moment the user ticks the confirm box).
            _gi_for_record = led.get(_gate_sub)
            st.session_state["_mfg_gate_result"] = dict(
                subsystem=_gate_sub,
                verdict=("block" if _blocks else "caution" if _warns else "clear"),
                blocks=list(_blocks), warns=list(_warns), oks=list(_oks),
                declared=(_gi_for_record.numeric_values() if _gi_for_record else {}),
                confirmed=(_gi_for_record is not None and not _gi_for_record.is_estimate),
            )

        # ---- render the stored verdict + sign-off interlock ---- #
        _gr = st.session_state.get("_mfg_gate_result")
        if _gr and _gr["subsystem"] == _gate_sub:
            _blocks, _warns, _oks = _gr["blocks"], _gr["warns"], _gr["oks"]
            # verdict
            if _gr["verdict"] == "block":
                st.markdown(f'<div class="tag bad" style="font-size:1rem">⛔ DO NOT '
                            f'RELEASE — {len(_blocks)} blocker(s)</div>',
                            unsafe_allow_html=True)
            elif _gr["verdict"] == "caution":
                st.markdown('<div class="tag warn" style="font-size:1rem">⚠ RELEASE '
                            'WITH CAUTION — review the items below</div>',
                            unsafe_allow_html=True)
            else:
                st.markdown('<div class="tag good" style="font-size:1rem">✅ CLEAR TO '
                            'MANUFACTURE — interface confirmed, loads solver-backed</div>',
                            unsafe_allow_html=True)
            for _b in _blocks:
                st.markdown(f'<div style="color:#ff6b6b;font-size:.9rem;padding:2px 0">⛔ {_b}</div>',
                            unsafe_allow_html=True)
            for _w in _warns:
                st.markdown(f'<div style="color:#e0b000;font-size:.9rem;padding:2px 0">⚠ {_w}</div>',
                            unsafe_allow_html=True)
            for _o in _oks:
                st.markdown(f'<div style="color:#5fd38a;font-size:.9rem;padding:2px 0">✓ {_o}</div>',
                            unsafe_allow_html=True)
            st.markdown(
                '<div style="font-size:.85rem;color:#e0b000;padding:8px 0 2px 0;">'
                '⚠ Whatever this verdict says, confirm with your subsystem lead before '
                'you cut — the lead should sanity-check both the approach and the '
                'coupling edges loading this part. A green gate means your declared '
                'numbers are consistent, not that the design is signed off.</div>',
                unsafe_allow_html=True)

            # ---- sign-off interlock ---- #
            # Only offer sign-off when the gate didn't hard-block: you cannot
            # record approval of a "DO NOT RELEASE". For block verdicts, the path
            # forward is fixing the blockers, not signing them off.
            if _gr["verdict"] == "block":
                st.markdown('<p class="hint">Resolve the blocker(s) above and re-run '
                            'the gate before any sign-off is possible.</p>',
                            unsafe_allow_html=True)
            else:
                st.markdown("###### Manufacturing sign-off")
                _so = st.columns([3, 2])
                _confirmed = _so[0].checkbox(
                    "I have confirmed this approach **and** the coupling edges loading "
                    "this part with my subsystem lead.",
                    key=f"_mfg_signoff_chk_{_gate_sub}")
                _lead = _so[1].text_input(
                    "Lead who confirmed", key=f"_mfg_signoff_lead_{_gate_sub}",
                    placeholder="lead's name")
                _ready = _confirmed and bool(_lead.strip())
                if not _ready:
                    st.caption("Tick the box and name the lead to record the sign-off.")
                if st.button("📝 Record manufacturing sign-off",
                             key=f"_mfg_signoff_btn_{_gate_sub}",
                             disabled=not _ready):
                    try:
                        _axn.engage("integration", "manufacturing_signoff")
                    except Exception:
                        pass
                    _vlabel = {"clear": "CLEAR TO MANUFACTURE",
                               "caution": "RELEASE WITH CAUTION"}[_gr["verdict"]]
                    _declared_txt = ", ".join(
                        f"{k}={v}" for k, v in _gr["declared"].items()) or "—"
                    _open_items = _gr["warns"]
                    _body = (
                        f"Manufacturing release sign-off for **{_gate_sub}**. "
                        f"Gate verdict: {_vlabel}. "
                        f"Confirmed with lead: {_lead.strip()}. "
                        f"Interface {'confirmed (not estimate)' if _gr['confirmed'] else 'still flagged ESTIMATE'}. "
                        f"Declared values at sign-off: {_declared_txt}."
                        + (f" Open caution items acknowledged: {'; '.join(_open_items)}."
                           if _open_items else ""))
                    _ok = log_decision_now(
                        "integration",
                        f"Manufacturing sign-off — {_gate_sub} ({_vlabel})",
                        _body, author=_lead.strip() or "—")
                    if _ok:
                        st.success(
                            f"Sign-off recorded for {_gate_sub}, confirmed with "
                            f"{_lead.strip()}, at {_datetime.datetime.now().strftime('%Y-%m-%d %H:%M')}. "
                            "It's in the decision log and will appear in the handover "
                            "export (PDF/Markdown/JSON) — a durable record, not a "
                            "file that gets lost on a laptop.")
                        try:
                            _axn.complete("integration", "manufacturing_signoff")
                        except Exception:
                            pass
                    else:
                        st.warning(
                            "Couldn't write to the handover record (backend "
                            "unavailable). Nothing was lost — re-try, or capture the "
                            "sign-off manually in Weight & Handover.")
                        try:
                            _axn.error("integration", kind="signoff_write_failed")
                        except Exception:
                            pass
