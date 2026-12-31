# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/pcb.py — the Electronics tab: a board, its harness and the ECU pins
# ============================================================================
"""The Electronics tab: the size of a board, a trace check, PCB Doctor (ui/pcb_doctor.py), the harness (ui/harness.py) and the ECU
pins (ui/ecu_pins.py)."""
from __future__ import annotations


def render(app):
    """Draw the tab. Board sizes in mm, current in A."""
    import streamlit as st
    from ui import harness as harness_ui
    from ui import pcb_doctor as pcb_doctor_ui
    _subsystem_cad_import = app.subsystem_cad_import
    publish_export_geometry = app.publish_export_geometry
    render_process_library = app.render_process_library
    unum = app.unum

    try:
      render_process_library("electrics", key_prefix="pcb_pl")
    except Exception:
      pass
    _subsystem_cad_import("data-acquisition", key_prefix="pcb")

    # ---- Board / sensor footprint — DXF export inputs ------------------- #
    # The Data-Acquisition Mesh & DXF tab draws a PCB/sensor bracket outline
    # from these dimensions. They live here so the user enters the export
    # geometry in the PCB tab, not only via a 3D part.
    st.markdown("#### 📐 Board / sensor footprint — DXF export inputs")
    st.markdown(
        '<p class="hint" style="margin:0 0 8px;">The <b>Mesh &amp; DXF</b> panel '
        'draws your PCB / sensor-bracket outline from these dimensions. Fill '
        'them in here and the export unlocks automatically.</p>',
        unsafe_allow_html=True)
    with st.expander("📐 Enter board footprint", expanded=False):
        _bd_cols = st.columns(3)
        _bd_w = unum(_bd_cols[0], "Board width (mm)", 10.0, 500.0, float(st.session_state.get("_bd_w_mm", 80.0)), 'mm', step=1.0, key="bd_w_mm", help="Width of the PCB / sensor board footprint.")
        _bd_h = unum(_bd_cols[1], "Board height (mm)", 10.0, 500.0, float(st.session_state.get("_bd_h_mm", 60.0)), 'mm', step=1.0, key="bd_h_mm", help="Height (length) of the PCB / sensor board footprint.")
        _bd_margin = unum(_bd_cols[2], "Mount margin (mm)", 2.0, 30.0, float(st.session_state.get("_bd_margin_mm", 6.0)), 'mm', step=0.5, key="bd_margin_mm", help="Inset from the board edge to the mounting-hole centres.")
        st.session_state["_bd_w_mm"]      = _bd_w
        st.session_state["_bd_h_mm"]      = _bd_h
        st.session_state["_bd_margin_mm"] = _bd_margin
        if _bd_w > 0 and _bd_h > 0:
            try:
                publish_export_geometry("data-acquisition", {
                    "w_mm": round(float(_bd_w), 1),
                    "h_mm": round(float(_bd_h), 1),
                    "hole_r_mm": 1.6, "margin_mm": float(_bd_margin),
                    "source": "PCB tab — board footprint inputs",
                })
                st.success(
                    f"✓ Board footprint locked in: {_bd_w:g} × {_bd_h:g} mm — the "
                    "Mesh & DXF panel will now draw the bracket outline.")
            except Exception as _bd_err:
                st.warning(f"Couldn't publish board geometry: {_bd_err}")
        else:
            st.info("Enter board width and height above to unlock the data-acq DXF export.")

    render_pcb_board(app)
    pcb_doctor_ui.render(app)
    harness_ui.render(app)
    # --- ECU pin check: a PE3 tune or a MoTeC M1 Wiring Summary against the wiring tables (ui/ecu_pins.py). --- #
    try:
      from ui import ecu_pins as _ecu_pins_ui
      _ecu_pins_ui.render()
      _ecu_pins_ui.render_m1()
      _ecu_pins_ui.render_harness_export()
    except Exception as _ecu_err:          # noqa: BLE001 — a broken panel must not kill the tab
      st.error(f"ECU pin check failed to render: {_ecu_err}")


def render_pcb_board(app):
    """
    The electronics layer, live: size copper traces and route the CAN differential
    pair, then run the pre-fab gate — does the worst simultaneous load (brake light
    + both cooling fans at once) melt a trace, overheat it, or brown out the ECU,
    and does the CAN pair run too close to the HV motor-controller net? Traces,
    pairs and aggressors persist with the project, and the worst-case currents are
    rolled up from the integration ledger's declared peak currents — the same
    single source of truth the LV/HV check uses.
    """
    import streamlit as st
    from suspension import interfaces as interfaces_mod
    get_store, save_store = app.get_store, app.save_store


    _MP_EMOJI = {"aerodynamics": "💛", "brakes": "🧡", "chassis": "💜", "cooling": "🩵",
                 "data-acquisition": "💚", "electrics": "💙", "powertrain": "❤️",
                 "suspension": "🩷", "ecu": "🖥️"}
    _SUBS = ["aerodynamics", "brakes", "chassis", "cooling",
             "data-acquisition", "electrics", "powertrain", "suspension"]
    # Only subsystems that can actually put an electrical load on a board trace
    # belong in the "Loads on <trace>" picker. Aero/chassis/suspension draw no
    # board current, so offering them just invites a nonsensical scenario.
    _LOAD_SUBS = ["brakes", "cooling", "data-acquisition", "electrics", "powertrain"]

    st.markdown(
        '<p class="hint">This is the check an electrical member runs the afternoon '
        'before sending a board to fab: under the worst <b>simultaneous load</b> '
        '(brake light + both cooling fans firing at once), do the thin copper '
        'traces <b>physically melt</b> (Onderdonk fusing), overheat past the board '
        'derate ceiling (IPC-2221), or drop enough voltage to push the rail below '
        'the <b>ECU brown-out</b> threshold and reset the car? And does a CAN '
        '<b>differential pair</b> route close enough to the switching '
        '<b>HV motor-controller</b> net to pick up its noise? It is an '
        '<i>analytic</i> screening check on declared traces and routes — not a PCB '
        'CAD kernel and not a field solver — so the impedance and coupling numbers '
        'are labelled estimates, and the true eye/reflection that need a field '
        'solver are reported as <i>not computed</i> rather than invented.</p>',
        unsafe_allow_html=True)

    store = get_store()
    board = store._ensure_board()
    led = interfaces_mod.IntegrationLedger.from_dict(st.session_state.ledger)

    scenario = _board_checks(app, _LOAD_SUBS, _MP_EMOJI, _SUBS, board, store)

    # ---- the pre-fab gate ---- #
    with st.expander("⚙️ Pre-fab board check", expanded=False):
      res = store.board_check(ledger=led, scenario=scenario)
      if res.findings:
          st.markdown(f'<p class="hint">{res.summary()}</p>', unsafe_allow_html=True)
      else:
          st.caption("Nothing to check yet — declare traces/pairs and a load scenario above.")

      _SEV_CLS = {"fail": "bad", "warning": "warn", "missing": "warn",
                  "info": "", "ok": "good"}
      order = ["fail", "warning", "missing", "info", "ok"]
      for f in sorted(res.findings, key=lambda x: order.index(x.severity.value)):
          cls = _SEV_CLS.get(f.severity.value, "")
          who = " ↔ ".join(f"{_MP_EMOJI.get(x,'')}{x}" for x in f.subsystems) if f.subsystems else ""
          st.markdown(
              f'<div style="border-left:3px solid var(--line);padding:6px 12px;margin:4px 0;">'
              f'<span class="tag {cls}">{f.severity.value.upper()}</span> '
              f'<b>{f.check}</b> &nbsp;<span style="color:#8d99a6;font-size:.8rem">{who}</span><br>'
              f'<span style="font-size:.92rem">{f.message}</span></div>',
              unsafe_allow_html=True)

      # ---- honest SI detail: what's analytic vs what needs a field solver ---- #
      if board.pairs:
          st.markdown("###### Signal-integrity detail (analytic vs field-solver)")
          which = st.selectbox("Pair", list(board.pairs), key="pcb_si_which")
          d = board.si_detail(which)
          sc = st.columns(2)
          sc[0].markdown(
              f"**Computed (analytic, IPC-2141 + edge coupling)**\n\n"
              f"- single-ended Z₀: {d['single_ended_z0_ohm']:.1f} Ω\n"
              f"- differential Z₀: {d['differential_z0_ohm']:.1f} Ω")
          sc[1].markdown(
              "**Not computed — needs a field solver / SPICE**\n\n"
              "- eye height: *not computed*\n"
              "- insertion loss: *not computed*\n"
              "- reflection coeff: *not computed*\n"
              "- coupled noise voltage: *not computed*")
          st.caption(d["note"])


def _board_checks(app, _LOAD_SUBS, _MP_EMOJI, _SUBS, board, store):
    """Traces, brown-out and heat of the board (mm, V, A, C). Returns the scenario."""
    import streamlit as st
    from suspension import units as units_mod
    from suspension.electronics import Aggressor, DiffPair, Trace
    save_store = app.save_store

    # ---- board-level brown-out / thermal context ---- #
    with st.expander("⚙️ Board context (rail + ambient the checks run against)", expanded=False):
      bc = st.columns(5)
      board.rail_nominal_v = bc[0].number_input("ECU rail (V)", 1.0, 60.0,
                                                value=float(board.rail_nominal_v), key="pcb_rail")
      board.ecu_brownout_v = bc[1].number_input("Brown-out (V)", 0.5, 60.0,
                                                value=float(board.ecu_brownout_v), key="pcb_bo")
      board.ambient_c = bc[2].number_input("Ambient", -20.0, 150.0,
                                           value=float(board.ambient_c), key="pcb_amb")
      board.max_trace_temp_c = bc[3].number_input("Trace ceiling", 50.0, 200.0,
                                                 value=float(board.max_trace_temp_c), key="pcb_ceil")
      board.fuse_safety_factor = bc[4].number_input("Fuse safety ×", 1.0, 10.0,
                                                   value=float(board.fuse_safety_factor), key="pcb_sf")

      # ---- editors: traces, pairs, aggressors ---- #
      ec = st.columns(3)
      with ec[0]:
          st.markdown("###### Copper traces (power / signal nets you size)")
          with st.expander("Add / replace a trace", expanded=not board.traces):
              tn = st.text_input("Name", key="tr_name", value="main_feed")
              tnet = st.text_input("Net", key="tr_net", value="lv_rail")
              town = st.selectbox("Owned by", _SUBS, index=_SUBS.index("electrics"), key="tr_own")
              tfeed = st.text_input("Feeds", key="tr_feed", value="ecu")
              tg = st.columns(3)
              tw = tg[0].number_input("Width", 0.05, 50.0, value=0.30, key="tr_w")
              toz = tg[1].number_input("Copper (oz)", 0.25, 6.0, value=1.0, key="tr_oz")
              tl = tg[2].number_input("Length", 1.0, 2000.0, value=100.0, key="tr_l")
              text = st.checkbox("Outer layer (external)", value=True, key="tr_ext")
              test = st.checkbox("Estimated geometry", value=False, key="tr_est")
              if st.button("Save trace", key="tr_save"):
                  store.set_trace(Trace(name=tn, net=tnet, owner_subsystem=town,
                                        feeds=tfeed, width_mm=tw, copper_oz=toz,
                                        length_mm=tl, is_external=text, is_estimate=test))
                  save_store(store); st.rerun()
          for name, tr in list(board.traces.items()):
              est = " · est" if tr.is_estimate else ""
              row = st.columns([5, 1])
              row[0].markdown(
                  f'<div style="border-left:3px solid var(--line);padding:4px 10px;margin:3px 0;">'
                  f'{_MP_EMOJI.get(tr.owner_subsystem,"")} <b>{name}</b> '
                  f'<span style="color:#8d99a6;font-size:.8rem">{tr.owner_subsystem} → {tr.feeds}{est}</span><br>'
                  f'<span style="font-size:.82rem;color:#8d99a6">'
                  f'{units_mod.from_metric(tr.width_mm,"mm"):.2f} {units_mod.label("mm")} · {tr.copper_oz:.0f} oz · {units_mod.from_metric(tr.length_mm,"mm"):.0f} {units_mod.label("mm")} · '
                  f'fuses @ {tr.fusing_current_a(ambient_c=board.ambient_c):.1f} A</span></div>',
                  unsafe_allow_html=True)
              if row[1].button("✕", key=f"tr_del_{name}"):
                  store.remove_trace(name); save_store(store); st.rerun()

      with ec[1]:
          st.markdown("###### Differential pairs (CAN H/L routes)")
          with st.expander("Add / replace a pair", expanded=not board.pairs):
              pn = st.text_input("Name", key="dp_name", value="CAN")
              pown = st.selectbox("Owned by", _SUBS, index=_SUBS.index("electrics"), key="dp_own")
              pg = st.columns(3)
              pw = pg[0].number_input("Trace w", 0.05, 5.0, value=0.20, key="dp_w")
              psp = pg[1].number_input("Spacing", 0.05, 5.0, value=0.20, key="dp_s")
              ph = pg[2].number_input("Dielectric h", 0.05, 5.0, value=0.20, key="dp_h")
              pg2 = st.columns(2)
              peps = pg2[0].number_input("eps_r", 1.0, 15.0, value=4.3, key="dp_eps")
              ptz = pg2[1].number_input("Target Zdiff (Ω)", 20.0, 200.0, value=120.0, key="dp_tz")
              ppath = st.text_input("Route (x,y; x,y; …)", key="dp_path", value="0,0; 60,0")
              pest = st.checkbox("Estimated routing", value=False, key="dp_est")
              if st.button("Save pair", key="dp_save"):
                  pts = _parse_path(ppath)
                  store.set_pair(DiffPair(name=pn, owner_subsystem=pown, trace_w_mm=pw,
                                          spacing_mm=psp, height_mm=ph, eps_r=peps,
                                          target_z0_ohm=ptz, path_mm=pts, is_estimate=pest))
                  save_store(store); st.rerun()
          for name, dp in list(board.pairs.items()):
              est = " · est" if dp.is_estimate else ""
              z = dp.differential_z0_ohm()
              row = st.columns([5, 1])
              row[0].markdown(
                  f'<div style="border-left:3px solid var(--line);padding:4px 10px;margin:3px 0;">'
                  f'{_MP_EMOJI.get(dp.owner_subsystem,"")} <b>{name}</b> '
                  f'<span style="color:#8d99a6;font-size:.8rem">{dp.owner_subsystem}{est}</span><br>'
                  f'<span style="font-size:.82rem;color:#8d99a6">'
                  f'~{z:.0f} Ω diff (est) · target {dp.target_z0_ohm:.0f} Ω · {len(dp.path_mm)} pts</span></div>',
                  unsafe_allow_html=True)
              if row[1].button("✕", key=f"dp_del_{name}"):
                  store.remove_pair(name); save_store(store); st.rerun()

      with ec[2]:
          st.markdown("###### Aggressor nets (noisy HV traces to avoid)")
          with st.expander("Add / replace an aggressor", expanded=not board.aggressors):
              an = st.text_input("Name", key="ag_name", value="INV")
              anet = st.text_input("Net", key="ag_net", value="hv_inverter")
              aown = st.selectbox("Owned by", _SUBS, index=_SUBS.index("powertrain"), key="ag_own")
              ag2 = st.columns(2)
              asw = ag2[0].number_input("Switched V", 1.0, 1000.0, value=400.0, key="ag_v")
              aedge = ag2[1].number_input("Edge (V/ns)", 0.1, 100.0, value=5.0, key="ag_e")
              apath = st.text_input("Route (x,y; x,y; …)", key="ag_path", value="0,0.3; 60,0.3")
              aest = st.checkbox("Estimated routing", value=False, key="ag_est")
              if st.button("Save aggressor", key="ag_save"):
                  pts = _parse_path(apath)
                  store.set_aggressor(Aggressor(name=an, net=anet, owner_subsystem=aown,
                                                sw_voltage_v=asw, edge_v_per_ns=aedge,
                                                path_mm=pts, is_estimate=aest))
                  save_store(store); st.rerun()
          for name, ag in list(board.aggressors.items()):
              est = " · est" if ag.is_estimate else ""
              row = st.columns([5, 1])
              row[0].markdown(
                  f'<div style="border-left:3px solid var(--line);padding:4px 10px;margin:3px 0;">'
                  f'{_MP_EMOJI.get(ag.owner_subsystem,"")} <b>{name}</b> '
                  f'<span style="color:#8d99a6;font-size:.8rem">{ag.owner_subsystem} · {ag.net}{est}</span><br>'
                  f'<span style="font-size:.82rem;color:#8d99a6">'
                  f'{ag.sw_voltage_v:.0f} V · {ag.edge_v_per_ns:.0f} V/ns · {len(ag.path_mm)} pts</span></div>',
                  unsafe_allow_html=True)
              if row[1].button("✕", key=f"ag_del_{name}"):
                  store.remove_aggressor(name); save_store(store); st.rerun()

    # ---- the simultaneous-load scenario ---- #
    with st.expander("⚙️ Worst-case simultaneous load", expanded=False):
      st.markdown(
          '<p class="hint">Each trace can carry several loads at once. Pick the '
          'subsystems whose peak currents sum onto it (e.g. cooling + cooling + '
          'brakes = both fans and the brake light). The per-load amps come from the '
          '<b>integration ledger</b> (each subsystem\'s declared peak current), not '
          'retyped here — so this can\'t drift from what TEAM FIT says.</p>',
          unsafe_allow_html=True)
      scenario = {}
      if board.traces:
          for name, tr in board.traces.items():
              # If a previous session stored a selection that's no longer an allowed
              # load (e.g. aerodynamics, before we restricted the picker to
              # current-drawing subsystems), drop it from session state first —
              # Streamlit errors if a persisted value isn't among the options.
              _skey = f"pcb_scn_{name}"
              if _skey in st.session_state:
                  st.session_state[_skey] = [
                      s for s in st.session_state[_skey] if s in _LOAD_SUBS]
              # NB: pass `key` only — Streamlit persists the selection in
              # st.session_state[key] across reruns. Passing `default=` alongside a
              # `key` that already exists makes Streamlit ignore the default and, on
              # rerun, silently reset the selection to [], so the scenario went empty
              # and every trace reported "no declared worst-case current".
              picks = st.multiselect(
                  f"Loads on '{name}'", _LOAD_SUBS,
                  key=_skey,
                  help="Choose the same subsystem twice (e.g. two fans) by it appearing once "
                       "per declared load — duplicates are summed.")
              if picks:
                  scenario[name] = picks
      else:
          st.caption("Add at least one trace to define a load scenario.")
    return scenario


def _parse_path(s: str):
    """Parse 'x,y; x,y; …' into a list of (x,y) float tuples. Tolerant of stray
    whitespace and trailing separators; returns [] on anything unparseable."""
    pts = []
    for chunk in str(s).replace("\n", ";").split(";"):
        chunk = chunk.strip()
        if not chunk:
            continue
        parts = chunk.replace(",", " ").split()
        if len(parts) >= 2:
            try:
                pts.append((float(parts[0]), float(parts[1])))
            except ValueError:
                continue
    return pts
