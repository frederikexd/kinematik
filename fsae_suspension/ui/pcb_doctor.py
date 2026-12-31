# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/pcb_doctor.py — PCB Doctor: a real board file checked for traces that are too thin
# ============================================================================
"""PCB Doctor: upload a board, give the currents, and see which traces are too thin and how to fix them. The math is in
suspension/pcb_doctor.py."""
from __future__ import annotations

# A routed board file can be multi-MB, and parsing it into the segment/via/footprint
# mesh is the expensive part. Keying the parse on the *text itself* means the
# whole process shares one parsed board per unique file: if three people open
# the same board (or one person triggers ten reruns) it is parsed once and the
# rest are cache hits. cache_data returns a copy each call, so no session ever
# mutates another's board. max_entries bounds the RAM this can hold and evicts
# LRU; ttl lets stale boards fall out. The hard size guard below keeps a single
# pathological upload from being parsed at all. Text is the cache key (hashable),
# so this is a module-level function, never a closure over a widget.
#  Sizing note, measured rather than assumed: a native binary Altium .PcbDoc is
#  an order of magnitude larger than the same board as text, because the OLE
#  container carries the whole design database, not just copper. A real
#  open-source 4-layer board (artiq-kasli: 51k segments, 3.1k pads) is 27 MB on
#  disk, so the old 24 MB ceiling — written when only text formats were read,
#  and commented "larger than any real FSAE board" — would have rejected a file
#  this tool parses correctly in under four seconds. 64 MB clears every board in
#  the validation corpus with room to spare while still stopping a pathological
#  upload from being parsed at all.
_PCB_MAX_BYTES = 64 * 1024 * 1024      # 64 MB — see the sizing note above
#  Above this many copper segments the inline SVG stops being a diagram and
#  starts being a denial-of-service on the browser: the largest real board
#  produces 6.6 MB of markup, which most tabs will not survive. The viewer is a
#  convenience, not a finding, so it degrades to a note rather than taking the
#  whole panel down with it.
_PCB_SVG_MAX_SEGMENTS = 6000


def render(app):
    """Draw the panel. Widths in mm, currents in A, temperature rise in C."""
    import streamlit as st
    from suspension import interfaces as interfaces_mod
    from suspension import rulebook as _rulebook
    get_store = app.get_store

    from suspension import pcb_doctor as pdr_mod

    st.markdown("---")
    st.markdown("### 🩺 PCB Doctor — import the real board, fix the traces on it")
    st.markdown(
        '<p class="hint">The panel above checks the traces you <i>declare</i>. '
        'This one checks the board you already <i>routed</i>: drop a '
        '<b>KiCad .kicad_pcb</b> or an <b>Altium / Protel ASCII .PcbDoc</b> '
        'straight in — same diagnosis either way — and the Doctor reads every '
        'copper segment, routed arc, via, footprint and pour, assigns each '
        'net its current from '
        'the <b>integration ledger</b> (every guess labelled and editable), and '
        'runs the physics DRC never sees — IPC-2221 heating at the bottleneck '
        'segment, Onderdonk fusing, the <b>via that chokes a wide trace</b>, '
        'true IR-drop → ECU brown-out by <b>nodal analysis of the actual routed '
        'copper mesh</b>, copper opens the rats-nest missed, the '
        '<b>spacing the rules want between high and low voltage</b>, differential-pair skew, HV nets coupling into '
        'signal pairs, and <b>component-level derating</b> (the electrolytic on '
        'hot copper, the fuse rated under its own net). Every finding says why '
        'the board fails <i>on the car</i> even though it simulated fine, names '
        'the component, and carries the exact numeric fix — then one click '
        '<b>re-traces the existing board</b>: only the under-sized width '
        'tokens are rewritten — KiCad\'s <code>(width …)</code>, Altium\'s '
        '<code>WIDTH=…</code>, in the file\'s own units — byte-for-byte '
        'otherwise, so the patched file reopens in the EDA it came from with '
        'everything intact. Analytic '
        'screening on the file you drop in — not a field solver, not a DRC '
        'replacement; anything needing one is reported as <i>not computed</i>, '
        'never invented.</p>',
        unsafe_allow_html=True)

    store = get_store()
    board_ctx = store._ensure_board()
    led = interfaces_mod.IntegrationLedger.from_dict(st.session_state.ledger)

    # ---------------- subsystem loads: typed here, written to the ledger ------- #
    # The electrical member enters each subsystem's peak current, voltage and power draw HERE, where they are
    # used; the integration ledger receives them, so the rest of the car (power budget, harness, the pre-fab gate)
    # sees the same numbers without anyone typing them twice.
    with st.expander("🔌 Subsystem loads (current, voltage, power) — entered here, written to the "
                     "integration ledger", expanded=not any(
                         r["peak_current_a"] is not None for r in pdr_mod.subsystem_loads(st.session_state.ledger))):
        st.markdown(
            '<p class="hint">Type each subsystem\'s <b>peak current</b>, <b>voltage</b> and <b>continuous power '
            'draw</b>. They go straight into the integration ledger (the Integration tab shows them, marked as '
            'set here) and every power net on the board matched to that subsystem takes them. Leave power blank '
            'to have it filled as V × I. Clear a cell to clear it in the ledger.</p>', unsafe_allow_html=True)
        import pandas as _pd_l
        _loads = pdr_mod.subsystem_loads(st.session_state.ledger)
        _ldf = _pd_l.DataFrame(_loads)
        _led_ed = st.data_editor(
            _ldf, key="pdr_loads_ed", hide_index=True, width='stretch', disabled=["subsystem"],
            column_config={
                "subsystem": st.column_config.TextColumn("subsystem"),
                "peak_current_a": st.column_config.NumberColumn("peak current (A)", min_value=0.0, max_value=1000.0,
                                                                step=0.1),
                "voltage_v": st.column_config.NumberColumn("voltage (V)", min_value=0.0, max_value=1000.0, step=0.1),
                "power_draw_w": st.column_config.NumberColumn("power draw (W)", min_value=0.0, max_value=200000.0,
                                                              step=1.0)})
        try:
            _changed = pdr_mod.write_loads_to_ledger(st.session_state.ledger, _led_ed.to_dict("records"))
        except ValueError as _e:
            st.error(f"Not written to the ledger: {_e}")
            _changed = []
        if _changed:
            st.session_state.ledger = dict(st.session_state.ledger)        # a new object: every reader sees it
            led = interfaces_mod.IntegrationLedger.from_dict(st.session_state.ledger)
            st.success(f"Written to the integration ledger: {', '.join(_changed)}.")

    _load_board()

    text = st.session_state.get("pdr_text")
    _blob = st.session_state.get("pdr_bytes")
    # A native binary board lives in `pdr_bytes` and has no text form at all,
    # so the "nothing loaded yet" gate has to consider both.
    if not text and not _blob:
        # the Prescriber works with no board at all — never gate it on a file
        _render_trace_prescriber(app, pdr_mod, board_ctx)
        return

    # ---------------- parse (process-wide cache, keyed on the text) ---------- #
    # Shared across sessions: the same board opened by several people is parsed
    # once. The cache copies its return, so the board this session then patches
    # in "Re-trace" is its own object, never the shared cached instance.
    _pdr_fname = st.session_state.get("pdr_name", "board")
    try:
        pboard = (_cached_parse_board_bytes(_blob, _pdr_fname) if not text
                  else _cached_parse_board(text, _pdr_fname))
    except ValueError as err:
        # Bare `return` here used to take the Trace Prescriber down with it, so
        # dropping the wrong file cost the member the one tool that needs no
        # file at all — the worst moment to remove it, since they are already
        # holding something the Doctor could not read.
        st.error(f"Couldn't read that board file: {err}")
        _render_trace_prescriber(app, pdr_mod, board_ctx)
        return

    _big, assign = _current_table(_pdr_fname, board_ctx, led, pboard)
    _knobs = (float(board_ctx.rail_nominal_v), float(board_ctx.ecu_brownout_v),
              float(board_ctx.ambient_c), float(board_ctx.max_trace_temp_c),
              float(board_ctx.fuse_safety_factor), bool(_big))
    _fp = _pcb_fingerprint(pboard, assign, (*_knobs, _rulebook.current().key))
    with st.spinner("Solving the large pours: this can take many minutes…" if _big
                    else "Diagnosing the routed copper…"):
        rep = _cached_diagnose(pboard, _fp, assign, _knobs)

    counts = rep.counts()
    st.markdown(f'<p class="hint"><b>{rep.summary()}</b></p>',
                unsafe_allow_html=True)

    _SEV_CLS = {"fail": "bad", "warning": "warn", "missing": "warn",
                "info": "", "ok": "good"}
    order = ["fail", "warning", "missing", "info", "ok"]
    with st.expander(
            f"🩺 Diagnosis — {counts['fail']} FAIL · {counts['warning']} WARN "
            f"({len(rep.findings)} findings)", expanded=counts["fail"] > 0):
        for f in sorted(rep.findings, key=lambda x: order.index(x.severity.value)):
            cls = _SEV_CLS.get(f.severity.value, "")
            st.markdown(
                f'<div style="border-left:3px solid var(--line);'
                f'padding:6px 12px;margin:4px 0;">'
                f'<span class="tag {cls}">{f.severity.value.upper()}</span> '
                f'<b>{f.check}</b><br>'
                f'<span style="font-size:.92rem">{f.message}</span></div>',
                unsafe_allow_html=True)

    # ---------------- re-trace the existing board ------------------------------ #
    #  The segments the verified fix actually writes; the board viewer below glows only these.
    _applied_segs = ()
    auto_n = sum(1 for fx in rep.fixes if fx.auto)
    manual_n = len(rep.fixes) - auto_n
    with st.expander(f"🔧 Re-trace this board — {auto_n} width fix(es) ready, "
                     f"{manual_n} prescription(s) need a human", expanded=auto_n > 0):
        if rep.fixes:
            for fx in rep.fixes:
                tag = ("<span class='tag good'>AUTO</span>" if fx.auto
                       else "<span class='tag warn'>MANUAL</span>")
                note = f" — {fx.note}" if fx.note else ""
                st.markdown(
                    f'<div style="border-left:3px solid var(--line);'
                    f'padding:4px 10px;margin:3px 0;font-size:.9rem">{tag} '
                    f'<b>{fx.net}</b> ({fx.layer}) '
                    f'{fx.old_width_mm:g} → <b>{fx.new_width_mm:g} mm</b>'
                    f'{note}</div>', unsafe_allow_html=True)
        else:
            st.caption("No under-sized copper at the assigned currents — "
                       "nothing to rewrite.")
        #  Recommended, never automatic: the engineer decides which of these go into the file.
        _picked_vias = []
        if rep.via_recommendations:
            st.markdown(
                f'<p class="hint"><b>{len(rep.via_recommendations)} stitching via(s) recommended</b> where a via '
                f'is the bottleneck. Each sits beside an existing via of the same net, is joined to it on every '
                f'layer it spans, and keeps {pdr_mod.FIX_MIN_CLEARANCE_MM:g} mm (or your net-class or high-voltage '
                f'spacing) to all other copper. <b>None is added unless you tick it.</b> Check the placement '
                f'against your mechanical and thermal intent before you do.</p>', unsafe_allow_html=True)
            for _k, _vf in enumerate(rep.via_recommendations):
                if st.checkbox(f"Add via on {_vf.net} at ({round(_vf.at[0], 2)}, {round(_vf.at[1], 2)}) mm, "
                               f"⌀{_vf.drill_mm:g} drill, {_vf.note}", value=False, key=f"pdr_via_{_k}",
                               disabled=pboard.fmt != "kicad",
                               help=None if pboard.fmt == "kicad" else
                               "Altium boards: add this via by hand in Altium; the Doctor writes vias into "
                               "KiCad files only."):
                    _picked_vias.append(_vf)
        if auto_n and not pboard.patchable:
            # Every prescription above still stands — only the automatic
            # rewrite is withheld, because writing widths into a binary board
            # risks corrupting a file that is about to go to a fab.
            st.info(
                f"These {auto_n} width fix(es) are computed but **not applied**: "
                f"a native binary .PcbDoc is read for diagnosis only. To get "
                f"the one-click re-trace, re-save from Altium as **File ▸ Save "
                f"As ▸ PCB ASCII File** and drop that in — the findings will be "
                f"the same, and the patched file will reopen in Altium.")
        elif auto_n or _picked_vias:
            try:
                _applied_segs, applied, patched = _apply_fixes(_big, _picked_vias, assign, board_ctx,
                    counts, pboard, rep)
            except ValueError:
                st.warning("Patched file failed to re-parse — not offered for "
                           "download. Please report this board.")
                patched = None
                _applied_segs = ()
            if patched:
                # Hand the file back with the extension it arrived with, so it
                # re-opens by double-click in the EDA that made it.
                _sfx = pboard.file_suffix
                base = _pdr_fname
                for _e in (".kicad_pcb", ".PcbDoc", ".pcbdoc", ".pcb", ".txt"):
                    if base.lower().endswith(_e.lower()):
                        base = base[: -len(_e)]
                        break
                dl = st.columns(2)
                dl[0].download_button(
                    f"⬇ Patched board ({sum(1 for _a in applied if not isinstance(_a, pdr_mod.ViaFix))} traces "
                    f"re-sized, {sum(1 for _a in applied if isinstance(_a, pdr_mod.ViaFix))} vias you picked)",
                    data=patched, file_name=f"{base}_doctored{_sfx}",
                    mime="text/plain", key="pdr_dl_board")
                dl[1].download_button(
                    "⬇ Fix report (hand-off .md)",
                    data=pdr_mod.fix_report_md(pboard, rep, applied, assign),
                    file_name=f"{base}_fix_report.md",
                    mime="text/markdown", key="pdr_dl_report")
        elif rep.fixes:
            st.download_button(
                "⬇ Prescription report (.md)",
                data=pdr_mod.fix_report_md(pboard, rep, [], assign),
                file_name="pcb_doctor_prescriptions.md",
                mime="text/markdown", key="pdr_dl_rx")

    # ---------------- solder-bridge screen + bring-up sheet --------------------- #
    with st.expander("🔍 Before first power-up: solder-bridge hit-list and bring-up sheet", expanded=False):
        try:
            _br = pdr_mod.bridge_risk_pairs(pboard)
            st.markdown("\n".join(pdr_mod.bridge_check_md(pboard, _br)))
            _sym = pdr_mod.bridge_symptom_md(_br)
            if _sym:                                        # expanders can't nest: a plain section
                st.markdown("\n".join(_sym))
            st.caption("Pad gaps match KiCad 7's own pad geometry on its 14 demo boards (866 pairs, worst "
                       "0.007 mm; BENCHMARK.md). Whether a gap actually bridges depends on paste, stencil and "
                       "reflow, which the file does not record: check the list with a multimeter.")
            #  The sheet solves every supply rail, so it is built on request, not on every rerun.
            if st.button("Prepare the bring-up sheet (bridge hit-list + supply-rail resistances)", key="pdr_mk_bringup"):
                st.session_state["pdr_bringup_md"] = pdr_mod.bringup_sheet_md(pboard)
            if st.session_state.get("pdr_bringup_md"):
                st.download_button("⬇ Bring-up sheet (.md)", data=st.session_state["pdr_bringup_md"],
                                   file_name="bringup_sheet.md", mime="text/markdown", key="pdr_dl_bringup")
        except Exception as _e:
            st.warning(f"The bridge check couldn't run on this board: {_e}")

    # ---------------- board viewer — failing copper glows red ------------------ #
    with st.expander("🗺️ Board viewer (copper by layer, every pad drawn — "
                     "segments the fixed file widens glow white)", expanded=False):
        show = st.multiselect("Layers", pboard.copper_layers,
                              default=pboard.copper_layers, key="pdr_layers")
        _shown = [s_ for s_ in pboard.segments
                  if not show or s_.layer in show]
        if len(_shown) > _PCB_SVG_MAX_SEGMENTS:
            st.info(
                f"This board has {len(_shown):,} copper segments on the "
                f"selected layers — too many to draw inline without hanging "
                f"the browser (the limit is {_PCB_SVG_MAX_SEGMENTS:,}). Pick "
                f"fewer layers to see them, or work from the findings and the "
                f"fix report above, which cover the whole board either way.")
        else:
            st.markdown(
                _cached_board_svg(pboard, rep, _fp, tuple(show or ()), _applied_segs),
                unsafe_allow_html=True)

    _render_trace_prescriber(app, pdr_mod, board_ctx)


def _apply_fixes(_big, _picked_vias, assign, board_ctx, counts, pboard, rep):
    """Put the picked fixes in the board and check again (mm). Returns the changed board."""
    import streamlit as st
    from suspension import pcb_doctor as pdr_mod

    _fixed = pdr_mod.fix_board(
        pboard, assign, report=rep, vias=_picked_vias,
        pour_max_cells=pdr_mod.LARGE_POUR_MAX_CELLS if _big else None,
        rail_v=float(board_ctx.rail_nominal_v),
        brownout_v=float(board_ctx.ecu_brownout_v),
        ambient_c=float(board_ctx.ambient_c),
        max_temp_c=float(board_ctx.max_trace_temp_c),
        fuse_sf=float(board_ctx.fuse_safety_factor))
    patched, applied = _fixed["text"], _fixed["applied"]
    _applied_segs = tuple(sorted(_a.seg_index for _a in applied if not isinstance(_a, pdr_mod.ViaFix)))
    if patched is None:
        raise ValueError("no widening could be applied without making something else worse")
    c2 = _fixed["report"].counts()
    _left = _fixed["remaining"]
    st.markdown(
        f'<p class="hint">Patched board re-diagnosed: '
        f'<b>{counts["fail"]} → {c2["fail"]} FAIL</b>, '
        f'{counts["warning"]} → {c2["warning"]} WARN. Verified: the patched '
        f'file has <b>no finding the original did not have, and none worse</b>; '
        f'a widening that would have caused one was withdrawn. Every widening '
        f'keeps {pdr_mod.FIX_MIN_CLEARANCE_MM:g} mm to other nets on its layer '
        f'(the high-voltage spacing next to a declared HV net). Only width tokens changed, in '
        f'the file\'s own units.</p>',
        unsafe_allow_html=True)
    if _left:
        st.warning(
            f"**{len(_left)} finding(s) remain on the patched board.** A width "
            f"rewrite cannot clear them: they need a reroute where there is no "
            f"room to widen, more vias, copper weight, or clearance changes. "
            f"They are listed in the fix report with the change each needs. "
            f"The patched file is better, not finished; run "
            f"{pboard.fmt_label.split(' /')[0]} DRC on it before fab.")
        with st.expander("What is still open"):
            for _f in _left:
                st.markdown(f"- **{_f.severity.value.upper()}** {_f.check}")
    else:
        st.success("Every finding the width fixes address is cleared on the patched board.")
    return _applied_segs, applied, patched


def _load_board():
    """Load a board file or the demo (no units)."""
    import streamlit as st
    from suspension import pcb_doctor as pdr_mod

    # ---------------- load: drag a file or one-click demo -------------------- #
    def _pdr_reset():
        for k in ("pdr_assign", "pdr_assign_fp", "pdr_assign_edits"):
            st.session_state.pop(k, None)

    lc = st.columns([3, 1, 1])
    up = lc[0].file_uploader(
        "Drop a routed board file — KiCad .kicad_pcb or Altium ASCII .PcbDoc",
        type=["kicad_pcb", "pcbdoc", "pcb", "txt"], key="pdr_up",
        help="KiCad 5–9, or an Altium / Protel board saved as ASCII "
             "(File ▸ Save As ▸ 'PCB ASCII File'). The format is detected "
             "from the contents, so a renamed export still works. The file is "
             "only read in this session; nothing is uploaded anywhere.")
    # Two demo boards describing the *same* ECU with the same three planted
    # failures, one per format — so a team can see their own file format go
    # through the whole loop before they trust it with a real board.
    if lc[1].button("Demo · KiCad", key="pdr_demo",
                    help="A small ECU board with three planted real-life "
                         "failures — see the whole loop in one click."):
        st.session_state["pdr_text"] = pdr_mod.demo_kicad_pcb()
        st.session_state["pdr_name"] = "demo_ecu_board.kicad_pcb"
        st.session_state["pdr_bytes"] = None
        _pdr_reset()
        st.session_state["pdr_is_demo"] = True
    if lc[2].button("Demo · Altium", key="pdr_demo_alt",
                    help="The identical board as an Altium ASCII export — "
                         "same geometry, same three failures, so you can see "
                         "the diagnosis is the same across both EDAs."):
        from suspension import pcb_altium as _alt
        st.session_state["pdr_text"] = _alt.demo_altium_pcb()
        st.session_state["pdr_name"] = "demo_ecu_board.PcbDoc"
        st.session_state["pdr_bytes"] = None
        _pdr_reset()
        st.session_state["pdr_is_demo"] = True
    if up is not None:
        raw_bytes = up.getvalue()
        # Guard before decode/parse so one giant upload can't spike RAM for
        # everyone. Checked on bytes, i.e. what actually arrived off the wire.
        if len(raw_bytes) > _PCB_MAX_BYTES:
            st.error(
                f"That file is {len(raw_bytes) / 1e6:.1f} MB — over the "
                f"{_PCB_MAX_BYTES // (1024 * 1024)} MB Doctor limit. Even a "
                f"dense 4-layer board saved as native binary Altium comes in "
                f"under half of this, so a file this large is usually a backup "
                f"bundle or a corrupted save rather than one board.")
        # A native binary .PcbDoc is what Altium saves by default, so it is the
        # most likely file to be dropped here. It is read directly (diagnosis
        # only, never patched); the bytes are kept as-is because decoding a
        # binary board to text would destroy it.
        # The uploader keeps its file across reruns, so without this a board
        # left sitting in it silently replaced the demo on the very rerun the
        # Demo button caused — the button looked dead. A dropped file is loaded
        # once, when it arrives; after that the buttons are free to take over.
        elif (getattr(up, "file_id", None) or up.name, len(raw_bytes)) \
                == st.session_state.get("pdr_up_seen"):
            pass
        elif pdr_mod.sniff_format(raw_bytes, up.name) == "altium_binary":
            st.session_state["pdr_up_seen"] = (
                getattr(up, "file_id", None) or up.name, len(raw_bytes))
            if raw_bytes != st.session_state.get("pdr_bytes"):
                st.session_state["pdr_bytes"] = raw_bytes
                st.session_state["pdr_text"] = None
                st.session_state["pdr_name"] = up.name
                _pdr_reset()
                st.session_state["pdr_is_demo"] = False
        else:
            st.session_state["pdr_up_seen"] = (
                getattr(up, "file_id", None) or up.name, len(raw_bytes))
            raw = raw_bytes.decode("utf-8", errors="replace")
            if raw != st.session_state.get("pdr_text"):
                st.session_state["pdr_text"] = raw
                st.session_state["pdr_bytes"] = None
                st.session_state["pdr_name"] = up.name
                _pdr_reset()
                st.session_state["pdr_is_demo"] = False


def _current_table(_pdr_fname, board_ctx, led, pboard):
    """The current of every net (A), filled in from the ledger. Returns the table and the currents."""
    import streamlit as st
    from suspension import pcb_doctor as pdr_mod

    # Altium layers are normalised to KiCad names for the physics; show the
    # names the Altium user actually sees in their own stackup, so nobody has
    # to translate "In3.Cu" back to "Mid Layer 3" in their head.
    #  The caption is a one-glance sanity check ("is this the board I meant?"),
    #  so it has to stay one glance. Spelling out every layer with its Altium
    #  name is fine on a 2-layer board and 294 characters of wall on a 5-layer
    #  one — nearly double the KiCad caption for the same information density.
    #  Past four layers the names move to the hover text, where they are still
    #  one gesture away and the viewer's layer picker lists them anyway.
    _layer_names = [
        (f"{l} ({pboard.native_layer(l)})" if pboard.fmt != "kicad"
         and pboard.native_layer(l) != l else l)
        for l in pboard.copper_layers]
    _inline = len(_layer_names) <= 4
    _arcs = sum(1 for sg in pboard.segments if sg.from_arc)
    st.caption(
        f"**{_pdr_fname}** · read as **{pboard.fmt_label}** — "
        f"{len(pboard.segments):,} trace segments"
        + (f" ({_arcs:,} from chorded arcs)" if _arcs else "") + " · "
        f"{len(pboard.vias):,} vias · "
        f"{len(pboard.footprints):,} components · "
        f"{len(pboard.routed_net_ids()):,} routed nets · "
        f"{len(pboard.copper_layers)} copper layers"
        + (f" ({', '.join(_layer_names)})" if _inline else "") + " · "
        f"{pboard.board_thickness_mm:g} mm thick",
        help=(None if _inline else
              "Copper layers: " + ", ".join(_layer_names)))

    # Import caveats, printed rather than buried. An Altium export carries a
    # couple of unavoidable assumptions (unit for bare numbers, net indexing);
    # a wrong one would mean a confident diagnosis of the wrong nets, so the
    # member gets told what to sanity-check before trusting any of it.
    if pboard.notes:
        with st.expander(f"ℹ️ What this import had to assume "
                         f"({len(pboard.notes)}) — worth 20 seconds",
                         expanded=False):
            for _n in pboard.notes:
                st.markdown(f'<p class="hint">• {_n}</p>',
                            unsafe_allow_html=True)

    # ---------------- per-net current/voltage assignments --------------------- #
    # The diagnosis below reads its ambient off board_ctx. Resolve that from the
    # car-level ledger here too, so the Doctor agrees with the pre-fab gate even
    # when a member opens this page without touching the board section first.
    if led is not None and board_ctx is not None:
        led.apply_environment(board_ctx)
    # Re-derive whenever the ledger's declared peak currents change. Keying this
    # on a fingerprint rather than "is it in session_state" is the difference
    # between the diagnosis following the ledger and it silently running all
    # session on whatever the amps were when the board was first loaded.
    _led_fp = pdr_mod.ledger_fingerprint(led)
    if (st.session_state.get("pdr_assign") is None
            or st.session_state.get("pdr_assign_fp") != _led_fp):
        _fresh = pdr_mod.auto_assign_net_currents(pboard, ledger=led)
        # The demo carries its own declarations. A fresh session's ledger
        # declares no peak currents, so without these the fan feed — the
        # demo's headline failure — was (correctly) reported MISSING, and the
        # demo showed "0 width fix(es) ready" under a board it had promised
        # three planted failures on. A real board never gets these.
        if st.session_state.get("pdr_is_demo"):
            pdr_mod.apply_demo_declarations(pboard, _fresh)
        # A number the electrical member typed by hand is theirs and survives the
        # re-derive; only ledger-sourced and assumed rows refresh underneath it.
        for _nid, _ov in (st.session_state.get("pdr_assign_edits") or {}).items():
            if _nid in _fresh:
                _fresh[_nid].update(_ov)
                _fresh[_nid]["source"] = "edited by hand — not from the ledger"
        st.session_state["pdr_assign"] = _fresh
        st.session_state["pdr_assign_fp"] = _led_fp
    assign = st.session_state["pdr_assign"]

    with st.expander("⚡ Net currents & voltages (auto-filled from the ledger — "
                     "the whole diagnosis runs on these)", expanded=False):
        st.markdown(
            '<p class="hint">Name-matched nets take the owning subsystem\'s '
            '<b>declared peak current</b> from the integration ledger; signal '
            'nets default to 50 mA, everything else to 1 A — every guess says '
            'so in <i>source</i>. Edit any number: the diagnosis, the fixes and '
            'the patched file all follow it.</p>', unsafe_allow_html=True)
        import pandas as _pd
        nids = sorted(assign)
        df = _pd.DataFrame([{"net": assign[n]["net"],
                             "current_a": float(assign[n]["current_a"]),
                             "voltage_v": float(assign[n]["voltage_v"]),
                             "source": assign[n]["source"]} for n in nids])
        edited = st.data_editor(
            df, key="pdr_assign_ed", hide_index=True, width='stretch',
            disabled=["net", "source"],
            column_config={
                "current_a": st.column_config.NumberColumn(
                    "current (A)", min_value=0.0, max_value=500.0, step=0.1),
                "voltage_v": st.column_config.NumberColumn(
                    "voltage (V)", min_value=0.0, max_value=1000.0, step=1.0)})
        _edits = st.session_state.setdefault("pdr_assign_edits", {})
        for i, n in enumerate(nids):
            try:
                _cur = float(edited.iloc[i]["current_a"])
                _vol = float(edited.iloc[i]["voltage_v"])
            except (KeyError, ValueError, IndexError):
                continue
            # Remember what the user overrode, so a later ledger change refreshes
            # the rows they never touched without discarding the ones they did.
            # Write ONLY on a real edit. Writing the same number back on every
            # rerun would promote every guessed current to a declaration the
            # moment the table rendered, and the whole board would get real
            # verdicts computed from numbers nobody ever supplied.
            if (_cur != float(assign[n]["current_a"])
                    or _vol != float(assign[n]["voltage_v"])):
                _edits[n] = {"current_a": _cur, "voltage_v": _vol}
                # A number the user typed is a declaration, not a guess:
                # assigning the current clears `assumed` on its own.
                pdr_mod.declare_net_current(
                    assign, n, _cur, voltage_v=_vol,
                    source="edited by hand — not from the ledger")
        if _edits:
            st.caption(
                f"{len(_edits)} net(s) edited by hand — these no longer follow "
                f"the integration ledger.")
            if st.button("Reset all nets to the ledger", key="pdr_assign_reset"):
                st.session_state.pop("pdr_assign_edits", None)
                st.session_state.pop("pdr_assign", None)
                st.session_state.pop("pdr_assign_fp", None)
                st.rerun()

    # ---------------- the diagnosis (runs live, no button) --------------------- #
    copper_oz = st.number_input(
        "Finished copper weight (oz)", 0.25, 6.0,
        value=float(st.session_state.get("pdr_oz", 1.0)), step=0.25, key="pdr_oz",
        help="From your fab's stackup. The rail, brown-out, ambient, ceiling and "
             "fuse-safety numbers come from ⚙️ Board context above — one source "
             "of truth for both panels.")
    pboard.copper_oz = float(copper_oz)
    _n_pour = len([n for n in pboard.zone_nets if n])
    _big = st.toggle(
        "Solve large pours (much slower)", value=False, key="pdr_big_pours", disabled=not _n_pour,
        help="Off: pours up to 150,000 cells are solved in seconds; larger ones are reported as NOT checked. "
             "On: planes up to about 3 million cells are solved too. That takes minutes per large pour and can "
             "take much longer on a whole-board ground plane, so the page waits until it is done. Planes larger "
             "than that are still reported as not checked.")
    if _big:
        st.warning(f"Large pours are on: this board has {_n_pour} poured net(s). Expect minutes per large pour, "
                   "longer for whole-board planes. Leave the page open; the result is kept once solved.")
    return _big, assign


def _cached_parse_board_bytes(blob: bytes, filename: str=''):
    """Same as `_cached_parse_board` for a native binary .PcbDoc, which cannot
    be decoded to text without destroying it."""
    import streamlit as st

    @st.cache_data(show_spinner=False, ttl=600, max_entries=4)
    def run(blob: bytes, filename: str=''):
        from suspension import pcb_doctor as _pdr
        return _pdr.parse_board(blob, filename)

    return run(blob, filename)


#  Streamlit reruns the whole script on every widget interaction, so anything
#  called at module scope in a panel runs again on every checkbox tick. Parsing
#  was already cached; diagnosing and drawing were not, and on a small board
#  nobody noticed. Measured on the largest real board in the validation corpus
#  (51k segments): parse 3.6 s, diagnose 8.1 s, viewer 1.5 s. Uncached, that is
#  ~10 s of dead UI *per click* — the panel is unusable at that size while being
#  perfectly snappy on the ~2k-segment boards it was developed against.
#  Both are keyed on a fingerprint of everything the result depends on, never on
#  the PcbBoard object (unhashable, and Streamlit would deep-copy it).
def _cached_diagnose(_board, fp: str, _assign, knobs: tuple):
    """Diagnose once per (board, currents, knobs). `_board`/`_assign` are
    underscore-prefixed so Streamlit does not try to hash them; `fp` and
    `knobs` carry the real cache identity."""
    import streamlit as st

    @st.cache_data(show_spinner=False, ttl=600, max_entries=8)
    def run(_board, fp: str, _assign, knobs: tuple):
        from suspension import pcb_doctor as _pdr
        rail, brown, amb, tmax, sf, big = knobs
        return _pdr.diagnose(_board, _assign, rail_v=rail, brownout_v=brown,
                             ambient_c=amb, max_temp_c=tmax, fuse_sf=sf,
                             pour_max_cells=_pdr.LARGE_POUR_MAX_CELLS if big else None)

    return run(_board, fp, _assign, knobs)


def _cached_board_svg(_board, _report, fp: str, layers: tuple, applied: tuple=()):
    import streamlit as st

    @st.cache_data(show_spinner=False, ttl=600, max_entries=4)
    def run(_board, _report, fp: str, layers: tuple, applied: tuple=()):
        from suspension import pcb_doctor as _pdr
        return _pdr.board_svg(_board, report=_report,
                              show_layers=list(layers) or None, applied=applied)

    return run(_board, _report, fp, layers, applied)


def _pcb_fingerprint(board, assign=None, extra=()) -> str:
    """Cheap, total identity for a parsed board plus its assigned currents.
    Cheap matters: this runs on every rerun, so it must not walk 51k segments.
    Counts plus the assignment values are enough — the board object itself is
    immutable between parses, and the parse is separately cached."""
    import hashlib
    parts = [board.fmt, str(len(board.segments)), str(len(board.vias)),
             str(len(board.footprints)), f"{board.copper_oz:g}",
             f"{board.board_thickness_mm:g}"]
    if assign is not None:
        for nid in sorted(assign):
            a = assign[nid]
            parts.append(f"{nid}:{a.get('current_a')}:{a.get('voltage_v')}:"
                         f"{int(bool(a.get('assumed')))}")
    parts.extend(str(e) for e in extra)
    return hashlib.md5("|".join(parts).encode(), usedforsecurity=False).hexdigest()


def _cached_parse_board(text: str, filename: str=''):
    """Parse once per unique board text, shared across sessions. Handles both
    EDAs — KiCad `.kicad_pcb` and Altium/Protel ASCII — via one dispatcher, so
    the cache, the size guard and the error path are written once. Returns the
    PcbBoard, or raises ValueError (surfaced to the user) on a bad file."""
    import streamlit as st

    @st.cache_data(show_spinner=False, ttl=600, max_entries=6)
    def run(text: str, filename: str=''):
        from suspension import pcb_doctor as _pdr
        return _pdr.parse_board(text, filename)

    return run(text, filename)


def _render_trace_prescriber(app, pdr_mod, board_ctx):
    """The multi-layer routing answer sheet: how wide, on which layer, at what
    copper weight, and how many vias per layer change — for one current."""
    import streamlit as st
    unum = app.unum

    with st.expander("📏 Trace Prescriber — \"how wide, which layer, how many "
                     "vias?\" (no board file needed)", expanded=False):
        st.markdown(
            '<p class="hint">The three questions that actually confuse people '
            'routing a multi-layer board, answered as one table: the minimum '
            'width for your current at each copper weight (outer and inner layers need '
            'the same: IPC-2152 found buried traces no hotter), and how many vias every layer change '
            'needs so the barrel — not the trace — doesn\'t become the '
            'fuse.</p>', unsafe_allow_html=True)
        pc = st.columns(4)
        cur = pc[0].number_input("Current (A)", 0.05, 500.0, value=8.0,
                                 step=0.5, key="pdr_rx_i")
        dT = unum(pc[1], "Allowed rise (°C)", 5.0, 100.0, 20.0, '°C', step=5.0, is_delta=True, key="pdr_rx_dt", help="10 °C is conservative, 20 °C typical, "
                                     "45 °C aggressive (hot underhood board).")
        ln = unum(pc[2], "Run length (mm)", 5.0, 2000.0, 120.0, 'mm', step=5.0, key="pdr_rx_len")
        drill = unum(pc[3], "Via drill (mm)", 0.15, 1.2, 0.3, 'mm', step=0.05, key="pdr_rx_drill")
        plane = st.checkbox("A copper plane lies under the trace", False, key="pdr_rx_plane",
                            help="A ground or power plane spreads the heat, so IPC-2221's width is enough. Without one, wide "
                                 "traces run hotter and need more width.")
        p = pdr_mod.prescribe_trace(
            cur, dT_c=dT, length_mm=ln, plane=plane,
            rail_v=float(board_ctx.rail_nominal_v), via_drill_mm=drill)
        rows = "".join(
            f"<tr><td>{r['copper_oz']:g} oz</td><td>{r['layer_class']}</td>"
            f"<td><b>{r['width_mm']:.2f} mm</b></td>"
            f"<td>{r['ir_drop_v']*1000:.0f} mV</td>"
            f"<td>{r['dissipation_w']:.2f} W</td></tr>"
            for r in p["rows"])
        st.markdown(
            f'<table style="width:100%;font-size:.9rem"><tr>'
            f'<th align="left">copper</th><th align="left">layer</th>'
            f'<th align="left">min width</th>'
            f'<th align="left">IR drop @ {ln:g} mm</th>'
            f'<th align="left">heat</th></tr>{rows}</table>',
            unsafe_allow_html=True)
        st.markdown(f'<p class="hint">🔩 <b>Layer changes:</b> {p["via_note"]}. '
                    f'The IR-drop column is the copper alone — connectors and '
                    f'harness add their own on top of the '
                    f'{board_ctx.rail_nominal_v:g} V rail\'s '
                    f'{board_ctx.rail_nominal_v - board_ctx.ecu_brownout_v:.2g} V '
                    f'brown-out margin.</p>', unsafe_allow_html=True)
