# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/documentation_center.py — the Documentation tab: write a report from what you did
# ============================================================================
"""The Documentation Center: templates, the sections the tools handed over, a voice memo that fills them in, and the PDF."""
from __future__ import annotations

#  Documentation template library                                             #
# A small library of ready-to-use documentation blocks, each an entry of
# (id, label, icon, default_on, short_markdown_skeleton). A member ticks the
# ones they want; KinematiK merges them with the declared interface numbers +
# session activity into one report — so nobody starts from a blank page or hunts
# for the right headings.
# Defined HERE (above render_documentation_expander / render_documentation_center
# and above every subsystem tab that calls them) on purpose: Streamlit runs the
# script top-to-bottom, so the data must exist before the first tab renders.
# Placing it lower in the file raised NameError at those early call sites, which
# dropped every subsystem to the simple fallback report.
# Each entry is (id, label, icon, default_on, skeleton_markdown, group).
# `group` sorts the section into one of three families in the picker:
#   • "Engineering"  — subsystem-specific blocks native to KinematiK
#   • "Process"      — general process-documentation blocks, structured after the
#                       Atlassian Confluence / Miro process-doc templates
#                       (document info, process overview, step detail, roles)
#   • "Project"      — project & team-management blocks, structured after the
#                       Notion / Slite project-documentation templates
#                       (charter, plan & timeline, risk log, status, closure)
# Older callers that only unpack five values still work — see _TMPL_UNPACK below.
_DOC_TEMPLATES = [
    # ---- Engineering (subsystem-native) --------------------------------- #
    ("design_intent", "Design intent & requirements", "🎯", True,
     "## Design intent\n"
     "- What this subsystem must achieve:\n"
     "- Key performance targets (with numbers):\n"
     "- Rules / regulations it answers to:\n"
     "- Constraints (mass budget, envelope, cost, manufacturing):\n",
     "Engineering"),

    ("assumptions", "Assumptions", "💡", True,
     "## Assumptions\n"
     "- Assumption 1 — sanity-checked below? (y/n):\n"
     "- Assumption 2 —\n"
     "- Anything taken on trust that a teammate should verify:\n",
     "Engineering"),

    ("calc_summary", "Calculation summary", "🔢", True,
     "## Calculation summary\n"
     "- Method / tool used:\n"
     "- Key inputs (with units):\n"
     "- Key results (with units):\n"
     "- Safety factor / margin:\n",
     "Engineering"),

    ("test_plan", "Validation & test plan", "🧪", False,
     "## Validation plan\n"
     "- What still needs FEA / CFD / bench test:\n"
     "- Pass criteria (measurable):\n"
     "- Test rig / equipment needed:\n"
     "- Who signs it off:\n",
     "Engineering"),

    ("interfaces", "Interface & integration notes", "🔗", False,
     "## Interface & integration\n"
     "- Load paths into / out of this subsystem:\n"
     "- Mounting points and bolt patterns:\n"
     "- Clearances to check with adjacent subsystems:\n"
     "- What this subsystem needs from others to be finalised:\n",
     "Engineering"),

    ("manufacturing", "Manufacturing & assembly notes", "🏭", False,
     "## Manufacturing & assembly\n"
     "- Process (see the process library tab):\n"
     "- Material & stock form:\n"
     "- Tolerances that matter:\n"
     "- Assembly sequence / fit notes:\n"
     "- Lead time to order / make:\n",
     "Engineering"),

    ("risks", "Risks & open items", "⚠️", False,
     "## Risks & open items\n"
     "- Risk 1 (likelihood · impact · mitigation):\n"
     "- Risk 2:\n"
     "- Decisions still pending:\n"
     "- Dependencies on another subsystem:\n",
     "Engineering"),

    ("changes", "Changes from last iteration", "🔄", False,
     "## Changes from last iteration\n"
     "- What was changed and why:\n"
     "- Previous value → new value:\n"
     "- Effect on other subsystems:\n",
     "Engineering"),

    ("handover", "Handover to next year", "📦", False,
     "## Handover notes\n"
     "- What worked and should be kept:\n"
     "- What to change next iteration (with reasoning):\n"
     "- Where the CAD / data / code lives:\n"
     "- Who to ask questions (name + contact):\n",
     "Engineering"),

    # ---- Process documentation (Atlassian Confluence / Miro shape) ------- #
    ("doc_information", "Document information", "🗂️", False,
     "## Document information\n"
     "- Title:\n"
     "- Version / revision:\n"
     "- Status (draft / approved / archived):\n"
     "- Author(s):\n"
     "- Created / last updated:\n",
     "Process"),

    ("process_overview", "Process overview", "🧭", False,
     "## Process overview\n"
     "- Purpose — what this process is for:\n"
     "- Objectives (measurable):\n"
     "- Scope — what's in / out:\n"
     "- Key stakeholders:\n"
     "- Resources / tools required:\n",
     "Process"),

    ("process_steps", "Process steps & detail", "🪜", False,
     "## Process steps\n"
     "- Step 1 — action, input → output:\n"
     "- Step 2 —\n"
     "- Decision point (condition → which branch):\n"
     "- Timing / deadline that matters:\n",
     "Process"),

    ("roles_resp", "Roles & responsibilities", "👥", False,
     "## Roles & responsibilities\n"
     "- Who does each step (name / role):\n"
     "- Who approves / signs off:\n"
     "- Who to contact for help:\n"
     "- Backup / cover if the owner is away:\n",
     "Process"),

    ("sop_checklist", "SOP checklist", "✅", False,
     "## Standard-operating-procedure checklist\n"
     "- [ ] Pre-checks done (what to confirm before starting):\n"
     "- [ ] Step completed and verified:\n"
     "- [ ] Post-checks / clean-up:\n"
     "- [ ] Signed off by:\n",
     "Process"),

    ("incident_report", "Incident / issue report", "🚨", False,
     "## Incident report\n"
     "- What happened (summary):\n"
     "- When / where / who was involved:\n"
     "- Root cause (if known):\n"
     "- Immediate fix applied:\n"
     "- Follow-up action to prevent recurrence:\n",
     "Process"),

    # ---- Project & team management (Notion / Slite shape) --------------- #
    ("project_charter", "Project charter / proposal", "📜", False,
     "## Project charter\n"
     "- Problem / opportunity this addresses:\n"
     "- Goal & success criteria (measurable):\n"
     "- Project lead & core team:\n"
     "- Scope statement (in / out):\n"
     "- Key milestones & target dates:\n",
     "Project"),

    ("project_plan", "Project plan & timeline", "🗓️", False,
     "## Project plan & timeline\n"
     "- Work breakdown (major tasks):\n"
     "- Owner per task:\n"
     "- Start / due dates:\n"
     "- Dependencies between tasks:\n"
     "- Budget / cost estimate:\n",
     "Project"),

    ("risk_issue_log", "Risk & issues log", "📛", False,
     "## Risk & issues log\n"
     "- Risk / issue — description:\n"
     "- Likelihood · impact:\n"
     "- Owner:\n"
     "- Mitigation / action:\n"
     "- Status (open / watching / closed):\n",
     "Project"),

    ("status_report", "Project status report", "📈", False,
     "## Status report\n"
     "- Overall status (on track / at risk / off track):\n"
     "- Done since last update:\n"
     "- Planned for next period:\n"
     "- Blockers / help needed:\n"
     "- Decisions awaiting sign-off:\n",
     "Project"),

    ("comms_plan", "Communication plan", "📣", False,
     "## Communication plan\n"
     "- Who needs updating & how often:\n"
     "- Channel (meeting / chat / doc):\n"
     "- Who owns the update:\n"
     "- Escalation path for urgent issues:\n",
     "Project"),

    ("project_closure", "Project closure / review", "🏁", False,
     "## Project closure\n"
     "- Goals met? (against the charter):\n"
     "- What went well:\n"
     "- What to improve next time:\n"
     "- Outstanding items handed off (to whom):\n"
     "- Where final deliverables live:\n",
     "Project"),
]
# Order the family groups appear in the picker.
_TMPL_GROUP_ORDER = ["Engineering", "Process", "Project"]
_TMPL_GROUP_LABELS = {
    "Engineering": "🔧 Engineering (subsystem-specific)",
    "Process":     "📚 Process documentation",
    "Project":     "📋 Project & team management",
}
# Lookup for fast access
_TMPL_BY_ID = {t[0]: t for t in _DOC_TEMPLATES}
#  Voice memos — spoken documentation                                          #
#  Typing up a subsystem doc after a long workshop evening is exactly the      #
#  moment documentation dies. So inside ✏️ Edit your sections a member can     #
#  UPLOAD a voice memo (recorded on a phone) and the picked template sections  #
#  PREFILL themselves from the transcript: spoken section names ("assumptions: #
#  … calculation summary: …") split the memo explicitly, and everything else   #
#  is keyword-matched to the best section. The member then just tweaks the     #
#  text in the ordinary editors — the info is already there.                   #
#  Transcription is attempted with whichever speech engine is installed (all   #
#  imports lazy and optional — the app never gains a hard dependency); with    #
#  none installed, the audio stays attached and a paste-a-transcript fallback  #
#  routes typed text through the exact same prefill path.                      #
#  Pure Python throughout: Streamlit widgets + stdlib (hashlib, re, wave, io). #
_VOICE_MEMO_KEY = "_kinematik_voice_memos"   # session_state: {subsystem: [memo]}
_VM_STOPWORDS = {
    "the", "and", "for", "with", "that", "this", "from", "into", "your",
    "have", "has", "was", "were", "are", "will", "would", "should", "could",
    "about", "them", "then", "than", "there", "here", "what", "when", "which",
    "where", "who", "how", "why", "not", "you", "our", "out", "per", "its",
    "any", "all", "can", "each", "one", "two", "over", "under", "after",
    "before", "been", "being", "onto", "also", "very", "just", "like",
    "section", "sections", "note", "notes", "fill", "edit", "e.g", "etc",
}


def render(app, _FEATURE_SUBSYS, subsystem_key, *, key_prefix, title_name=None, extra_sections=None, enable_voice=False):
    """Draw the tab (every section carries its own units)."""
    import streamlit as st
    from suspension.subsystem_names import _VC_LABEL
    _activity_sections = app.activity_sections
    _do_rerun = app.do_rerun
    _hashlib_sig = app.hashlib_sig
    _report_slug = app.report_slug
    _report_title = app.report_title
    _vc_disclaimer = app.vc_disclaimer
    collect_report_figures = app.collect_report_figures
    log_decision_now = app.log_decision_now
    render_myth_check = app.render_myth_check

    _name = title_name or _VC_LABEL.get(
        subsystem_key, subsystem_key.replace("-", " ").title())
    _safe = subsystem_key.replace("-", "_")

    # ------------------------------------------------------------------ #
    #  1. Intro                                                            #
    # ------------------------------------------------------------------ #
    _voice_blurb = (
        ' — or <b>🎙️ record or upload a voice memo</b> inside <i>Edit your '
        'sections</i> and the picked sections prefill themselves from what you '
        'said — '
        if enable_voice else ', ')
    st.markdown(
        f'<p class="hint" style="margin:0 0 10px;">'
        f'Build the <b>{_name}</b> document without starting from a blank page. '
        f'Everything you&rsquo;ve logged anywhere — declared numbers, calculations '
        f'run, decisions logged to the Handover, and cross-team Lead Notes — is '
        f'pulled in <b>automatically</b>. Choose any extra template sections, tweak '
        f'the wording inline{_voice_blurb}sanity-check assumptions, then export '
        f'the merged report as PDF or Markdown.</p>',
        unsafe_allow_html=True)

    # ------------------------------------------------------------------ #
    #  2. Templates checkbox  →  template library multiselect             #
    #                                                                      #
    #  The team asked for a single, obvious "Templates" checkbox: opening  #
    #  it reveals a small library of ready-made documentation sections a   #
    #  member can pick from and fill out before downloading the PDF,       #
    #  instead of writing every subsystem doc from a blank page. Left      #
    #  unchecked, the report still assembles from declared numbers and     #
    #  everything recorded this session — so the checkbox only ever adds   #
    #  structure, never gets in the way.                                   #
    # ------------------------------------------------------------------ #
    # Build the label ↔ id maps once, using the safe unpacker so both the old
    # 5-field and the new 6-field (grouped) entries work. Labels are prefixed
    # with a short group tag so the same option list stays readable even though
    # Streamlit's multiselect is a flat control.
    _entries = [_TMPL_UNPACK(t) for t in _DOC_TEMPLATES]
    _label_to_id = {}
    _id_to_label = {}
    _labels_by_group = {g: [] for g in _TMPL_GROUP_ORDER}
    for _id, _lbl, _icon, _default, _body, _group in _entries:
        _full = f"{_icon} {_lbl}"
        _label_to_id[_full] = _id
        _id_to_label[_id] = _full
        _labels_by_group.setdefault(_group, []).append(_full)
    _default_labels = [_id_to_label[_id]
                       for (_id, _l, _ic, _default, _b, _g) in _entries if _default]

    _use_templates = st.checkbox(
        "📚 Templates",
        value=st.session_state.get(f"{key_prefix}_tpl_on", False),
        key=f"{key_prefix}_tpl_on",
        help="Open a small library of ready-made documentation sections, grouped "
             "into Engineering (subsystem-specific), Process documentation, and "
             "Project & team management. Tick the ones you need, fill them out "
             "inline, and they’re merged into the report you download.")

    _picked_ids = []
    if _use_templates:
        # Seed the picker's selection ONCE, before the multiselect widget is
        # created. Streamlit forbids passing both `default=` and `key=` when the
        # keyed value already lives in session_state — doing so logs a state-rules
        # warning and, combined with the bundle buttons writing that same key,
        # made the widgets below intermittently drop out. So we own the value in
        # session_state and never pass `default=` to the widget.
        _picks_key = f"{key_prefix}_tpl_picks"
        if _picks_key not in st.session_state:
            st.session_state[_picks_key] = list(_default_labels)

        # Quick-start bundles: one tap fills the multiselect with a sensible set
        # for a whole family, so a member isn't ticking sections one by one.
        st.markdown(
            '<p class="hint" style="margin:2px 0 4px;font-size:.75rem;">'
            'Quick-start a family, then fine-tune below:</p>',
            unsafe_allow_html=True)
        _bcols = st.columns(4)
        def _ids_in_group(group):
            return [_TMPL_UNPACK(t)[0] for t in _DOC_TEMPLATES
                    if _TMPL_UNPACK(t)[5] == group]
        _bundles = {
            "🔧 Engineering": _ids_in_group("Engineering"),
            "📚 Process":     _ids_in_group("Process"),
            "📋 Project":     _ids_in_group("Project"),
            "✨ Clear":       [],
        }
        for _bi, (_blabel, _bids) in enumerate(_bundles.items()):
            if _bcols[_bi].button(_blabel, key=f"{key_prefix}_bundle_{_bi}",
                                  width='stretch',
                                  help="Load this family's sections into the "
                                       "picker (replaces the current selection)."
                                  if _bids else "Clear all selected sections."):
                st.session_state[_picks_key] = [_id_to_label[i] for i in _bids]
                _do_rerun()

        st.caption("Pick the sections you need — each one drops in below as an "
                   "editable, pre-filled skeleton. Untick anything you don’t need.")

        # One grouped multiselect: options are ordered by family so related
        # sections sit together. Streamlit doesn't do optgroups, so the group
        # tag lives in each label and we order the option list by family. The
        # current selection is owned via session_state[_picks_key] (no default=).
        _ordered_options = []
        for _g in _TMPL_GROUP_ORDER:
            _ordered_options.extend(_labels_by_group.get(_g, []))

        # Guard: drop any stale saved labels that aren't valid options anymore
        # (e.g. after a template rename), so the widget never errors on init.
        st.session_state[_picks_key] = [
            lbl for lbl in st.session_state.get(_picks_key, [])
            if lbl in _ordered_options]

        _selected_labels = st.multiselect(
            "Template library — choose sections to include",
            options=_ordered_options,
            key=_picks_key,
            label_visibility="collapsed",
            help="Grouped: Engineering (subsystem-specific), then Process "
                 "documentation, then Project & team management. Pick as many "
                 "or as few as you need.")

        _picked_ids = [_label_to_id[lbl] for lbl in _selected_labels
                       if lbl in _label_to_id]

        # Show which families the current picks span, as a quick orientation.
        if _picked_ids:
            _picked_groups = []
            for _g in _TMPL_GROUP_ORDER:
                _n = sum(1 for pid in _picked_ids
                         if _TMPL_BY_ID.get(pid) is not None
                         and _TMPL_UNPACK(_TMPL_BY_ID[pid])[5] == _g)
                if _n:
                    _picked_groups.append(
                        f"{_TMPL_GROUP_LABELS[_g].split(' ',1)[0]} {_n}")
            st.caption(f"{len(_picked_ids)} section(s) selected "
                       f"({' · '.join(_picked_groups)}) — edit below, then "
                       f"scroll down to sanity-check and export.")
        else:
            st.caption("No sections selected yet — tick some above, or leave "
                       "them off and the report will still include your declared "
                       "numbers and everything recorded this session.")

    _edit_sections(app, _FEATURE_SUBSYS, _name, _picked_ids, _safe, enable_voice, extra_sections, key_prefix,
        subsystem_key)


def _edit_sections(app, _FEATURE_SUBSYS, _name, _picked_ids, _safe, enable_voice, extra_sections, key_prefix,
                   subsystem_key):
    """Edit the picked sections and pull in what the tools logged (each section has its own units)."""
    import streamlit as st
    from suspension import interfaces as interfaces_mod
    _activity_sections = app.activity_sections
    _hashlib_sig = app.hashlib_sig
    _report_slug = app.report_slug
    _report_title = app.report_title
    _vc_disclaimer = app.vc_disclaimer
    collect_report_figures = app.collect_report_figures
    log_decision_now = app.log_decision_now
    render_myth_check = app.render_myth_check

    # ------------------------------------------------------------------ #
    #  3. Inline section editors                                           #
    # ------------------------------------------------------------------ #
    _edited_sections = []  # [(heading_str, [lines]), ...]

    if _picked_ids:
        st.markdown(
            '<hr style="margin:10px 0 6px;border:none;'
            'border-top:1px solid rgba(128,128,128,.12);">',
            unsafe_allow_html=True)
        with st.expander("⚙️ ✏️ Edit your sections", expanded=False):
          # Unpack the picked sections once — the voice-memo prefill and the
          # editors below both need (id, label, icon, heading, skeleton).
          _picked_meta = []
          for _tid in _picked_ids:
              _, _tlabel, _ticon, _tdefault, _tbody, _tgroup = _TMPL_UNPACK(
                  _TMPL_BY_ID[_tid])
              _heading = next(
                  (ln[3:] for ln in _tbody.splitlines() if ln.startswith("## ")),
                  _tlabel)
              _skeleton = "\n".join(
                  ln for ln in _tbody.splitlines() if not ln.startswith("## "))
              _picked_meta.append((_tid, _tlabel, _ticon, _heading, _skeleton))

          # ------------------------------------------------------------ #
          #  🎙️ Voice-memo prefill — MUST render before the text_areas    #
          #  below: it writes routed transcript text into their           #
          #  session_state keys, and Streamlit forbids changing a         #
          #  widget's state once the widget is instantiated. Keeping the  #
          #  uploader physically above the editors makes the ordering     #
          #  natural AND legal.                                           #
          # ------------------------------------------------------------ #
          if enable_voice:
              try:
                  _render_voice_memo_prefill(app, subsystem_key,
                                             key_prefix=key_prefix,
                                             picked_meta=_picked_meta,
                                             surface="documentation")
              except Exception as _vm_err:
                  st.caption(f"Voice-memo prefill unavailable "
                             f"({type(_vm_err).__name__}) — the section "
                             f"editors below still work as normal.")
              st.markdown(
                  '<hr style="margin:8px 0 6px;border:none;'
                  'border-top:1px solid rgba(128,128,128,.12);">',
                  unsafe_allow_html=True)

          for _tid, _tlabel, _ticon, _heading, _skeleton in _picked_meta:
              # Own the editor's value in session_state (seed once, never pass
              # value=) — same rule as the template multiselect above. This is
              # also what lets the voice-memo prefill hand text to this editor
              # without tripping Streamlit's "default value + Session State
              # API" state-rules warning.
              if f"{key_prefix}_edit_{_tid}" not in st.session_state:
                  st.session_state[f"{key_prefix}_edit_{_tid}"] = _skeleton
              with st.expander(f"{_ticon} {_tlabel}", expanded=False):
                  _edited = st.text_area(
                      "Content",
                      height=160,
                      key=f"{key_prefix}_edit_{_tid}",
                      label_visibility="collapsed",
                      help="Edit freely. Lines starting with '- ' become bullets "
                           "in the report. Your edits persist while this tab is open.")
                  _edited_sections.append((
                      _heading,
                      [ln for ln in _edited.splitlines() if ln.strip()]))

    # ------------------------------------------------------------------ #
    #  4. Sanity-check                                                     #
    # ------------------------------------------------------------------ #
    st.markdown(
        '<hr style="margin:14px 0 8px;border:none;'
        'border-top:1px solid rgba(128,128,128,.15);">',
        unsafe_allow_html=True)
    with st.expander("⚙️ 🔎 Sanity-check an assumption", expanded=False):
      st.markdown(
          '<p class="hint" style="margin:0 0 6px;font-size:.75rem;">'
          'Type any claim and hit <b>Bust it →</b>. '
          'The verdict is automatically added to your report under '
          '<i>Assumptions checked this session</i>.</p>',
          unsafe_allow_html=True)
      try:
          render_myth_check(subsystem_key, key_prefix=f"{key_prefix}_docmyth")
      except Exception as _mc_err:
          st.error(f"sanity-check render error: {_mc_err}")

      # ------------------------------------------------------------------ #
      #  5 & 6. Build markdown, preview, and export                          #
      # ------------------------------------------------------------------ #
      st.markdown(
          '<hr style="margin:14px 0 8px;border:none;'
          'border-top:1px solid rgba(128,128,128,.15);">',
          unsafe_allow_html=True)
    with st.expander("⚙️ 📄 Report", expanded=False):

      # Build the merged markdown here so the export buttons always reflect
      # the current editors + activity + everything logged this season — no
      # double-appending of activity.
      _all_extra = (_edited_sections
                    + list(extra_sections or [])
                    + _activity_sections(subsystem_key)
                    + _logged_record_sections(app, subsystem_key))

      def _build_md():
          import datetime as _dt
          L = [_report_title(f"{_name} Subsystem Report"),
               f"_Generated {_dt.datetime.now():%Y-%m-%d %H:%M} from KinematiK._", ""]
          try:
              _led = interfaces_mod.IntegrationLedger.from_dict(
                  st.session_state.get("ledger", {}) or {})
              _it = _led.get(subsystem_key)
          except Exception:
              _led, _it = None, None
          if _it is not None and _it.declared_fields():
              L.append("## Declared to INTEGRATION")
              for _f in _it.declared_fields():
                  _lbl = interfaces_mod.FIELD_LABELS.get(_f, (_f, ""))[0]
                  L.append(f"- {_lbl}: "
                           f"**{interfaces_mod._fmt_val(_f, getattr(_it, _f))}**")
              if _it.is_estimate:
                  L.append("- _Marked ESTIMATE — placeholder, not yet confirmed._")
              if getattr(_it, "rationale", ""):
                  L.append(f"- Rationale: {_it.rationale}")
              if getattr(_it, "owner", ""):
                  L.append(f"- Owner: {_it.owner}")
              if getattr(_it, "updated_on", ""):
                  L.append(f"- Last updated: {_it.updated_on}")
              L.append("")
          for _heading, _lines in _all_extra:
              if _lines:
                  L.append(f"## {_heading}")
                  L.extend(_lines)
                  L.append("")
          if _led is not None:
              try:
                  _finds = interfaces_mod.findings_for(
                      _led.check_all(), subsystem_key)
                  if _finds:
                      L.append("## Cross-team checks (live)")
                      for _fd in _finds:
                          _sv = getattr(_fd.severity, "value", _fd.severity)
                          L.append(f"- [{str(_sv).upper()}] {_fd.message}")
                      L.append("")
              except Exception as _cx_e2:
                  # Omitting the checks reads as "no findings" — say it instead.
                  L.append("## Cross-team checks (live)")
                  L.append(f"- [WARNING] Could not compute live cross-team "
                           f"checks for this report ({type(_cx_e2).__name__}). "
                           f"Re-open Integration and re-export before relying "
                           f"on this document.")
                  L.append("")
          if len(L) <= 3:
              L.append(f"_No {_name.lower()} results yet — work through this "
                       f"subsystem's views and publish to INTEGRATION first._")
          return "\n".join(L)

      _md = _build_md()

      _preview_and_export(app, _FEATURE_SUBSYS, _md, _name, _safe, key_prefix, subsystem_key)


def _preview_and_export(app, _FEATURE_SUBSYS, _md, _name, _safe, key_prefix, subsystem_key):
    """Preview the report and save, commit or download it (no units)."""
    import streamlit as st
    from suspension import project as project_mod
    _hashlib_sig = app.hashlib_sig
    _report_slug = app.report_slug
    _vc_disclaimer = app.vc_disclaimer
    collect_report_figures = app.collect_report_figures
    log_decision_now = app.log_decision_now

    with st.expander("Preview the report", expanded=False):
        st.markdown(_md)

    _mode = st.radio(
        "What should this do?",
        [f"Just create a PDF for the {_name.lower()} subsystem",
         "Create the PDF **and** record it in the Handover"],
        key=f"{key_prefix}_doc_mode")

    _cols = st.columns([2, 3])
    # BUILD ON DEMAND, NOT ON EVERY RUN. This panel is reached from a
    # module-scope tab body, so rendering the PDF here ran reportlab and
    # matplotlib on every script-run for a document almost nobody downloads
    # on any given run. Cached against a hash of the markdown, so reruns
    # reuse the bytes and an edited report invalidates them.
    _doc_sig = _hashlib_sig(_md.encode("utf-8"))
    _doc_slot = f"_subsyspdf_{_safe}"
    _doc_cached = st.session_state.get(_doc_slot)
    _pdf_bytes = (_doc_cached[1] if _doc_cached and _doc_cached[0] == _doc_sig
                  else None)

    if _pdf_bytes is None:
        if _cols[0].button(f"🖨 Build {_name} report PDF", width="stretch",
                           key=f"{key_prefix}_doc_pdf_build",
                           help="Renders the subsystem's captured charts "
                                "into a PDF. The download appears here when "
                                "it's ready."):
            try:
                import tempfile as _tf3, os as _os3
                _pdf_path = _os3.path.join(_tf3.gettempdir(), f"{_report_slug()}_{_safe}_report.pdf")
                # Figures for every feature THIS subsystem owns — the same set whose
                # captured sections _build_md() just wrote into the Markdown.
                _sub_feats = [_f for _f, _s in _FEATURE_SUBSYS.items()
                              if _s == str(subsystem_key)]
                with st.spinner("Rendering charts into the PDF…"):
                    project_mod.render_pdf(
                        _md, _pdf_path, figures=collect_report_figures(_sub_feats))
                with open(_pdf_path, "rb") as _pf:
                    st.session_state[_doc_slot] = (_doc_sig, _pf.read())
                _pdf_bytes = st.session_state[_doc_slot][1]
                _cols[0].download_button(
                    f"⬇ {_name} report (.pdf)", _pdf_bytes,
                    file_name=f"{_report_slug()}_{_safe}_report.pdf",
                    mime="application/pdf", width="stretch",
                    key=f"{key_prefix}_doc_pdf_now")
                #  NO RERUN. Building the PDF used to end with st.rerun() so the download
                #  button would appear on the next pass. That pass re-executes the WHOLE
                #  script — every tab body, every solve — which on this app is seconds of work
                #  and, for the aero solvers, wipes results that were gated on a button press.
                #  Asking for a PDF should not cost a full re-render. Streamlit repaints after
                #  the callback anyway, so the bytes are simply used in this same run.
            except Exception as _pe:
                _cols[0].warning(f"PDF unavailable: {_pe}")
    else:
        _cols[0].download_button(
            f"⬇ {_name} report (.pdf)", _pdf_bytes,
            file_name=f"{_report_slug()}_{_safe}_report.pdf", mime="application/pdf",
            width="stretch", key=f"{key_prefix}_doc_pdf")

    # Markdown costs nothing to render, so it is always offered — it never
    # needed the PDF to have been built first.
    _cols[1].download_button(
        f"⬇ {_name} report (.md)", _md.encode("utf-8"),
        file_name=f"{_report_slug()}_{_safe}_report.md", mime="text/markdown",
        width="stretch", key=f"{key_prefix}_doc_md")

    if _mode.startswith("Create the PDF **and**"):
        if st.button("✓ Record this report in the Handover",
                     key=f"{key_prefix}_doc_log"):
            _ok = log_decision_now(
                subsystem_key, f"{_name} subsystem report generated",
                _md, author=subsystem_key)
            if _ok:
                st.success("Recorded in the Handover — visible in the Weight & "
                           "Handover tab and carried into the season handover report.")
            else:
                st.warning("Couldn't write to the Handover log (backend offline) — "
                           "the PDF above is still yours to download.")

    _vc_disclaimer(f"the {_name.lower()} document")


def _logged_record_sections(app, subsystem_key):
    """Pull everything the user has LOGGED for this subsystem into report sections.

    This is what makes the documentation near-complete on its own: every decision
    logged to the Handover (via log_decision_now / any tab's "Log this…" button)
    and every Lead Note addressed to or from this subsystem is folded straight
    into the report. The member then only tweaks wording before exporting the PDF,
    instead of re-typing what they already recorded elsewhere.

    Returns a list of (heading, [markdown lines]); [] if nothing is logged, so an
    empty subsystem simply omits these sections. Never raises — a reporting
    convenience must not break the documentation tab.
    """
    from suspension import integration as integ_mod
    get_shared_store, get_store = app.get_shared_store, app.get_store

    sections = []
    try:
        _store = get_store()
    except Exception:
        return sections

    # --- Handover decisions logged for this subsystem ---------------------- #
    try:
        _decs = _store.search_decisions(team=subsystem_key)
    except Exception:
        _decs = []
    # Don't echo the "…subsystem report generated" rows a previous export wrote —
    # that would nest the whole report inside itself on the next generation.
    _decs = [d for d in _decs
             if "subsystem report generated" not in (d.title or "").lower()]
    if _decs:
        lines = []
        for d in _decs:
            _date = f"  ·  {d.date}" if getattr(d, "date", "") else ""
            _part = f" [{d.part}]" if getattr(d, "part", "") else ""
            _who = f" — _{d.author}_" if getattr(d, "author", "") \
                and d.author not in ("auto", subsystem_key) else ""
            lines.append(f"- **{d.title}**{_part}: {d.rationale}{_who}{_date}")
        sections.append(("Decisions logged to Handover", lines))

    # --- Lead notes to/from this subsystem --------------------------------- #
    # Notes are a cross-workspace shared surface — read them from the shared
    # store, not the per-workspace one (decisions above stay workspace-scoped).
    try:
        _notes = [n for n in get_shared_store().notes
                  if n.to_team == subsystem_key or n.from_team == subsystem_key]
        _notes = sorted(_notes, key=lambda n: getattr(n, "ts", ""), reverse=True)
    except Exception:
        _notes = []
    if _notes:
        lines = []
        for n in _notes:
            _dir = ("→ " + integ_mod.TEAMS.get(n.to_team, {}).get(
                        "label", n.to_team)
                    if n.from_team == subsystem_key
                    else "from " + integ_mod.TEAMS.get(n.from_team, {}).get(
                        "label", n.from_team))
            _flags = []
            if getattr(n, "is_request", False):
                _flags.append("request")
            if getattr(n, "urgent", False):
                _flags.append("urgent")
            _status = getattr(n, "status", "open")
            _flags.append(_status)
            _flagstr = f" _({', '.join(_flags)})_" if _flags else ""
            lines.append(f"- {_dir}: {n.message}{_flagstr}")
        sections.append(("Cross-team notes (Lead Notes)", lines))

    return sections


def _TMPL_UNPACK(entry):
    """Return (id, label, icon, default_on, body, group) for a template entry,
    tolerating older 5-field entries (group defaults to 'Engineering')."""
    if len(entry) >= 6:
        return entry[0], entry[1], entry[2], entry[3], entry[4], entry[5]
    _id, _label, _icon, _default, _body = entry
    return _id, _label, _icon, _default, _body, "Engineering"


def _voice_memo_store(subsystem_key):
    """Per-subsystem list of memo dicts, living in session_state. Never raises."""
    import streamlit as st

    try:
        _all = st.session_state.setdefault(_VOICE_MEMO_KEY, {})
        return _all.setdefault(str(subsystem_key), [])
    except Exception:
        return []


def _vm_words(text):
    """Lowercased content words of `text` (stopwords and short tokens out)."""
    import re as _re
    return {w for w in _re.findall(r"[a-zA-Z][a-zA-Z\-]{2,}", (text or "").lower())
            if w not in _VM_STOPWORDS}


def _vm_sentences(text):
    """Split a transcript into sentence-ish chunks (engines rarely punctuate
    perfectly, so newlines count as boundaries too)."""
    import re as _re
    _parts = _re.split(r"(?<=[.!?])\s+|\n+", (text or "").strip())
    return [p.strip().strip(",;") for p in _parts if p and p.strip()]


def _vm_route_transcript(text, picked_meta):
    """Distribute a spoken transcript across the picked template sections.

    picked_meta: [(tid, label, icon, heading, skeleton), ...]
    Returns ({tid: [lines]}, used_markers: bool).

    Two pure-Python passes:
      1. SPOKEN MARKERS — if the member says section names while talking
         ("…assumptions: we ran on cold tires… calculation summary: peak was
         1.6 g…"), the transcript is split at those phrases and each chunk
         lands in the named section. This is the frictionless dictation path.
      2. KEYWORD SCORING — anything not claimed by a marker is scored
         sentence-by-sentence against each section's vocabulary (its label,
         heading and skeleton prompts); each sentence goes to its best match,
         and no-signal sentences follow the previous sentence's section (talk
         tends to stay on topic), defaulting to the first picked section.
    """
    _routed = {tid: [] for (tid, *_rest) in picked_meta}
    if not text or not text.strip() or not picked_meta:
        return _routed, False

    _flat = " ".join(text.split())
    _low = _flat.lower()

    # ---- pass 1: spoken section-name markers ---------------------------- #
    _hits = []  # (pos_in_flat, phrase_len, tid)
    for _tid, _label, _icon, _heading, _skel in picked_meta:
        _phrases = set()
        for _base in ((_label or "").lower().strip(),
                      (_heading or "").lower().strip()):
            if not _base:
                continue
            # Nobody SAYS "&" or the bracketed part of a template name — match
            # the natural spoken variants too ("design intent & requirements"
            # → "design intent and requirements", "design intent").
            _phrases.update({
                _base,
                _base.replace("&", "and").replace("  ", " "),
                _base.split("&")[0].strip(),
                _base.split("(")[0].strip(),
                _base.split("—")[0].strip(),
            })
        for _phrase in _phrases:
            if len(_phrase) < 4:
                continue
            _from = 0
            while True:
                _p = _low.find(_phrase, _from)
                if _p < 0:
                    break
                _hits.append((_p, len(_phrase), _tid))
                _from = _p + 1
    _hits.sort()
    # De-dup overlapping hits, longest phrase first at equal positions (so
    # "design intent and requirements" beats its own "design intent" variant).
    _hits.sort(key=lambda h: (h[0], -h[1]))
    _marks, _last_end = [], -1
    for _p, _ln, _tid in _hits:
        if _p >= _last_end:
            _marks.append((_p, _ln, _tid))
            _last_end = _p + _ln
    _used_markers = len({t for (_p, _l, t) in _marks}) >= 2 or (
        len(_marks) >= 1 and _marks[0][0] <= 3)

    _leftover = _flat
    if _used_markers:
        _leftover = _flat[:_marks[0][0]]
        for _i, (_p, _ln, _tid) in enumerate(_marks):
            _start = _p + _ln
            _stop = _marks[_i + 1][0] if _i + 1 < len(_marks) else len(_flat)
            _chunk = _flat[_start:_stop].strip(" .,:;—-")
            for _s in _vm_sentences(_chunk):
                _routed[_tid].append(_s)

    # ---- pass 2: keyword scoring for whatever's left --------------------- #
    _vocab = {tid: (_vm_words(_label) | _vm_words(_heading) | _vm_words(_skel))
              for (tid, _label, _icon, _heading, _skel) in picked_meta}
    _first_tid = picked_meta[0][0]
    _prev_tid = _first_tid
    for _s in _vm_sentences(_leftover):
        _sw = _vm_words(_s)
        _best_tid, _best = None, 0
        for _tid, _kw in _vocab.items():
            _score = len(_sw & _kw)
            if _score > _best:
                _best_tid, _best = _tid, _score
        _tgt = _best_tid if _best_tid is not None else _prev_tid
        _routed[_tgt].append(_s)
        _prev_tid = _tgt
    return _routed, _used_markers


def _vm_apply_prefill(key_prefix, picked_meta, routed):
    """Write routed lines into the section editors' session_state — MUST run
    before those text_areas are instantiated on this run (Streamlit forbids
    changing a widget's state afterwards; the caller guarantees the ordering).

    An untouched editor (empty, or still exactly the template skeleton) is
    REPLACED by the spoken content; an already-edited one gets the new lines
    appended, so a prefill never destroys typed work.

    Returns [(label, n_lines)] for the sections that actually received text.
    """
    import streamlit as st

    _filled = []
    for _tid, _label, _icon, _heading, _skel in picked_meta:
        _lines = [ln for ln in (routed.get(_tid) or []) if ln.strip()]
        if not _lines:
            continue
        _k = f"{key_prefix}_edit_{_tid}"
        _cur = st.session_state.get(_k, "")
        _block = "\n".join(_lines)
        if not _cur.strip() or _cur.strip() == (_skel or "").strip():
            st.session_state[_k] = _block
        else:
            st.session_state[_k] = _cur.rstrip() + "\n\n" + _block
        _filled.append((_label, len(_lines)))
    return _filled


def _render_voice_memo_prefill(app, subsystem_key, *, key_prefix, picked_meta, surface='documentation'):
    """🎙️ The voice-memo uploader at the top of ✏️ Edit your sections.

    Drop in an audio file → it's transcribed (when a speech engine is
    installed) → the transcript is routed across the PICKED template sections
    and prefills their editors below, so the member only tweaks a few words
    instead of writing each section. Uploads are de-duplicated by content
    digest and each memo is routed exactly once, so Streamlit reruns never
    double-fill anything.
    """
    import streamlit as st
    from ui.voice import _VM_AUDIO_TYPES, _VM_MIME, _vm_digest, _vm_engine_available, _vm_fmt_dur, _vm_mic_permission_dialog, _vm_stt_allowed, _vm_transcribe, _vm_wav_duration
    _do_rerun = app.do_rerun

    if not _vm_stt_allowed(surface):
        return
    _memos = _voice_memo_store(subsystem_key)

    st.markdown(
        '<p class="hint" style="margin:0 0 4px;font-size:.75rem;">'
        '🎙️ <b>Prefill from a voice memo</b> — <b>record right here</b> or talk '
        'through the doc on your phone (say the section names as you go: '
        '<i>“assumptions: … calculation summary: …”</i>), and the sections '
        'below fill themselves in. You just tweak.</p>',
        unsafe_allow_html=True)

    # Two ways in, side by side: record in the browser (st.audio_input, behind
    # the same mic-permission dialog the Lead Notes dock uses) OR drop an audio
    # file. Both funnel into ONE list of (name, bytes, ext) and are processed by
    # the identical transcribe → route → prefill pipeline below, so a recorded
    # note routes across the picked sections exactly like an uploaded memo.
    _incoming = []  # (name, bytes, ext)
    _rc, _uc = st.columns(2)
    with _rc:
        if hasattr(st, "audio_input"):
            _mic_key = f"{key_prefix}_vm_mic_ok"
            if st.session_state.get(_mic_key):
                _rec = st.audio_input(
                    "🔴 Record the doc",
                    key=f"{key_prefix}_vm_rec",
                    help="Records from your microphone, right in the browser. "
                         "Stop, listen back, and the transcript is split across "
                         "the sections you picked — the audio is kept as backup.")
                if _rec is not None and _rec.getvalue():
                    _incoming.append(("recorded note", _rec.getvalue(), "wav"))
                if st.button("🔇 Disable microphone",
                             key=f"{key_prefix}_vm_mic_off",
                             help="Hide the recorder again for this session. "
                                  "Anything already captured stays."):
                    st.session_state[_mic_key] = False
                    _do_rerun()
            elif st.session_state.get(f"{_mic_key}_inline_confirm"):
                # Streamlit builds without st.dialog: explicit inline confirm.
                st.caption("Recording uses your microphone; your browser will "
                           "also ask for permission. Enable the recorder?")
                _ic = st.columns(2)
                if _ic[0].button("✅ Allow", key=f"{_mic_key}_inline_yes"):
                    st.session_state[_mic_key] = True
                    st.session_state.pop(f"{_mic_key}_inline_confirm", None)
                    _do_rerun()
                if _ic[1].button("Not now", key=f"{_mic_key}_inline_no"):
                    st.session_state.pop(f"{_mic_key}_inline_confirm", None)
                    _do_rerun()
            else:
                # No permission yet → no mic widget on the page. The pop-up
                # appears only when the member asks to record, and stays mounted
                # (the `_asking` flag) until explicitly answered.
                if st.button("🔴 Record the doc",
                             key=f"{key_prefix}_vm_mic_ask",
                             help="Opens a permission pop-up first — the "
                                  "microphone is only used after you allow it."):
                    st.session_state[f"{_mic_key}_asking"] = True
                if st.session_state.get(f"{_mic_key}_asking"):
                    _vm_mic_permission_dialog(_mic_key)
                st.caption("Asks for microphone permission before recording.")
        else:
            st.caption("In-browser recording needs Streamlit ≥ 1.39 — "
                       "use the uploader instead.")
    with _uc:
        _ups = st.file_uploader(
            "🎙️ …or drop voice memo(s)", type=_VM_AUDIO_TYPES,
            accept_multiple_files=True,
            key=f"{key_prefix}_vm_up", label_visibility="visible",
            help="Voice Memos (iPhone .m4a), Android recordings, WhatsApp voice "
                 "notes — anything audio. The transcript is split across the "
                 "sections you picked above and dropped into the editors below.")
        for _u in (_ups or []):
            import os as _os
            _root, _uext = _os.path.splitext(_u.name)
            if _u.getvalue():
                _incoming.append(
                    ((_root or "voice memo").replace("_", " ").strip(),
                     _u.getvalue(), (_uext or ".wav").lstrip(".").lower()))

    _known = {_m.get("digest") for _m in _memos}
    _engine_ok = _vm_engine_available()
    _any_new = False
    for _name, _data, _ext in _incoming:
        if not _data:
            continue
        _dig = _vm_digest(_data)
        if _dig in _known:
            continue
        _any_new = True
        import datetime as _dt
        _txt, _eng, _filled = "", None, []
        if _engine_ok:
            with st.spinner(f"Transcribing “{_name}”…"):
                _t, _eng = _vm_transcribe(_data, f"memo.{_ext}")
            _txt = (_t or "").strip()
        if _txt:
            _routed, _mk = _vm_route_transcript(_txt, picked_meta)
            _filled = _vm_apply_prefill(key_prefix, picked_meta, _routed)
        _memos.append({
            "id": _dig, "digest": _dig,
            "name": _name,
            "when": f"{_dt.datetime.now():%Y-%m-%d %H:%M}",
            "data": _data, "ext": _ext,
            "mime": _VM_MIME.get(_ext, "audio/wav"),
            "dur": _vm_wav_duration(_data) if _ext == "wav" else None,
            "text": _txt, "engine": _eng, "filled": _filled,
        })
        _known.add(_dig)
        if _filled:
            st.success("Prefilled from “{}”: {} — tweak below, the wording is "
                       "yours.".format(
                           _name,
                           ", ".join(f"{l} ({n} line{'s' if n != 1 else ''})"
                                     for l, n in _filled)))
        elif _txt:
            st.info(f"Transcribed “{_name}” but couldn't match it to the "
                    f"picked sections — its text was added to the first one.")

    if _any_new and not _engine_ok:
        st.caption("Speech-to-text isn't available on this deployment, so the "
                   "audio is attached but can't fill the sections "
                   "automatically — paste its transcript below. (The offline "
                   "engine ships in requirements-pinned.txt as `vosk` + "
                   "`imageio-ffmpeg`; add them to enable automatic "
                   "transcription — its model self-installs on first use.)")

    # Manual transcript path — also the no-engine fallback: paste (or type)
    # what was said and it's routed into the sections exactly the same way.
    with st.expander("…or paste a transcript to route into the sections",
                     expanded=False):
        _paste = st.text_area(
            "Transcript text", key=f"{key_prefix}_vm_paste", height=120,
            label_visibility="collapsed",
            placeholder="assumptions: we assumed 50/50 static split… "
                        "calculation summary: peak lateral was 1.6 g…")
        if st.button("↧ Route into the sections below",
                     key=f"{key_prefix}_vm_paste_go"):
            if (_paste or "").strip():
                _routed, _mk = _vm_route_transcript(_paste, picked_meta)
                _filled = _vm_apply_prefill(key_prefix, picked_meta, _routed)
                if _filled:
                    st.success("Prefilled: " + ", ".join(
                        f"{l} ({n})" for l, n in _filled))

    # Memos already used — playback + transcript for reference, delete to tidy.
    if _memos:
        with st.expander(f"🎙️ {len(_memos)} memo(s) used for this document",
                         expanded=False):
            for _m in list(_memos):
                _mid = _m["id"]
                _cols = st.columns([5, 1])
                _cols[0].markdown(
                    f"**{_m.get('name', 'memo')}**"
                    f"{_vm_fmt_dur(_m.get('dur'))} · {_m.get('when', '')}"
                    + (f" · 📝 {_m['engine']}" if _m.get("engine") else "")
                    + (" · prefilled " + ", ".join(l for l, _n in _m["filled"])
                       if _m.get("filled") else ""))
                if _cols[1].button("🗑", key=f"{key_prefix}_vm_del_{_mid}",
                                   help="Forget this memo (the text already "
                                        "in the editors stays)."):
                    _memos[:] = [_x for _x in _memos if _x["id"] != _mid]
                    _do_rerun()
                try:
                    st.audio(_m["data"], format=_m.get("mime", "audio/wav"))
                except Exception:
                    pass
                if (_m.get("text") or "").strip():
                    st.caption(f"Transcript: {_m['text'][:400]}"
                               f"{'…' if len(_m['text']) > 400 else ''}")
