# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/mythbuster.py — check a belief against the physics, in the Integration tab
# ============================================================================
"""The myth-buster: type what you believe, and see what the models and the rule sets say. The rules are in suspension/mythbuster.py."""
from __future__ import annotations

_MB_VCFG = {
    "myth":    dict(label="\u274c Myth",    bg="#1f1214", border="#5a2422",
                    accent="#ff5a52", badge_bg="#3d1a18"),
    "depends": dict(label="\u26a0\ufe0f Depends", bg="#171510", border="#5a4317",
                    accent="#ffb02e", badge_bg="#3a2c10"),
    "true":    dict(label="\u2705 True",    bg="#0f1c1a", border="#1f4d49",
                    accent="#37e0d0", badge_bg="#0e2a27"),
    "unknown": dict(label="\u2753 Unknown",  bg="#131318", border="#303050",
                    accent="#9b8cff", badge_bg="#1a1a2e"),
}
# Discipline labels for the picker. The engine's discipline ids map to the eight
# channels; we group tyres+balance under Suspension and structures under Chassis,
# matching how the rules register.
_MB_DISCIPLINES = [
    ("Any (auto-detect)", None),
    ("Powertrain",        "powertrain"),
    ("Suspension / tyres", "suspension"),
    ("Aerodynamics",      "aerodynamics"),
    ("Brakes",            "brakes"),
    ("Cooling",           "cooling"),
    ("Electrics",         "electrics"),
    ("Chassis / structures", "chassis"),
]


def render(app):
    """Draw the view (each verdict carries its own unit)."""
    import streamlit as st
    from suspension import analytics as _axn
    _mb_disclaimer_banner, record_activity = app.mb_disclaimer_banner, app.record_activity

    from suspension import mythbuster as _mb

    # Activate the data-driven entity engine as a fallback under the hand-written
    # rules (idempotent). Its registry_lookup pulls VERIFIED declared values from
    # the Integration ledger so a formula that uses one scores higher confidence.
    try:
        from suspension import myth_bridge as _mb_bridge

        def _verified_lookup(key):
            """Resolve an entity's registry_key (e.g. 'aero.downforce_n') to a
            verified live number from the Integration ledger, or None."""
            led = st.session_state.get("integration_ledger") or {}
            # ledger is keyed by declared field; accept either dotted or leaf key
            if key in led:
                return _mb_coerce_float(led.get(key))
            leaf = key.split(".")[-1]
            for _k, _v in led.items():
                if str(_k).split(".")[-1] == leaf:
                    return _mb_coerce_float(_v)
            return None

        _mb_bridge.install_entity_engine(registry_lookup=_verified_lookup)
    except Exception:
        pass  # the hand-written rules still work without the entity engine

    st.markdown(
        '<p class="hint" style="margin:0 0 10px;">Type an assumption from <b>any</b> '
        'subsystem \u2014 tyres, aero, brakes, cooling, electrics, structures, '
        'powertrain \u2014 and the checker answers it. Registered claims are tested '
        'against the live models with exact numbers; anything else is assessed '
        'against a built-in physics / engineering / FSAE knowledge base. '
        '<b>No AI.</b> Same claim always gives the same answer, and every verdict '
        'shows the reasoning so it can\u2019t be argued away in a meeting. Share '
        'the verdict in the channel instead of re-running the argument.</p>',
        unsafe_allow_html=True)

    try:
        _mb_disclaimer_banner()
    except Exception:
        pass

    _labels = [l for l, _ in _MB_DISCIPLINES]
    _c1, _c2 = st.columns([2, 5])
    _pick = _c1.selectbox("Discipline", _labels, index=0,
                          key="mb_discipline", label_visibility="collapsed")
    _disc = dict(_MB_DISCIPLINES).get(_pick, None)

    _input = _c2.text_input(
        "Your assumption",
        placeholder='e.g. "twice the load gives twice the grip" \u00b7 '
                    '"more downforce always means a faster lap" \u00b7 '
                    '"a stronger chassis is a stiffer chassis"',
        label_visibility="collapsed", key="mb_input_xdisc")
    _go = st.button("Check it \u2192", key="mb_btn_xdisc")

    _ctx = _mb_build_context()
    # Tell the general-knowledge fallback which discipline the user picked (if
    # any) so it can prioritise topics from that channel before the generic
    # responders. Harmless to the registered rules, which ignore this key.
    if isinstance(_ctx, dict):
        _ctx["_discipline"] = _disc

    if _go and _input.strip():
        _ax = _axn
        try:
            if _ax is not None:
                _ax.engage("mythbuster", "check")
            import time as _t
            _t0 = _t.perf_counter()
            _res = _mb.check(_input, _ctx)
            if _ax is not None:
                _ax.render("mythbuster", int((_t.perf_counter() - _t0) * 1000),
                           "check")
            st.session_state["mb_last_input"] = _input
            st.session_state["mb_last_result_dict"] = _res.as_dict()
            # Capture into the subsystem activity log so the Documentation report
            # for that discipline lists this busted assumption. Map the checker's
            # discipline id (from the picked channel or the matched rule) onto a
            # subsystem key; fall back to the result's own discipline.
            _rd = _res.as_dict()
            _res_disc = _disc or _rd.get("discipline") or ""
            _disc_to_sub = {"aerodynamics": "aerodynamics", "brakes": "brakes",
                            "cooling": "cooling", "electrics": "electrics",
                            "powertrain": "powertrain", "chassis": "chassis",
                            "suspension": "suspension"}
            _sub = _disc_to_sub.get(_res_disc)
            if _sub:
                _vl = {"myth": "MYTH (false)", "true": "TRUE",
                       "depends": "DEPENDS", "unknown": "no match"}.get(
                           _rd.get("verdict"), _rd.get("verdict", ""))
                record_activity(_sub, "myth",
                                f"\u201c{_input.strip()}\u201d \u2192 {_vl}")
            if _ax is not None:
                _ax.complete("mythbuster", "check",
                             payload={"verdict": _res.as_dict().get("verdict")})
        except Exception as _e:
            if _ax is not None:
                _ax.error("mythbuster", _e)
            st.warning(f"Couldn't check that: {_e}")
    elif _go:
        st.caption("Type an assumption first.")

    # Render last result (persisted across reruns via its dict form).
    _last_in = st.session_state.get("mb_last_input", "")
    _last = st.session_state.get("mb_last_result_dict")
    if _last:
        _mb_render_card(_last_in, _MBDictResult(_last))

    # Reference myths for the selected discipline, evaluated against live context.
    _ref_disc = _disc or None
    with st.expander("Reference \u2014 known myths"
                     + (f" for {_pick}" if _disc else " across all disciplines"),
                     expanded=False):
        try:
            _refs = _mb.reference_myths(_ref_disc, _ctx, limit=12)
        except Exception:
            _refs = []
        if not _refs:
            st.caption("No reference myths registered for that discipline yet.")
        for _r in _refs:
            _claim = getattr(_r.matched_rule, "reference_claim", None) or _last_in
            # use the rule's own example claim where available
            _ex = _r.user_values  # not the claim; fall through to explanation
            _mb_render_card(_mb_reference_claim_for(_mb, _r), _r, compact=True)

    # ---- Add a myth from the UI (no code, no SQL) ------------------------ #
    with st.expander("➕ Add a myth your channel argues about", expanded=False):
        st.caption("The lead who owns a discipline owns its rules — and adds them "
                   "right here. Type the claim in plain language; KinematiK turns "
                   "it into a rule the checker uses from now on. No code, no SQL.")
        try:
            from suspension import myth_bridge as _mb_br
            _author = _mb_br.author()
            _ents = _mb_br.existing_entities()
            _backend_label = {"supabase": "saved to Supabase (shared with the team)",
                              "local": "saved locally (this install)",
                              "memory": "in-memory only"}.get(_author.backend, "")
            _af1, _af2 = st.columns(2)
            _src = _af1.text_input("More of this…", key="myth_src",
                                   placeholder="tyre pressure")
            _tgt = _af2.text_input("…affects this", key="myth_tgt",
                                   placeholder="grip")
            _ef1, _ef2, _ef3 = st.columns(3)
            _eff = _ef1.selectbox("Effect", ["increases", "decreases", "depends",
                                             "none"], index=2, key="myth_eff")
            _verd = _ef2.selectbox("Verdict the checker returns",
                                   ["depends", "true", "myth"], key="myth_verd")
            _disc_opts = ["shared", "suspension", "aerodynamics", "powertrain",
                          "electrics", "brakes", "chassis", "cooling"]
            _mdisc = _ef3.selectbox("Discipline", _disc_opts, key="myth_disc")
            _expl = st.text_area(
                "Explanation the checker shows", key="myth_expl", height=90,
                placeholder="Why it's true / a myth / depends — the reasoning a "
                            "teammate should see, plus where to verify it "
                            "(lap sim, skidpad, FEA).")
            _who = st.text_input("Your name (recorded as the author)",
                                 key="myth_author",
                                 value=st.session_state.get("_ax_member", ""))
            if _backend_label:
                st.caption(f"This rule will be {_backend_label}.")
            if st.button("Add this myth rule", type="primary", key="myth_add_btn"):
                if not (_src.strip() and _tgt.strip() and _expl.strip()):
                    st.warning("Fill in both quantities and an explanation.")
                else:
                    _ax = _axn
                    _r = _author.add_myth(
                        source_phrase=_src, target_phrase=_tgt, effect=_eff,
                        verdict=_verd, explanation=_expl, discipline=_mdisc,
                        existing_entities=_ents, author=_who.strip())
                    if _r.get("ok"):
                        _mb_br.refresh_entity_engine()
                        if _ax is not None:
                            _ax.complete("mythbuster", "add_rule")
                        _newp = (f" Created {', '.join(_r['created_entities'])}."
                                 if _r.get("created_entities") else "")
                        st.success(
                            f"Added — “more {_src.strip()} → {_tgt.strip()}” is now "
                            f"checkable.{_newp} Try asking it above.")
                    else:
                        st.error(f"Couldn't save the rule: {_r.get('error')}")
        except Exception as _myth_e:
            st.caption(f"Authoring unavailable right now: {_myth_e}")

    # Always-on validation disclaimer: the myth-buster is the fast first pass,
    # not the final word. Name the real tools so it's unambiguous.
    _mb_validation_disclaimer()


def _mb_verdict_value(result):
    """Return the verdict as a plain string whether it's a str-enum or str."""
    v = getattr(result, "verdict", "unknown")
    return getattr(v, "value", v)


def _mb_render_card(claim_text, result, *, compact=False):
    """Render one verdict card, reusing the powertrain myth-buster styling."""
    import streamlit as st

    import re as _rem
    _v = _MB_VCFG.get(_mb_verdict_value(result), _MB_VCFG["unknown"])
    _disc = getattr(result, "discipline", "") or ""
    _prov = getattr(result, "provenance", "") or ""
    _hl = _rem.sub(
        r'(\b\d[\d\s,.]*(?:kW|rpm|km/h|N\u00b7m|V|A|\u00b0C|mm|kg|%|:\d)?)',
        lambda m: ('<span style="font-family:\'JetBrains Mono\',monospace;'
                   'font-weight:600;color:' + _v["accent"] + ';">'
                   + m.group() + '</span>'),
        getattr(result, "explanation", ""))
    _disc_chip = (
        f'<span style="font-family:\'JetBrains Mono\',monospace;font-size:.6rem;'
        f'font-weight:700;letter-spacing:.08em;text-transform:uppercase;'
        f'color:#8d99a6;margin-left:.4rem;">{_disc}</span>' if _disc else "")
    _prov_line = (
        f'<p style="margin:.4rem 0 0;font-size:.7rem;color:#7d8893;'
        f'font-family:\'JetBrains Mono\',monospace;">\u2514 {_prov}</p>'
        if _prov else "")
    _rad = "10px" if compact else "12px"
    st.markdown(
        f'<div style="background:{_v["bg"]};border:1px solid {_v["border"]};'
        f'border-left:3px solid {_v["accent"]};border-radius:{_rad};'
        f'padding:.85rem 1.1rem;margin:.4rem 0;">'
        f'<div style="display:flex;align-items:center;gap:.6rem;margin-bottom:.45rem;'
        f'flex-wrap:wrap;">'
        f'<span style="font-family:\'JetBrains Mono\',monospace;font-size:.68rem;'
        f'font-weight:700;letter-spacing:.1em;text-transform:uppercase;'
        f'background:{_v["badge_bg"]};color:{_v["accent"]};'
        f'border:1px solid {_v["border"]};border-radius:6px;'
        f'padding:.15rem .5rem;white-space:nowrap;flex:0 0 auto;">{_v["label"]}</span>'
        f'<span style="font-size:.85rem;font-style:italic;color:#8d99a6;">'
        f'\u201c{claim_text}\u201d</span>{_disc_chip}</div>'
        f'<p style="margin:0;font-size:.83rem;line-height:1.65;color:#c4cdd6;">{_hl}</p>'
        f'{_prov_line}'
        f'</div>',
        unsafe_allow_html=True)


def _mb_coerce_float(v):
    """Best-effort float from a ledger value that might be a number, a dict with
    a 'value' field, or a string like '42.0 mm'. Returns None if not numeric."""
    if v is None:
        return None
    if isinstance(v, (int, float)):
        return float(v)
    if isinstance(v, dict):
        return _mb_coerce_float(v.get("value", v.get("val")))
    import re as _re
    m = _re.search(r'-?\d[\d,]*\.?\d*', str(v))
    if m:
        try:
            return float(m.group(0).replace(",", ""))
        except ValueError:
            return None
    return None


def _mb_build_context():
    """Assemble the live context bundle the engine hands to whichever rule fires.

    Keyed by discipline so each rule gets the object it expects: the fitted tyre
    for suspension/tyre rules, the motor envelope for powertrain, vehicle params
    for balance. Everything is best-effort — a rule with no context degrades to a
    DEPENDS/UNKNOWN rather than crashing, by design.
    """
    import streamlit as st
    from suspension import tiremodel as tire_mod
    from suspension import VehicleParams

    ctx = {}
    # tyre (suspension rules)
    try:
        _tire = tire_mod.PacejkaLateral(
            coeffs=dict(st.session_state.get("tire_coeffs", {})),
            FNOMIN=float(st.session_state.get("tire_fnomin", 1100.0)))
        ctx["suspension"] = {"tire": _tire,
                             "veh": VehicleParams(**{
                                 k: v for k, v in st.session_state.get("vp", {}).items()
                                 if k in VehicleParams().__dict__})}
    except Exception:
        pass
    # powertrain envelope, if the powertrain tab has defined one this session
    try:
        from suspension.myth_rules.powertrain import PowertrainContext
        _env = st.session_state.get("pti_last_envelope")
        if _env is not None:
            ctx["powertrain"] = PowertrainContext(
                env=_env,
                gear_final_drive=float(st.session_state.get("_pti_final_drive", 3.5)))
    except Exception:
        pass
    # brakes: live throttle-return redundancy result, if the pedal-box view has
    # computed one this session. Lets the mythbuster refute "identical springs so
    # the backup is fine" against the ACTUAL per-spring numbers, not just theory.
    try:
        _rr = st.session_state.get("throttle_return_result")
        if _rr is not None:
            ctx["brakes"] = {"return_result": _rr}
    except Exception:
        pass
    return ctx


def _mb_validation_disclaimer(compact: bool=False):
    """The 'validate in the real tools' reminder for the Myth-Buster.

    Kept in one place so every myth-buster surface (the full view and the
    inline per-subsystem checks) carries the same honest reminder: this is a
    deterministic screening pass, the hour BEFORE you open the analysis
    packages — not a replacement for them.

    ``compact=True`` renders a tight one-line note meant to sit DIRECTLY under a
    verdict card (no divider, small margin) so the disclaimer travels with the
    outcome; ``compact=False`` is the fuller footer for the bottom of a view.
    """
    import streamlit as st

    if compact:
        st.markdown(
            '<p class="hint" style="font-size:.7rem;line-height:1.5;'
            'color:var(--dim);margin:6px 2px 2px;">'
            '⚠️ <b>Screening result — the hour before ANSYS, SolidWorks &amp; '
            'MATLAB.</b> Deterministic sanity check, not FEA/CFD or a full sim. '
            'Validate anything you\'ll design, cut, order or sign off in the real '
            'tools, and confirm rule limits against the current rulebook.</p>',
            unsafe_allow_html=True)
        return
    st.markdown(
        '<hr style="border:none;border-top:1px solid rgba(128,128,128,.18);'
        'margin:14px 0 8px;">', unsafe_allow_html=True)
    st.markdown(
        '<p class="hint" style="font-size:.72rem;line-height:1.55;'
        'color:var(--dim);margin:0;">'
        '⚠️ <b>This is the hour before ANSYS, SolidWorks and MATLAB — not a '
        'replacement for them.</b> The myth-buster is a fast, deterministic '
        'sanity check against declared numbers and encoded physics/FSAE rules: '
        'it catches bad assumptions early and settles arguments, but it does '
        'not run FEA, CFD or a full vehicle sim. Always validate anything you\'re '
        'about to design, cut, order or sign off in the real tools — '
        '<b>ANSYS / CFD</b> for structural &amp; thermal &amp; flow, '
        '<b>SolidWorks</b> for geometry, fit and mass properties, '
        '<b>MATLAB / Simulink</b> for lap-time and dynamics — and confirm rule '
        'limits against the current season\'s official rulebook.</p>',
        unsafe_allow_html=True)


def _mb_reference_claim_for(_mb, result):
    """Best-effort: recover the example claim text that produced a reference
    result, so the card shows the claim, not a blank."""
    rule = next((r for r in _mb.all_rules() if r.name == result.matched_rule), None)
    if rule is not None:
        ex = getattr(rule.check, "reference_claim", None)
        if ex:
            return ex
    return "(reference)"


class _MBDictResult:
    """Adapt a stored result-dict back to the attribute interface the card
    renderer expects (Streamlit reruns lose the live object)."""
    def __init__(self, d):
        self.verdict = d.get("verdict", "unknown")
        self.matched_rule = d.get("matched_rule", "")
        self.explanation = d.get("explanation", "")
        self.discipline = d.get("discipline", "")
        self.provenance = d.get("provenance", "")
        self.user_values = d.get("user_values", {})
