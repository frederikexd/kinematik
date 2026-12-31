# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/brake_report.py — what the brake views hand to the Documentation tab
# ============================================================================
"""Brakes view: collects the numbers the other brake views stored and hands them to the Documentation tab."""
from __future__ import annotations


def render(app):
    """Build the report sections from the stored results (each section carries its own units) and publish them."""
    import streamlit as st
    from suspension import units as units_mod
    publish_doc_sections = app.publish_doc_sections

    st.markdown(
        '<p class="hint">The full <b>brakes documentation &amp; verdict</b> — report '
        'builder, PDF export and Handover logging — now lives in the '
        '<b>📄 Documentation</b> tab (pick <i>Brakes</i> there). This keeps every '
        'subsystem\'s docs in one place. Everything you\'ve worked out here — bias, '
        'hydraulics, pedal box, throttle return — is carried over automatically, '
        'so you only tweak wording before downloading.</p>',
        unsafe_allow_html=True)

    # brakes-specific result sections that don't live in the ledger
    _bx = []
    _bias = st.session_state.get("brake_front_bias_pct")
    _rotor = st.session_state.get("brake_rotor_dia_mm")
    if _bias is not None or _rotor is not None:
        _l = []
        if _bias is not None:
            _l.append(f"- Front brake bias: **{_bias:.0f}%**")
        if _rotor is not None:
            _l.append(f"- Rotor diameter: **{_rotor:.0f} mm**")
        _bx.append(("Bias & lock-up", _l))
    _pratio = st.session_state.get("brake_pedal_ratio")
    _dforce = st.session_state.get("brake_driver_pedal_force")
    if _pratio is not None or _dforce is not None:
        _l = []
        if _pratio is not None:
            _l.append(f"- Pedal ratio: **{_pratio:.2f}**")
        if _dforce is not None:
            _l.append(f"- Driver pedal force: **{_dforce:.0f} N**")
        _bx.append(("Hydraulics & pedal", _l))
    if st.session_state.get("pedal_w") is not None:
        try:
            from suspension import throttle_return as _trd
            _pres_doc = _trd.check_brake_pedal_2000N(
                width_mm=st.session_state.get("pedal_w", 35.0),
                thickness_mm=st.session_state.get("pedal_t", 8.0),
                lever_arm_mm=st.session_state.get("pedal_lever", 90.0),
                material=st.session_state.get("pedal_mat", "Aluminium 7075-T6"),
                load_N=2000.0
                if st.session_state.get("pedal_load_pin2000", False)
                else st.session_state.get("pedal_load", 2000.0))
            _l = [f"- Verdict: **{_pres_doc.verdict}** (min FoS "
                  f"{_pres_doc.min_fos:.2f} vs {_pres_doc.fos_target:.2f}, "
                  f"governing {_pres_doc.governing_mode})",
                  f"- Material {st.session_state.get('pedal_mat','?')}, "
                  f"{st.session_state.get('pedal_w',0):.0f}×"
                  f"{st.session_state.get('pedal_t',0):.0f} mm, lever "
                  f"{st.session_state.get('pedal_lever',0):.0f} mm"]
            if _pres_doc.screening_only:
                _l.append("- _Screening only — a PASS earns the SolidWorks/Ansys "
                          "run, it does not replace it._")
            _bx.append(("Brake pedal — 2000 N rule", _l))
        except Exception as _pd_e:
            # A safety-rule verdict that silently vanishes from the handover
            # reads as "not applicable" — say it failed to compute instead.
            _bx.append(("Brake pedal — 2000 N rule",
                        [f"- ⚠ Verdict could not be computed for this "
                         f"document ({type(_pd_e).__name__}). Re-run the "
                         f"pedal check in the Brakes tab before relying on "
                         f"this handover."]))
    _rr_doc = st.session_state.get("throttle_return_result")
    if _rr_doc is not None:
        _l = [f"- Verdict: **{getattr(_rr_doc,'verdict','?')}** (worst "
              f"single-failure case {getattr(_rr_doc,'worst_case','?')}, margin "
              f"{getattr(_rr_doc,'worst_margin',float('nan')):.2f})"]
        for _c in getattr(_rr_doc, "cases", []):
            _l.append(f"  - {_c.label}: net closed {_c.net_closed_Nm:.2f} N·m, "
                      f"net open {_c.net_open_Nm:.2f} N·m — "
                      f"{'closes' if _c.closes else 'HANGS OPEN'}")
        _bx.append(("Throttle return springs — single-fault redundancy", _l))

    # --- Packaging & travel -------------------------------------------
    # These come from the Packaging & travel view via session_state, the
    # same way bias/pedal-ratio do above. Written through usentence so an
    # imperial user gets an imperial report, not millimetres.
    _uSd = units_mod.usentence
    _pk = st.session_state.get("pbx_doc_stack")
    if _pk:
        _l = [_uSd(f"- Installed length **{_pk['installed_mm']:.1f} mm** vs "
                   f"**{_pk['available_mm']:.1f} mm** available — "
                   f"**{_pk['verdict']}**")]
        if _pk.get("deficit_mm", 0) > 0:
            _l.append(_uSd(f"- Deficit to find: **{_pk['deficit_mm']:.1f} mm**"))
        _l.append(f"- Line exit modelled as _{_pk.get('outlet','?')}_, "
                  f"cylinder body from _{_pk.get('mc_family','?')}_")
        for _nm, _mm in (_pk.get("segments") or [])[:4]:
            _l.append(_uSd(f"  - {_nm}: {_mm:.1f} mm"))
        if _pk.get("is_estimate"):
            _l.append("- _Segment lengths include catalogue placeholders — "
                      "measure the real cylinders before ordering._")
        _bx.append(("Pedal box — longitudinal packaging", _l))

    _pl = st.session_state.get("pbx_doc_plan")
    if _pl:
        _l = [_uSd(f"- Recovered **{_pl['total_gain_mm']:.1f} mm** of the "
                   f"**{_pl['deficit_mm']:.1f} mm** needed — "
                   + ("**solved**" if _pl.get("solved")
                      else f"**{_pl['remaining_mm']:.1f} mm still to find**")),
              f"- Appetite for change: _{_pl.get('appetite','?')}_"]
        for _nm, _g, _c in (_pl.get("chosen") or []):
            _l.append(_uSd(f"  - {_g:+.1f} mm — {_nm} ({_c})"))
        if not _pl.get("solved"):
            _l.append("- _Not an adjustment problem: needs a shorter cylinder "
                      "family, a floor-mounted pedal, or a bulkhead move._")
        _bx.append(("Pedal box — shortening plan", _l))

    _bb = st.session_state.get("pbx_doc_bias")
    if _bb:
        _l = [f"- Reachable front bias: "
              f"**{_bb['bias_min']*100:.1f}% – {_bb['bias_max']*100:.1f}%** "
              f"(centred bar {_bb['bias_at_centre']*100:.1f}%)",
              f"- Target **{_bb['target']*100:.0f}%** front — "
              + (_uSd(f"reachable at **{_bb['offset_mm']:+.2f} mm** bar offset")
                 if _bb.get("reachable")
                 else "**NOT reachable** with these bores; change a bore"),
              _uSd(f"- Bores: front **{_bb['bore_f']:.2f} mm**, rear "
                   f"**{_bb['bore_r']:.2f} mm**, bar span "
                   f"{_bb['bar_len_mm']:.1f} mm"),
              f"- Adjuster sensitivity: **{_bb['per_turn']*100:.2f}% bias "
              f"per turn**",
              _uSd(f"- Line pressure {_bb['press_f']:.0f} bar front / "
                   f"{_bb['press_r']:.0f} bar rear; axle torque "
                   f"{_bb['torque_f']:.0f} N·m / {_bb['torque_r']:.0f} N·m")]
        _bx.append(("Balance bar — bias authority", _l))

    _tv = st.session_state.get("pbx_doc_travel")
    if _tv:
        _l = [_uSd(f"- Pedal travel **{_tv['travel_mm']:.1f} mm** at the pad of "
                   f"**{_tv['available_mm']:.1f} mm** available — "
                   f"**{_tv['verdict']}**"),
              _uSd(f"- Fluid demand {_tv['total_cc']:.3f} cc → "
                   f"{_tv['stroke_mm']:.1f} mm of cylinder stroke "
                   f"({_tv['utilisation']*100:.0f}% of the "
                   f"{_tv['stroke_limit_mm']:.1f} mm limit)"),
              _uSd(f"- Lines: {_tv.get('hose','?')}, {_tv['hose_m']:.2f} m per "
                   f"corner + {_tv['hardline_m']:.2f} m hardline at "
                   f"{_tv['pressure_bar']:.0f} bar")]
        for _nm, _cc in (_tv.get("items") or [])[:3]:
            _l.append(_uSd(f"  - {_nm}: {_cc:.3f} cc"))
        _l.append("- _Calibrated: " + _tv.get("fitted_to", "") + "_"
                  if _tv.get("calibrated") else
                  "- _Representative compliance parameters — calibrate against "
                  "one bench measurement before quoting an absolute travel._")
        _bx.append(("Pedal travel budget", _l))

    # Documentation now lives in the central DOCUMENTATION tab. Publish the
    # brakes-specific report sections there so they're not lost.
    #
    # If nothing has been computed yet, say WHY and where to go. Publishing a
    # silent empty list is what makes the Documentation tab read "nothing is
    # captured" with no hint that the fix is simply to open the other views
    # first -- every section above is built from numbers that only exist once
    # its view has run.
    if not _bx:
        _bx.append((
            "Nothing captured yet",
            ["- No brakes numbers have been computed in this session yet.",
             "- Each section of this report is built from a view's live "
             "results, so open the ones you need and they appear here:",
             "  - **Bias & lock-up** — front bias, rotor diameter",
             "  - **Hydraulic sizing** — pedal ratio, driver pedal force",
             "  - **Pedal box & throttle** — 2000 N pedal check, return springs",
             "  - **Packaging & travel** — stack-up, shortening plan, "
             "balance-bar authority, pedal-travel budget",
             "- Then come back here; nothing else is needed."]))
    publish_doc_sections("brakes", _bx)
