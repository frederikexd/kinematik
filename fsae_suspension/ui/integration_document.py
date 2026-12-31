# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/integration_document.py — the one combined document, in the Integration tab
# ============================================================================
"""The Integration Document: every tool's numbers that were committed, in one PDF."""
from __future__ import annotations


def render(app, *, key_prefix='integration_doc'):
    """Draw the view (every row carries its own unit)."""
    import streamlit as st
    from suspension import project as project_mod
    from suspension.subsystem_names import _VC_LABEL
    _doc_ledger = app.doc_ledger
    _load_doc_ledger_from_store = app.load_doc_ledger_from_store
    _report_slug = app.report_slug
    _vc_disclaimer = app.vc_disclaimer
    collect_report_figures = app.collect_report_figures

    try:
        _load_doc_ledger_from_store()
        _led = _doc_ledger()
        _n = len(_led)
        st.markdown("###### 📚 Integration Document")
        st.caption("Every feature committed to the Integration Ledger, "
                   "assembled into one comprehensive document grouped by "
                   "subsystem. Each feature's documentation panel is where "
                   "things get committed here.")
        if not _led:
            st.info("Nothing committed yet. In any feature, open **Document "
                    "this feature** and choose **Commit to the Integration "
                    "Ledger**.")
            return
        # a compact manifest of what's in the document
        _by_sub = {}
        for _feat, _entry in _led.items():
            _by_sub.setdefault(_entry.get("subsystem", "integration"),
                               []).append(_entry.get("label", _feat))
        _manifest = "  ·  ".join(
            f"**{_VC_LABEL.get(_s, _s.title())}**: {', '.join(_labs)}"
            for _s, _labs in _by_sub.items())
        st.markdown(_manifest)

        _md = build_integration_document(app)
        with st.expander("Preview the full Integration Document",
                         expanded=False):
            st.markdown(_md)

        _cols = st.columns([2, 3])
        _pdf_ok = False
        try:
            import tempfile as _tf, os as _os
            _pp = _os.path.join(_tf.gettempdir(),
                                f"{_report_slug()}_integration_document.pdf")
            # No feature filter: the Integration Document spans every committed
            # feature, so it resolves figures from the whole session.
            with st.spinner("Rendering charts into the PDF…"):
                project_mod.render_pdf(_md, _pp,
                                       figures=collect_report_figures())
            with open(_pp, "rb") as _pf:
                _pdf_bytes = _pf.read()
            _pdf_ok = True
        except Exception as _pe:
            _cols[0].warning(f"PDF unavailable: {_pe}")
        if _pdf_ok:
            _cols[0].download_button(
                "⬇ Integration Document (.pdf)", _pdf_bytes,
                file_name=f"{_report_slug()}_integration_document.pdf",
                mime="application/pdf", width="stretch",
                key=f"{key_prefix}_pdf")
            _cols[1].download_button(
                "⬇ Integration Document (.md)", _md.encode("utf-8"),
                file_name=f"{_report_slug()}_integration_document.md",
                mime="text/markdown", width="stretch",
                key=f"{key_prefix}_md")
        _vc_disclaimer("the Integration Document")
    except Exception as _pe2:
        try:
            st.caption(f"(Integration Document unavailable: "
                       f"{type(_pe2).__name__})")
        except Exception:
            pass


def build_integration_document(app):
    """Assemble THE one comprehensive document from every committed feature,
    grouped by subsystem. This is the cross-team deliverable that grows as
    each feature is committed — one Markdown string, ready for render_pdf."""
    from suspension.subsystem_names import _VC_LABEL
    from suspension.subsystem_names import _VC_SUBSYS
    _doc_ledger = app.doc_ledger
    _load_doc_ledger_from_store = app.load_doc_ledger_from_store
    _report_title = app.report_title

    import datetime as _dt
    _load_doc_ledger_from_store()
    _led = _doc_ledger()
    L = [_report_title("Integration Document"),
         f"_Comprehensive cross-subsystem record · generated "
         f"{_dt.datetime.now():%Y-%m-%d %H:%M} from KinematiK._", ""]
    if not _led:
        L.append("_Nothing committed to the Integration Ledger yet. In any "
                 "feature's documentation panel, choose **Commit to the "
                 "Integration Ledger** and it will appear here alongside every "
                 "other subsystem._")
        return "\n".join(L)

    # group committed features by subsystem, in the canonical _VC_SUBSYS order
    _by_sub = {}
    for _feat, _entry in _led.items():
        _by_sub.setdefault(_entry.get("subsystem", "integration"),
                           []).append((_feat, _entry))
    _order = [k for k, _e, _lab in _VC_SUBSYS] + ["integration", "cost"]
    _seen_sub = set()

    # contents line
    _n_feats = len(_led)
    _n_subs = len({e.get("subsystem", "integration") for e in _led.values()})
    L.append(f"_Contains {_n_feats} committed feature"
             f"{'s' if _n_feats != 1 else ''} across {_n_subs} subsystem"
             f"{'s' if _n_subs != 1 else ''}._")
    L.append("")

    def _emit_subsystem(_sub):
        _entries = _by_sub.get(_sub)
        if not _entries:
            return
        _subname = _VC_LABEL.get(_sub, _sub.replace("-", " ").title())
        L.append(f"# {_subname}")
        for _feat, _entry in _entries:
            L.append(f"## {_entry.get('label', _feat)}")
            _co = _entry.get("committed_on")
            if _co:
                L.append(f"_Committed {_co}._")
            L.append("")
            # inline the feature's own report, demoting its headings one level
            # so it nests cleanly (## calc-groups become ### under the feature)
            for _line in (_entry.get("md", "") or "").splitlines():
                if _line.startswith("# ") or _line.startswith("## "):
                    # drop the feature report's own H1 title/subtitle lines;
                    # demote its section H2s to H3s
                    if _line.startswith("## "):
                        L.append("#" + _line)  # ## -> ###
                    # (skip the H1 title line entirely; we already printed it)
                elif _line.startswith("_Generated ") or _line.startswith(
                        "_No calculations"):
                    continue
                else:
                    L.append(_line)
            L.append("")

    for _sub in _order:
        if _sub in _seen_sub:
            continue
        _seen_sub.add(_sub)
        _emit_subsystem(_sub)
    # any subsystem not in the canonical order (safety net)
    for _sub in _by_sub:
        if _sub not in _seen_sub:
            _emit_subsystem(_sub)

    return "\n".join(L)
