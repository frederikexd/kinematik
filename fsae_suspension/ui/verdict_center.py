# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/verdict_center.py — one verdict per subsystem, in the Integration tab
# ============================================================================
"""The Verdict Center: pass, warning or fail for every subsystem, from what was calculated in this session."""
from __future__ import annotations


#  2.  The Verdict Center — Overview page + per-subsystem sub-tabs             #
def render(app):
    """Draw the view (each verdict carries its own unit)."""
    import streamlit as st
    from suspension.subsystem_names import _VC_EMOJI
    from suspension.subsystem_names import _VC_LABEL
    from suspension.subsystem_names import _VC_SUBSYS
    from ui import mythbuster as mythbuster_ui
    _vc_collect, _vc_disclaimer, render_myth_check = app.vc_collect, app.vc_disclaimer, app.render_myth_check

    st.markdown(
        '<p class="hint" style="margin:0 0 10px;">One place to see <b>how the car '
        'is doing</b>. Start on <b>Overview</b> for the whole-car picture, then '
        'step into any subsystem for the detail — each one tells you plainly '
        'what works, what to look at, and what needs attention. '
        'The <b>Sanity-check</b> page is the deterministic myth-buster.</p>',
        unsafe_allow_html=True)

    # Page picker — the "arrows to different pages" the request asked for.
    _pages = ["📋 Overview"] + [
        f"{_VC_EMOJI[k]} {_VC_LABEL[k]}" for k, _e, _l in _VC_SUBSYS
    ] + ["🔎 Sanity-check (myth-buster)"]
    _page = st.radio("Verdict page", _pages, horizontal=True,
                     label_visibility="collapsed", key="vc_page_nav")

    # ---- OVERVIEW --------------------------------------------------------- #
    if _page == "📋 Overview":
        _all = {k: _vc_collect(k) for k, _e, _l in _VC_SUBSYS}
        _counts = {"green": 0, "amber": 0, "red": 0, "empty": 0}
        for d in _all.values():
            _counts[d["verdict"]] += 1
        _worst = ("red" if _counts["red"] else
                  "amber" if _counts["amber"] else
                  "green" if _counts["green"] else "empty")
        _c = {"green": "#37e0d0", "amber": "#ffb02e",
              "red": "#ff5a52", "empty": "#9b8cff"}[_worst]
        _dot = {"green": "🟢", "amber": "🟡", "red": "🔴", "empty": "⚪"}[_worst]
        _msg = {"green": "Every declared subsystem is clear.",
                "amber": "Some subsystems need a closer look.",
                "red": "At least one subsystem needs attention.",
                "empty": "Declare some subsystem numbers to light this up."}[_worst]
        st.markdown(
            f'<div class="card" style="border-left:4px solid {_c};display:flex;'
            f'align-items:center;gap:1rem;margin:.2rem 0 .8rem;">'
            f'<div style="font-size:1.6rem;line-height:1">{_dot}</div>'
            f'<div style="flex:1"><div style="font-family:\'JetBrains Mono\';'
            f'font-size:.7rem;letter-spacing:.14em;text-transform:uppercase;'
            f'color:var(--dim)">Whole-car verdict</div>'
            f'<div style="font-weight:600;font-size:1.05rem;color:{_c}">{_msg}'
            f'</div></div>'
            f'<div style="text-align:right;font-family:\'JetBrains Mono\'">'
            f'<div style="font-size:.8rem;color:#37e0d0">🟢 {_counts["green"]} clear</div>'
            f'<div style="font-size:.8rem;color:#ffb02e">🟡 {_counts["amber"]} watch</div>'
            f'<div style="font-size:.8rem;color:#ff5a52">🔴 {_counts["red"]} attention</div>'
            f'</div></div>', unsafe_allow_html=True)

        with st.expander("⚙️ Per-subsystem", expanded=False):
          st.caption("Tap a subsystem's page above for the detail. Worst-first.")
          _rank = {"red": 0, "amber": 1, "green": 2, "empty": 3}
          _ordered = sorted(_VC_SUBSYS, key=lambda t: _rank[_all[t[0]]["verdict"]])
          _cols = st.columns(2)
          for _i, (k, _e, _l) in enumerate(_ordered):
              d = _all[k]
              _dot2 = {"green": "🟢", "amber": "🟡", "red": "🔴",
                       "empty": "⚪"}[d["verdict"]]
              _cc = {"green": "#37e0d0", "amber": "#ffb02e",
                     "red": "#ff5a52", "empty": "#9b8cff"}[d["verdict"]]
              _headline = (d["attention"][0] if d["attention"] else
                           d["closer"][0] if d["closer"] else
                           d["works"][0] if d["works"] else
                           "Nothing declared yet.")
              with _cols[_i % 2]:
                  st.markdown(
                      f'<div style="border:1px solid {_cc}44;border-left:4px solid {_cc};'
                      f'border-radius:8px;padding:10px 12px;margin:0 0 10px;'
                      f'background:{_cc}0d;min-height:88px;">'
                      f'<div style="font-weight:600;font-size:.92rem;">'
                      f'{_e} {_l} &nbsp;{_dot2}</div>'
                      f'<div style="font-size:.75rem;color:var(--dim);margin-top:2px;">'
                      f'✅ {len(d["works"])} · 🔎 {len(d["closer"])} · '
                      f'🛑 {len(d["attention"])}</div>'
                      f'<div style="font-size:.8rem;margin-top:6px;'
                      f'line-height:1.4;">{_headline}</div>'
                      f'</div>', unsafe_allow_html=True)
          _vc_disclaimer("this overview")
          return

    # ---- SANITY-CHECK (full myth-buster, unchanged engine) ---------------- #
    if _page.startswith("🔎"):
        mythbuster_ui.render(app)
        # render_mythbuster() already ends with the tool-validation disclaimer
        # (validate in ANSYS / SolidWorks / MATLAB), so no second footer here.
        return

    # ---- a single subsystem page ------------------------------------------ #
    for k, _e, _l in _VC_SUBSYS:
        if _page == f"{_e} {_l}":
            render_subsystem_verdict_card(app, k)
            # inline sanity-check scoped to this subsystem. render_myth_check
            # carries its own tool-validation disclaimer (validate in ANSYS /
            # SolidWorks / MATLAB) once a check runs.
            with st.expander("⚙️ Sanity-check an assumption here", expanded=False):
              try:
                  render_myth_check(k, key_prefix=f"vc_{k}")
              except Exception:
                  pass
            # footer for the subsystem verdict card as a whole.
            _vc_disclaimer(f"the {_l.lower()} verdict")
            return


def _vc_box(title, emoji, items, accent, empty_msg):
    """Render one of the three coloured boxes inside a subsystem card."""
    import streamlit as st

    _inner = ""
    if items:
        _lis = "".join(
            f'<li style="margin:0 0 4px;line-height:1.45;">{i}</li>'
            for i in items)
        _inner = (f'<ul style="margin:6px 0 0;padding-left:1.1rem;'
                  f'font-size:.85rem;color:var(--text,#d8d8e0);">{_lis}</ul>')
    else:
        _inner = (f'<p style="margin:6px 0 0;font-size:.8rem;color:var(--dim);'
                  f'font-style:italic;">{empty_msg}</p>')
    st.markdown(
        f'<div style="border:1px solid {accent}44;border-left:4px solid {accent};'
        f'border-radius:8px;padding:10px 12px;margin:0 0 10px;'
        f'background:{accent}0d;">'
        f'<div style="font-family:\'JetBrains Mono\',monospace;font-size:.7rem;'
        f'letter-spacing:.1em;text-transform:uppercase;color:{accent};'
        f'font-weight:600;">{emoji} {title}'
        f'<span style="color:var(--dim);font-weight:400;"> · {len(items)}</span>'
        f'</div>{_inner}</div>', unsafe_allow_html=True)


def render_subsystem_verdict_card(app, subsys_key):
    """One subsystem's full three-box verdict: works / closer look / attention."""
    import streamlit as st
    from suspension.subsystem_names import _VC_EMOJI
    from suspension.subsystem_names import _VC_LABEL
    _vc_collect = app.vc_collect

    data = _vc_collect(subsys_key)
    _emoji = _VC_EMOJI.get(subsys_key, "•")
    _name = _VC_LABEL.get(subsys_key, subsys_key.title())
    _dot = {"green": "🟢", "amber": "🟡", "red": "🔴", "empty": "⚪"}[data["verdict"]]
    _head = {"green": "Looks clear on what's declared",
             "amber": "Usable, but some things need a closer look",
             "red": "Needs attention before you commit",
             "empty": "Nothing to check yet — declare this subsystem's numbers"
             }[data["verdict"]]
    st.markdown(
        f"#### {_emoji} {_name} &nbsp; {_dot}")
    st.caption(_head)

    _vc_box("This works", "✅", data["works"], "#37e0d0",
            "No confirmed-good items yet.")
    _vc_box("Take a closer look", "🔎", data["closer"], "#ffb02e",
            "Nothing flagged as soft right now.")
    _vc_box("Pay attention to this", "🛑", data["attention"], "#ff5a52",
            "No hard problems detected. ✔")
