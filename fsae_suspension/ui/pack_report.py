# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/pack_report.py — save the battery layouts you try and download them as a report
# ============================================================================
"""In the battery cooling panel: save the layout on screen under a name, try another one, and download them side by side
as a PDF. The numbers come from suspension/pack_report.py; the conclusion is the user's own."""
from __future__ import annotations

from dataclasses import replace

RUNS = "pcm_report_runs"
MOST = 6                                 # layouts the report's table has room for


def render(run=None) -> None:
    """Draw the report part for `run`, the `PackRun` on screen (None: nothing to save yet)."""
    import datetime

    import streamlit as st

    from suspension import pack_report as pr
    from suspension.provenance import graded
    runs = st.session_state.setdefault(RUNS, [])
    with st.expander(f"📄 Make a report of these layouts ({len(runs)} saved)", expanded=bool(runs)):
        st.caption("Save the layout above, change something, and save that one too. The report puts them side by side.")
        c = st.columns([3, 1, 1], vertical_alignment="bottom")
        name = c[0].text_input("Name for the layout above", f"Layout {len(runs) + 1}", max_chars=40,
                               key=f"pcm_rep_name_{len(runs)}")
        if c[1].button("Save it", key="pcm_rep_add", disabled=run is None or len(runs) >= MOST, width="stretch"):
            st.session_state[RUNS] = [*runs, replace(run, name=name.strip() or f"Layout {len(runs) + 1}")]
            st.rerun()
        if c[2].button("Remove last", key="pcm_rep_pop", disabled=not runs, width="stretch"):
            st.session_state[RUNS] = runs[:-1]
            st.rerun()
        if len(runs) >= MOST:
            st.caption(f"{MOST} is the most that fits on the page.")
        if not runs:
            return
        for r in runs:
            st.markdown(f"- **{r.name}**: between the cells " + graded(round(r.airflow().cfm), "estimate", "cfm", digits=3)
                        + ", hottest cell " + graded(r.hottest_c, "estimate", "°C", digits=3))
        w = st.columns(2)
        words = {"made_for": w[0].text_input("For", key="pcm_rep_for"), "made_by": w[1].text_input("By", key="pcm_rep_by"),
                 "assumed": st.text_input("Which values did you assume?", key="pcm_rep_assumed",
                                          help="Say it here, so the reader knows what to replace with their own values."),
                 "conclusion": st.text_area("Your conclusion", key="pcm_rep_words", height=100,
                                            help="KinematiK doesn't write this for you. Leave it empty to leave it out.")}
        if st.button("Make the PDF", key="pcm_rep_make", type="primary"):
            today = datetime.date.today()
            st.download_button("⬇ Download the report", pr.report_pdf(runs, date=f"{today.day} {today:%B %Y}", **words),
                               file_name="Battery_airflow_report.pdf", mime="application/pdf", key="pcm_rep_get")
