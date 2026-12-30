# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/fan_gap.py — how much room to leave between the exhaust channel and the fans
# ============================================================================
"""In the battery cooling panel: sweep the gap between the exhaust channel and the fans, and download it as a PDF. The
numbers come from suspension/fan_gap.py; the conclusion is the user's own."""
from __future__ import annotations

DONE = "pcm_gap_done"


def figure(points, open_points=None):
    """Plotly figure of the airflow (cfm) and the hottest cell (°C) against the gap (mm), tops closed off and open."""
    from plotly.subplots import make_subplots
    fig = make_subplots(rows=1, cols=2, subplot_titles=("Air between the cells (cfm)", "Hottest cell (°C)"))
    for k, value in enumerate(("cfm", "hottest_c")):
        for name, colour, some in (("Tops of the cells closed off", "#338ced", points), ("Tops open", "#e76624", open_points)):
            if some:
                fig.add_scatter(x=[p.gap_mm for p in some], y=[getattr(p, value) for p in some], name=name, legendgroup=name,
                                showlegend=k == 0, line=dict(color=colour, width=2.5), row=1, col=k + 1)
    fig.update_xaxes(title_text="Gap (mm)", rangemode="tozero")
    fig.update_yaxes(rangemode="tozero", row=1, col=1)
    fig.update_layout(title="Air and hottest cell for each gap", height=400, legend=dict(orientation="h", y=-0.25))
    return fig


def render(run=None) -> None:
    """Draw the sweep for `run`, the `PackRun` on screen (None: nothing to sweep yet)."""
    import datetime

    import streamlit as st

    from suspension import fan_gap as fg
    from suspension.provenance import graded
    done = st.session_state.get(DONE)
    with st.expander("📏 How big should the gap to the fans be?", expanded=done is not None):
        st.caption("For fans above a long exhaust channel. It uses the cells, fans and "
                   "load above, and works out the opening itself, so the smallest opening above is not used here.")
        a, b, c = st.columns(4), st.columns(4), st.columns([1, 3], vertical_alignment="bottom")
        gap = fg.FanGap(
            channel_width_mm=a[0].number_input("Channel width (mm)", 1.0, 500.0, 20.0, key="pcm_gap_w"),
            channel_length_mm=a[1].number_input("Channel length (mm)", 10.0, 3000.0, 400.0, key="pcm_gap_l"),
            fan_mm=a[2].number_input("Fan size (mm)", 20.0, 400.0, 92.0, key="pcm_gap_fan"),
            inlet_cm2=a[3].number_input("Inlet holes together (cm², 0 = left out)", 0.0, 5000.0, 0.0, key="pcm_gap_in"),
            open_sides=int(b[1].number_input("Open sides per fan", 1, 4, 2, key="pcm_gap_sides",
                                             help="From how many sides the air can reach each fan through the gap. 2 for a raised "
                                                  "strip over the channel, 4 when the whole lid goes up.")),
            wall_length_mm=b[2].number_input("Wall that gets taller (mm, 0 = no weight)", 0.0, 20000.0, 0.0, key="pcm_gap_wl",
                                             help="Its whole length around: the lid's edge, or the raised strip's."),
            layers=int(c[0].number_input("Layers of cells on top of each other", 1, 10, 1, key="pcm_gap_layers")),
            wall_mm=b[3].number_input("Wall thickness (mm)", 0.1, 20.0, 2.3, key="pcm_gap_wt", help="Aluminium, 2700 kg/m³."))
        most = b[0].number_input("Largest gap (mm)", 1.0, 300.0, 40.0, key="pcm_gap_max")
        tops = c[1].checkbox("Also with the tops of the cells open", key="pcm_gap_tops",
                             help="When the whole lid goes up, air can go over the cells instead of between them.")
        if st.button("Run the sweep", key="pcm_gap_run", type="primary", disabled=run is None):
            with st.spinner("Running ten gaps…"):
                st.session_state[DONE] = done = (
                    run, gap, fg.sweep(run, gap, float(most)), fg.sweep(run, gap, float(most), True) if tops else None)
        if done is None:
            return
        if (run, gap) != done[:2]:
            st.caption("⚠ Something above changed since this sweep. Run it again.")
        points, open_points = done[2:]
        st.plotly_chart(figure(points, open_points), width="stretch", key="pcm_gap_chart")
        st.markdown("**" + graded(fg.enough_mm(points), "estimate", "mm", digits=2, limited_by="areas, not CFD")
                    + "** gives 90 % of the airflow that the largest gap adds" + (" with the tops closed off." if open_points else "."))
        st.dataframe([{"Gap (mm)": p.gap_mm, "Air between the cells": graded(p.cfm, "estimate", "cfm", digits=3),
                       "Hottest cell": graded(p.hottest_c, "estimate", "°C", digits=3),
                       **({"Hottest cell, tops open": graded(o.hottest_c, "estimate", "°C", digits=3)} if open_points else {}),
                       "Extra wall (g)": round(p.wall_g)}
                      for p, o in zip(points, open_points or points, strict=True)], hide_index=True, width="stretch")
        w = st.columns(2)
        words = {"made_for": w[0].text_input("Made for", key="pcm_gap_for"), "made_by": w[1].text_input("Made by", key="pcm_gap_by"),
                 "assumed": st.text_input("What did you assume?", key="pcm_gap_assumed"),
                 "conclusion": st.text_area("Your own conclusion", key="pcm_gap_words", height=100)}
        if st.button("Make the gap PDF", key="pcm_gap_make"):
            today = datetime.date.today()
            st.download_button("⬇ Download the gap report", fg.report_pdf(*done, date=f"{today.day} {today:%B %Y}", **words),
                               file_name="Fan_gap_report.pdf", mime="application/pdf", key="pcm_gap_get")
