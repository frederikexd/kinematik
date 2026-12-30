# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""App panel: the rest of a run's battery temperature from its first part (suspension/cell_temp_log.py)."""
from __future__ import annotations


def render():
    """The 'cell temperature from your log' panel: a log in, the temperature after its first part out."""
    import streamlit as st

    from suspension import cell_temp_log as ctl

    with st.expander("🔋 Have a log with a cell temperature? Predict the rest of the run", expanded=False):
        st.caption("Give it the first part of a run and it predicts the temperature after that, for example the second driver "
                   "from the first. It needs no cell data, layout or airflow: it learns them from your log. The log stays in "
                   "this session.")
        up = st.file_uploader("Log (CSV): time in seconds, pack current in A, cell temperature in °C", type=["csv", "txt"],
                              key="ctl_file", help="Three columns in this order. The temperature may be empty in some lines.")
        c1, c2, c3 = st.columns(3)
        split = c1.number_input("Learn from the first (min)", 1.0, 600.0, 10.0, 1.0, key="ctl_split",
                                help=f"The cell must warm up by at least {ctl.MIN_RISE_C:g} °C in this part.")
        harder = c2.number_input("Current after that (% of the log)", 10.0, 200.0, 100.0, 5.0, key="ctl_harder",
                                 help="Above 100 for a harder second part.")
        knows = c3.checkbox("I know the air temperature", key="ctl_knows")
        air = c3.number_input("Air around the cells (°C)", -20.0, 60.0, 25.0, 1.0, key="ctl_air") if knows else None
        if up is None:
            return
        try:
            r = ctl.run(*ctl.read_log(up.getvalue().decode("utf-8", errors="replace")), 60.0 * split, air_c=air,
                        harder=harder / 100.0)
            text = ctl.report(r)
        except ValueError as e:
            st.error(f"Could not calculate it: {e}")
            return
        st.text(text)
        step = max(r["seconds"].size // 600, 1)
        st.line_chart({"Minutes": r["seconds"][::step] / 60.0, "Prediction": r["temp_c"][::step], "Lowest": r["low_c"][::step],
                       "Highest": r["high_c"][::step]}, x="Minutes", y=["Prediction", "Lowest", "Highest"],
                      y_label="Cell temperature (°C)")
        st.caption("In a blind test on a race car the prediction was 2.4 °C too low and the range held, so plan with the highest "
                   "line. It assumes the same airflow for the whole run. The temperature is the sensor's: the inside of the cell is "
                   "hotter. Do not use it as a safety limit.")
