# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""App panel: the rest of a run's battery or motor temperature from its first part (suspension/cell_temp_log.py)."""
from __future__ import annotations


def share(text: str):
    """The result of a team's own check, ready to copy (suspension/self_check.py). Nothing is sent from here."""
    import streamlit as st

    from suspension.self_check import ISSUES

    st.markdown("**Want to help? Share how close it was, also if it was off.** This text has no temperatures, currents, flows or sizes in it:")
    st.code(text, language=None)
    st.caption(f"Nothing is sent by itself. Copy it, check it with your team, and post it as [an issue on GitHub]({ISSUES}), which is "
               "public, or send it to Frederik Thio on LinkedIn.")


def render(key: str = "ctl", motor_first: bool = False):
    """The 'temperature from your log' panel: a log in, the temperature after its first part out. It is in two tabs, so `key` keeps
    their inputs apart."""
    import streamlit as st

    from suspension import cell_temp_log as ctl

    with st.expander("🌡️ Have a log with a battery or motor temperature? Predict the rest of the run", expanded=False):
        st.caption("Give it the first part of a run and it predicts the temperature after that, for example the second driver "
                   "from the first. It needs no cell, motor or cooling data: it learns that from your log. The log stays in "
                   "this session.")
        motor = st.radio("Temperature of", ("Battery cell", "Motor"), index=int(motor_first), key=f"{key}_what", horizontal=True,
                         help="For a motor, use the motor's own (phase) current, or its torque, not the battery current. Only "
                              "the shape matters, so the unit does not.") == "Motor"
        up = st.file_uploader("Log (CSV): time in seconds, " + ("motor current or torque, motor" if motor else "pack current in A, cell")
                              + " temperature in °C", type=["csv", "txt"],
                              key=f"{key}_file", help="Three columns in this order. The temperature may be empty in some lines.")
        c1, c2, c3 = st.columns(3)
        split = c1.number_input("Learn from the first (min)", 1.0, 600.0, 10.0, 1.0, key=f"{key}_split",
                                help=f"It must warm up by at least {ctl.MIN_RISE_C:g} °C in this part.")
        harder = c2.number_input("Current after that (% of the log)", 10.0, 200.0, 100.0, 5.0, key=f"{key}_harder",
                                 help="Above 100 for a harder second part.")
        knows = c3.checkbox("I know the air or coolant temperature", key=f"{key}_knows")
        air = c3.number_input("Air or coolant (°C)", -20.0, 60.0, 25.0, 1.0, key=f"{key}_air") if knows else None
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
        shared = ctl.check_share(r, "motor" if motor else "battery cell")
        if shared:
            share(shared)
        step = max(r["seconds"].size // 600, 1)
        st.line_chart({"Minutes": r["seconds"][::step] / 60.0, "Prediction": r["temp_c"][::step], "Lowest": r["low_c"][::step],
                       "Highest": r["high_c"][::step]}, x="Minutes", y=["Prediction", "Lowest", "Highest"],
                      y_label="Temperature (°C)")
        st.caption(("In a blind test on a race car the motor prediction was 1.5 °C too high. " if motor else
                    "In a blind test on a race car the prediction was 2.4 °C too low and the range held. ")
                   + "Plan with the highest line. It assumes the same cooling for the whole run. The temperature is the "
                   "sensor's: the inside of the cell or motor is hotter. Do not use it as a safety limit.")
