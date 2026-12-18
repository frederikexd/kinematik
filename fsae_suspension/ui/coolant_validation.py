# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""App panel: score a logged cooling run against KinematiK's coolant temperature (suspension/coolant_validation.py)."""
from __future__ import annotations

import json

from suspension import private_mode

TEMPLATE = {
    "loop": {"thermal_mass_j_k": 6000.0, "ua_ref_w_per_k": 0.0, "ua_ref_air_speed_m_s": 1.0, "core_face_area_m2": 0.0,
             "flow_lpm": 5.0, "coolant_key": "water", "air_speed_ratio": 1.0, "min_air_speed_m_s": 0.0,
             "core": {"core_height_m": 0.2, "core_width_m": 0.25, "core_depth_m": 0.03, "n_channels": 20,
                      "channel_inner_height_m": 0.0015, "channel_inner_depth_m": 0.03, "fins_per_row": 80,
                      "fin_rows_per_gap": 1, "rows_stacked": True, "channel_wall_m": 0.0003,
                      "fin_thickness_m": 0.0001}},
    "window_s": [0.0, 1800.0], "start_c": 20.0, "ambient_c": 20.0,
    "trace_columns": {"time_s": "time_s", "power_w": "battery_power_w", "speed_m_s": "speed_m_s"},
    "power": {"kind": "battery", "motor_eff": 0.93, "inverter_eff": 0.95, "coolant_fraction": 0.85},
    "log_columns": {"time": "time_s", "coolant_c": "radiator_in_c"}, "log_sync": [0.0, 0.0],
    "limits": {"peak_hit_k": 3.0, "peak_partial_k": 6.0, "rms_hit_k": 3.0, "rms_partial_k": 5.0},
    "sync_check_s": 30.0,
}


def _text(upload) -> str:
    return upload.getvalue().decode("utf-8-sig")


def render():
    """The 'Score a logged cooling run' panel: three uploads in, the graded comparison and chart out."""
    import plotly.graph_objects as go
    import streamlit as st

    from suspension import coolant_validation as cv

    with st.expander("🌡️ Score a logged cooling run: KinematiK's coolant temperature against your log",
                     expanded=False):
        st.caption(
            "Upload the run settings (.json), the power and speed trace (.csv) and the logged coolant temperature "
            "(.csv). KinematiK runs its cooling model over the window, compares every logged sample, grades the peak "
            "and RMS hit, partial or miss against the limits in the settings, and shows how far a shift of the clock "
            "sync moves them. Files are read in memory and not saved to the project.")
        st.download_button("Download a settings template (run.json)", json.dumps(TEMPLATE, indent=1),
                           file_name="run.json", mime="application/json", key="cv_template")
        cfg_up = st.file_uploader("Run settings (.json)", type=["json"], key="cv_config")
        trace_up = st.file_uploader("Power and speed trace (.csv)", type=["csv"], key="cv_trace")
        log_up = st.file_uploader("Logged coolant temperature (.csv)", type=["csv"], key="cv_log")
        if not (cfg_up and trace_up and log_up):
            st.info("Add all three files to score the run.")
            return
        if not st.button("Score the run", key="cv_run"):
            return
        try:
            res = cv.validate_coolant(json.loads(_text(cfg_up)), _text(trace_up), _text(log_up))
        except (ValueError, KeyError, TypeError, json.JSONDecodeError) as e:
            st.error(f"Could not score the run: {e}")
            return
        (st.success if res["passed"] else st.warning)(cv.summary(res))
        report = cv.render(res)
        st.markdown(report)
        fig = go.Figure(cv.coolant_figure(res))
        st.plotly_chart(fig, use_container_width=True, key="cv_chart")
        st.download_button("Download the report (.md)", report, file_name="coolant_run.md", key="cv_report")
        st.download_button("Download the chart (.html)", fig.to_html(include_plotlyjs=private_mode.plotly_js_mode()),
                           file_name="coolant_run.html", mime="text/html", key="cv_html")
        if res.get("balance") and "shed_w" in res["balance"]:
            st.caption("Calibrate the heat and the radiator from this run's two sensors. The calibrated settings are "
                       "tested by a prediction for another run, registered before that run's temperatures are seen; "
                       "scoring this same run with them is only an in-sample check.")
            try:
                cal = cv.calibrate(json.loads(_text(cfg_up)), _text(trace_up), _text(log_up))
                st.download_button("Download the calibrated settings (run_calibrated.json)", json.dumps(cal, indent=1),
                                   file_name="run_calibrated.json", mime="application/json", key="cv_cal")
            except ValueError as e:
                st.info(f"No calibration from this run: {e}")
