# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/powertrain.py — the Powertrain tab: electric or combustion, and what both share
# ============================================================================
"""The Powertrain tab. The switch at the top picks electric (ui/ev_powertrain.py) or combustion (ui/ice_powertrain.py). The CAD import
and the radiator tools are for both."""
from __future__ import annotations


def render(app, veh):
    """Draw the tab. `veh` is the app's vehicle model (mass in kg, lengths in mm), None when the geometry has no solution."""
    import streamlit as st
    _subsystem_cad_import = app.subsystem_cad_import

    _sw = st.columns([0.09, 0.07, 0.84], vertical_alignment="center")
    _ice_mode = bool(st.session_state.get("pt_ice_mode", False))
    _sw[0].markdown("**⚡ EV**" if not _ice_mode else '<span style="opacity:0.45">⚡ EV</span>',
                    unsafe_allow_html=True)
    _ice_mode = _sw[1].toggle("Combustion (ICE)", key="pt_ice_mode", label_visibility="collapsed",
                              help="Slide right for a combustion car (engine, restrictor, gears, fuel); left for "
                                   "an electric car (motors, pack, regen).")
    _sw[2].markdown("**⛽ ICE** (beta)" if _ice_mode else '<span style="opacity:0.45">⛽ ICE (beta)</span>',
                    unsafe_allow_html=True)
    if _ice_mode:
      try:
        from ui import ice_powertrain as _ice_mod
        _ice_mod.render(app)
      except Exception as _ice_err:           # noqa: BLE001 — a broken panel must not kill the tab
        st.error(f"ICE powertrain failed to render: {_ice_err}")
    _subsystem_cad_import("powertrain", key_prefix="ev")       # engine or motor CAD: both car types
    _subsystem_cad_import("cooling", key_prefix="ev_cooling")
    # --- A radiator measured once, at other air flows (ui/radiator_from_point.py): EV and ICE alike. --- #
    try:
      from ui import radiator_from_point as _rp_ui
      _rp_ui.render()
    except Exception as _rp_err:          # noqa: BLE001 — a broken panel must not kill the tab
      st.error(f"Radiator from one point failed to render: {_rp_err}")
    # --- A radiator's pressure drop on the air side, for CFD (ui/radiator_air.py): EV and ICE alike. --- #
    try:
      from ui import radiator_air as _ra_ui
      _ra_ui.render()
    except Exception as _ra_err:          # noqa: BLE001 — a broken panel must not kill the tab
      st.error(f"Radiator pressure drop failed to render: {_ra_err}")
    # --- Radiator design check from core size at a design point (ui/radiator_check.py): EV and ICE alike. --- #
    try:
      from ui import radiator_check as _rc_ui
      _rc_ui.render()
    except Exception as _rc_err:          # noqa: BLE001 — a broken panel must not kill the tab
      st.error(f"Radiator design check failed to render: {_rc_err}")
    if _ice_mode:
      return
    # --- Motor (or cell) temperature for the rest of a run, from its first part (ui/cell_temp_log.py). --- #
    try:
      from ui import cell_temp_log as _mt_ui
      _mt_ui.render("motor_log", motor_first=True)
    except Exception as _mt_err:          # noqa: BLE001 — a broken panel must not kill the tab
      st.error(f"Temperature from a log failed to render: {_mt_err}")
    st.markdown(
        '<p class="hint" style="margin:0 0 6px;">Pick the <b>motor architecture</b> and '
        'size the pack. KinematiK runs the same lap on each option, with each one '
        'carrying its own weight (more motors = more mass), its own usable drive grip '
        'on corner exit, and a full <b>energy budget with regen</b> — then tells you '
        'which is fastest <i>and</i> whether it finishes endurance. Torque-vectoring\u2019s '
        'yaw benefit is reported separately and never quietly folded into the lap time.</p>',
        unsafe_allow_html=True)

    if veh is None:
        st.warning("The vehicle model isn't available — fix the linkage/geometry first.")
    else:
        from ui import ev_powertrain
        ev_powertrain.render(app, veh)

    # --- Score a logged cooling run against KinematiK's coolant temperature (ui/coolant_validation.py). --- #
    try:
      from ui import coolant_validation as _cv_ui
      _cv_ui.render()
    except Exception as _cv_err:          # noqa: BLE001 — a broken panel must not kill the tab
      st.error(f"Cooling run check failed to render: {_cv_err}")
