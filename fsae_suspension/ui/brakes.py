# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/brakes.py — the Brakes tab: the menu of brake tools, and the car they work on
# ============================================================================
"""The Brakes tab. It reads the car once, shows the menu and opens the tool that was picked; each tool is its own file:
brake_bias, brake_hydraulics, brake_bolts, pedal_box, brake_packaging, brake_rotor and brake_report. `app` is the app's own
helpers (ui/shell.py)."""
from __future__ import annotations


def render(app, kin):
    """Draw the tab. `kin` is the current suspension solution, used by the rotor view's lap (unitless handle). Car mass in kg,
    CG height and wheelbase in mm."""
    import streamlit as st
    from suspension.dynamics import VehicleParams
    feature_menu = app.feature_menu

    try:
        _vp_b = VehicleParams(**{k: v for k, v in st.session_state.vp.items()
                                 if k in set(VehicleParams.__dataclass_fields__.keys())})
    except Exception:
        _vp_b = VehicleParams()
    _g = 9.81
    _mass = float(_vp_b.mass)
    _cgh = float(_vp_b.cg_height)
    _wb = float(_vp_b.wheelbase)
    _wdf = float(_vp_b.weight_dist_front)
    _mu = float(getattr(_vp_b, "mu_peak", 1.5))

    st.markdown(
        '<p class="hint" style="margin:0 0 6px;">Size the brakes to <b>lock all four '
        'wheels</b> (the FSAE brake test) and set a stable <b>front/rear bias</b>. Under '
        'braking, weight shifts forward, so the front needs more brake than its static '
        'share — and you want the front to lock <i>just</i> before the rear so the car '
        'stays straight. Everything below comes from the live car\u2019s mass, CG height '
        'and wheelbase.</p>', unsafe_allow_html=True)

    _bview = feature_menu("brakes",
                          ["Bias & lock-up", "Hydraulic sizing",
                           "Bolt & bracket FoS", "Pedal box & throttle",
                           "Packaging & travel",
                           "Rotor thermal", "Documentation"],
                          title="Brakes tools",
                          descriptions={
                              "Bias & lock-up": "Front/rear bias, decel, lock-up margin",
                              "Hydraulic sizing": "Master cylinder, pedal ratio, line pressure",
                              "Bolt & bracket FoS": "Mount bolt + bracket safety factors",
                              "Pedal box & throttle": "Pedal geometry & throttle bench",
                              "Packaging & travel": "Does it fit? Balance-bar bias, pedal travel",
                              "Rotor thermal": "Rotor temp, optimiser, mesh & DXF export",
                              "Documentation": "Report, verdict, export for brakes"})

    _wheel_r_mm = st.session_state.get("brake_wheel_r", 228.0)

    if _bview == "Bias & lock-up":
        from ui import brake_bias
        brake_bias.render(app, _mass, _cgh, _wb, _wdf, _mu, _g, _wheel_r_mm)
    elif _bview == "Hydraulic sizing":
        from ui import brake_hydraulics
        brake_hydraulics.render(app)
    elif _bview == "Bolt & bracket FoS":
        from ui import brake_bolts
        brake_bolts.render(app)
    elif _bview == "Pedal box & throttle":
        from ui import pedal_box
        pedal_box.render(app)
    elif _bview == "Packaging & travel":
        try:
            import suspension.pedal_box as _pb
        except Exception:
            _pb = None
        if _pb is None:
            st.info("The pedal-box packaging model isn't available in this "
                    "deployment yet — the `suspension/pedal_box.py` module hasn't "
                    "been deployed. The rest of the Brakes workspace works; once "
                    "that file is pushed, this view will compute the longitudinal "
                    "stack-up, the balance-bar bias authority and the pedal-travel "
                    "budget.")
        else:
            from ui import brake_packaging
            brake_packaging.render(app, _pb, float(_mass))
    elif _bview == "Rotor thermal":
        try:
            import suspension.brake_thermal as _bt
        except Exception:
            _bt = None
        if _bt is None:
            st.info("The rotor-thermal model isn't available in this deployment "
                    "yet — the `suspension/brake_thermal.py` module hasn't been "
                    "deployed. The rest of the Brakes workspace works; once that "
                    "file is pushed, this view will compute single-stop and "
                    "endurance rotor temperatures.")
        else:
            from ui import brake_rotor
            brake_rotor.render(app, _bt, float(_mass), kin)
    elif _bview == "Documentation":
        from ui import brake_report
        brake_report.render(app)
