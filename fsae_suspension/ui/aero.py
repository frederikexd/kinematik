# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/aero.py — the Aero tab: speed, ride height and yaw, and the menu of aero tools
# ============================================================================
"""The Aero tab. It asks for the attitude once and opens the tool that was picked: aero_downforce, aero_sizing, aero_map,
panel_solver, run_log, aero_scale_model or aero_mounting. `app` is the app's own helpers (ui/shell.py)."""
from __future__ import annotations


def render(app, veh):
    """Draw the tab. `veh` is the app's vehicle model (wheelbase in mm); only the panel-method solver needs it."""
    import streamlit as st
    from suspension import units as units_mod
    from suspension.aero import Attitude as _AeroAttitude
    from suspension.aero import ReferenceAeroModel as _AeroRefModel
    feature_menu, unum, umetric, record_activity = app.feature_menu, app.unum, app.umetric, app.record_activity

    _RHO = 1.225  # kg/m³, sea-level ISA — same default as the aero coupling
    st.markdown(
        '<p class="hint" style="margin:0 0 6px;">Trade <b>drag for downforce</b> and '
        'see it on the car. Downforce grows with speed² and as the floor nears the '
        'ground (ground effect); every count of downforce costs drag. These are live '
        'analytic trends — instant, no solver — meant for direction and sizing. The '
        'panel-method solve on your STL and the Fluent verification deck (already in '
        'KinematiK) are the correlation path for absolute numbers.</p>',
        unsafe_allow_html=True)

    # Reference area: prefer the vehicle's declared frontal area, else an FSAE-typical
    # 1.0 m². This is the area C_L/C_D are normalised to, so forces scale with it.
    _aero_area = float(st.session_state.vp.get("frontal_area_m2", 0.0) or 0.0)
    _ac = st.columns([1, 1, 1, 1])
    _aero_area = unum(_ac[0], "Reference area A (m²)", 0.5, 2.0, _aero_area if _aero_area > 0 else 1.0, 'm²', step=0.05, help="Planform/frontal area the coefficients are referenced to. FSAE cars "
             "are ~1.0 m². Forces scale linearly with this.")
    _aero_v = _ac[1].number_input(
        f"Speed ({units_mod.label('km/h')})", 10.0, 140.0, value=60.0, step=5.0,
        help="A typical FSAE corner is 40–70 km/h; the endurance straight ~100+.")
    _aero_v_ms = _aero_v / 3.6
    _aero_ride = _ac[2].number_input(
        f"Ride height ({units_mod.label('mm')})", 10.0, 70.0, value=30.0, step=2.5,
        help="Front floor clearance. Lower = more ground effect, to a floor.")
    _aero_yaw = _ac[3].number_input(
        "Yaw / sideslip (°)", 0.0, 12.0, value=0.0, step=1.0,
        help="In a corner the car runs a few degrees of sideslip; downforce is "
             "lost and drag gained with yaw.")

    _aero_model = _AeroRefModel()

    def _aero_forces(ride_mm, yaw_deg, v_ms, area):
        """(downforce_N, drag_N, c_lift, c_drag, front_balance) at an attitude."""
        cl, cd, cs, fb = _aero_model._coeffs(
            _AeroAttitude(ride_height_mm=ride_mm, yaw_deg=yaw_deg, speed_ms=v_ms))
        q = 0.5 * _RHO * v_ms * v_ms
        downforce = q * (-cl * area)   # -C_L*A is positive for downforce
        drag = q * (cd * area)
        return downforce, drag, cl, cd, fb

    _view = feature_menu("aerodynamics",
        ["Downforce & ground effect", "Wing & diffuser sizing",
         "Aero map (attitude sweep)", "Panel-method solver (your STL)",
         "ANSYS run-log consolidation",
         "Scale model planning",
         "Plug & layup build planner", "Mounting & bonding designer"],
        title="Aerodynamics tools",
        descriptions={
            "Downforce & ground effect": "Downforce, drag, L/D at attitude",
            "Wing & diffuser sizing": "Element sizing & diffuser geometry",
            "Aero map (attitude sweep)": "Ride/yaw attitude sweep map",
            "Panel-method solver (your STL)":
                "Solve the real flow on your own geometry, ground image and all",
            "ANSYS run-log consolidation":
                "Screen the Fluent run sheet & average the runs worth keeping",
            "Scale model planning": "Wind-tunnel scale + full-size chord (DXF source)",
            "Plug & layup build planner":
                "Foam slice templates + BOM + cure-aware build-day schedule",
            "Mounting & bonding designer":
                "Where & how to attach aero to the car — loads, brackets, bonds"})

    # Live headline numbers at the chosen attitude — shared across the tools.
    # Only rendered once a tool is picked, so the menu stays clean.
    if _view:
      _df, _dr, _cl, _cd, _fb = _aero_forces(_aero_ride, _aero_yaw, _aero_v_ms, _aero_area)
      _ld = (_df / _dr) if _dr else 0.0
      mcol = st.columns(4)
      umetric(mcol[0], "Downforce", _df, "N", help="≈ %.0f kgf of grip-adding load" % (_df/9.81))
      umetric(mcol[1], "Drag", _dr, "N")
      mcol[2].metric("Efficiency L/D", f"{_ld:.2f}", help="Downforce per unit drag — higher is better.")
      mcol[3].metric("Aero balance", f"{_fb*100:.0f}% front",
                     help="Share of downforce on the front axle. ~45% front is a typical FSAE target.")

      #  SAY WHICH MODEL THESE CAME FROM.
      #
      #  This row is the ANALYTIC REFERENCE MODEL evaluated at the tab's own
      #  attitude sliders. It knows nothing about any STL. Sitting directly
      #  above the panel-method view it read as a summary of the solve below,
      #  which it is not — and the two disagree on purpose: the surrogate
      #  always produces an aero balance, while the panel method returns a
      #  blank whenever the front and rear loads oppose each other and the
      #  split is not a real measurement. A member seeing "9% front" in the
      #  table and "45% front" in the headline had no way to know they were
      #  reading two different models.
      _hdr_note = ("Reference model at this tab's attitude — a generic FSAE "
                   "car, not your geometry.")
      if _view == "Panel-method solver (your STL)":
          _hdr_note += (" **The solve below uses your STL; where they "
                        "disagree, believe the solve.**")
      st.caption(_hdr_note)

      try:
        record_activity(
            "aerodynamics", "condition",
            f"Evaluated at {units_mod.from_metric(_aero_v_ms*3.6,'km/h'):.0f} "
            f"km/h, ride {_aero_ride:g}, yaw {_aero_yaw:g}°")
        record_activity(
            "aerodynamics", "calculation",
            f"Aero: downforce {_df:.0f} N, drag {_dr:.0f} N, L/D {_ld:.2f}, "
            f"balance {_fb*100:.0f}% front (Cl {_cl:.2f}, Cd {_cd:.2f})")
      except Exception:
        pass

    if _view == "Downforce & ground effect":
        from ui import aero_downforce
        aero_downforce.render(app, _aero_forces, _aero_area, _aero_ride, _aero_yaw, _aero_v, _aero_v_ms)
    elif _view == "Wing & diffuser sizing":
        from ui import aero_sizing
        aero_sizing.render(app, _aero_area, _aero_v, _aero_v_ms, _RHO, _df)
    elif _view == "Aero map (attitude sweep)":
        from ui import aero_map
        aero_map.render(app, _aero_forces, _aero_area, _aero_ride, _aero_yaw, _aero_v, _aero_v_ms)
    #  The wings team keeps a shared spreadsheet: one row per Fluent run, filled
    #  in by whoever drove the solver that night. Most early rows are not
    #  defensible — inverted mesh sizes, y+ in the buffer layer, a stagnation
    #  pressure that says the reference velocity was wrong. Averaging the sheet
    #  as-is produces a confident number built on runs nobody would defend.
    #  Engine: suspension/aero/run_log.py (pure, tested, no Streamlit).
    #  This view is the shell: upload, thresholds, verdicts, downloads, handoff.
    elif _view == "Panel-method solver (your STL)":
        #  The engine has been complete and tested for a while; it was simply
        #  never wired to a control, so the README and the mission briefing
        #  promised a tool nobody could reach. Extracted view, same pattern as
        #  the run-log slice: the shell hands over the reference values the aero
        #  tab already normalises by, so a coefficient from here and one from
        #  the map cannot silently disagree about area.
        from ui import panel_solver as _panel_mod
        #  VehicleParams.wheelbase is in MILLIMETRES; CaseSpec wants metres
        #  for the pitching-moment reference length.
        _panel_mod.render(st, _aero_area, float(veh.p.wheelbase) / 1000.0)
    elif _view == "ANSYS run-log consolidation":
        # EXTRACTED to ui/run_log.py (Aug 2026) — the first slice moved under
        # the strangulation plan in ui/__init__.py. 317 lines left this file.
        # The shell's only job here is to hand over the two things the view
        # actually needs; everything else it imports itself.
        from ui import run_log as _run_log_mod
        _run_log_mod.render(st, _aero_area)
    elif _view == "Scale model planning":
        from ui import aero_scale_model
        aero_scale_model.render(app, _aero_area)
    # Plug & layup build planner — the shop-floor half of the scaled programme:
    # foam slice plan + 1:1 templates, computed ordering list (CSV), cure-aware
    # build-day schedule, and the two part-scrapping hard gates. All the logic
    # lives in suspension/aero/plug_builder.py (tested, import-light); this hook
    # only mounts the panel so the app file stays navigable.
    elif _view == "Plug & layup build planner":
        try:
            from suspension.aero import plug_builder as _pb_mod
            _pb_mod.render_streamlit_panel()
            try:
                record_activity("aerodynamics", "calculation",
                                "Planned plug & layup build (slice/BOM/schedule/gate)")
            except Exception:
                pass
        except Exception as _e_pb:
            st.error(f"Plug & layup planner failed: {_e_pb}")
    # Mounting & bonding designer — answers the question every aero subteam hits
    # late in the year ("where — and HOW — do we actually attach this to the
    # car?") without anyone having to trawl past-project archives or forums.
    # Three layers, each one step more quantitative:
    #   1) Playbook — per element, the conventional FSAE answer (mount to the
    #      CHASSIS, not the bodywork), the usual hardware, and the why.
    #   2) Mount-load calculator — takes the live aero model's forces at a
    #      design speed, adds a gust/transient factor and a safety factor,
    #      spreads them over the element's mount points, and compares against
    #      the rulebook push-test so the bracket is sized by the governing
    #      load instead of a guess.
    #   3) Attachment sizer — bolts, bonded pads and rivnuts/inserts checked
    #      against that per-mount load, with the classic failure modes called
    #      out (the bolt is almost never the weak link; the insert/laminate is).
    # It ends with a copy-paste status summary so "give the team an update"
    # takes one click, not an evening of research.
    elif _view == "Mounting & bonding designer":
        from ui import aero_mounting
        aero_mounting.render(app, _aero_forces, _aero_area, _aero_ride, _aero_yaw, _aero_v)

    with st.expander("How honest is this? (provenance)", expanded=False):
        _prov = _aero_model.provenance()
        st.markdown(
            f"**Backend:** {_prov.backend} · **fidelity:** {_prov.fidelity.value} · "
            f"**correlated:** {'yes' if _prov.is_correlated else 'no'}  \n"
            f"{_prov.notes}")
        st.markdown(
            "The upgrade path, all shipped in KinematiK and runnable without a paid "
            "license: a **3D source-panel potential-flow solve** on your actual floor/"
            "wing STL (ground effect emerges from geometry, not a constant), a "
            "**Virtual Wind Tunnel** that sweeps ride heights and writes the identical "
            "points for ANSYS Fluent verification, **pressure-tap correlation** that "
            "maps measured C_p onto the wing to find stall, and a **DAQ front-end** that "
            "cleans force-balance + pressure-scanner data. This tab is the fast trend "
            "layer that sits on top of all of it.")
