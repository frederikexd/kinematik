# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/car3d.py — the whole car in 3D: what to show, and the panels below it
# ============================================================================
"""The Car tab, full-car view: the strip above the car, the layers, and four panels: car_part_drop, car_part_requests, car_part_edit
and car_figure (the 3D car itself)."""
from __future__ import annotations


def render(app, lib, kin, _topo_labels):
    """Draw the view. Sizes in mm, masses in kg. `lib` is the team's CAD library (ui/shell.py), `kin` the suspension solution."""
    import streamlit as st
    from suspension import fullcar3d as fullcar_mod
    _part_tools_slot = lib.part_tools_slot

    st.markdown(
        '<p class="hint" style="margin:0 0 8px;">The whole car, live. '
        '<b>Drag</b> to rotate, scroll to zoom, <b>click a part</b> to zoom in. '
        'Tools and details are below the model.</p>',
        unsafe_allow_html=True)

    # ---- compact control strip (sits directly above the car) ------------- #
    _SUBSYS_CHOICES = ["(whole car)", "suspension", "aerodynamics", "powertrain",
                       "cooling", "electrics", "brakes", "chassis",
                       "data-acquisition"]
    hc1, hc2, hc3, hc4 = st.columns([2, 1, 1, 1])
    _hl_choice = hc1.selectbox(
        "Spotlight subsystem", _SUBSYS_CHOICES, index=0, key="car3d_highlight",
        help="Glow your subsystem and dim the rest, to see your part in the whole car.")
    _highlight = None if _hl_choice == "(whole car)" else _hl_choice
    _prev_hl = st.session_state.get("_car3d_hl_prev")
    if _hl_choice != _prev_hl:
        st.session_state._car3d_hl_prev = _hl_choice
        if _hl_choice == "(whole car)":
            st.session_state.pop("car3d_focus", None)
    _tire_w = hc2.number_input("Tire width mm", value=180.0, min_value=80.0,
                               max_value=320.0, step=10.0, key="car3d_tirew")
    _show_floor = hc3.checkbox("Ground", value=True, key="car3d_floor")
    if hc4.button("Reset zoom", key="car3d_resetzoom",
                  help="Pull the camera back out to the whole-car view."):
        st.session_state.pop("car3d_focus", None)
        st.session_state.pop("car3d_plot", None)

    with st.expander("Layers", expanded=False):
        lc = st.columns(4)
        _show_tires = lc[0].checkbox("Tires", True, key="car3d_tires")
        _show_brakes = lc[0].checkbox("Brakes", True, key="car3d_brakes")
        _show_aero = lc[1].checkbox("Aero (wings)", True, key="car3d_aero")
        _show_cool = lc[1].checkbox("Cooling (sidepods)", True, key="car3d_cool")
        _show_pt = lc[2].checkbox("Powertrain", True, key="car3d_pt")
        _show_el = lc[2].checkbox("Electrics", True, key="car3d_el")
        _show_body = lc[3].checkbox("Bodywork (spaceframe + hoops)", True, key="car3d_body")
        # “⚓ Show these mount points on the 3D car” (Aerodynamics tab) raises
        # car3d_aeromounts_req. A keyed checkbox IGNORES its value= argument
        # once the widget owns its session state, so the request must be written
        # INTO the widget's own key BEFORE the checkbox is instantiated — the
        # only way a button on another tab can switch it on after first render.
        st.session_state.setdefault(
            "car3d_aeromounts",
            bool(st.session_state.get("car3d_aeromounts_on", False)))
        if st.session_state.pop("car3d_aeromounts_req", False):
            st.session_state["car3d_aeromounts"] = True
        _show_mounts = lc[3].checkbox(
            "⚓ Aero mount points",
            key="car3d_aeromounts",
            help="Show where each aero element attaches to the chassis — the "
                 "mount points and their load paths into primary structure. "
                 "Companion to Aerodynamics → Mounting & bonding designer.")
        st.session_state["car3d_aeromounts_on"] = bool(_show_mounts)

    # The car renders HERE, directly under the controls. Streamlit fills a
    # container in the order it was CREATED, not called, so we reserve this slot
    # now and draw the figure into it after the part-editing tools below have
    # written their values to session_state. This is what puts the model first
    # and pushes every tool/panel below it — far less to scroll past.
    _car_slot = st.container()

    with _part_tools_slot("parttool_heading"):
        st.markdown('<p class="hint" style="margin:10px 0 2px;font-family:JetBrains Mono;'
                    'font-size:.7rem;letter-spacing:.12em;color:#6f7d8c;">PART TOOLS</p>',
                    unsafe_allow_html=True)

    # ===================================================================== #
    #  DROP YOUR PART ON THE CAR  —  the frictionless "does it fit" path.    #
    # ===================================================================== #
    # The recurring sub-team question ("here's a radiator 289×124, how does it
    # sit on the car / does it fit / which way up?") answered in three numbers.
    # Type the part's REAL size in mm and roughly where it goes, hit add, and it
    # appears on the car immediately — clickable, colour-matched to its team,
    # with a live clearance read. No scale factors, no CAD export, no waiting on
    # someone else's file. This is deliberately the first thing on the tab.
    if "car3d_custom_parts" not in st.session_state:
        st.session_state.car3d_custom_parts = []

    # Seed the entry-form fields once. After this, each widget owns its key, so we
    # never pass both value= and a session_state default (which makes Streamlit
    # warn and ignore the value). Presets write straight into these keys + rerun.
    _CP_DEFAULTS = dict(car3d_cp_name="My part",
                        car3d_cp_subsys="(custom / unassigned)",
                        car3d_cp_shape="box", car3d_cp_l=200.0, car3d_cp_w=150.0,
                        car3d_cp_h=100.0, car3d_cp_x=0.0, car3d_cp_y=0.0,
                        car3d_cp_z=250.0)
    for _k, _v in _CP_DEFAULTS.items():
        if _k not in st.session_state:
            st.session_state[_k] = _v

    # One-tap starting points drawn from real parts the teams are juggling, so a
    # lead who is skeptical of "yet another tool" gets a result on the first click
    # and can edit the numbers after, instead of facing an empty form.
    _PART_PRESETS = {
        "— pick a starting point —": None,
        "Radiator — Koolance HX-240YC (289×124×34)":
            dict(name="Radiator (HX-240YC)", subsys="cooling",
                 l_mm=289.0, w_mm=124.0, h_mm=34.0, x_mm=-150.0, y_mm=0.0,
                 z_mm=320.0, shape="box"),
        "Accumulator — 3 modules (320×330×280)":
            dict(name="Accumulator", subsys="electrics",
                 l_mm=320.0, w_mm=330.0, h_mm=280.0, x_mm=100.0, y_mm=0.0,
                 z_mm=190.0, shape="box"),
        "Traction motor (Ø150×200)":
            dict(name="Traction motor", subsys="powertrain",
                 l_mm=200.0, w_mm=150.0, h_mm=150.0, x_mm=-620.0, y_mm=0.0,
                 z_mm=200.0, shape="cylinder"),
        "Blank box (edit the numbers)":
            dict(name="My part", subsys="(custom / unassigned)",
                 l_mm=200.0, w_mm=150.0, h_mm=100.0, x_mm=0.0, y_mm=0.0,
                 z_mm=250.0, shape="box"),
    }
    _CP_SUBSYS = ["(custom / unassigned)", "cooling", "powertrain", "electrics",
                  "aerodynamics", "brakes", "chassis", "suspension"]
    # SIMPLIFIED: replace by SUBSYSTEM. The picker value is
    # (subsys_key, display, anchor_part_key, [draw-names to hide]). Replacing a
    # subsystem hides all its procedural bodies; the rest stay as dummies.
    _SUB_CATALOG = fullcar_mod.subsystem_catalog()  # (key, display, [drawnames])
    _SUB_ANCHOR = fullcar_mod.SUBSYS_ANCHOR_PART
    _PART_PICK = {"(not replacing a subsystem)": None}
    for _sk, _sdisp, _sdn in _SUB_CATALOG:
        _PART_PICK[_sdisp] = (_sk, _sdisp, _SUB_ANCHOR.get(_sk), list(_sdn))
    _PART_PICK_LABELS = list(_PART_PICK.keys())

    from ui import car_part_drop
    car_part_drop.render(app, lib, _CP_SUBSYS, _PART_PICK, _PART_PICK_LABELS, _PART_PRESETS)

    # ===================================================================== #
    #  WAITING ON A PART?  —  unblock the missing-CAD handoff.               #
    # ===================================================================== #
    # The other recurring stall: a part lives in someone else's CAD that never
    # arrives ("I'll ask for the CAD again / one day they'll send it") or shows
    # up wrong (a mirror of the original). Dependent work freezes because there's
    # nothing to package around. This panel breaks that: declare the missing part
    # with a best-guess size NOW and a translucent stand-in lands on the car so
    # your work continues; when the real CAD finally arrives, drop it on the same
    # request and it auto-reads the true dimensions, tells you if your guess was
    # off (catching the mirror / wrong-size handoff), and replaces the stand-in
    # in place — keeping the position you already worked out.
    if "car3d_part_requests" not in st.session_state:
        st.session_state.car3d_part_requests = []

    _open_reqs = [r for r in st.session_state.car3d_part_requests
                  if not r.get("resolved")]
    from ui import car_part_requests
    car_part_requests.render(app, lib, _CP_SUBSYS, _open_reqs)


    _about_this_view(app)
    _part_overrides = dict(st.session_state.car3d_overrides)

    from ui import car_figure
    car_figure.render(app, lib, kin, _topo_labels, _car_slot, _highlight, _part_overrides, _show_aero, _show_body, _show_brakes, _show_cool, _show_el, _show_floor, _show_mounts, _show_pt, _show_tires, _tire_w)


def _about_this_view(app):
    """What the 3D view can and cannot tell (no units)."""
    import streamlit as st

    with st.expander("ⓘ  About this view — and the build-day check it is *not*",
                     expanded=False):
        st.markdown(
            '<span style="font-size:.92rem;line-height:1.5;">This is the assembled car '
            'as a <i>picture</i>: it shows where every subsystem sits and lets you '
            'resize or reposition a body to explore packaging. Moving a part here '
            'changes the <b>drawing</b>, not the real car \u2014 it will not catch a '
            'collision on build day. For a team that can manufacture only once, the '
            'check that actually protects the build lives in the '
            '<b>INTEGRATION tab \u2192 \u201cMount-point clash\u201d</b> view: declare '
            'each subsystem\u2019s reserved volume and where its parts bolt on, and the '
            '<b>manufacturing-readiness board</b> there gives a single go/no-go \u2014 '
            'red if parts physically overlap (do not cut), amber for thin clearances to '
            'decide deliberately, green when the car will assemble. It flags anything '
            'still based on an <i>estimate</i> so you know what to confirm before '
            'sign-off.</span>', unsafe_allow_html=True)

    # ---- Edit parts: per-part size & position overrides ------------------- #
    # Each part the car draws can be nudged in x/y/z (mm) and resized (uniform
    # or per-axis), on top of whatever its subsystem numbers produced. These are
    # pure presentation overrides held in session_state["car3d_overrides"] and
    # handed to build_full_car_figure as part_overrides; the underlying
    # engineering declarations are untouched. Keys are the parts' draw names.
    _PART_EDIT = {
        "Front wing":        "aerodynamics",
        "Rear wing":         "aerodynamics",
        "Sidepod (cooling)": "cooling",
        "Radiator core":     "cooling",
        "Motor + inverter":  "powertrain",
        "Accumulator":       "electrics",
        "Space frame":       "chassis",
        "Spaceframe":        "chassis",
        "Monocoque":         "chassis",
        "Roll hoop":         "chassis",
        "Driver":            "chassis",
        "Tire":              "suspension",
        "Brake disc":        "brakes",
        "Data logger":       "data-acquisition",
    }
    if "car3d_overrides" not in st.session_state:
        st.session_state.car3d_overrides = {}

    # Widget-state keys a single part owns. The number inputs / slider / checkbox
    # cache their own value in session_state under these keys, and once a key
    # exists Streamlit ignores the `value=`/`default=` we pass on later runs. So
    # a reset that only clears car3d_overrides[part] gets instantly overwritten by
    # the stale widget values on the same rerun. To make resets actually stick we
    # must also drop these keys so the widgets re-seed from the cleared override.
    def _ov_widget_keys(part):
        return [f"car3d_ov_dx_{part}", f"car3d_ov_dy_{part}", f"car3d_ov_dz_{part}",
                f"car3d_ov_sx_{part}", f"car3d_ov_sy_{part}", f"car3d_ov_sz_{part}",
                f"car3d_ov_scale_{part}"]

    def _clear_ov_widgets(parts):
        for _p in parts:
            for _k in _ov_widget_keys(_p):
                st.session_state.pop(_k, None)
        st.session_state.pop("car3d_ov_adv", None)
        st.session_state.pop("car3d_plot", None)

    from ui import car_part_edit
    car_part_edit.render(app, _PART_EDIT, _clear_ov_widgets)
