# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/car_part_drop.py — put a part on the car: from a preset, by size, or from CAD
# ============================================================================
"""The Car tab: place a part on the 3D car, from a list of usual parts, with your own size, or from a CAD file."""
from __future__ import annotations


def render(app, lib, _CP_SUBSYS, _PART_PICK, _PART_PICK_LABELS, _PART_PRESETS):
    """Draw the panel. Positions and sizes in mm, masses in kg. `lib` is the team's CAD library (ui/shell.py)."""
    import streamlit as st
    from suspension import chassis as chassis_mod
    from suspension import fullcar3d as fullcar_mod
    from suspension import interfaces as interfaces_mod
    from suspension import units as units_mod
    from suspension.dynamics import VehicleParams
    unum = app.unum
    _part_tools_slot = lib.part_tools_slot

    with _part_tools_slot("parttool_drop").expander(
            "➕  Drop your part on the car — type its size in mm, see it fit",
            expanded=False):
        st.markdown(
            '<p class="hint">Got a part with real dimensions \u2014 a radiator off a '
            'spec sheet, an accumulator box, a motor? Put its <b>actual size in '
            'millimetres</b> here and roughly where it sits, and it lands on the car '
            'right away so you can see how it fits and which way it should face. '
            'These are real mm, not scale factors. It draws as a clickable body in '
            'your team\u2019s colour; this is a packaging sketch, not a collision '
            'check \u2014 the build-day go/no-go still lives in the INTEGRATION '
            'tab.</p>', unsafe_allow_html=True)

        # ---- UPLOAD A REAL CAD / SKETCH ------------------------------------ #
        # The team can drop their actual SolidWorks part (or a quick sketch
        # exported as STEP/STL) and the REAL geometry renders on the car — not a
        # box approximation. We load + normalise the mesh once, cache it in
        # session_state keyed by the part name, then add it as a mesh-backed
        # custom part that flows through the same renderer as everything else.
        st.markdown('<p class="hint" style="margin:2px 0 4px;"><b>Have the actual '
                    'CAD?</b> Drop a SolidWorks part or a quick sketch '
                    '(STEP / STL / OBJ / GLB) and the real shape renders on the car '
                    '\u2014 not just a box.</p>', unsafe_allow_html=True)
        _cad_up = st.file_uploader(
            "Upload CAD / sketch", type=["step", "stp", "stl", "obj", "glb"],
            key="car3d_cad_up",
            help="STEP is most reliable from SolidWorks (File ▸ Save As ▸ STEP). "
                 "STL/OBJ/GLB also work for a quick sketch.")
        if _cad_up is not None:
            # Load + normalise only once per uploaded file (keyed by name+size).
            _sig = f"{_cad_up.name}:{_cad_up.size}"
            if st.session_state.get("car3d_cad_sig") != _sig:
                try:
                    import tempfile as _tf, os as _os
                    _sfx = "." + _cad_up.name.split(".")[-1]
                    with _tf.NamedTemporaryFile(delete=False, suffix=_sfx) as _f:
                        _f.write(_cad_up.getbuffer())
                        _cad_path = _f.name
                    with st.spinner("Reading geometry…"):
                        _payload = chassis_mod.load_part_mesh(_cad_path, max_faces=4000)
                    _os.unlink(_cad_path)
                    st.session_state.car3d_cad_payload = _payload
                    st.session_state.car3d_cad_sig = _sig
                    st.session_state.car3d_cad_name_default = \
                        _cad_up.name.rsplit(".", 1)[0]
                except Exception as _ce:
                    st.session_state.car3d_cad_payload = None
                    st.error(
                        "Couldn't read that CAD (" + str(_ce) + "). STEP is the most "
                        "reliable export from SolidWorks; for a STEP make sure the "
                        "cascadio package is installed in the deployment.")

            _payload = st.session_state.get("car3d_cad_payload")
            if _payload:
                _sz = _payload["size_mm"]
                _unit_note = ("" if _payload["unit_scale"] == 1.0 else
                              " · auto-scaled ×{:g} (looked like {})".format(
                                  _payload["unit_scale"],
                                  "metres" if _payload["unit_scale"] == 1000 else "inches"))
                st.markdown(
                    f'<p class="hint">Loaded <b>{_payload["triangles"]} triangles</b>, '
                    f'bounding box <b>{_sz[0]:.0f}\u00d7{_sz[1]:.0f}\u00d7{_sz[2]:.0f} '
                    f'mm</b>{_unit_note}. Pick the part it represents, then snap or '
                    'type where it sits.</p>', unsafe_allow_html=True)

                # Seed position fields once so the number_inputs own their keys.
                for _k, _v in dict(car3d_cad_x=0.0, car3d_cad_y=0.0,
                                   car3d_cad_z=250.0).items():
                    if _k not in st.session_state:
                        st.session_state[_k] = _v

                _cc = st.columns([3, 3])
                _cad_name = _cc[0].text_input(
                    "Part name", key="car3d_cad_name",
                    value=st.session_state.get("car3d_cad_name_default", "CAD part"))
                _cad_pick_lbl = _cc[1].selectbox(
                    "Which part is this? (sets colour + snap target)",
                    _PART_PICK_LABELS, key="car3d_cad_pick",
                    help="Pick the body this CAD represents. It sets the colour and "
                         "gives you a one-tap Snap to drop it exactly where that "
                         "part's placeholder sits. You choose below whether to hide "
                         "the placeholder.")
                _cad_pick = _PART_PICK.get(_cad_pick_lbl)
                # tuple = (subsys_key, display, anchor_part_key, [drawnames])
                _cad_sub = _cad_pick[0] if _cad_pick else "(custom / unassigned)"
                _is_part = _cad_pick is not None

                # Resolve this car's anchor for the chosen subsystem's representative
                # body, so position fields and the Snap button use real coordinates.
                try:
                    _vp_cad = VehicleParams(**{k: v for k, v in st.session_state.vp.items()
                                               if k in set(VehicleParams.__dataclass_fields__.keys())})
                except Exception:
                    _vp_cad = VehicleParams()
                try:
                    _led_cad = interfaces_mod.IntegrationLedger.from_dict(st.session_state.ledger)
                except Exception:
                    _led_cad = None
                _anchor = (fullcar_mod.part_anchor(_vp_cad, _cad_pick[2], ledger=_led_cad)
                           if _is_part else None)

                # The generic anchor above is a rough per-subsystem GUESS. The
                # real dummy a member sees is drawn at its true position (e.g. the
                # monocoque spans ~2 m and sits nowhere near the guess), which is
                # exactly why a snapped CAD part landed "aligned" yet visibly off.
                # Prefer the REAL union box of the actual drawn bodies this
                # subsystem owns — measured from the last render into
                # car3d_part_boxes — so Snap and the alignment read-out track what
                # is actually on screen. Fall back to the guess only when the
                # measured boxes aren't available yet (first render).
                if _is_part:
                    try:
                        _dns_a = _cad_pick[3] or []
                        _pbx_a = st.session_state.get("car3d_part_boxes", {}) or {}
                        # If the real boxes haven't been measured yet (first
                        # render, before the Model tab has drawn the car), build
                        # one figure now and measure the bodies we need, caching
                        # per-body so this stays cheap on reruns. This makes the
                        # FIRST snap land correctly rather than on the guess.
                        _need = [d for d in _dns_a if d not in _pbx_a]
                        if _need:
                            _fpc = st.session_state.get("_dummy_footprints", {})
                            _missing = [d for d in _need if d not in _fpc]
                            if _missing:
                                _fig_a = fullcar_mod.build_full_car_figure(
                                    vp=_vp_cad, ledger=_led_cad)
                                for _d in _missing:
                                    _fpc[_d] = fullcar_mod.dummy_body_footprint(
                                        _fig_a, _d)
                                st.session_state["_dummy_footprints"] = _fpc
                            # merge measured footprints into a boxes-like view
                            for _d in _need:
                                _fp = _fpc.get(_d)
                                if _fp:
                                    _pbx_a = dict(_pbx_a)
                                    _pbx_a[_d] = dict(
                                        centre=[_fp["x_mm"], _fp["y_mm"],
                                                _fp["z_mm"]],
                                        size=[_fp["l_mm"], _fp["w_mm"],
                                              _fp["h_mm"]])
                        _los_a, _his_a = [], []
                        for _dn in _dns_a:
                            _b = _pbx_a.get(_dn)
                            if _b:
                                _bc = _b["centre"]; _bs = _b["size"]
                                _los_a.append([_bc[i] - _bs[i] / 2 for i in range(3)])
                                _his_a.append([_bc[i] + _bs[i] / 2 for i in range(3)])
                        if _los_a:
                            _lo_a = [min(p[i] for p in _los_a) for i in range(3)]
                            _hi_a = [max(p[i] for p in _his_a) for i in range(3)]
                            _anchor = {
                                "x_mm": (_lo_a[0] + _hi_a[0]) / 2.0,
                                "y_mm": (_lo_a[1] + _hi_a[1]) / 2.0,
                                "z_mm": (_lo_a[2] + _hi_a[2]) / 2.0,
                                "l_mm": _hi_a[0] - _lo_a[0],
                                "w_mm": _hi_a[1] - _lo_a[1],
                                "h_mm": _hi_a[2] - _lo_a[2],
                                "shape": (_anchor or {}).get("shape", "box"),
                            }
                    except Exception:
                        pass  # keep the guessed anchor on any trouble

                # Initialise the position/scale widget keys ONCE, and flush any
                # pending writes from the Snap / Fit-scale / pick-changed actions
                # BEFORE the widgets are created (Streamlit forbids assigning to a
                # widget's key after the widget exists in the same run).
                for _k, _dv in (("car3d_cad_x", 0.0), ("car3d_cad_y", 0.0),
                                ("car3d_cad_z", 250.0), ("car3d_cad_scale", 1.0),
                                ("car3d_cad_yaw", 0.0)):
                    if _k not in st.session_state:
                        st.session_state[_k] = _dv
                _pend = st.session_state.pop("_car3d_cad_pending", None)
                if _pend:
                    for _k, _v in _pend.items():
                        st.session_state[_k] = _v

                # When the picked part changes, queue its anchor centre so the CAD
                # starts in the right neighbourhood (flushed on the next run).
                if st.session_state.get("_car3d_cad_pick_prev") != _cad_pick_lbl:
                    st.session_state._car3d_cad_pick_prev = _cad_pick_lbl
                    if _anchor:
                        st.session_state._car3d_cad_pending = dict(
                            car3d_cad_x=units_mod.from_metric(float(_anchor["x_mm"]), "mm"),
                            car3d_cad_y=units_mod.from_metric(float(_anchor["y_mm"]), "mm"),
                            car3d_cad_z=units_mod.from_metric(float(_anchor["z_mm"]), "mm"))
                        st.rerun()

                _o1 = st.columns([2, 2, 2])
                _cad_axis = _o1[0].selectbox(
                    "Orientation", ["auto", "z_up", "y_up", "x_up"],
                    key="car3d_cad_axis",
                    format_func=lambda v: {
                        "auto": "Auto-align to the slot",
                        "z_up": "Z is up", "y_up": "Y is up", "x_up": "X is up"}[v],
                    help="Auto rotates the part by a clean 90° to line its longest "
                         "side up with the slot — never distorts. Override with a "
                         "fixed up-axis if needed.")
                _cad_scale = _o1[1].number_input(
                    "Scale ×", min_value=0.05, max_value=20.0, step=0.05,
                    key="car3d_cad_scale",
                    help="Multiplier on the real CAD size. Leave at 1.0 to keep its "
                         "true dimensions; use “Fit scale” to match the slot.")
                _cad_yaw = _o1[2].number_input(
                    "Yaw °", -180.0, 180.0, step=15.0, key="car3d_cad_yaw",
                    help="Spin about the car's vertical axis to line it up.")

                # One-click: compute the uniform scale that makes the CAD match the
                # chosen part's slot, WITHOUT letting the renderer auto-balloon. The
                # user gets a real number they can then see and fine-tune.
                if _is_part and _anchor and st.button(
                        f"↧ Fit scale to the “{_cad_pick[1]}” area",
                        key="car3d_cad_fitscale",
                        help="Sets the scale × so your CAD fills the space that "
                             "subsystem occupies, at true proportions. Nudge after."):
                    try:
                        # Union the actual placeholder boxes of ALL bodies this
                        # subsystem owns (e.g. chassis = monocoque+hoop+driver), so
                        # the CAD fills the real area you see, not one sub-part.
                        _pbx = st.session_state.get("car3d_part_boxes", {})
                        _dns = _cad_pick[3]
                        _los, _his = [], []
                        for _d in _dns:
                            _b = _pbx.get(_d)
                            if _b:
                                _c = _b["centre"]; _s2 = _b["size"]
                                _los.append([_c[i] - _s2[i] / 2 for i in range(3)])
                                _his.append([_c[i] + _s2[i] / 2 for i in range(3)])
                        if _los:
                            _lo = [min(p[i] for p in _los) for i in range(3)]
                            _hi = [max(p[i] for p in _his) for i in range(3)]
                            _slotd = sorted([_hi[i] - _lo[i] for i in range(3)])
                            _ctr = [(_lo[i] + _hi[i]) / 2 for i in range(3)]
                        else:
                            _slotd = sorted([float(_anchor["l_mm"]),
                                             float(_anchor["w_mm"]), float(_anchor["h_mm"])])
                            _ctr = [_anchor["x_mm"], _anchor["y_mm"], _anchor["z_mm"]]
                        _rawd = sorted([float(x) for x in _sz])
                        _factor = _slotd[1] / _rawd[1] if _rawd[1] > 1e-6 else 1.0
                        st.session_state._car3d_cad_pending = dict(
                            car3d_cad_scale=round(_factor, 3),
                            car3d_cad_x=units_mod.from_metric(float(_ctr[0]), "mm"),
                            car3d_cad_y=units_mod.from_metric(float(_ctr[1]), "mm"),
                            car3d_cad_z=units_mod.from_metric(float(_ctr[2]), "mm"))
                        st.rerun()
                    except Exception:
                        pass

                # Live placed size at the current scale + orientation.
                _sx, _sy, _sz2 = _sz
                _axis_now = st.session_state.get("car3d_cad_axis", "auto")
                if _axis_now == "y_up":
                    _Lr, _Wr, _Hr = _sx, _sz2, _sy
                elif _axis_now == "x_up":
                    _Lr, _Wr, _Hr = _sz2, _sy, _sx
                else:
                    _Lr, _Wr, _Hr = _sx, _sy, _sz2
                _Lr, _Wr, _Hr = _Lr * _cad_scale, _Wr * _cad_scale, _Hr * _cad_scale

                st.markdown('<p class="hint" style="margin:6px 0 2px;"><b>Position of '
                            'its centre (mm)</b> — x: −rear / +front, y: +right, '
                            'z: up. Type coordinates, or Snap to the part below.</p>',
                            unsafe_allow_html=True)
                _cp = st.columns([2, 2, 2, 2])
                _cad_x = unum(_cp[0], "Centre x (mm)", -2000, 2000, 0, "mm",
                              step=10.0, key="car3d_cad_x")
                _cad_y = unum(_cp[1], "Centre y (mm)", -1200, 1200, 0, "mm",
                              step=10.0, key="car3d_cad_y")
                _cad_z = unum(_cp[2], "Centre z (mm)", -200, 2000, 250, "mm",
                              step=10.0, key="car3d_cad_z")
                if _cp[3].button("⌖ Snap to part", key="car3d_cad_snap",
                                 disabled=not _is_part,
                                 help="Drop the centre exactly onto the chosen "
                                      "part's position, so it lines up with the car."):
                    if _anchor:
                        st.session_state._car3d_cad_pending = dict(
                            car3d_cad_x=units_mod.from_metric(float(_anchor["x_mm"]), "mm"),
                            car3d_cad_y=units_mod.from_metric(float(_anchor["y_mm"]), "mm"),
                            car3d_cad_z=units_mod.from_metric(float(_anchor["z_mm"]), "mm"))
                        st.rerun()

                # Alignment read-out: how far the current centre is from the target
                # part's anchor, so the user can see when it lines up.
                if _anchor:
                    _dx = _cad_x - _anchor["x_mm"]
                    _dy = _cad_y - _anchor["y_mm"]
                    _dz = _cad_z - _anchor["z_mm"]
                    _off = (_dx**2 + _dy**2 + _dz**2) ** 0.5
                    _al_col = "#5ad17a" if _off < 15 else ("#ffd166" if _off < 150 else "#ff6b5a")
                    _al_txt = ("aligned with its slot" if _off < 15 else
                               f"offset {_off:.0f} mm from the {_cad_pick[1]} slot (Δ {_dx:+.0f}, {_dy:+.0f}, {_dz:+.0f})")
                    st.markdown(
                        f'<div style="border:1px solid var(--line);border-left:4px '
                        f'solid {_al_col};border-radius:8px;padding:6px 12px;margin:4px 0;">'
                        f'<span style="font-size:.9rem;">Placed size '
                        f'<b>{_Lr:.0f}×{_Wr:.0f}×{_Hr:.0f} mm</b> · '
                        f'<span style="color:{_al_col};">{_al_txt}</span></span></div>',
                        unsafe_allow_html=True)

                _rc = st.columns([3, 2])
                _cad_replace = _rc[0].checkbox(
                    (f"Replace the dummy “{_cad_pick[1]}” (hide its placeholder)"
                     if _is_part else "Pick a subsystem above to replace it"),
                    value=_is_part, key="car3d_cad_replace", disabled=not _is_part,
                    help="On: every dummy body of that subsystem is hidden so only "
                         "your CAD shows there — the rest of the car stays as dummy "
                         "suggestions. Off: your CAD sits alongside the dummy.")
                _cad_mass = _rc[1].number_input(
                    "Mass kg (moves CG)", min_value=0.0, max_value=300.0,
                    value=0.0, step=0.5, key="car3d_cad_mass",
                    help="If set, this part's weight is folded into the gold CG "
                         "marker so the car re-balances as parts firm up.")

                _cad_autofit = st.checkbox(
                    "Auto-size into the area (uniform, true shape) — otherwise keep "
                    "real CAD size", value=True, key="car3d_cad_autofit",
                    disabled=not _is_part,
                    help="On (default): uniformly scaled to fill that subsystem's "
                         "area — handy when the real size is unknown. Off: draws at "
                         "real exported size × the scale above. Never distorts.")

                if st.button("Add CAD part to car", key="car3d_cad_add",
                             type="primary"):
                    _ax = st.session_state.get("car3d_cad_axis", "auto")
                    _hide = bool(_cad_replace and _is_part)
                    _fit = bool(_cad_autofit and _is_part)
                    _skey = _cad_pick[0] if _is_part else None      # subsystem
                    _apart = _cad_pick[2] if _is_part else None      # anchor part
                    _dns = _cad_pick[3] if _is_part else []          # draw-names
                    st.session_state.car3d_custom_parts.append(dict(
                        name=(_cad_name.strip() or "CAD part"), subsys=_cad_sub,
                        shape="mesh", mesh=_payload, axis_map=_ax,
                        yaw_deg=float(_cad_yaw), mesh_scale=float(_cad_scale),
                        fit_to_envelope=_fit, fit_mode="fit",
                        replaces_part=_apart,
                        replaces_drawnames=(_dns if _hide else []),
                        replaces_subsys=(_skey if _hide else None),
                        snap_part=_apart, mass_kg=float(_cad_mass),
                        x_mm=float(_cad_x), y_mm=float(_cad_y), z_mm=float(_cad_z),
                        l_mm=float(_Lr), w_mm=float(_Wr), h_mm=float(_Hr)))
                    st.session_state.car3d_focus = (
                        _cad_sub if _cad_sub != "(custom / unassigned)" else None)
                    st.session_state.pop("car3d_cad_sig", None)
                    st.rerun()

        st.markdown('<p class="hint" style="margin:8px 0 2px;border-top:1px solid '
                    'var(--line);padding-top:8px;"><b>Or sketch it by hand</b> with '
                    'dimensions:</p>', unsafe_allow_html=True)

        _pp = st.selectbox("Quick start", list(_PART_PRESETS.keys()), index=0,
                           key="car3d_cp_preset")
        if st.session_state.get("_car3d_cp_preset_prev") != _pp:
            st.session_state._car3d_cp_preset_prev = _pp
            _seed = _PART_PRESETS.get(_pp)
            if _seed:
                st.session_state.car3d_cp_name = _seed["name"]
                st.session_state.car3d_cp_subsys = _seed["subsys"]
                st.session_state.car3d_cp_l = _seed["l_mm"]
                st.session_state.car3d_cp_w = _seed["w_mm"]
                st.session_state.car3d_cp_h = _seed["h_mm"]
                st.session_state.car3d_cp_x = _seed["x_mm"]
                st.session_state.car3d_cp_y = _seed["y_mm"]
                st.session_state.car3d_cp_z = _seed["z_mm"]
                st.session_state.car3d_cp_shape = _seed["shape"]
                st.rerun()

        _r1 = st.columns([3, 2, 1])
        _cp_name = _r1[0].text_input("Part name", key="car3d_cp_name")
        _cp_sub = _r1[1].selectbox(
            "Belongs to", _CP_SUBSYS, key="car3d_cp_subsys",
            help="Colours the part in this team\u2019s hue and lets the spotlight / "
                 "click-to-zoom treat it as that subsystem.")
        _cp_shape = _r1[2].selectbox("Shape", ["box", "cylinder"],
                                     key="car3d_cp_shape",
                                     help="Cylinder: length is L, diameter is W (e.g. a motor).")

        st.markdown(units_mod.ulabel(
                    '<p class="hint" style="margin:6px 0 2px;"><b>Size (mm)</b> '
                    '\u2014 L is fore\u2013aft, W is left\u2013right, H is up. For a '
                    'cylinder, L = length and W = diameter.</p>'),
                    unsafe_allow_html=True)
        _sz = st.columns(3)
        _cp_l = unum(_sz[0], "Length L (mm)", 1, 3000, 100, "mm",
                     step=5.0, key="car3d_cp_l")
        _cp_w = unum(_sz[1], "Width W (mm)", 1, 2000, 100, "mm",
                     step=5.0, key="car3d_cp_w")
        _cp_h = unum(_sz[2], "Height H (mm)", 1, 2000, 100, "mm",
                     step=5.0, key="car3d_cp_h")

        st.markdown('<p class="hint" style="margin:6px 0 2px;"><b>Position of its '
                    'centre</b> \u2014 x: \u2212 toward rear axle / + toward '
                    'front, y: + to the right, z: up from the ground. Leave at 0,0,250 '
                    'and nudge from there.</p>', unsafe_allow_html=True)
        _ps = st.columns(3)
        _cp_x = unum(_ps[0], "Centre x (mm)", -1500, 1500, 0, "mm",
                     step=10.0, key="car3d_cp_x")
        _cp_y = unum(_ps[1], "Centre y (mm)", -900, 900, 0, "mm",
                     step=10.0, key="car3d_cp_y")
        _cp_z = unum(_ps[2], "Centre z (mm)", 0, 1500, 250, "mm",
                     step=10.0, key="car3d_cp_z")

        # Live fit read on the part being entered — answers "does it fit?" BEFORE
        # you even add it, against the car's wheelbase/track/hoop-height envelope.
        try:
            _vp_fit = VehicleParams(**{k: v for k, v in st.session_state.vp.items()
                                       if k in set(VehicleParams.__dataclass_fields__.keys())})
        except Exception:
            _vp_fit = VehicleParams()
        _draft = dict(name=_cp_name, subsys=_cp_sub, l_mm=_cp_l, w_mm=_cp_w,
                      h_mm=_cp_h, x_mm=_cp_x, y_mm=_cp_y, z_mm=_cp_z, shape=_cp_shape)
        _fit = fullcar_mod.custom_part_fit(_vp_fit, _draft)
        _fit_color = {"ok": "#5ad17a", "tight": "#ffd166", "over": "#ff6b5a"}[_fit["status"]]
        _fit_word = {"ok": "Fits the envelope", "tight": "Tight \u2014 check it",
                     "over": "Pokes outside the car"}[_fit["status"]]
        st.markdown(
            f'<div style="border:1px solid var(--line);border-left:4px solid '
            f'{_fit_color};border-radius:8px;padding:8px 12px;margin:4px 0;">'
            f'<b style="color:{_fit_color};">{_fit_word}.</b> '
            f'<span style="font-size:.9rem;">' + "; ".join(_fit["messages"]) +
            '.</span><br><span class="hint" style="font-size:.82rem;">Quick '
            'envelope read against wheelbase, track and hoop height \u2014 not a '
            'collision check. Confirm real clearances in INTEGRATION.</span></div>',
            unsafe_allow_html=True)

        _ab = st.columns([1, 1, 3])
        if _ab[0].button("Add to car", key="car3d_cp_add", type="primary"):
            st.session_state.car3d_custom_parts.append(dict(_draft))
            st.session_state.car3d_focus = _cp_sub if _cp_sub != "(custom / unassigned)" else None
            st.rerun()
        if _ab[1].button("Clear all", key="car3d_cp_clearall",
                         disabled=not st.session_state.car3d_custom_parts):
            st.session_state.car3d_custom_parts = []
            st.rerun()

        # The parts already on the car, each removable. Keeps the list honest and
        # lets a team pull a part once they've seen it doesn't belong there.
        if st.session_state.car3d_custom_parts:
            st.markdown('<p class="hint" style="margin:8px 0 2px;"><b>On the car '
                        'now:</b></p>', unsafe_allow_html=True)
            for _ci, _cpd in enumerate(list(st.session_state.car3d_custom_parts)):
                _lc = st.columns([5, 1])
                _tag = (' <span style="color:#ffd166;">· awaiting CAD</span>'
                        if _cpd.get("provisional") else '')
                _is_mesh = _cpd.get("shape") == "mesh" and _cpd.get("mesh")
                _mtag = (' <span style="color:#37e0d0;">· CAD mesh</span>'
                         if _is_mesh else '')
                _f = lambda v: units_mod.from_metric(float(v), "mm")
                _ul = units_mod.label("mm")
                _lc[0].markdown(
                    f'<span style="font-size:.9rem;">\u2022 <b>{_cpd["name"]}</b> '
                    f'({_cpd["subsys"]}) \u2014 {_f(_cpd.get("l_mm",0)):.0f}\u00d7'
                    f'{_f(_cpd.get("w_mm",0)):.0f}\u00d7{_f(_cpd.get("h_mm",0)):.0f} {_ul} @ '
                    f'({_f(_cpd.get("x_mm",0)):.0f}, {_f(_cpd.get("y_mm",0)):.0f}, '
                    f'{_f(_cpd.get("z_mm",0)):.0f}){_mtag}{_tag}</span>',
                    unsafe_allow_html=True)
                if _lc[1].button("Remove", key=f"car3d_cp_rm_{_ci}"):
                    st.session_state.car3d_custom_parts.pop(_ci)
                    st.rerun()
                # Orientation + nudge for imported CAD meshes. The library
                # autosync places CAD with yaw 0 / z-up; when a frame comes in
                # BACKWARDS or lying on its side, these fix it without
                # re-exporting. Mutations land in session_state before the
                # figure builds (the car draws into _car_slot after this
                # section), so they take effect on the same run. Keys use the
                # library id where present so state survives list reordering.
                if _is_mesh:
                    _pk = str(_cpd.get("lib_id") or f"idx{_ci}")
                    _oc = st.columns([1.1, 1.1, 1.8, 1.3, 1.3, 1.3])
                    if _oc[0].button("↻ 180°", key=f"car3d_cp_flip_{_pk}",
                                     help="Spin this CAD half a turn about z — "
                                          "the fix when an imported frame "
                                          "reads backwards on the car."):
                        _cpd["yaw_deg"] = (float(_cpd.get("yaw_deg", 0.0)
                                                 or 0.0) + 180.0) % 360.0
                    if _oc[1].button("↻ +90°", key=f"car3d_cp_yaw90_{_pk}",
                                     help="Rotate 90° about z (vertical)."):
                        _cpd["yaw_deg"] = (float(_cpd.get("yaw_deg", 0.0)
                                                 or 0.0) + 90.0) % 360.0
                    _AXES = ["z_up", "y_up", "x_up"]
                    _ax_now = _cpd.get("axis_map", "z_up")
                    _ax_new = _oc[2].selectbox(
                        "Up axis", _AXES,
                        index=_AXES.index(_ax_now if _ax_now in _AXES
                                          else "z_up"),
                        key=f"car3d_cp_ax_{_pk}",
                        help="If the part lies on its side, the CAD was "
                             "exported with a different up axis — switch it "
                             "here (SolidWorks exports are often y-up).")
                    if _ax_new != _ax_now:
                        _cpd["axis_map"] = _ax_new
                    for _col, _dk, _dlbl, _dhelp in (
                            (_oc[3], "dx_mm", "Δx mm", "Nudge fore(+)/aft(−)"),
                            (_oc[4], "dy_mm", "Δy mm", "Nudge right(+)/left(−)"),
                            (_oc[5], "dz_mm", "Δz mm", "Nudge up(+)/down(−)")):
                        _dv = _col.number_input(
                            _dlbl, min_value=-2000.0, max_value=2000.0,
                            value=float(_cpd.get(_dk, 0.0) or 0.0), step=10.0,
                            key=f"car3d_cp_{_dk}_{_pk}", help=_dhelp)
                        if _dv != float(_cpd.get(_dk, 0.0) or 0.0):
                            _cpd[_dk] = float(_dv)
