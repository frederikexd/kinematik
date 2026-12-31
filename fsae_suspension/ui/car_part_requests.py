# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/car_part_requests.py — parts you are still waiting for, in the Car tab
# ============================================================================
"""The Car tab: a stand-in for a part another subteam still has to deliver, and the list of open requests."""
from __future__ import annotations


def render(app, lib, _CP_SUBSYS, _open_reqs):
    """Draw the panel. Positions and sizes in mm, masses in kg. `_open_reqs` are the requests that are not done yet."""
    import datetime as _datetime
    import streamlit as st
    from suspension import chassis as chassis_mod
    from suspension import fullcar3d as fullcar_mod
    from suspension import interfaces as interfaces_mod
    from suspension import units as units_mod
    from suspension.dynamics import VehicleParams
    unum = app.unum
    _part_tools_slot = lib.part_tools_slot

    with _part_tools_slot("parttool_wait").expander(
            "⏳  Waiting on a part? Place a stand-in so you're not blocked"
            + (f"  ·  {len(_open_reqs)} open" if _open_reqs else ""),
            expanded=False):
        st.markdown(
            '<p class="hint">A part stuck in someone else\u2019s CAD shouldn\u2019t '
            'freeze your work. Put your <b>best-guess</b> size and position here and '
            'a clearly-marked translucent stand-in goes on the car right away, so '
            'you can keep packaging around it. When the real CAD lands, attach it to '
            'this request \u2014 it reads the true L\u00d7W\u00d7H automatically, '
            'warns you if it\u2019s a different size or looks <b>mirrored</b> from '
            'your guess, and swaps the stand-in for the real part without losing the '
            'spot you placed it.</p>', unsafe_allow_html=True)

        # Seed the request-form fields once so a "suggest" button can fill them
        # (a widget can't take both value= and a session_state-owned key).
        _RQ_DEFAULTS = dict(car3d_rq_l=200.0, car3d_rq_w=150.0, car3d_rq_h=100.0,
                            car3d_rq_x=0.0, car3d_rq_y=0.0, car3d_rq_z=250.0)
        for _k, _v in _RQ_DEFAULTS.items():
            if _k not in st.session_state:
                st.session_state[_k] = _v

        _rq = st.columns([3, 2, 2])
        _rq_name = _rq[0].text_input("Part you're waiting on", key="car3d_rq_name",
                                     placeholder="e.g. Radiator core")
        _rq_sub = _rq[1].selectbox("For subsystem", _CP_SUBSYS, key="car3d_rq_subsys")
        _rq_owner = _rq[2].text_input("Owed by (team / person)", key="car3d_rq_owner",
                                      placeholder="e.g. Powertrain / Joe")

        # ---- FALLBACK: no idea how big it should be? Let the system propose a
        # target. This is the deepest version of the unblock — a team that can't
        # even guess gets car-scaled x/y/z dimensions to design TOWARD, derived
        # from this car's wheelbase/track/tyre and FSAE-typical proportions.
        _sg1, _sg2 = st.columns([2, 3])
        if _sg1.button("💡 Suggest target dimensions", key="car3d_rq_suggest",
                       help="No guess? Fill the boxes with a size the car can "
                            "actually fit for this subsystem — a number to strive "
                            "toward until the real part exists."):
            try:
                _vp_sg = VehicleParams(**{k: v for k, v in st.session_state.vp.items()
                                          if k in set(VehicleParams.__dataclass_fields__.keys())})
            except Exception:
                _vp_sg = VehicleParams()
            _sub_for = _rq_sub if _rq_sub != "(custom / unassigned)" else "chassis"
            try:
                _led_sg = interfaces_mod.IntegrationLedger.from_dict(st.session_state.ledger)
            except Exception:
                _led_sg = None
            _sg = fullcar_mod.suggest_part_geometry(_vp_sg, _sub_for, ledger=_led_sg)
            st.session_state.car3d_rq_l = float(_sg["l_mm"])
            st.session_state.car3d_rq_w = float(_sg["w_mm"])
            st.session_state.car3d_rq_h = float(_sg["h_mm"])
            st.session_state.car3d_rq_x = float(_sg["x_mm"])
            st.session_state.car3d_rq_y = float(_sg["y_mm"])
            st.session_state.car3d_rq_z = float(_sg["z_mm"])
            st.session_state.car3d_rq_suggest_basis = _sg
            st.rerun()

        _sgb = st.session_state.get("car3d_rq_suggest_basis")
        if _sgb:
            _decl = (" Kept your declared " + "/".join(_sgb["from_declared"])
                     + " from the ledger." if _sgb.get("from_declared") else "")
            _sg2.markdown(
                '<div style="border:1px solid var(--line);border-left:4px solid '
                '#9b8cff;border-radius:8px;padding:6px 12px;margin-top:26px;">'
                '<span style="font-size:.86rem;"><b>Suggested target</b> '
                f'\u2014 {_sgb["l_mm"]:.0f}\u00d7{_sgb["w_mm"]:.0f}\u00d7{_sgb["h_mm"]:.0f} '
                'mm. <span class="hint">' + "; ".join(_sgb["basis"]) + "." + _decl +
                ' A goal to build toward, not a spec.</span></span></div>',
                unsafe_allow_html=True)

        st.markdown('<p class="hint" style="margin:6px 0 2px;"><b>Best-guess size '
                    '(mm)</b> \u2014 a rough box is fine, or use the suggestion above; '
                    'you\u2019ll replace it with the real one.</p>',
                    unsafe_allow_html=True)
        _rs = st.columns(3)
        _rq_l = unum(_rs[0], "Guess L (mm)", 1, 3000, 100, "mm",
                     step=5.0, key="car3d_rq_l")
        _rq_w = unum(_rs[1], "Guess W (mm)", 1, 2000, 100, "mm",
                     step=5.0, key="car3d_rq_w")
        _rq_h = unum(_rs[2], "Guess H (mm)", 1, 2000, 100, "mm",
                     step=5.0, key="car3d_rq_h")
        _rp = st.columns(3)
        _rq_x = unum(_rp[0], "Centre x (mm)", -1500, 1500, 0, "mm",
                     step=10.0, key="car3d_rq_x")
        _rq_y = unum(_rp[1], "Centre y (mm)", -900, 900, 0, "mm",
                     step=10.0, key="car3d_rq_y")
        _rq_z = unum(_rp[2], "Centre z (mm)", 0, 1500, 250, "mm",
                     step=10.0, key="car3d_rq_z")

        if st.button("Place stand-in & log the request", key="car3d_rq_add",
                     type="primary"):
            _pid = (f"req_{len(st.session_state.car3d_part_requests)}"
                    f"_{_datetime.datetime.now().strftime('%H%M%S%f')}")
            _stand = dict(name=(_rq_name.strip() or "Awaited part"),
                          subsys=_rq_sub, l_mm=_rq_l, w_mm=_rq_w, h_mm=_rq_h,
                          x_mm=_rq_x, y_mm=_rq_y, z_mm=_rq_z, shape="box",
                          provisional=True, req_id=_pid)
            st.session_state.car3d_custom_parts.append(_stand)
            st.session_state.car3d_part_requests.append(dict(
                req_id=_pid, name=_stand["name"], subsys=_rq_sub,
                owner=_rq_owner.strip(), guess=dict(l_mm=_rq_l, w_mm=_rq_w, h_mm=_rq_h),
                suggested=bool(_sgb),
                placed_on=_datetime.date.today().isoformat(), resolved=False))
            st.session_state.car3d_focus = (_rq_sub if _rq_sub != "(custom / unassigned)"
                                            else None)
            st.session_state.pop("car3d_rq_suggest_basis", None)
            st.rerun()

        # ---- open requests: each can take the real CAD and be reconciled ---- #
        if _open_reqs:
            st.markdown('<p class="hint" style="margin:10px 0 4px;"><b>Open requests '
                        '\u2014 attach the CAD when it arrives:</b></p>',
                        unsafe_allow_html=True)
        for _req in _open_reqs:
            _rid = _req["req_id"]
            _g = _req.get("guess", {})
            st.markdown(
                f'<div style="border:1px solid var(--line);border-left:4px solid '
                f'#ffd166;border-radius:8px;padding:8px 12px;margin:4px 0;">'
                f'<b>{_req["name"]}</b> \u2014 for <i>{_req["subsys"]}</i>'
                + (f', owed by <b>{_req["owner"]}</b>' if _req.get("owner") else '')
                + f' \u00b7 stand-in {units_mod.from_metric(_g.get("l_mm",0),"mm"):.0f}\u00d7{units_mod.from_metric(_g.get("w_mm",0),"mm"):.0f}'
                f'\u00d7{units_mod.from_metric(_g.get("h_mm",0),"mm"):.0f} {units_mod.label("mm")} \u00b7 since {_req.get("placed_on","")}'
                '</div>', unsafe_allow_html=True)

            _cad = st.file_uploader(
                f"Drop the real CAD for \u201c{_req['name']}\u201d (STEP / STL / OBJ / GLB)",
                type=["step", "stp", "stl", "obj", "glb"],
                key=f"car3d_rq_cad_{_rid}")
            if _cad is not None:
                try:
                    import tempfile as _tf, os as _os
                    _sfx = "." + _cad.name.split(".")[-1]
                    with _tf.NamedTemporaryFile(delete=False, suffix=_sfx) as _f:
                        _f.write(_cad.getbuffer())
                        _cad_path = _f.name
                    with st.spinner("Reading the arrived CAD…"):
                        _payload_r = chassis_mod.load_part_mesh(_cad_path, max_faces=4000)
                    _os.unlink(_cad_path)
                    _real = dict(l_mm=_payload_r["size_mm"][0],
                                 w_mm=_payload_r["size_mm"][1],
                                 h_mm=_payload_r["size_mm"][2],
                                 centre_mm=[0.0, 0.0, 0.0])
                    _rec = fullcar_mod.reconcile_part(_g, _real)
                    _col = {"match": "#5ad17a", "resize": "#ffd166",
                            "mirrored": "#ff6b5a", "new": "#5ad17a"}[_rec["status"]]
                    _word = {"match": "Matches your stand-in",
                             "resize": "Different size than your guess",
                             "mirrored": "Looks mirrored / wrong orientation",
                             "new": "Placing the real part"}[_rec["status"]]
                    st.markdown(
                        f'<div style="border:1px solid var(--line);border-left:4px '
                        f'solid {_col};border-radius:8px;padding:8px 12px;margin:4px 0;">'
                        f'<b style="color:{_col};">{_word}.</b> '
                        f'<span style="font-size:.9rem;">Real part reads '
                        f'<b>{units_mod.from_metric(_real["l_mm"],"mm"):.0f}\u00d7{units_mod.from_metric(_real["w_mm"],"mm"):.0f}'
                        f'\u00d7{units_mod.from_metric(_real["h_mm"],"mm"):.0f} {units_mod.label("mm")}</b> ({_payload_r["triangles"]} '
                        f'triangles). ' + " ".join(_rec["messages"])
                        + ' The real geometry will replace the stand-in box.'
                        + '</span></div>', unsafe_allow_html=True)

                    _kx = st.checkbox("Keep my stand-in's position (recommended)",
                                      value=True, key=f"car3d_rq_keep_{_rid}")
                    _ax_r = st.selectbox(
                        "Up axis in CAD", ["z_up", "y_up", "x_up"],
                        key=f"car3d_rq_axis_{_rid}",
                        help="If the part comes in lying on its side, switch this.")
                    if st.button(f"Confirm & replace stand-in for \u201c{_req['name']}\u201d",
                                 key=f"car3d_rq_confirm_{_rid}", type="primary"):
                        # Turn the stand-in into the confirmed REAL MESH, in place.
                        for _p in st.session_state.car3d_custom_parts:
                            if _p.get("req_id") == _rid:
                                _p["shape"] = "mesh"
                                _p["mesh"] = _payload_r
                                _p["axis_map"] = _ax_r
                                _p["yaw_deg"] = 0.0
                                _p["mesh_scale"] = 1.0
                                _p["l_mm"] = _real["l_mm"]
                                _p["w_mm"] = _real["w_mm"]
                                _p["h_mm"] = _real["h_mm"]
                                _p["provisional"] = False
                                break
                        _req["resolved"] = True
                        _req["real"] = _real
                        _req["verdict"] = _rec["status"]
                        st.session_state.car3d_focus = (
                            _req["subsys"] if _req["subsys"] != "(custom / unassigned)"
                            else None)
                        st.rerun()
                except Exception as _ce:
                    st.error(
                        "Couldn't read that CAD (" + str(_ce) + "). STEP is most "
                        "reliable; if it's a STEP make sure cascadio is installed. "
                        "You can keep using the stand-in meanwhile.")

            _rcols = st.columns([1, 4])
            if _rcols[0].button("Cancel request", key=f"car3d_rq_cancel_{_rid}"):
                st.session_state.car3d_custom_parts = [
                    _p for _p in st.session_state.car3d_custom_parts
                    if _p.get("req_id") != _rid]
                st.session_state.car3d_part_requests = [
                    _r for _r in st.session_state.car3d_part_requests
                    if _r["req_id"] != _rid]
                st.rerun()

        # Resolved history — a short record of which guesses were right, and which
        # handoffs came back mirrored/resized, so the team sees its own pattern.
        _done = [r for r in st.session_state.car3d_part_requests if r.get("resolved")]
        if _done:
            st.markdown('<p class="hint" style="margin:10px 0 2px;"><b>Resolved:'
                        '</b></p>', unsafe_allow_html=True)
            for _r in _done:
                _vc = {"match": "#5ad17a", "resize": "#ffd166",
                       "mirrored": "#ff6b5a", "new": "#5ad17a"}.get(
                    _r.get("verdict", "match"), "#8d99a6")
                st.markdown(
                    f'<span style="font-size:.88rem;">\u2713 <b>{_r["name"]}</b> '
                    f'(<span style="color:{_vc};">{_r.get("verdict","resolved")}</span>) '
                    f'\u2014 now confirmed on the car.</span>', unsafe_allow_html=True)
