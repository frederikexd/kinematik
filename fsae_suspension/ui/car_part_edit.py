# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/car_part_edit.py — move and resize a part of the car
# ============================================================================
"""The Car tab: change the position and size of a part on the 3D car."""
from __future__ import annotations


def render(app, _PART_EDIT, _clear_ov_widgets):
    """Draw the panel. Offsets in mm, scale factors unitless."""
    import streamlit as st
    unum = app.unum

    with st.expander("Edit parts — size & position", expanded=False):
        st.markdown(
            '<p class="hint">Nudge any part\u2019s <b>location</b> (x: rear\u2194front, '
            'y: left\u2194right, z: down\u2194up, in mm) and its <b>size</b> right '
            'beside it (uniform, or per-axis under \u201cAdvanced\u201d). These are '
            'view overrides on top of your subsystem numbers \u2014 they move and '
            'resize the body in the model without changing any declared '
            'engineering value. Tires and brake discs resize at all four corners '
            'at once.</p>', unsafe_allow_html=True)

        _ep1, _ep2 = st.columns([3, 1])
        _part = _ep1.selectbox("Part", list(_PART_EDIT.keys()), key="car3d_editpart")
        if _ep2.button("Reset all parts", key="car3d_ov_resetall",
                       help="Clear every part override and return all parts to "
                            "their computed size and place."):
            _clear_ov_widgets(_PART_EDIT.keys())
            st.session_state.car3d_overrides = {}
            st.rerun()

        _cur = dict(st.session_state.car3d_overrides.get(_part, {}))
        _adv = st.checkbox("Advanced (per-axis scale)", key="car3d_ov_adv",
                           value=any(k in _cur for k in ("sx", "sy", "sz")))

        # Location on the left, size on the right — the two live side by side.
        _loc_col, _size_col = st.columns(2)

        with _loc_col:
            st.markdown('<p class="hint" style="margin-bottom:2px;"><b>Location'
                        '</b></p>', unsafe_allow_html=True)
            _dx = unum(st, "Move x (mm)", -1500, 1500,
                       float(_cur.get("dx", 0.0)), "mm", step=10.0,
                       key=f"car3d_ov_dx_{_part}")
            _dy = unum(st, "Move y (mm)", -1500, 1500,
                       float(_cur.get("dy", 0.0)), "mm", step=10.0,
                       key=f"car3d_ov_dy_{_part}")
            _dz = unum(st, "Move z (mm)", -1500, 1500,
                       float(_cur.get("dz", 0.0)), "mm", step=10.0,
                       key=f"car3d_ov_dz_{_part}")

        _new = dict(dx=_dx, dy=_dy, dz=_dz)

        with _size_col:
            st.markdown('<p class="hint" style="margin-bottom:2px;"><b>Size</b>'
                        '</p>', unsafe_allow_html=True)
            if _adv:
                _sx = st.number_input(
                    "Scale x", value=float(_cur.get("sx", _cur.get("scale", 1.0))),
                    min_value=0.2, max_value=4.0, step=0.05,
                    key=f"car3d_ov_sx_{_part}")
                _sy = st.number_input(
                    "Scale y", value=float(_cur.get("sy", _cur.get("scale", 1.0))),
                    min_value=0.2, max_value=4.0, step=0.05,
                    key=f"car3d_ov_sy_{_part}")
                _sz = st.number_input(
                    "Scale z", value=float(_cur.get("sz", _cur.get("scale", 1.0))),
                    min_value=0.2, max_value=4.0, step=0.05,
                    key=f"car3d_ov_sz_{_part}")
                _new.update(sx=_sx, sy=_sy, sz=_sz)
            else:
                _scl = st.slider(
                    "Size (uniform scale)", min_value=0.2, max_value=4.0,
                    value=float(_cur.get("scale", _cur.get("sx", 1.0))),
                    step=0.05, key=f"car3d_ov_scale_{_part}")
                _new["scale"] = _scl

        if st.button(f"Reset \u201c{_part}\u201d", key=f"car3d_ov_reset_{_part}"):
            st.session_state.car3d_overrides.pop(_part, None)
            _clear_ov_widgets([_part])
            st.rerun()

        # Persist only meaningful (non-identity) overrides so the dict stays clean.
        _is_identity = (_new.get("dx", 0) == 0 and _new.get("dy", 0) == 0
                        and _new.get("dz", 0) == 0
                        and all(_new.get(k, 1.0) == 1.0
                                for k in ("scale", "sx", "sy", "sz") if k in _new))
        if _is_identity:
            st.session_state.car3d_overrides.pop(_part, None)
        else:
            st.session_state.car3d_overrides[_part] = _new

        _active = st.session_state.car3d_overrides
        if _active:
            st.markdown('<p class="hint" style="margin-bottom:2px;">Active part '
                        'overrides:</p>', unsafe_allow_html=True)
            _summ = []
            for _pn, _o in _active.items():
                _mv = [f"{ax}{_o[k]:+.0f}" for ax, k in
                       (("x", "dx"), ("y", "dy"), ("z", "dz"))
                       if _o.get(k)]
                if "scale" in _o and _o["scale"] != 1.0:
                    _mv.append(f"×{_o['scale']:.2f}")
                for ax, k in (("sx", "sx"), ("sy", "sy"), ("sz", "sz")):
                    if _o.get(k, 1.0) != 1.0:
                        _mv.append(f"{ax}×{_o[k]:.2f}")
                _summ.append(f"<b>{_pn}</b>: {', '.join(_mv) if _mv else 'none'}")
            st.markdown('<p class="hint">' + " &nbsp;·&nbsp; ".join(_summ) + '</p>',
                        unsafe_allow_html=True)
