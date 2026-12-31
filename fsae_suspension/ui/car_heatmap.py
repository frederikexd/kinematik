# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/car_heatmap.py — the car colored by heat, power or mass, in the Car tab
# ============================================================================
"""The Car tab, heatmap view: the same car, colored by a number from the integration ledger, with a magenta outline where a subsystem
asks for more than the car can carry."""
from __future__ import annotations


def render(app, kin, _topo_labels):
    """Draw the view (each layer shows its own unit)."""
    import streamlit as st
    from suspension import Hardpoints
    from suspension import fullcar3d as fullcar_mod
    from suspension import interfaces as interfaces_mod
    from suspension.dynamics import VehicleParams
    uval = app.uval

    _MK = {"Heat": "heat", "Electrical": "power", "Mass": "mass"}
    _mk_label = st.radio(
        "Metric", list(_MK.keys()), horizontal=True, key="heat3d_metric",
        help="Heat = waste heat each subsystem dumps (cooling has to remove it); "
             "Electrical = continuous LV draw (supply has to feed it); "
             "Mass = where the weight sits (drives CG and the mass budget).")
    _metric = _MK[_mk_label]

    try:
        _vp_fields_h = set(VehicleParams.__dataclass_fields__.keys())
        _vp_kwargs_h = {k: v for k, v in st.session_state.vp.items()
                        if k in _vp_fields_h}
        _vp_h = VehicleParams(**_vp_kwargs_h)
        _led_h = interfaces_mod.IntegrationLedger.from_dict(st.session_state.ledger)

        _topo_now_h = st.session_state.get("topology", "double_wishbone")
        _topo_lbl_h = _topo_labels.get(_topo_now_h, _topo_now_h)
        if _topo_now_h == "double_wishbone":
            _car_kwargs_h = dict(hp_front=Hardpoints.from_dict(st.session_state.hp))
        else:
            _car_kwargs_h = dict(corner_front=kin)

        _hm = fullcar_mod.subsystem_metrics(_vp_h, _led_h, _metric)

        # If nothing's been declared for this metric yet, say so plainly — the
        # heatmap is only as good as the INTEGRATION numbers behind it.
        if not _hm["values"]:
            st.info(
                f"No **{_mk_label.lower()}** numbers declared yet. Enter "
                f"{'heat rejection' if _metric=='heat' else 'electrical draw' if _metric=='power' else 'subsystem masses'} "
                "for powertrain, cooling and electrics in the INTEGRATION tab and "
                "they'll light up here.")

        st.markdown(
            f'<p class="hint" style="margin:6px 0 8px;">Each body is shaded by its '
            f'<b>{_hm["label"].lower()}</b>. Cool = light load, hot = heavy load. '
            f'Bodies outlined in <span style="color:#ff2bd6;font-weight:600;">'
            f'magenta</span> exceed what the car can carry. {_hm["blurb"]}</p>',
            unsafe_allow_html=True)

        # Mirror the Full-car view: a CAD part that replaces a subsystem hides
        # that subsystem's dummy bodies here too, so the heatmap shades the real
        # geometry rather than a leftover placeholder.
        _suppress_h = set()
        _suppress_parts_h = set()
        for _p in st.session_state.get("car3d_custom_parts", []):
            if _p.get("replaces_subsys"):
                _suppress_h.add(_p["replaces_subsys"])
            for _dn in (_p.get("replaces_drawnames") or []):
                _suppress_parts_h.add(_dn)
            if _p.get("replaces_drawname"):
                _suppress_parts_h.add(_p["replaces_drawname"])
            if _p.get("replaces_dummy"):
                _suppress_parts_h.add(_p["replaces_dummy"])
        _fig_h = fullcar_mod.build_full_car_figure(
            vp=_vp_h, ledger=_led_h, topology_label=_topo_lbl_h,
            heatmap=_hm,
            custom_parts=st.session_state.get("car3d_custom_parts", []),
            part_overrides=dict(st.session_state.get("car3d_overrides", {})),
            suppress_subsystems=_suppress_h,
            suppress_parts=_suppress_parts_h,
            height=560, **_car_kwargs_h)
        st.plotly_chart(_fig_h, width='stretch', key="heat3d_plot",
                        config={"scrollZoom": True, "displaylogo": False})

        # ---- legend: colour ramp + the actual ranked numbers -------------- #
        _vmax = _hm["vmax"]
        _unit = _hm["unit"]
        _cap = _hm["capacity"]
        # gradient bar
        _stops = ", ".join(
            f"{fullcar_mod.heat_color(t / 10.0)} {t * 10}%"
            for t in range(11))
        _cap_txt = ""
        if _cap:
            if _metric == "heat":
                _cap_txt = (f" · cooling can move <b>{uval(_cap, 'm³/s', fmt='{:.3f}')}</b> of airflow")
            elif _metric == "power":
                _cap_txt = f" · LV supply <b>{_cap:.0f} W</b>"
            else:
                _cap_txt = f" · mass target <b>{uval(_cap, 'kg')}</b>"
        st.markdown(
            f'<div style="margin:6px 0 2px;">'
            f'<div style="height:12px;border-radius:6px;border:1px solid var(--line);'
            f'background:linear-gradient(90deg,{_stops});"></div>'
            f'<div class="hint" style="display:flex;justify-content:space-between;'
            f'margin-top:2px;"><span>0 {_unit}</span>'
            f'<span>peak {_vmax:.0f} {_unit}{_cap_txt}</span></div></div>',
            unsafe_allow_html=True)

        # ranked contributions (the "where is it" table)
        if _hm["values"]:
            _ranked = sorted(_hm["values"].items(), key=lambda kv: -kv[1])
            _total = sum(_hm["values"].values())
            import pandas as _pd_h
            _df_h = _pd_h.DataFrame([
                dict(Subsystem=s.replace("-", " ").title(),
                     **{_hm["label"]: f"{v:.0f} {_unit}"},
                     Share=f"{100*v/_total:.0f}%",
                     Status=("⚠ over budget" if _hm["over"].get(s) else "ok"))
                for s, v in _ranked])
            st.dataframe(_df_h, hide_index=True, width='stretch')
            st.markdown(
                f'<p class="hint" style="margin:2px 0 0;">Total declared '
                f'{_hm["label"].lower()}: <b>{_total:.0f} {_unit}</b>'
                + (f' against a {_cap:.0f} {_unit} budget.' if (_cap and _metric!="heat")
                   else '.') + '</p>', unsafe_allow_html=True)

        # ---- warnings straight from the ledger checks --------------------- #
        if _hm["warnings"]:
            st.markdown('<p class="hint" style="margin:8px 0 2px;"><b>What this '
                        'means for the car:</b></p>', unsafe_allow_html=True)
            for _w in _hm["warnings"]:
                _sev = _w.get("severity", "info")
                if _sev == "fail":
                    st.error(_w["message"])
                elif _sev == "warning":
                    st.warning(_w["message"])
                else:
                    st.info(_w["message"])
        elif _hm["values"]:
            st.success(
                f"No {_mk_label.lower()} conflicts flagged — declared "
                f"{_hm['label'].lower()} sits within the car's budget.")
    except Exception as _eh:
        st.error(f"Could not build the heatmap view: {_eh}")
