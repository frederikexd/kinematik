# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/car_figure.py — the 3D car itself
# ============================================================================
"""The Car tab: builds the 3D car from the live numbers and draws it."""
from __future__ import annotations


def render(app, lib, kin, _topo_labels, _car_slot, _highlight, _part_overrides, _show_aero, _show_body, _show_brakes, _show_cool, _show_el, _show_floor, _show_mounts, _show_pt, _show_tires, _tire_w):
    """Draw the car into `_car_slot`. Tire width in mm; the `_show_*` switches say which layers to draw. `kin` is the suspension
    solution, `_topo_labels` the names of the suspension types."""
    import streamlit as st
    from suspension import Hardpoints
    from suspension import fullcar3d as fullcar_mod
    from suspension import interfaces as interfaces_mod
    from suspension import units as units_mod
    from suspension.dynamics import VehicleParams
    get_store = app.get_store
    _lib_autosync = lib.lib_autosync
    _lib_snap_overrides = lib.lib_snap_overrides

    with _car_slot:
      try:
          _vp_fields_car = set(VehicleParams.__dataclass_fields__.keys())
          _vp_kwargs_car = {k: v for k, v in st.session_state.vp.items()
                            if k in _vp_fields_car}
          _vp_car = VehicleParams(**_vp_kwargs_car)
          _led_car = interfaces_mod.IntegrationLedger.from_dict(st.session_state.ledger)

          # Reflect the CHOSEN suspension architecture. For double wishbone we hand
          # the renderer the live Hardpoints; for every other topology we hand it
          # the already-solved topology-aware kinematics (`kin`), which reports its
          # own member set. `kin` and `_topo` are the live objects the whole app is
          # running on, so the full car always matches the topology in the sidebar.
          _topo_now = st.session_state.get("topology", "double_wishbone")
          _topo_lbl = _topo_labels.get(_topo_now, _topo_now)
          if _topo_now == "double_wishbone":
              _hp_car = Hardpoints.from_dict(st.session_state.hp)
              _car_kwargs = dict(hp_front=_hp_car)
          else:
              # `kin` is the GenericKinematics solved above for this topology.
              _car_kwargs = dict(corner_front=kin)

          # The clicked part (if any) drives both the spotlight and the camera
          # zoom. A click from a previous run is stored in car3d_focus; choosing a
          # subsystem in the spotlight picker also zooms to it. "(whole car)"
          # clears the zoom back to the wide shot.
          _focus = st.session_state.get("car3d_focus")
          if _highlight:
              _focus = _highlight
          # A CAD part that replaces a subsystem hides ALL that subsystem's dummy
          # bodies (its draw-names). Other subsystems stay on as dummy
          # suggestions. Build the suppression sets from every custom part.
          # Library ⇄ 3D autosync: the model mirrors the CAD library — parts
          # published in ANY session appear, deleted ones eject their dummy back.
          try:
              _lib_autosync(get_store())
          except Exception:
              pass
          _suppress = set()
          _suppress_parts = set()
          for _p in st.session_state.get("car3d_custom_parts", []):
              if _p.get("replaces_subsys"):
                  _suppress.add(_p["replaces_subsys"])
              for _dn in (_p.get("replaces_drawnames") or []):
                  _suppress_parts.add(_dn)
              # Back-compat with any single-draw-name parts (older sessions).
              if _p.get("replaces_drawname"):
                  _suppress_parts.add(_p["replaces_drawname"])
              if _p.get("replaces_dummy"):
                  _suppress_parts.add(_p["replaces_dummy"])
          # --- Rebuild guard (WebGL/RAM leak fix, Python side) -------------- #
          # build_full_car_figure allocates large numpy vertex arrays for every
          # body on the car. A full rerun fires on every tab switch, slider nudge
          # and click, so rebuilding it unconditionally is what churns RAM. We
          # can't @st.cache_data it (its inputs are live kinematics/ledger
          # objects with methods — not reliably hashable), so instead we
          # fingerprint the handful of SCALAR inputs that actually change the
          # geometry and reuse the last figure (plus its side-effect box attrs)
          # when nothing relevant moved. Fully guarded: any hiccup falls straight
          # through to a normal rebuild, so correctness never depends on the memo.
          _cust_parts = st.session_state.get("car3d_custom_parts", [])
          _po_snap = _lib_snap_overrides(_part_overrides)
          _fig_car = None
          try:
              import json as _json
              _fp = _json.dumps({
                  "topo": _topo_lbl,
                  "flags": [bool(_show_tires), bool(_show_brakes),
                            bool(_show_aero), bool(_show_cool), bool(_show_pt),
                            bool(_show_el), bool(_show_body), bool(_show_floor)],
                  "focus": _focus, "tire_w": round(float(_tire_w), 3),
                  "po": _po_snap, "cust": _cust_parts,
                  "supp": sorted(_suppress),
                  "supp_parts": sorted(_suppress_parts),
                  "vp": getattr(_vp_car, "fingerprint", lambda: None)()
                        if hasattr(_vp_car, "fingerprint")
                        else [round(float(getattr(_vp_car, _a, 0.0)), 3)
                              for _a in ("wheelbase", "track_front",
                                         "track_rear")],
                  # Ledger is rebuilt fresh each rerun, so id() would never
                  # match; fingerprint its stable session-state source instead.
                  "led": st.session_state.get("ledger"),
                  "extra": sorted(_car_kwargs.keys()),
              }, sort_keys=True, default=str)
          except Exception:
              _fp = None
          _car3d_memo = st.session_state.get("_car3d_fig_memo")
          if (_fp is not None and _car3d_memo is not None
                  and _car3d_memo.get("fp") == _fp and _car3d_memo.get("fig") is not None):
              _fig_car = _car3d_memo["fig"]

          if _fig_car is None:
              _fig_car = fullcar_mod.build_full_car_figure(
                  vp=_vp_car, ledger=_led_car, topology_label=_topo_lbl,
                  show_tires=_show_tires, show_brakes=_show_brakes,
                  show_aero=_show_aero, show_cooling=_show_cool,
                  show_powertrain=_show_pt, show_electrics=_show_el,
                  show_bodywork=_show_body, show_floor=_show_floor,
                  highlight_subsystem=_focus,
                  focus_subsystem=_focus, tire_width_mm=float(_tire_w),
                  part_overrides=_po_snap,
                  custom_parts=_cust_parts,
                  suppress_subsystems=_suppress,
                  suppress_parts=_suppress_parts,
                  **_car_kwargs)
              # Keep only ONE figure in the memo (max_entries=1) so this can't
              # itself become a leak — the previous figure is dropped and freed.
              if _fp is not None:
                  st.session_state["_car3d_fig_memo"] = {"fp": _fp,
                                                         "fig": _fig_car}
          if getattr(_fig_car, "_skipped_parts", None):
              st.warning("Not drawn, because their data could not be read: "
                         + ", ".join(_fig_car._skipped_parts))
          # Stash the actual drawn part boxes so the CAD form (which runs before
          # this build on the next rerun) can fit a part to its REAL placeholder,
          # not just the rough anchor. Read from the prior run; refreshes on redraw.
          try:
              st.session_state.car3d_part_boxes = dict(_fig_car._part_boxes)
          except Exception:
              pass
          # Per-instance boxes (one per copy of a multi-corner body) feed the
          # CAD library's Fit forecast, so clearance / interference reasons
          # about a single tire, not a ring spanning the whole car.
          try:
              st.session_state.car3d_part_instances = dict(
                  _fig_car._part_instance_boxes)
          except Exception:
              pass

          # ---- Aero mount-point overlay (from the Mounting designer) ------ #
          # Anchored to the REAL drawn part boxes, so the anchors track wing
          # resizes and wheelbase changes. The element currently selected in
          # Aerodynamics → Mounting & bonding designer is emphasised, and its
          # mount COUNT there drives how many markers appear on that element.
          if _show_mounts:
              try:
                  _n_shown = _add_aero_mount_overlay(
                      _fig_car,
                      selected_el=st.session_state.get("aero_mnt_el"),
                      n_selected=st.session_state.get("aero_mnt_n"))
                  if _n_shown:
                      st.caption(
                          f"⚓ {_n_shown} aero mount points shown — gold diamonds; "
                          "dotted lines are the load path into primary structure "
                          "(front bulkhead, main hoop, lower rails). Size them in "
                          "Aerodynamics → Mounting & bonding designer.")
                  else:
                      st.caption(
                          "⚓ Mount points need a chassis body to anchor to — "
                          "turn the “Bodywork (spaceframe + hoops)” layer on, "
                          "or put a chassis CAD on the car, and they'll appear.")
              except Exception as _mnt_err:
                  st.caption(f"⚓ The aero mount points could not be drawn: {_mnt_err}")

          # ---- Assembly Completion Index (Master Assembly engine) --------- #
          # Volume-weighted share of the car's boundary volume occupied by
          # true CAD vs dummy placeholders, κ-discounted by fit confidence.
          # Live by design: dummy volumes track hardpoints, so the number
          # legitimately moves when geometry moves — signal, not a bug.
          try:
              from suspension import master_assembly as _ma_mod
              _aci_res = _ma_mod.aci_from_part_boxes(
                  getattr(_fig_car, "_part_boxes", {}) or {},
                  st.session_state.get("car3d_custom_parts", []))
              if _aci_res["total_volume_mm3"] > 0:
                  st.progress(
                      max(0.0, min(1.0, float(_aci_res["aci"]))),
                      text=(f"Assembly Completion Index · "
                            f"{_aci_res['aci'] * 100:.1f}%  ·  "
                            f"{_aci_res['n_cad']} of {_aci_res['n_slots']} "
                            f"bodies are true CAD (volume-weighted)"))
          except Exception:
              pass

          # Native Streamlit selection events (streamlit>=1.49): a click returns the
          # picked point, whose customdata carries the subsystem id we tagged each
          # body with. We store it and rerun so build_full_car_figure reframes the
          # camera onto that part — i.e. clicking a part auto-zooms.
          _sel = st.plotly_chart(_fig_car, width='stretch', key="car3d_plot",
                                 on_select="rerun",
                                 selection_mode=("points",),
                                 config={"scrollZoom": True, "displaylogo": False})
          st.markdown(
              f'<p class="hint" style="margin:2px 0 0;">Suspension: '
              f'<b>{_topo_lbl}</b>'
              + (f' · zoomed on <b>{_focus}</b> — click another part to move, or '
                 '“Reset zoom” to pull back.' if _focus else
                 ' · <b>click a part to zoom in.</b>')
              + '</p>', unsafe_allow_html=True)
          try:
              _pts = (_sel or {}).get("selection", {}).get("points", [])
          except Exception:
              _pts = []
          if _pts:
              # customdata is [subsystem, part_key, corner] per point. The
              # Full-car view zooms by SUBSYSTEM, so take element 0. Stay
              # backward-compatible with a bare-string customdata just in case.
              _cd = _pts[0].get("customdata")
              if isinstance(_cd, (list, tuple)):
                  _clicked = _cd[0][0] if (_cd and isinstance(_cd[0], (list, tuple))) else _cd[0]
              else:
                  _clicked = _cd
              if _clicked and _clicked != st.session_state.get("car3d_focus"):
                  st.session_state.car3d_focus = _clicked
                  st.rerun()

          # Live influence read-out + sizing notes, tucked away so the model
          # itself stays the focus. Open it when you want the detail.
          _rows = fullcar_mod.influence_summary(_vp_car, _led_car, topology_label=_topo_lbl)
          with st.expander("Live influence & sizing notes", expanded=False):
              st.markdown('<p class="hint" style="margin-bottom:4px;"><b>What each '
                          'subsystem\u2019s current declaration is doing to the model '
                          'right now:</b></p>', unsafe_allow_html=True)
              import pandas as _pd
              _df_inf = _pd.DataFrame(_rows)[["subsystem", "status", "detail"]]
              st.dataframe(_df_inf, hide_index=True, width='stretch')
              _uL = units_mod.label("mm")
              _wb = units_mod.from_metric(_vp_car.wheelbase, "mm")
              _tf = units_mod.from_metric(_vp_car.track_front, "mm")
              _tr = units_mod.from_metric(_vp_car.track_rear, "mm")
              st.markdown(
                  f'<p class="hint">Wheelbase <b>{_wb:.0f} {_uL}</b> · '
                  f'front/rear track <b>{_tf:.0f}/{_tr:.0f} {_uL}</b>. '
                  'Bodies with a declared envelope are drawn at their reserved size; bodies '
                  'sized from a performance number (downforce, power, airflow, brake torque) '
                  'are labelled "(sized from \u2026)" \u2014 they show direction of change, not '
                  'a CFD/analysis result. Declare masses + CG positions for every subsystem '
                  'in the INTEGRATION tab to make the gold CG marker reflect the real car.</p>',
                  unsafe_allow_html=True)
      except Exception as _e:
          st.error(f"Could not assemble the full-car view: {_e}")


#  Aero mount-point overlay for the full-car view. Companion to the AERO tab's
#  "Mounting & bonding designer": lights up WHERE each aero element attaches to
#  the chassis, anchored to the ACTUAL drawn geometry (the figure's _part_boxes),
#  so it stays put when the user resizes the wings or the wheelbase changes.
#  Markers are tagged customdata="aerodynamics" so clicking one zooms to the
#  aero package like clicking any other body. Load-path lines run from each
#  mount to the primary-structure target (front bulkhead, main hoop / rear
#  bulkhead, lower rails) — a visual restatement of the tab's rule of thumb:
#  aero mounts to the CHASSIS, never the bodywork.
def _add_aero_mount_overlay(fig, *, selected_el=None, n_selected=None):
    """Draw the aero mount points on the car figure (positions in mm). Returns how many were drawn."""
    import numpy as np
    import plotly.graph_objects as go
    import streamlit as st

    _pbx = getattr(fig, "_part_boxes", None) or {}
    _mono = _pbx.get("Space frame") or _pbx.get("Spaceframe") or _pbx.get("Monocoque")
    if not _mono:
        # The dummy chassis body wasn't drawn this render (Bodywork layer off,
        # typical once real chassis CAD replaces it). Anchor to the user's own
        # chassis part instead — its drawn box is in _part_boxes under the
        # part's name (provisional stand-ins draw with an “(awaiting CAD)”
        # suffix, so try both spellings).
        for _cp in st.session_state.get("car3d_custom_parts", []):
            if not (_cp.get("define_car") or _cp.get("lib_slot") == "Chassis"
                    or _cp.get("subsys") == "chassis"):
                continue
            _nm = str(_cp.get("name") or "")
            _mono = _pbx.get(_nm) or _pbx.get(_nm + " (awaiting CAD)")
            if _mono:
                break
    if not _mono:
        return 0
    _mc = np.array(_mono["centre"], float)
    _ms = np.array(_mono["size"], float)
    _x_front_bh = _mc[0] + _ms[0] / 2.0      # front bulkhead face
    _x_rear_bh = _mc[0] - _ms[0] / 2.0       # rear bulkhead face
    _z_rail = _mc[2] - _ms[2] / 2.0          # lower-rail height
    _hoop = _pbx.get("Roll hoop")

    _DEF_N = {"Front wing": 4, "Rear wing": 4,
              "Undertray / floor + diffuser": 8,
              "Sidepods / bodywork panels": 6}

    def _npts(el):
        if selected_el == el and n_selected:
            return max(2, int(n_selected))
        return _DEF_N[el]

    _sets = []   # (element, pts Nx3, path target per point or None, note)
    _fw = _pbx.get("Front wing")
    if _fw:
        c, s = np.array(_fw["centre"], float), np.array(_fw["size"], float)
        n = _npts("Front wing")
        ys = np.linspace(-0.35, 0.35, n) * s[1]
        pts = np.column_stack([np.full(n, c[0] - s[0] / 2.0), ys,
                               np.full(n, c[2] + s[2] * 0.25)])
        tgt = np.column_stack([np.full(n, _x_front_bh), ys * 0.5,
                               np.full(n, _mc[2])])
        _sets.append(("Front wing", pts, tgt,
                      "bracket / swan-neck to FRONT BULKHEAD"))
    _rw = _pbx.get("Rear wing")
    if _rw:
        c, s = np.array(_rw["centre"], float), np.array(_rw["size"], float)
        n = _npts("Rear wing")
        ys = np.linspace(-0.30, 0.30, n) * s[1]
        pts = np.column_stack([np.full(n, c[0]), ys,
                               np.full(n, c[2] - s[2] / 2.0)])
        # target: main hoop top if drawn, else rear bulkhead top
        if _hoop:
            hc = np.array(_hoop["centre"], float)
            hs = np.array(_hoop["size"], float)
            tz, tx = hc[2] + hs[2] / 2.0, hc[0] - hs[0] * 0.3
        else:
            tz, tx = _mc[2] + _ms[2] / 2.0, _x_rear_bh
        tgt = np.column_stack([np.full(n, tx), ys * 0.6, np.full(n, tz)])
        _sets.append(("Rear wing", pts, tgt,
                      "upright / swan-neck to MAIN HOOP + rear bulkhead"))
    # Undertray rails: the floor bolts to the chassis lower rails themselves —
    # mounts alternate left/right along the monocoque bottom edge, no path line.
    n = _npts("Undertray / floor + diffuser")
    xs = np.linspace(_mc[0] - 0.45 * _ms[0], _mc[0] + 0.45 * _ms[0], n)
    ys = np.where(np.arange(n) % 2 == 0, 1.0, -1.0) * (_ms[1] / 2.0) * 0.95
    pts = np.column_stack([xs, ys, np.full(n, _z_rail)])
    _sets.append(("Undertray / floor + diffuser", pts, None,
                  "rubber-isolated tab on LOWER RAIL"))
    _sp = _pbx.get("Sidepod (cooling)")
    if _sp:
        c, s = np.array(_sp["centre"], float), np.array(_sp["size"], float)
        n = _npts("Sidepods / bodywork panels")
        half = max(2, n // 2)
        xs = np.tile(np.linspace(c[0] - 0.35 * s[0], c[0] + 0.35 * s[0], half), 2)[:n]
        ys = np.concatenate([np.full(half, s[1] / 2.0 * 0.9),
                             np.full(half, -s[1] / 2.0 * 0.9)])[:n]
        pts = np.column_stack([xs, ys, np.full(n, c[2] + s[2] / 2.0)])
        tgt = np.column_stack([xs, np.sign(ys) * (_ms[1] / 2.0),
                               np.full(n, _mc[2])])
        _sets.append(("Sidepods / bodywork panels", pts, tgt,
                      "DZUS / quarter-turn to chassis tab"))

    _total = 0
    for _el, _p, _t, _note in _sets:
        _is_sel = (selected_el == _el)
        _n = len(_p)
        fig.add_trace(go.Scatter3d(
            x=_p[:, 0], y=_p[:, 1], z=_p[:, 2], mode="markers",
            name=f"⚓ {_el} mounts",
            marker=dict(size=(9 if _is_sel else 6),
                        color="#ffd93b",
                        opacity=(1.0 if _is_sel else 0.55),
                        symbol="diamond",
                        line=dict(color="#ffffff",
                                  width=(2 if _is_sel else 0))),
            customdata=[["aerodynamics", _el, ""]] * _n,
            hovertemplate=(f"<b>{_el}</b> — mount %{{pointNumber}}"
                           f" of {_n}<br>{_note}<extra></extra>"),
            showlegend=True))
        if _t is not None:
            lx, ly, lz = [], [], []
            for _i in range(_n):
                lx += [_p[_i, 0], _t[_i, 0], None]
                ly += [_p[_i, 1], _t[_i, 1], None]
                lz += [_p[_i, 2], _t[_i, 2], None]
            fig.add_trace(go.Scatter3d(
                x=lx, y=ly, z=lz, mode="lines",
                line=dict(color="#ffd93b", width=(5 if _is_sel else 2),
                          dash="dot"),
                opacity=(0.9 if _is_sel else 0.35),
                hoverinfo="skip", showlegend=False))
        _total += _n
    return _total
