# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/kinematics.py — the Kinematics tab: the geometry editor and what the wheel does over its travel
# ============================================================================
"""The Kinematics tab: edit the hardpoints, then see camber, toe and motion ratio over the wheel travel. The math is in
suspension/kinematics.py. `app` is the app's own helpers (ui/shell.py)."""
from __future__ import annotations

# Per-topology definition of the upright/carrier mount points — the outboard
# joints where the links meet the upright. These are the points the mount-plate
# export cares about: the PCD is the span across them and the bolt count is how
# many there are. The wishbone path stays on the editable `hp` dict; every other
# architecture reads its live points from the solved mechanism (kin.named_points),
# so the panel now tracks the selected topology instead of always showing
# wishbone ball-joints. Each entry: (point-name-in-mechanism, human label,
# is_optional). The first two non-optional points define the PCD span.
_UPRIGHT_MOUNTS = {
    "macpherson_strut": [("lo", "Lower ball joint", False),
                         ("sl", "Strut lower mount", False),
                         ("tro", "Tie-rod outer", True)],
    "multilink": [("out0", "Lower-fore link end", False),
                  ("out2", "Upper-camber link end", False),
                  ("out4", "Toe-link end", True)],
    "trailing_arm": [("hub", "Arm-to-hub joint", False),
                     ("wc", "Wheel centre", False)],
    "semi_trailing_arm": [("hub", "Arm-to-hub joint", False),
                          ("wc", "Wheel centre", False)],
    "solid_axle": [("lout0", "Lower link end", False),
                   ("lout2", "Upper link end", False),
                   ("lat", "Lateral-device end", True)],
    "twist_beam": [("hubL", "Trailing-arm hub", False),
                   ("beamL", "Beam attach", False)],
    "truck_steer_linkage": [("sp", "Spindle joint", False),
                            ("sa", "Steering-arm joint", False),
                            ("tri", "Tie-rod inner", True)],
    "from_links": [("upper_outer", "Upper outer", False),
                   ("lower_outer", "Lower outer", False),
                   ("tie_rod_outer", "Tie-rod outer", True)],
}


def render(app, _CAPTURE_HEADING_KEY, _TOPO_LABELS, _U_LEN, _U_TRAVEL, _ad, _as, _mr, _mr_real, _spring_demo, _topo,
           _wr, bump_steer, camber_gain, hp, kin, rear_kin, s, solve_ok, sweep, travels_u):
    """Draw the tab. Coordinates and travel in mm, angles in deg, camber gain and bump steer in deg/mm. `kin` and `rear_kin` are the
    suspension solutions, `sweep` the solved travel positions."""
    import numpy as np
    import plotly.graph_objects as go
    import streamlit as st
    from suspension import units as units_mod
    from ui.shell import AMBER, CYAN, PLOT_LAYOUT
    _drop_rocker_table_capture = app.drop_rocker_table_capture
    _rocker_mount_table = app.rocker_mount_table
    _subsystem_cad_import = app.subsystem_cad_import
    metric = app.metric
    publish_export_geometry = app.publish_export_geometry
    record_activity = app.record_activity
    render_geometry_editor = app.render_geometry_editor
    render_process_library = app.render_process_library

    # The suspension geometry is edited here, at the top of Kinematics.
    render_geometry_editor("kin")
    # Publish the REAL upright mount section from the live hardpoints so the DXF
    # exporter draws the actual ball-joint span, not a guess. The upper/lower
    # outer ball joints define the upright mounting PCD a member builds to.
    try:
        _hp = st.session_state.get("hp", {}) or {}
        _uo = _hp.get("upper_outer")
        _lo = _hp.get("lower_outer")
        if _uo and _lo and len(_uo) >= 3 and len(_lo) >= 3:
            _span = ((_uo[0]-_lo[0])**2 + (_uo[1]-_lo[1])**2
                     + (_uo[2]-_lo[2])**2) ** 0.5
            # tie-rod outer as a third mount if present → 3 bolts, else 2
            _tro = _hp.get("tie_rod_outer")
            _nb = 3 if (_tro and len(_tro) >= 3) else 2
            publish_export_geometry("suspension", {
                "n_bolts": _nb,
                "pcd_mm": round(float(_span), 1),
                "hole_d_mm": 8.0,
                "load_n": None,
                "source": "hardpoints (ball-joint span)",
            })
    except Exception:
        pass
    # Mirror the sidebar hardpoint numbers here in the tab, so a member sees the
    # exact points + derived PCD/bolt-count that feed the DXF export without having
    # to go hunting for where the inputs live.
    try:
      render_suspension_hardpoint_summary(_TOPO_LABELS, _U_LEN, kin, key_prefix="susp_hp_main")
    except Exception:
      pass
    try:
      render_process_library("suspension", key_prefix="kin_pl")
    except Exception:
      pass
    # --- SUSPENSION HEADLINE CARDS ----------------------------------------- #
    # Relocated from the global header so each subteam's numbers live inside its
    # own tab. Computations (s, kin, camber_gain, _mr, _ad, _as, …) happen
    # earlier in the script. The card ROWS are now rendered inside the "Kinematic
    # sweeps" expander below (so the headline numbers and the plots they describe
    # collapse together); here we only keep the non-display logic — the activity
    # log and the linkage-close warning.
    try:
        record_activity(
            "suspension", "calculation",
            f"Kinematics: static camber {s.camber:+.2f}°, camber gain "
            f"{camber_gain*10:+.2f}°/10mm, bump steer {bump_steer*10:+.3f}°/10mm, "
            f"caster {s.caster:+.1f}°, scrub {s.scrub_radius:+.0f} mm")
    except Exception:
        pass

    _subsystem_cad_import("suspension", key_prefix="susp")

    with st.expander("📈  Kinematic sweeps vs wheel travel — camber · bump steer · "
                     "scrub · caster", expanded=False):
      # Headline metric cards — the computed numbers these sweeps describe.
      _kc = st.columns(6)
      _kitems = [
          ("Static camber", f"{s.camber:+.2f}", "°", ""),
          ("Camber gain", f"{camber_gain*10:+.2f}", "°/10mm",
           "good" if camber_gain < 0 else "warn"),
          ("Bump steer", f"{bump_steer*10:+.3f}", "°/10mm",
           "good" if abs(bump_steer*10) < 0.1 else "warn"),
          ("Caster", f"{s.caster:+.1f}", "°", ""),
          ("KPI", f"{s.kpi:+.1f}", "°", ""),
          ("Scrub radius", f"{s.scrub_radius:+.0f}", "mm",
           "good" if abs(s.scrub_radius) < 25 else "warn"),
      ]
      for _c, (_k, _v, _u, _cls) in zip(_kc, _kitems):
          _c.markdown(metric(_k, _v, _u, _cls), unsafe_allow_html=True)
      if not solve_ok:
          st.markdown('<span class="tag bad">⚠ linkage does not close over full '
                      'travel — check wishbone lengths</span>',
                      unsafe_allow_html=True)

      _kc2 = st.columns(6)
      _kitems2 = [
          ("Motion ratio", f"{_mr:.3f}" if np.isfinite(_mr) else "—",
           "spring/wheel", "good" if _mr_real else "warn"),
          ("MR source", (("direct damper" if getattr(kin, "_has_direct", False)
                          else "rocker") if _mr_real else "proxy"), "",
           "good" if _mr_real else "warn"),
          ("Wheel rate", f"{_wr:.1f}" if np.isfinite(_wr) else "—",
           f"N/mm @{_spring_demo:.0f}", ""),
          ("Anti-dive", f"{_ad:+.0f}" if np.isfinite(_ad) else "—", "%",
           "good" if (np.isfinite(_ad) and 0 <= _ad <= 50) else "warn"),
          # Anti-squat is a rear-axle quantity. With no rear corner entered the
          # rear solve falls back to this front corner, whose "anti-squat" means
          # nothing, so say there is no rear corner rather than print it.
          (("Anti-squat", f"{_as:+.0f}" if np.isfinite(_as) else "—", "%",
            "good" if (np.isfinite(_as) and 0 <= _as <= 60) else "warn")
           if rear_kin is not kin else
           ("Anti-squat", "—", "no rear corner", "")),
          # Level pickups put the side-view instant centre at infinity, but a
          # float solve returns a huge finite length (−1.1e9 mm was printed);
          # past 1 km the arm is parallel for every practical purpose.
          ("SVA length", f"{_sva:.0f}" if (np.isfinite(_sva := kin.side_view_swing_arm_length())
                                            and abs(_sva) < 1e6) else "∞", "mm", ""),
      ]
      for _c, (_k, _v, _u, _cls) in zip(_kc2, _kitems2):
          _c.markdown(metric(_k, _v, _u, _cls), unsafe_allow_html=True)
      if not _mr_real:
          st.markdown('<span class="tag warn">motion ratio is a direct-acting '
                      'proxy — enable “Pushrod-actuated” in 📐 Kinematics → ✏️ Edit suspension geometry → Pushrod &amp; rocker and enter '
                      'your rocker geometry, or pick a direct-acting damper, for real spring→wheel rates</span>',
                      unsafe_allow_html=True)
      st.write("")

      c1, c2 = st.columns(2)
      fig = go.Figure()
      fig.add_trace(go.Scatter(x=travels_u, y=[st_.camber for st_ in sweep],
                    mode="lines", line=dict(color=CYAN, width=3), name="Camber"))
      fig.update_layout(**PLOT_LAYOUT, title="Camber vs wheel travel",
                        xaxis_title=f"travel ({_U_TRAVEL}, + bump)",
                        yaxis_title="camber (°)", height=340)
      c1.plotly_chart(fig, width='stretch')

      fig2 = go.Figure()
      fig2.add_trace(go.Scatter(x=travels_u, y=[st_.toe for st_ in sweep],
                     mode="lines", line=dict(color=AMBER, width=3), name="Toe"))
      fig2.update_layout(**PLOT_LAYOUT, title="Bump steer (toe vs travel)",
                         xaxis_title=f"travel ({_U_TRAVEL}, + bump)",
                         yaxis_title="toe (°, + out)", height=340)
      c2.plotly_chart(fig2, width='stretch')

      c3, c4 = st.columns(2)
      fig3 = go.Figure()
      fig3.add_trace(go.Scatter(
          x=travels_u,
          y=[units_mod.from_metric(st_.scrub_radius, "mm") for st_ in sweep],
          mode="lines", line=dict(color="#9b8cff", width=3)))
      fig3.update_layout(**PLOT_LAYOUT, title="Scrub radius vs travel",
                         xaxis_title=f"travel ({_U_TRAVEL})",
                         yaxis_title=f"scrub ({_U_TRAVEL})", height=320)
      c3.plotly_chart(fig3, width='stretch')

      fig4 = go.Figure()
      fig4.add_trace(go.Scatter(x=travels_u, y=[st_.caster for st_ in sweep],
                     mode="lines", line=dict(color="#62d27a", width=3)))
      fig4.update_layout(**PLOT_LAYOUT, title="Caster vs travel",
                         xaxis_title=f"travel ({_U_TRAVEL})",
                         yaxis_title="caster (°)", height=320)
      c4.plotly_chart(fig4, width='stretch')

      st.markdown('<p class="hint">Camber gain should be negative in bump so the '
                  'outside wheel keeps its contact patch flat as the car rolls. Aim to '
                  'keep bump steer under ~0.1°/10 mm — non-zero toe change with travel '
                  'steers the car over bumps and under load.</p>', unsafe_allow_html=True)

      # Only a corner that HAS a rocker gets a rocker table. motion_ratio_is_real()
      # is also true for a direct-acting damper, which has no rocker to load; and a
      # table captured while a rocker was on (the example's, before an import) must
      # not stay in the report once the corner has none.
      if not (_topo == "double_wishbone" and kin.hp.has_rocker()):
          _drop_rocker_table_capture()
      if _topo == "double_wishbone" and kin.hp.has_rocker():
          _rml_fz = float(st.session_state.get("rml_fz", 1000.0))
          _rml_sp = float(st.session_state.get("rml_sp", 15.0))
          _rml_tr = float(st.session_state.get("rml_tr", 25.0))
          try:
              _rml = _rocker_mount_table(hp, _rml_fz, _rml_sp, _rml_tr)
          except Exception:  # an unsolvable linkage is reported in the geometry editor
              _rml = None
          if _rml:
              _rml_title = (f"Rocker mount loads over travel — {round(_rml_fz)} N vertical at the contact patch, "
                            f"bearings {_rml_sp:g} mm apart")
              st.session_state[_CAPTURE_HEADING_KEY] = _rml_title
              st.markdown(f"**{_rml_title}**")
              # a DataFrame, not a list of rows: the report capture reads a bare list as the container
              import pandas as _pd_rml
              st.dataframe(_pd_rml.DataFrame(_rml), hide_index=True, width="stretch")
              st.caption("Quasi-static, rigid links; loads are linear in the wheel load. Set the load, bearing "
                         "spacing and travel under Edit suspension geometry → Pushrod & rocker.")
      # --- Third element: a heave spring between the rockers (ui/third_element.py). --- #
      if _topo == "double_wishbone":
          try:
              from ui import third_element as _third_element_ui
              _third_element_ui.render(kin, rear_kin)
          except Exception as _te_err:          # noqa: BLE001 — a broken panel must not kill the tab
              st.error(f"Third element failed to render: {_te_err}")


def render_suspension_hardpoint_summary(_TOPO_LABELS, _U_LEN, kin, *, key_prefix='susp_hp'):
    """Bring the live hardpoint numbers INTO the suspension tab, for ANY topology.

    Suspension is the one subsystem whose export inputs (the outboard mount
    joints) live in the left sidebar, not in the tab body — which is exactly
    what confused members hunting for 'where the numbers come from'. This panel
    closes that gap: it shows the actual upright-mount points and the PCD + bolt
    count they derive (the very numbers the DXF export reads), and points plainly
    to the sidebar editor. On a double-wishbone it reads the editable `hp` dict;
    on every other architecture it reads the solved mechanism's live points so
    the tiles, PCD and bolt count follow the selected topology. It reads state
    only — the sidebar remains the single place you edit — so there's one source
    of truth, mirrored where people look first."""
    import numpy as np
    import streamlit as st
    from suspension import units as units_mod

    topo = st.session_state.get("topology", "double_wishbone")
    is_wb = (topo == "double_wishbone")

    def _fmt(v):
        if v is None or len(v) < 3:
            return None
        try:
            xs = [units_mod.from_metric(float(c), "mm") for c in v[:3]]
        except Exception:
            return None
        fmt = "%.1f" if _U_LEN == "in" else "%.0f"
        return "(" + ", ".join(fmt % c for c in xs) + f") {_U_LEN}"

    # Resolve the mount-point spec + a coordinate lookup for the active topology.
    if is_wb:
        _spec = [("upper_outer", "Upper ball joint", False),
                 ("lower_outer", "Lower ball joint", False),
                 ("tie_rod_outer", "Tie-rod outer", True)]
        _hp = st.session_state.get("hp", {}) or {}
        def _coord(name):
            return _hp.get(name)
        _src_txt = "SIDEBAR ▸ HARDPOINT EDITOR"
    else:
        _spec = _UPRIGHT_MOUNTS.get(topo)
        _named = {}
        try:
            _kin = kin
            if _kin is not None and hasattr(_kin, "named_points"):
                _named = {n: [float(c) for c in np.asarray(p, float).ravel()]
                          for n, p in _kin.named_points().items()}
        except Exception:
            _named = {}
        def _coord(name):
            return _named.get(name)
        _src_txt = f"SIDEBAR ▸ {_TOPO_LABELS.get(topo, topo).upper()}"

    _title_arch = ("from your hardpoints" if is_wb
                   else _TOPO_LABELS.get(topo, topo))

    # If we have no spec (unknown topology) or no live points, degrade gracefully.
    if not _spec:
        st.markdown(
            f'''
<div class="hp-card">
  <div class="hp-top">
    <span class="hp-ttl">📐 Upright mount — {_title_arch}</span>
    <span class="hp-src">{_src_txt} · {_U_LEN}</span>
  </div>
  <div class="hp-note">This architecture exports from a representative mount
  set. Edit its geometry under <b>✏️ Edit suspension
  geometry</b> above.</div>
</div>
''',
            unsafe_allow_html=True)
        return

    # Build the point tiles + collect the two PCD-defining (non-optional) joints.
    _tiles = ""
    _pcd_pts = []
    for name, label, optional in _spec:
        v = _coord(name)
        disp = _fmt(v)
        if disp is None:
            _txt = "not set" + (" (optional)" if optional else "")
            _tiles += (f'<div class="hp-pt miss"><div class="l">{label}</div>'
                       f'<div class="v">{_txt}</div></div>')
        else:
            _tiles += (f'<div class="hp-pt"><div class="l">{label}</div>'
                       f'<div class="v">{disp}</div></div>')
            if not optional and len(_pcd_pts) < 2:
                _pcd_pts.append(v)

    # Derived numbers the export reads: span across the two primary mount joints
    # → PCD; total present mount points → bolt count.
    _pcd = None
    if len(_pcd_pts) == 2:
        try:
            a, b = _pcd_pts[0], _pcd_pts[1]
            _span = ((a[0]-b[0])**2 + (a[1]-b[1])**2 + (a[2]-b[2])**2) ** 0.5
            _pcd = units_mod.from_metric(float(_span), "mm")
        except Exception:
            _pcd = None
    _nb = sum(1 for name, _lbl, _opt in _spec if _coord(name) is not None)

    _pcd_fmt = "%.1f" if _U_LEN == "in" else "%.0f"
    _pcd_txt = (f'{_pcd_fmt % _pcd} {_U_LEN}' if _pcd is not None else "—")
    _pcd_cls = "" if _pcd is not None else "warn"

    _derived = (
        f'<div class="hp-derived">'
        f'<div class="hp-d"><span class="k">Mount PCD (span)</span>'
        f'<span class="n {_pcd_cls}">{_pcd_txt}</span></div>'
        f'<div class="hp-d"><span class="k">Bolt count</span>'
        f'<span class="n">{_nb}</span></div>'
        f'</div>')

    # Status note: name the exact next action, in the sidebar, where it happens.
    if _pcd is None:
        if is_wb:
            _note = ('<div class="hp-note">Set the <b>upper</b> and <b>lower ball '
                     'joints</b> to define the mount PCD. Edit them in the left '
                     '<b>✏️ Edit suspension geometry → Pickup points</b> above.'
                     '</div>')
        else:
            _note = ('<div class="hp-note">Move the outboard mount points in the '
                     '<b>✏️ Edit suspension geometry</b> above to define the mount PCD for this '
                     'architecture.</div>')
    else:
        _note = ('<div class="hp-note"><span class="hp-here">✓ feeding the '
                 'export</span> &nbsp;These are the numbers the Mesh &amp; DXF '
                 'exporter reads. Edit any point under '
                 '<b>✏️ Edit suspension geometry</b> above and this '
                 'updates live.</div>')

    st.markdown(
        f'''
<div class="hp-card">
  <div class="hp-top">
    <span class="hp-ttl">📐 Upright mount — {_title_arch}</span>
    <span class="hp-src">{_src_txt} · {_U_LEN}</span>
  </div>
  <div class="hp-grid">{_tiles}</div>
  {_derived}
  {_note}
</div>
''',
        unsafe_allow_html=True)
