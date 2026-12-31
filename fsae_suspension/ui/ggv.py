# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/ggv.py — the g-g-V diagram, in Track Testing
# ============================================================================
"""How hard the car can brake, corner and accelerate at every speed. The math is in suspension/ggv.py."""
from __future__ import annotations


#  Save / Load project — one file captures the whole session
#  GGV DIAGRAM TAB — combined acceleration envelope vs speed
def render(app, hp_dict, veh, _gp, _pt_ggv, g_pw, g_tract, g_eff, g_cda, g_cla, g_crr, g_drive, g_brake):
    """Draw the section. Power in kW, force in N, areas in m^2, acceleration in g, speed in m/s."""
    import numpy as np
    import plotly.graph_objects as go
    import streamlit as st
    from suspension import analytics as _axn
    from suspension import ggv as ggv_mod
    from ui.shell import CYAN, PLOT_LAYOUT
    metric, render_process_library, uval = app.metric, app.render_process_library, app.uval

    try:
      render_process_library("suspension", key_prefix="ggv_pl")
    except Exception:
      pass
    st.markdown('<p class="hint">The <b>GGV diagram</b> is the car\'s combined '
                'acceleration envelope: at each speed, the boundary of longitudinal '
                'g (accel up / brake down) vs lateral g it can sustain. It is the '
                'one steady-state picture that shows how much combined grip you '
                'have, where you go power-limited vs grip-limited, and — the point '
                'for an underfunded team — <b>how a design change reshapes the whole '
                'envelope</b> before you cut a single tube. Built on the same live '
                'load-transfer + Pacejka chain as everything else, so CG height, '
                'roll-centre, wheel rate and camber are the levers that move it.</p>',
                unsafe_allow_html=True)

    # Reuse the live dynamics object the rest of the app already solved.
    _veh_ggv = veh

    # Powertrain/aero + combined-slip come from the shared Track Testing window;
    # the derived GGVParams (_gp) and the raw values (for the memo signature) are
    # passed in.

    # ---- Build the envelope --------------------------------------------- #
    _vmax_ui = st.slider("Top speed to chart", 20.0, 45.0, 38.0, 1.0,
                         key="ggv_vmax")
    try:
        _speeds = np.linspace(5.0, _vmax_ui, 12)
        # Memoize the envelope: regenerate only when an input that affects it
        # changes. _veh_ggv / _gp aren't hashable, so key on a cheap signature
        # built from the underlying primitives instead.
        _ggv_sig = (
            round(float(_vmax_ui), 3),
            repr(st.session_state.vp),
            repr(dict(st.session_state.tire_coeffs)),
            float(st.session_state.tire_fnomin),
            round(float(g_pw), 3), round(float(g_tract), 3), round(float(g_eff), 4),
            round(float(g_cda), 4), round(float(g_cla), 4), round(float(g_crr), 5),
            g_drive, round(float(g_brake), 4),
            st.session_state.get("topology", "double_wishbone"),
            repr(hp_dict),
            repr(st.session_state.get("hp_rear")),
            repr(st.session_state.get("topo_hp", {}).get(
                st.session_state.get("topology", ""))),
        )
        if st.session_state.get("_ggv_sig") == _ggv_sig and \
           st.session_state.get("_ggv_res") is not None:
            _res = st.session_state["_ggv_res"]
        else:
            _res = ggv_mod.GGVGenerator(_veh_ggv, _gp).generate(speeds=_speeds)
            st.session_state["_ggv_sig"] = _ggv_sig
            st.session_state["_ggv_res"] = _res
    except Exception as e:
        _res = None
        st.error(f"GGV generation failed: {e}")

    if _res is not None:
        # Sort warnings into the repetitive inner-wheel-lift family vs. everything
        # else. The lift warning fires once per speed point, so left as-is it
        # stacks 6-10 identical yellow boxes and buries the diagram. Collapse the
        # family into ONE callout that states the explanation once and lists the
        # affected speeds, and show it *after* the chart so the diagram leads.
        import re as _re
        _lift_pts = []          # (g, v) tuples parsed from the lift warnings
        _other_warns = []
        for w in _res.warnings:
            m = _re.search(r"Inner-wheel lift at ~([\d.]+)\s*g\s*\(v=([\d.]+)", w)
            if m:
                _lift_pts.append((float(m.group(1)), float(m.group(2))))
            else:
                _other_warns.append(w)
        _lift_pts.sort(key=lambda p: p[1])

        # Non-lift warnings are rare and worth seeing immediately.
        for w in _other_warns:
            st.warning(f"⚠ {w}")

        # headline metrics
        mc = st.columns(4)
        mc[0].markdown(metric("Peak lateral", f"{np.nanmax(_res.max_lat_g):.2f}",
                              "g"), unsafe_allow_html=True)
        mc[1].markdown(metric("Peak accel", f"{np.nanmax(_res.max_accel_g):.2f}",
                              "g"), unsafe_allow_html=True)
        mc[2].markdown(metric("Peak braking", f"{np.nanmax(_res.max_brake_g):.2f}",
                              "g"), unsafe_allow_html=True)
        mc[3].markdown(metric("Grip model",
                              "Pacejka" if "Pacejka" in _res.grip_model else "linear",
                              ""), unsafe_allow_html=True)

        # ---- GGV cross-sections (the diagram itself) -------------------- #
        figG = go.Figure()
        _ns = len(_res.speeds)
        for i, v in enumerate(_res.speeds):
            if i % 2 and i != _ns - 1:
                continue  # thin the legend a little
            lon, lat = _res.long_g[i], _res.lat_g[i]
            # mirror lateral so both left and right cornering show
            x = np.concatenate([lat, -lat[::-1]])
            y = np.concatenate([lon, lon[::-1]])
            # colour ramp dim->cyan with speed
            t = i / max(_ns - 1, 1)
            col = f"rgba({int(55 + 200 * (1 - t))},{int(120 + 100 * t)},"\
                  f"{int(160 + 50 * t)},0.95)"
            figG.add_trace(go.Scatter(x=x, y=y, mode="lines",
                                      line=dict(color=col, width=2),
                                      name=uval(v, "m/s")))
        figG.update_layout(**PLOT_LAYOUT,
                           title="GGV cross-sections — combined g envelope by speed",
                           xaxis_title="lateral g", yaxis_title="longitudinal g  (+accel / −brake)",
                           height=460)
        figG.add_hline(y=0, line_color="#33414e", line_width=1)
        figG.add_vline(x=0, line_color="#33414e", line_width=1)
        st.plotly_chart(figG, width='stretch')
        st.markdown('<p class="hint">Each closed curve is the limit at one speed. '
                    'It grows downward (braking gains from aero downforce + drag) and '
                    'wider (more cornering grip with downforce) as speed rises; the '
                    'top flattens where the car runs out of power. Keep the combined-g '
                    'vector inside the curve for the current speed.</p>',
                    unsafe_allow_html=True)

        _wheel_lift_note(app, _lift_pts, _res)

        # ---- "What does changing X do?" sweep -------------------------- #
        with st.expander("🟢 Design-input sweep", expanded=True):
          sw = st.columns([2, 2, 1, 1])
          _param_opts = {
              "CG height (mm)": ("cg_height", [250, 300, 350, 400]),
              "Weight dist. front (frac)": ("weight_dist_front", [0.42, 0.46, 0.50, 0.54]),
              "Front static camber (°)": ("static_camber_front", [0.0, -1.0, -2.0, -3.0]),
              "Front roll stiffness (N·m/°)": ("roll_stiffness_front", [250, 350, 450, 550]),
              "Downforce ClA (m²)": ("cl_a", [0.0, 1.5, 2.5, 3.5]),
              "Peak power (W)": ("power_w", [40000, 60000, 80000, 100000]),
          }
          _param_label = sw[0].selectbox("Parameter", list(_param_opts.keys()),
                                         key="ggv_sweep_param")
          _metric_label = sw[1].selectbox(
              "Metric", ["max lateral g", "max accel g", "max braking g"],
              key="ggv_sweep_metric")
          _sweep_v = sw[2].number_input("at speed", 5.0, 45.0, 20.0, 1.0,
                                        key="ggv_sweep_v")
          _metric_key = {"max lateral g": "max_lat_g", "max accel g": "max_accel_g",
                         "max braking g": "max_brake_g"}[_metric_label]
          if sw[3].button("Sweep", key="ggv_sweep_btn", width='stretch'):
              st.session_state._ggv_run_sweep = True
          if st.session_state.get("_ggv_run_sweep"):
              _pname, _pvals = _param_opts[_param_label]
              try:
                  _sres = ggv_mod.sweep_parameter(_veh_ggv, _gp, _pname, _pvals,
                                                  speed=_sweep_v, metric=_metric_key)
                  figS = go.Figure()
                  figS.add_trace(go.Scatter(x=_sres["values"], y=_sres["metric"],
                                            mode="lines+markers",
                                            line=dict(color=CYAN, width=2.5)))
                  figS.update_layout(**PLOT_LAYOUT,
                                     title=f"{_metric_label} vs {_param_label} "
                                           f"@ {uval(_sweep_v, 'm/s')}",
                                     xaxis_title=_param_label, yaxis_title=_metric_label,
                                     height=300)
                  st.plotly_chart(figS, width='stretch')
                  if _pname == "static_camber_front" and \
                          len(set(round(x, 3) for x in _sres["metric"])) <= 1:
                      st.markdown('<p class="hint">Camber looks flat because the '
                                  '<b>generic tire is nearly camber-insensitive</b> by '
                                  'design. Load your TTC-fitted tire (TIRE &amp; GRIP) — '
                                  'a real fit carries camber terms and this curve will '
                                  'respond.</p>', unsafe_allow_html=True)
              except Exception as e:
                  st.error(f"Sweep failed: {e}")

          # ---- Cross-check against the Lap Sim --------------------------- #
          with st.expander("Cross-check: does the GGV agree with the Lap Sim?",
                           expanded=False):
              st.markdown('<p class="hint">Both the GGV and the Lap Sim run on the '
                          'same load-transfer + Pacejka chain, so their axis limits '
                          'should match. This button compares them directly — a '
                          'divergence means one has drifted and is worth chasing.</p>',
                          unsafe_allow_html=True)
              if st.button("Run cross-check", key="ggv_validate_btn"):
                  try:
                      _axn.engage("ggv", "cross_check")
                  except Exception:
                      pass
                  try:
                      _vres = ggv_mod.validate_against_laptime(_veh_ggv, _pt_ggv)
                      _cls = "good" if _vres["ok"] else "warn"
                      st.markdown(metric("Max difference vs Lap Sim",
                                         f"{_vres['max_reldiff'] * 100:.2f}", "%", _cls),
                                  unsafe_allow_html=True)
                      if _vres["ok"]:
                          st.success("Agrees with the Lap Sim within tolerance.")
                      else:
                          st.warning(_vres.get("note", _vres["reason"]))
                      # small comparison table
                      import pandas as _pd
                      _df = _pd.DataFrame({
                          "speed m/s": [round(x, 1) for x in _vres["speeds"]],
                          "lat GGV": [round(x, 3) for x in _vres["lat_ggv"]],
                          "lat Lap": [round(x, 3) for x in _vres["lat_lap"]],
                          "accel GGV": [round(x, 3) for x in _vres["accel_ggv"]],
                          "accel Lap": [round(x, 3) for x in _vres["accel_lap"]],
                          "brake GGV": [round(x, 3) for x in _vres["brake_ggv"]],
                          "brake Lap": [round(x, 3) for x in _vres["brake_lap"]],
                      })
                      st.dataframe(_df, width='stretch', hide_index=True)
                      try:
                          _axn.complete("ggv", "cross_check")
                      except Exception:
                          pass
                  except Exception as e:
                      st.error(f"Cross-check failed: {e}")
                      try:
                          _axn.error("ggv", e, kind="cross_check_failed")
                      except Exception:
                          pass

          if st.session_state.get("tire_is_default", True):
              st.markdown('<p class="hint" style="border-left:2px solid #5a4317;'
                          'padding-left:10px;">Running on the <b>generic default tire</b>. '
                          'The envelope shape and the way it responds to setup changes are '
                          'right; load your TTC-fitted tire in TIRE &amp; GRIP before '
                          'quoting absolute g numbers.</p>', unsafe_allow_html=True)


def _wheel_lift_note(app, _lift_pts, _res):
    """One box that says at which speeds an inner wheel lifts (m/s)."""
    import plotly.graph_objects as go
    import streamlit as st
    from suspension import units as units_mod
    from ui.shell import AMBER, CYAN, PLOT_LAYOUT, RED
    uval = app.uval

    # ---- Inner-wheel-lift summary (one box, not one-per-speed) ------ #
    if _lift_pts:
        _gmin = min(p[0] for p in _lift_pts)
        _gmax = max(p[0] for p in _lift_pts)
        _vmin = min(p[1] for p in _lift_pts)
        _vmax = max(p[1] for p in _lift_pts)
        _g_rng = (f"{_gmin:.2f} g" if abs(_gmax - _gmin) < 0.005
                  else f"{_gmin:.2f}–{_gmax:.2f} g")
        _v_rng = (uval(_vmin, "m/s") if abs(_vmax - _vmin) < 0.5
                  else f"{units_mod.from_metric(_vmin,'m/s'):.0f}–{uval(_vmax, 'm/s')}")
        _chips = " ".join(
            f'<span style="display:inline-block;font-family:\'JetBrains Mono\',monospace;'
            f'font-size:.72rem;color:var(--amber);background:rgba(255,176,46,.08);'
            f'border:1px solid #5a4317;border-radius:6px;padding:.12rem .45rem;'
            f'margin:.12rem .2rem .12rem 0;">{uval(v, "m/s")} · {g:.2f} g</span>'
            for g, v in _lift_pts)
        st.markdown(
            f'<div style="border:1px solid #5a4317;border-left:3px solid var(--amber);'
            f'border-radius:10px;background:rgba(255,176,46,.05);'
            f'padding:.8rem 1rem;margin:.2rem 0 1rem;">'
            f'<div style="display:flex;align-items:center;gap:.5rem;'
            f'font-weight:600;color:var(--amber);margin-bottom:.35rem;">'
            f'⚠ Inner wheel lifts above ~{_g_rng} '
            f'<span style="color:var(--dim);font-weight:400;font-size:.8rem;">'
            f'({len(_lift_pts)} of {len(_res.speeds)} speed points · {_v_rng})</span></div>'
            f'<p class="hint" style="margin:.1rem 0 .55rem;">Past these points an '
            f'inside tire has fully unloaded, so the rigid load-transfer model '
            f'saturates at its zero-load floor. The lateral-grip number there is an '
            f'<b>upper bound / artifact</b>, not real grip — it can even rise with CG '
            f'height, which is unphysical. Lower the CG, soften the inside bar, or '
            f'read those points as "lifting a wheel".</p>'
            f'<div>{_chips}</div></div>',
            unsafe_allow_html=True)

    # ---- Capability vs speed --------------------------------------- #
    with st.expander("Capability vs speed", expanded=False):
      _uSp = units_mod.label("m/s")
      _spd_u = [units_mod.from_metric(v, "m/s") for v in _res.speeds]
      figC = go.Figure()
      figC.add_trace(go.Scatter(x=_spd_u, y=_res.max_lat_g, mode="lines+markers",
                                line=dict(color=CYAN, width=2.5), name="max lateral g"))
      figC.add_trace(go.Scatter(x=_spd_u, y=_res.max_accel_g, mode="lines+markers",
                                line=dict(color=AMBER, width=2.5), name="max accel g"))
      figC.add_trace(go.Scatter(x=_spd_u, y=_res.max_brake_g, mode="lines+markers",
                                line=dict(color=RED, width=2.5), name="max braking g"))
      figC.update_layout(**PLOT_LAYOUT, title="Capability vs speed",
                         xaxis_title=f"speed ({_uSp})", yaxis_title="g", height=320)
      # Flag the speeds where lateral g is a wheel-lift artifact so the curve
      # isn't read as honest grip there.
      if _lift_pts:
          _lift_v = {round(v, 1) for _, v in _lift_pts}
          _mx = [s for s in _res.speeds if round(float(s), 1) in _lift_v]
          _my = [g for s, g in zip(_res.speeds, _res.max_lat_g)
                 if round(float(s), 1) in _lift_v]
          if _mx:
              figC.add_trace(go.Scatter(
                  x=_mx, y=_my, mode="markers",
                  marker=dict(color=AMBER, size=11, symbol="circle-open",
                              line=dict(width=2)),
                  name="lateral g = wheel-lift artifact"))
      st.plotly_chart(figC, width='stretch')
