# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/chassis_fit.py — does the suspension fit the chassis? In the Integration tab
# ============================================================================
"""Subsystem against chassis: the suspension points against the envelope of an uploaded chassis."""
from __future__ import annotations


#  4.  Generic "short-list to mesh + export DXF" for any subsystem             #
def render(app, hp, kin):
    """Draw the view. Coordinates and clearances in mm."""
    import numpy as np
    import os
    import plotly.graph_objects as go
    import streamlit as st
    from suspension import chassis as chassis_mod
    from suspension import interfaces as interfaces_mod
    from suspension import units as units_mod
    from ui.shell import AMBER, CYAN, RED
    log_decision_now, metric = app.log_decision_now, app.metric

    _IFm = interfaces_mod
    _led_cad = _IFm.IntegrationLedger.from_dict(st.session_state.ledger)
    # Any physical subsystem can be checked against the chassis. Suspension is
    # special — it MOVES, so it gets a swept-clearance check. Every other physical
    # subsystem is statically mounted, so it gets an envelope-fit check (does the
    # part's bounding box sit inside the frame and clear the tubes). Data-acquisition
    # is excluded: it's wiring/loggers with no meaningful rigid envelope to fit.
    _CAD_SUBSYSTEMS = [s for s in _IFm.SUBSYSTEMS if s != "data-acquisition"]
    subsys = st.selectbox("Which subsystem to check against the chassis?",
                          _CAD_SUBSYSTEMS,
                          index=_CAD_SUBSYSTEMS.index("suspension"),
                          key="cad_subsystem")

    if subsys != "suspension":
        _render_envelope_vs_chassis(app, subsys, _led_cad)
        return

    st.markdown('<p class="hint">Load the team\'s chassis CAD (STEP or STL) to check '
                'two things before you cut tube: do the inboard pickups land on the '
                'frame (fit), and does the moving linkage clear the chassis through '
                'full travel (clearance). Coordinates must share the suspension origin '
                '— use the offset boxes to align the CAD if needed.</p>',
                unsafe_allow_html=True)

    up = st.file_uploader("Chassis CAD", type=["step", "stp", "stl", "obj", "glb"],
                          label_visibility="collapsed")
    oc1, oc2, oc3, oc4 = st.columns(4)
    off_x = oc1.number_input("offset x", value=0.0, step=10.0)
    off_y = oc2.number_input("offset y", value=0.0, step=10.0)
    off_z = oc3.number_input("offset z", value=0.0, step=10.0)
    cad_scale = oc4.number_input("scale (m→mm = 1000)", value=1.0, step=1.0)

    if up is None:
        st.markdown('<p class="hint" style="padding-top:.5rem;">Waiting for a chassis '
                    'file. Don\'t have the CAD handy? Export it from your assembly as '
                    'STEP — that\'s the most reliable format here.</p>',
                    unsafe_allow_html=True)
    else:
        import tempfile as _tf
        suffix = "." + up.name.split(".")[-1]
        with _tf.NamedTemporaryFile(suffix=suffix, delete=False) as f:
            f.write(up.getbuffer())
            cad_path = f.name
        try:
            with st.spinner("Loading chassis and sweeping the linkage…"):
                mesh = chassis_mod.load_chassis(
                    cad_path, offset=(off_x, off_y, off_z), scale=cad_scale)
                summ = chassis_mod.mesh_summary(mesh)
                fit = chassis_mod.fit_check(hp, mesh, tol_mm=12.0)
                clr = chassis_mod.clearance_check(kin, mesh, warn_mm=8.0)

            verdict = clr["verdict"]
            vcolor = {"CLEAR": ("good", "Linkage clears the chassis"),
                      "TIGHT": ("warn", "Clearance below 8 mm — review before fab"),
                      "COLLISION": ("bad", "Linkage hits the chassis — fix geometry")}[verdict]
            st.markdown(f'<div class="metric" style="margin:.4rem 0;">'
                        f'<span class="k">CLEARANCE VERDICT</span>'
                        f'<span class="v {vcolor[0]}">{verdict}'
                        f'<span class="u"> · {vcolor[1]}</span></span></div>',
                        unsafe_allow_html=True)

            cL, cR = st.columns(2)
            with cL:
                with st.expander("⚙️ Inboard pickup fit", expanded=False):
                  for r in fit:
                      tag = "good" if r["mountable"] else "bad"
                      note = "on frame" if r["mountable"] else "off frame"
                      st.markdown(metric(r["label"], f"{r['distance_mm']:.1f}",
                                         f"mm · {note}", tag), unsafe_allow_html=True)
            with cR:
                with st.expander("⚙️ Link clearance (min over travel)", expanded=False):
                  order = sorted(clr["per_link"].items(),
                                 key=lambda kv: kv[1]["min_clearance_mm"])
                  for link, v in order:
                      tag = ("bad" if v["collision"] else
                             "warn" if v["warning"] else "good")
                      label = link.replace("_", " ")
                      st.markdown(metric(label, f"{v['min_clearance_mm']:.1f}", "mm", tag),
                                  unsafe_allow_html=True)

            # 3D overlay: chassis mesh + swept linkage
            with st.expander("⚙️ Linkage swept through travel, overlaid on chassis", expanded=False):
              pts, names = chassis_mod.sweep_link_points(kin, -30, 30, 11)
              fig = go.Figure()
              vx, vy, vz = mesh.vertices[:, 0], mesh.vertices[:, 1], mesh.vertices[:, 2]
              i, j, k = mesh.faces[:, 0], mesh.faces[:, 1], mesh.faces[:, 2]
              fig.add_trace(go.Mesh3d(x=vx, y=vy, z=vz, i=i, j=j, k=k,
                            color="#5a6b7a", opacity=0.35, name="Chassis",
                            flatshading=True))
              names_arr = np.array(names)
              palette = {"upper_wishbone_front": CYAN, "upper_wishbone_rear": CYAN,
                         "lower_wishbone_front": AMBER, "lower_wishbone_rear": AMBER,
                         "upright": "#ffffff", "tie_rod": RED, "wheel_spindle": "#9b8cff"}
              for link in np.unique(names_arr):
                  m = names_arr == link
                  fig.add_trace(go.Scatter3d(
                      x=pts[m, 0], y=pts[m, 1], z=pts[m, 2], mode="markers",
                      marker=dict(size=2, color=palette.get(link, "#888")),
                      name=link.replace("_", " ")))
              fig.update_layout(
                  paper_bgcolor="rgba(0,0,0,0)",
                  scene=dict(
                      xaxis=dict(title="x", backgroundcolor="#0e1216", gridcolor="#1d242c", color="#8d99a6"),
                      yaxis=dict(title="y", backgroundcolor="#0e1216", gridcolor="#1d242c", color="#8d99a6"),
                      zaxis=dict(title="z", backgroundcolor="#0e1216", gridcolor="#1d242c", color="#8d99a6"),
                      aspectmode="data", camera=dict(eye=dict(x=1.6, y=-1.5, z=0.9))),
                  font=dict(family="JetBrains Mono", color="#cdd6df", size=10),
                  height=520, margin=dict(l=0, r=0, t=10, b=0),
                  legend=dict(bgcolor="rgba(0,0,0,0)", font=dict(size=9)))
              st.plotly_chart(fig, width='stretch')

              _smm2 = [units_mod.from_metric(_v, "mm") for _v in summ["size_mm"]]
              st.markdown(f'<p class="hint">Chassis mesh: {summ["triangles"]:,} triangles, '
                          f'bounding box {_smm2[0]:.0f}×{_smm2[1]:.0f}×'
                          f'{_smm2[2]:.0f} {units_mod.label("mm")}. If the linkage and chassis look '
                          f'misaligned above, adjust the offset boxes so the origins match.</p>',
                          unsafe_allow_html=True)

              if verdict in ("COLLISION", "TIGHT"):
                  worst = clr["worst_link"].replace("_", " ")
                  _uL = units_mod.label("mm")
                  _wc = units_mod.from_metric(clr['worst_clearance_mm'], "mm")
                  if verdict == "COLLISION":
                      sug = (f"Suspension: {worst} hits the chassis through travel "
                             f"(worst {_wc:.0f} {_uL}). Geometry "
                             f"adjusted / flagged before cutting tube.")
                  else:
                      sug = (f"Suspension: {worst} clears the chassis by only "
                             f"{_wc:.1f} {_uL} at full travel — tight. "
                             f"Reviewed before fabrication.")
                  st.markdown('<p class="hint" style="margin-top:.4rem;">⚑ Worth recording '
                              'for handover:</p>', unsafe_allow_html=True)
                  edited = st.text_area("Decision note (edit before logging)",
                                        value=sug, height=80, key="autocap_susp")
                  if st.button("＋ Log this to handover", key="autocap_susp_btn"):
                      log_decision_now("suspension",
                                       f"Suspension {verdict.lower()} vs chassis",
                                       edited, author="INTEGRATION")
                      st.success("Logged to project.json — visible in WEIGHT & HANDOVER.")

              sheet = chassis_mod.manufacturing_sheet(hp, kin)
              st.download_button("⬇ Manufacturing pickup schedule (.csv)", sheet,
                                 file_name="kinematik_pickups.csv", mime="text/csv")
        except Exception as e:
            st.error(f"Could not process the chassis file: {e}")
        finally:
            try:
                os.unlink(cad_path)
            except Exception:
                pass


# ----- SUSPENSION vs CHASSIS (now a section of the merged INTEGRATION tab) ----- #
def _render_envelope_vs_chassis(app, subsys, led):
    """Static envelope-fit check of a non-suspension subsystem against the chassis."""
    import os
    import plotly.graph_objects as go
    import streamlit as st
    from suspension import chassis as chassis_mod
    from suspension import units as units_mod
    from ui.shell import AMBER, RED
    log_decision_now, metric, uval = app.log_decision_now, app.metric, app.uval

    it = led.get(subsys)
    have_env = it is not None and None not in (
        getattr(it, "env_x_mm", None), getattr(it, "env_y_mm", None),
        getattr(it, "env_z_mm", None))
    st.markdown(f'<p class="hint">Static fit check for <b>{subsys}</b>: does its '
                'envelope sit inside the chassis interior and clear the frame tubes? '
                'Unlike suspension, a statically-mounted subsystem doesn\'t move, so '
                'this checks the bounding box, not a travel sweep. The envelope comes '
                'from the subsystem\'s declaration in the cross-subsystem ledger — set '
                'it there if it\'s blank.</p>', unsafe_allow_html=True)

    if not have_env:
        st.markdown(f'<span class="tag warn">{subsys} has no envelope declared — add '
                    'env X/Y/Z (and optionally an origin) in the cross-subsystem '
                    'ledger first.</span>', unsafe_allow_html=True)
        return

    size = (float(it.env_x_mm), float(it.env_y_mm), float(it.env_z_mm))
    default_origin = getattr(it, "env_origin_mm", None)
    with st.expander("⚙️ Envelope placement (min corner, mm in the chassis frame)", expanded=False):
      pc = st.columns(3)
      ox = pc[0].number_input("origin x", value=float(default_origin[0]) if default_origin else 0.0,
                              step=10.0, key=f"env_ox_{subsys}")
      oy = pc[1].number_input("origin y", value=float(default_origin[1]) if default_origin else 0.0,
                              step=10.0, key=f"env_oy_{subsys}")
      oz = pc[2].number_input("origin z", value=float(default_origin[2]) if default_origin else 0.0,
                              step=10.0, key=f"env_oz_{subsys}")
      _es = [units_mod.from_metric(size[i], "mm") for i in range(3)]
      _eu = units_mod.label("mm")
      _ep = 2 if units_mod.is_us() else 0
      st.caption(f"Envelope size: {_es[0]:.{_ep}f} × {_es[1]:.{_ep}f} × {_es[2]:.{_ep}f} {_eu} "
                 "(from the ledger). Place its min corner above to match where it mounts.")

      up = st.file_uploader("Chassis CAD", type=["step", "stp", "stl", "obj", "glb"],
                            label_visibility="collapsed", key=f"env_cad_{subsys}")
      oc1, oc2, oc3, oc4 = st.columns(4)
      off_x = oc1.number_input("offset x", value=0.0, step=10.0, key=f"env_offx_{subsys}")
      off_y = oc2.number_input("offset y", value=0.0, step=10.0, key=f"env_offy_{subsys}")
      off_z = oc3.number_input("offset z", value=0.0, step=10.0, key=f"env_offz_{subsys}")
      cad_scale = oc4.number_input("scale (m→mm = 1000)", value=1.0, step=1.0, key=f"env_scale_{subsys}")

      if up is None:
          st.markdown('<p class="hint" style="padding-top:.5rem;">Waiting for a chassis '
                      'file (STEP most reliable). Same CAD as the suspension check — the '
                      'envelope is placed in the same frame.</p>', unsafe_allow_html=True)
          return

      import tempfile as _tf
      suffix = "." + up.name.split(".")[-1]
      with _tf.NamedTemporaryFile(suffix=suffix, delete=False) as f:
          f.write(up.getbuffer())
          cad_path = f.name
      try:
          with st.spinner(f"Loading chassis and fitting the {subsys} envelope…"):
              mesh = chassis_mod.load_chassis(cad_path, offset=(off_x, off_y, off_z),
                                              scale=cad_scale)
              summ = chassis_mod.mesh_summary(mesh)
              res = chassis_mod.envelope_fit_check(mesh, (ox, oy, oz), size,
                                                   name=subsys, warn_mm=8.0)

          vmap = {"CLEAR": ("good", "Envelope fits and clears the frame"),
                  "TIGHT": ("warn", "Within 8 mm of a tube — review before mounting"),
                  "COLLISION": ("bad", "Envelope intersects the frame — reposition or resize"),
                  "OUTSIDE": ("bad", "Envelope pokes outside the chassis interior")}
          vc = vmap.get(res["verdict"], ("warn", res["verdict"]))
          st.markdown(f'<div class="metric" style="margin:.4rem 0;">'
                      f'<span class="k">{subsys.upper()} FIT VERDICT</span>'
                      f'<span class="v {vc[0]}">{res["verdict"]}'
                      f'<span class="u"> · {vc[1]}</span></span></div>',
                      unsafe_allow_html=True)

          mc = st.columns(3)
          mc[0].markdown(metric("Min clearance to frame", f"{res['min_clearance_mm']:.1f}", "mm",
                                vc[0]), unsafe_allow_html=True)
          mc[1].markdown(metric("Contained in chassis", "yes" if res["contained"] else "no",
                                "", "good" if res["contained"] else "bad"), unsafe_allow_html=True)
          oob = ", ".join(res["oob_axes"]) if res["oob_axes"] else "—"
          mc[2].markdown(metric("Outside on axes", oob, "", "bad" if res["oob_axes"] else "good"),
                         unsafe_allow_html=True)

          # 3D overlay: chassis mesh + subsystem box surface
          st.markdown(f"###### {subsys} envelope overlaid on chassis")
          box_pts = chassis_mod.envelope_box_points((ox, oy, oz), size, step_mm=25.0)
          fig = go.Figure()
          vx, vy, vz = mesh.vertices[:, 0], mesh.vertices[:, 1], mesh.vertices[:, 2]
          i, j, k = mesh.faces[:, 0], mesh.faces[:, 1], mesh.faces[:, 2]
          fig.add_trace(go.Mesh3d(x=vx, y=vy, z=vz, i=i, j=j, k=k,
                        color="#5a6b7a", opacity=0.30, name="Chassis", flatshading=True))
          boxcolor = {"CLEAR": "#37e0d0", "TIGHT": AMBER, "COLLISION": RED, "OUTSIDE": RED}.get(
              res["verdict"], "#9b8cff")
          fig.add_trace(go.Scatter3d(x=box_pts[:, 0], y=box_pts[:, 1], z=box_pts[:, 2],
                        mode="markers", marker=dict(size=2.5, color=boxcolor),
                        name=f"{subsys} envelope"))
          fig.update_layout(
              paper_bgcolor="rgba(0,0,0,0)",
              scene=dict(
                  xaxis=dict(title="x", backgroundcolor="#0e1216", gridcolor="#1d242c", color="#8d99a6"),
                  yaxis=dict(title="y", backgroundcolor="#0e1216", gridcolor="#1d242c", color="#8d99a6"),
                  zaxis=dict(title="z", backgroundcolor="#0e1216", gridcolor="#1d242c", color="#8d99a6"),
                  aspectmode="data", camera=dict(eye=dict(x=1.6, y=-1.5, z=0.9))),
              font=dict(family="JetBrains Mono", color="#cdd6df", size=10),
              height=500, margin=dict(l=0, r=0, t=10, b=0),
              legend=dict(bgcolor="rgba(0,0,0,0)", font=dict(size=9)))
          st.plotly_chart(fig, width='stretch')

          _smm = [units_mod.from_metric(_v, "mm") for _v in summ["size_mm"]]
          st.markdown(f'<p class="hint">Chassis: {summ["triangles"]:,} triangles, '
                      f'{_smm[0]:.0f}×{_smm[1]:.0f}×{_smm[2]:.0f} {units_mod.label("mm")}. '
                      'If the envelope sits in the wrong place, adjust the origin or the '
                      'CAD offset so the frames align.</p>', unsafe_allow_html=True)

          if res["verdict"] in ("COLLISION", "TIGHT", "OUTSIDE"):
              sug = (f"{subsys}: envelope {res['verdict'].lower()} vs chassis "
                     f"(min clearance {uval(res['min_clearance_mm'], 'mm', fmt='{:.1f}')}"
                     + (f", outside on {', '.join(res['oob_axes'])}" if res["oob_axes"] else "")
                     + "). Flagged before mounting.")
              note = st.text_area("Decision note (edit before logging)", value=sug,
                                  height=80, key=f"env_note_{subsys}")
              if st.button("＋ Log this to handover", key=f"env_log_{subsys}"):
                  ok = log_decision_now(subsys, f"{subsys} {res['verdict'].lower()} vs chassis",
                                        note, author="INTEGRATION")
                  st.success("Logged to handover." if ok else
                             "Couldn't write to the handover log (backend offline) — verdict still stands.")
      except Exception as e:
          st.error(f"Could not process the chassis file: {e}")
      finally:
          try:
              os.unlink(cad_path)
          except Exception:
              pass
