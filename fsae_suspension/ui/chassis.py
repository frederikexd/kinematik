# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/chassis.py — the Chassis tab: the frame checked against the rules and the parts that fit in it
# ============================================================================
"""The Chassis tab: an uploaded frame checked against the tube rules, its stiffness, and where the subsystems fit. The math is in
suspension/tubeframe.py and suspension/integration.py."""
from __future__ import annotations


def render(app):
    """Draw the tab. Tube sizes in mm, loads in N, torsional stiffness in N*m/deg, mass in kg."""
    import os
    import plotly.graph_objects as go
    import streamlit as st
    from suspension import integration as integ_mod
    from suspension import project as project_mod
    from ui.shell import RED
    _do_rerun = app.do_rerun
    _make_shared_store = app.make_shared_store
    _make_store = app.make_store
    metric = app.metric
    publish_export_geometry = app.publish_export_geometry
    render_process_library = app.render_process_library
    unum = app.unum
    uval = app.uval

    try:
      render_process_library("chassis", key_prefix="teamfit_pl")
    except Exception:
      pass

    _frame_planner(app)

    tcol1, tcol2 = st.columns(2)
    team_keys = list(integ_mod.TEAMS.keys())
    team = tcol1.selectbox("Your subteam", team_keys,
                           format_func=lambda k: integ_mod.TEAMS[k]["label"])
    part_name = tcol2.text_input("Part name", value="my_part")

    rc1, rc2 = st.columns(2)
    with rc1:
        with st.expander("🟢 Shared chassis (reference)", expanded=True):
          chassis_up = st.file_uploader("Chassis CAD", type=["step", "stp", "stl", "obj", "glb"],
                                        key="team_chassis", label_visibility="collapsed")
    with rc2:
        st.markdown(f"###### {integ_mod.TEAMS[team]['label']} part")
        part_up = st.file_uploader("Part CAD", type=["step", "stp", "stl", "obj", "glb"],
                                   key="team_part", label_visibility="collapsed")

    with st.expander("⚙️ Position your part in the chassis frame", expanded=False):
      pc = st.columns(7)
      p_ox = pc[0].number_input("x mm", value=0.0, step=10.0, key="p_ox")
      p_oy = pc[1].number_input("y mm", value=0.0, step=10.0, key="p_oy")
      p_oz = pc[2].number_input("z mm", value=0.0, step=10.0, key="p_oz")
      p_rx = pc[3].number_input("rot x°", value=0.0, step=15.0, key="p_rx")
      p_ry = pc[4].number_input("rot y°", value=0.0, step=15.0, key="p_ry")
      p_rz = pc[5].number_input("rot z°", value=0.0, step=15.0, key="p_rz")
      p_scale = pc[6].number_input("scale", value=1.0, step=1.0, key="p_scale")

      if chassis_up is None or part_up is None:
          st.markdown('<p class="hint" style="padding-top:.5rem;">Load both the chassis '
                      'and your part to run the check. Only chassis and suspension have '
                      'CAD right now — as your team produces geometry, this works the same '
                      'way for you. Export STEP from your assembly for best results.</p>',
                      unsafe_allow_html=True)
      else:
          import tempfile as _tf
          def _save(uploaded):
              sfx = "." + uploaded.name.split(".")[-1]
              with _tf.NamedTemporaryFile(suffix=sfx, delete=False) as f:
                  f.write(uploaded.getbuffer())
                  return f.name
          ch_path = _save(chassis_up)
          pt_path = _save(part_up)
          try:
              with st.spinner("Loading geometry and checking interference…"):
                  ref = integ_mod.load_part(ch_path)
                  part = integ_mod.load_part(
                      pt_path, offset=(p_ox, p_oy, p_oz), scale=p_scale,
                      rotate_deg=(p_rx, p_ry, p_rz))
                  res = integ_mod.interference_check(part, ref, warn_mm=5.0)
                  psum = integ_mod.part_summary(part)

              vmap = {"CLEAR": ("good", "Part clears the chassis"),
                      "TIGHT": ("warn", "Under 5 mm — review before fab"),
                      "COLLISION": ("bad", "Part intersects the chassis — reposition")}
              tag, msg = vmap[res["verdict"]]
              st.markdown(f'<div class="metric" style="margin:.4rem 0;">'
                          f'<span class="k">INTERFERENCE VERDICT · {integ_mod.TEAMS[team]["label"].upper()}</span>'
                          f'<span class="v {tag}">{res["verdict"]}'
                          f'<span class="u"> · {msg}</span></span></div>',
                          unsafe_allow_html=True)

              mc1, mc2, mc3 = st.columns(3)
              mc1.markdown(metric("Min clearance", f"{res['min_clearance_mm']:.1f}", "mm", tag),
                           unsafe_allow_html=True)
              mc2.markdown(metric("Part overlap", f"{res['collision_fraction']*100:.0f}", "%",
                                  "bad" if res['collision_fraction'] > 0 else "good"),
                           unsafe_allow_html=True)
              mc3.markdown(metric("Part size",
                                  f"{psum['size_mm'][0]:.0f}×{psum['size_mm'][1]:.0f}×{psum['size_mm'][2]:.0f}",
                                  "mm"), unsafe_allow_html=True)

              _fit_result(app, part_name, res, team)

              # Auto-populate the weight budget from this part's CAD volume
              if psum.get("volume_mm3"):
                  st.markdown('<p class="hint" style="margin-top:.4rem;">This part is '
                              'watertight, so its mass can be estimated from CAD volume — '
                              'log it straight into the weight budget:</p>',
                              unsafe_allow_html=True)
                  awc = st.columns([1.6, 1, 1])
                  aw_mat = awc[0].selectbox("Material", list(project_mod.MATERIALS.keys()),
                                            key="awmat")
                  aw_qty = awc[1].number_input("Qty", value=1, min_value=1, step=1, key="awqty")
                  est = project_mod.estimate_mass_g(psum["volume_mm3"], aw_mat)
                  awc[2].markdown(metric("Est. mass each",
                                         f"{est:.0f}" if est else "—", "g"),
                                  unsafe_allow_html=True)
                  if est and st.button("＋ Add to weight budget", key="aw_btn"):
                      s_ = _make_store()
                      s_.add_weight(project_mod.WeightItem(
                          team=team, name=part_name, mass_g=float(est), qty=int(aw_qty),
                          material=aw_mat, source="cad_estimate"))
                      s_.save()
                      st.success(f"Added {part_name} ({est:.0f} g × {aw_qty}) to the budget.")
                  elif not est:
                      st.markdown('<p class="hint">Pick a material with a known density to '
                                  'estimate mass (or use manual entry in WEIGHT & HANDOVER '
                                  'for hollow/lattice parts).</p>', unsafe_allow_html=True)

              fig = go.Figure()
              for mesh, color, name, opac in [(ref, "#5a6b7a", "Chassis", 0.30),
                                              (part, integ_mod.TEAMS[team]["color"], part_name, 0.65)]:
                  v = mesh.vertices
                  f = mesh.faces
                  fig.add_trace(go.Mesh3d(x=v[:, 0], y=v[:, 1], z=v[:, 2],
                                i=f[:, 0], j=f[:, 1], k=f[:, 2],
                                color=color, opacity=opac, name=name, flatshading=True))
              if res["worst_point"] and res["verdict"] != "CLEAR":
                  wp = res["worst_point"]
                  fig.add_trace(go.Scatter3d(x=[wp[0]], y=[wp[1]], z=[wp[2]],
                                mode="markers", marker=dict(size=6, color=RED),
                                name="Worst point"))
              fig.update_layout(
                  paper_bgcolor="rgba(0,0,0,0)",
                  scene=dict(
                      xaxis=dict(backgroundcolor="#0e1216", gridcolor="#1d242c", color="#8d99a6"),
                      yaxis=dict(backgroundcolor="#0e1216", gridcolor="#1d242c", color="#8d99a6"),
                      zaxis=dict(backgroundcolor="#0e1216", gridcolor="#1d242c", color="#8d99a6"),
                      aspectmode="data", camera=dict(eye=dict(x=1.6, y=-1.5, z=0.9))),
                  font=dict(family="JetBrains Mono", color="#cdd6df", size=10),
                  height=520, margin=dict(l=0, r=0, t=10, b=0),
                  legend=dict(bgcolor="rgba(0,0,0,0)", font=dict(size=10)))
              st.plotly_chart(fig, width='stretch')
              st.markdown('<p class="hint">If the part is in the wrong place relative to '
                          'the chassis, adjust the offset and rotation above until it sits '
                          'where it mounts. The red dot marks the tightest/worst point so '
                          'you know which corner to move.</p>', unsafe_allow_html=True)
          except Exception as e:
              st.error(f"Could not process the files: {e}")
          finally:
              for p in (ch_path, pt_path):
                  try:
                      os.unlink(p)
                  except Exception:
                      pass


def _fit_result(app, part_name, res, team):
    """Does the part fit where the subteam wants it? Clearances in mm."""
    import streamlit as st
    from suspension import integration as integ_mod, project as project_mod
    _make_shared_store, _make_store, uval = app.make_shared_store, app.make_store, app.uval

    if res["verdict"] in ("COLLISION", "TIGHT"):
        tlabel = integ_mod.TEAMS[team]["label"]
        if res["verdict"] == "COLLISION":
            suggested = (f"{tlabel}: {part_name} intersects the chassis "
                         f"(overlap {res['collision_fraction']*100:.0f}%, "
                         f"worst point {uval(res['min_clearance_mm'], 'mm')} inside). "
                         f"Repositioned / flagged for redesign before fabrication.")
        else:
            suggested = (f"{tlabel}: {part_name} clears the chassis by only "
                         f"{uval(res['min_clearance_mm'], 'mm', fmt='{:.1f}')} — below the {uval(5.0, 'mm')} "
                         f"margin. Reviewed for clearance before fabrication.")
        st.markdown('<p class="hint" style="margin-top:.4rem;">⚑ This is worth '
                    'recording for handover — log it so next year knows the '
                    'constraint existed, and ping the team that owns what it '
                    'hits:</p>', unsafe_allow_html=True)
        edited = st.text_area("Decision note (edit before logging)",
                              value=suggested, height=80, key="autocap_team")
        ncol = st.columns([1.6, 1.4, 1.4])
        notify_opts = ["(don't notify)"] + list(integ_mod.TEAMS.keys())
        default_idx = notify_opts.index("chassis") if "chassis" in notify_opts else 0
        notify_team = ncol[0].selectbox(
            "Notify team", notify_opts, index=default_idx,
            format_func=lambda k: k if k == "(don't notify)"
            else integ_mod.TEAMS[k]["label"], key="notify_team")
        notify_urgent = ncol[1].checkbox("Mark urgent", key="notify_urgent",
                                         value=(res["verdict"] == "COLLISION"))
        note_author = ncol[2].text_input("Your name", key="notify_author")
        if st.button("＋ Log to handover" +
                     (" & notify" if notify_team != "(don't notify)" else ""),
                     key="autocap_team_btn"):
            _s = _make_store()
            _s.add_decision(project_mod.Decision(
                team=team, title=f"{part_name} chassis {res['verdict'].lower()}",
                rationale=edited, author="TEAM FIT", tags="auto-captured"))
            posted = ""
            if notify_team != "(don't notify)":
                # The notification is a Lead Note — a cross-workspace
                # shared surface — so it posts to the SHARED store
                # (the decision above stays in this workspace).
                _ns = _make_shared_store()
                _ns.add_note(project_mod.Note(
                    from_team=team, to_team=notify_team,
                    message=(f"{part_name} {res['verdict'].lower()} vs chassis "
                             f"(min {uval(res['min_clearance_mm'], 'mm', fmt='{:.1f}')}). {edited}"),
                    author=note_author or "TEAM FIT",
                    is_request=True, urgent=notify_urgent))
                _ns.save()
                posted = f" · note sent to {integ_mod.TEAMS[notify_team]['label']}"
            _s.save()
            st.success(f"Logged to handover{posted}.")


def _frame_planner(app):
    """Check, compare and draw a frame: tube sizes in mm, stiffness in N*m/deg."""
    import html as _html
    import numpy as np
    import streamlit as st
    from suspension import tubeframe as tf_mod
    _do_rerun = app.do_rerun
    metric = app.metric
    publish_export_geometry = app.publish_export_geometry
    unum = app.unum

    _tf_verdict_cls = _frame_audit(app)

    # ---- 3 · panels & attachments (the four subteam briefs) ---------------- #
    with st.expander("🔩 Panel & attachment planner — seat & harness · floor · "
                     "firewall · aero panels", expanded=False):
        _KINDS = [("aero", "Aero panel / bodywork"), ("floor", "Chassis floor"),
                  ("firewall", "Firewall"), ("seat", "Seat panel")]
        _pk = st.radio("Panel", [k for k, _ in _KINDS],
                       format_func=dict(_KINDS).get, horizontal=True,
                       key="tf_panel_kind")
        _pc1 = st.columns(4)
        _p_w = unum(_pc1[0], "Width (mm)", 50.0, 3000.0, 900.0, 'mm', step=10.0, key="tf_p_w")
        _p_h = unum(_pc1[1], "Height (mm)", 50.0, 3000.0, 450.0, 'mm', step=10.0, key="tf_p_h")
        _p_t = unum(_pc1[2], "Thickness (mm)", 0.3, 15.0, 2.0, 'mm', step=0.1, key="tf_p_t")
        _p_mat = _pc1[3].selectbox("Material", list(tf_mod.PANEL_MATERIALS),
                                   key="tf_p_mat")
        _pc2 = st.columns(4)
        _p_pitch = unum(_pc2[0], "Fastener pitch (mm)", 20.0, 1000.0, 150.0, 'mm', step=5.0, key="tf_p_pitch")
        _p_v = unum(_pc2[1], "Top speed (km/h)", 0.0, 200.0, 110.0, 'km/h', step=5.0, key="tf_p_v", help="Sets the aero pressure via q = ½ρv²·Cp "
                                         "(Cp 1.2, conservative worst patch).")
        _p_press = unum(_pc2[2], "…or pressure override (kPa)", 0.0, 50.0, 0.0, 'kPa', step=0.1, key="tf_p_press", help="0 = use the speed-derived q.")
        _p_g = _pc2[3].number_input("Inertial g (vibration)", 0.0, 20.0, 3.0,
                                    0.5, key="tf_p_g",
                                    help="Screening judgement figure, not a "
                                         "rulebook load.")
        _plan = tf_mod.plan_panel_attachment(
            _pk, _p_w, _p_h, _p_t, _p_mat, _p_pitch,
            pressure_kPa=(_p_press if _p_press > 0 else None),
            speed_kph=_p_v if _p_press <= 0 else None, g_load=_p_g)
        _pm = st.columns(4)
        _pm[0].markdown(metric("Fasteners", str(_plan.n_fasteners), ""),
                        unsafe_allow_html=True)
        _pm[1].markdown(metric("Load / fastener",
                               f"{_plan.load_per_fastener_N:.0f}", "N"),
                        unsafe_allow_html=True)
        _pm[2].markdown(metric("Deflection between",
                               f"{_plan.deflection_mm:.2f}", "mm",
                               "good" if _plan.deflection_mm
                               <= _plan.deflection_limit_mm else "bad"),
                        unsafe_allow_html=True)
        _pm[3].markdown(metric("Max stable pitch",
                               f"{_plan.max_pitch_mm:.0f}" if
                               np.isfinite(_plan.max_pitch_mm) else "∞", "mm",
                               _tf_verdict_cls[_plan.verdict]),
                        unsafe_allow_html=True)
        st.markdown(f'<p class="hint">{_html.escape(_plan.notes)} Pressure used: '
                    f'{_plan.pressure_kPa:.2f} kPa; panel mass '
                    f'{_plan.panel_mass_kg:.2f} kg. <b>Max stable pitch</b> is '
                    'aero\'s "how close together do the mounting points need to '
                    'be" answered in millimetres.</p>', unsafe_allow_html=True)
        st.dataframe([{
            "Fastener": _o["name"],
            "Quick-release": "yes" if _o["quick_release"] else "no",
            "Capacity (N)": _o["capacity_N"],
            "FoS": _o["fos"],
            "Screens": "✓" if _o["ok"] else "✗",
            "Note": _o["note"],
        } for _o in _plan.options], width="stretch", hide_index=True)
        st.markdown('<p class="hint">Capacities are typical published figures '
                    '(judgement) — confirm against the vendor datasheet before '
                    'manufacture.</p>', unsafe_allow_html=True)

        st.markdown("###### Seat & harness — attachment loads")
        _hc = st.columns(4)
        _h_m = unum(_hc[0], "Driver + gear (kg)", 40.0, 150.0, 77.0, 'kg', step=1.0, key="tf_h_m")
        _h_g = _hc[1].number_input("Frontal decel (g)", 5.0, 40.0, 20.0, 1.0,
                                   key="tf_h_g",
                                   help="Screening judgement figure. The rules set "
                                        "their own minimum per mount, whatever it gives.")
        _h_sa = _hc[2].number_input("Shoulder belt angle (°)", 0.0, 45.0, 10.0,
                                    1.0, key="tf_h_sa")
        _h_la = _hc[3].number_input("Lap belt angle (°)", 30.0, 80.0, 55.0, 1.0,
                                    key="tf_h_la")
        _har = tf_mod.harness_attachment_loads(
            driver_mass_kg=_h_m, decel_g=_h_g,
            shoulder_angle_deg=_h_sa, lap_angle_deg=_h_la)
        st.dataframe([{
            "Attachment": _p["point"], "Count": _p["n"],
            "Belt tension (N)": round(_p["belt_tension_N"]),
            "Rules minimum (N)": round(_p["rule_min_N"]),
            "Size it for (N)": round(_p["design_N"]),
            "Mounts to": _p["mounts_to"],
        } for _p in _har["points"]], width="stretch", hide_index=True)
        st.markdown('<p class="hint">Put the last number into the Brakes tab\'s '
                    '<b>Bolt &amp; bracket FoS</b> screen as the bracket load '
                    'P (tension, not shear) to size the tab and weld. '
                    + _html.escape(_har["note"]) + '</p>',
                    unsafe_allow_html=True)

        _sc2 = st.columns(4)
        _s_m = unum(_sc2[0], "Seat mass (kg)", 1.0, 20.0, 4.0, 'kg', step=0.5, key="tf_s_m")
        _s_n = _sc2[1].number_input("Seat mounts", 2, 8, 4, 1, key="tf_s_n")
        _s_f = _sc2[2].selectbox("Seat fastener",
                                 [o["name"] for o in tf_mod.FASTENER_OPTIONS],
                                 index=3, key="tf_s_f")
        _seat = tf_mod.seat_mount_check(_s_m, _h_m, n_mounts=int(_s_n),
                                        fastener=_s_f)
        _sc2[3].markdown(metric("Removable-seat verdict", _seat["verdict"], "",
                                _tf_verdict_cls[_seat["verdict"]]),
                         unsafe_allow_html=True)
        st.markdown(f'<p class="hint">{_seat["load_per_mount_N"]:.0f} N per '
                    f'mount at {_seat["resultant_g"]:.1f} g resultant. '
                    + _html.escape(_seat["note"]) + '</p>',
                    unsafe_allow_html=True)

    # ---- Node gusset — DXF export inputs -------------------------------- #
    # The Chassis Mesh & DXF tab draws a node gusset plate from these leg
    # lengths. They live here so the user enters the export geometry in the
    # chassis tab, not only via a 3D part.
    st.markdown("#### 📐 Node gusset — DXF export inputs")
    st.markdown(
        '<p class="hint" style="margin:0 0 8px;">The <b>Mesh &amp; DXF</b> panel '
        'draws a tube-node gusset plate from these two leg lengths. Fill them '
        'in here and the export unlocks automatically.</p>',
        unsafe_allow_html=True)
    with st.expander("📐 Enter gusset leg lengths", expanded=False):
        _gu_cols = st.columns(2)
        _gu_a = unum(_gu_cols[0], "Gusset leg A (mm)", 10.0, 500.0, float(st.session_state.get("_gu_leg_a_mm", 60.0)), 'mm', step=1.0, key="gu_leg_a_mm", help="Length of the first gusset leg — one edge of the triangular "
                 "reinforcement plate at the tube node.")
        _gu_b = unum(_gu_cols[1], "Gusset leg B (mm)", 10.0, 500.0, float(st.session_state.get("_gu_leg_b_mm", 45.0)), 'mm', step=1.0, key="gu_leg_b_mm", help="Length of the second gusset leg — the other edge meeting at "
                 "the node.")
        st.session_state["_gu_leg_a_mm"] = _gu_a
        st.session_state["_gu_leg_b_mm"] = _gu_b
        if _gu_a > 0 and _gu_b > 0:
            try:
                publish_export_geometry("chassis", {
                    "leg_a_mm": round(float(_gu_a), 1),
                    "leg_b_mm": round(float(_gu_b), 1),
                    "holes": [{"c": (_gu_a * 0.28, _gu_b * 0.18), "r": 5.0},
                              {"c": (_gu_a * 0.14, _gu_b * 0.5), "r": 5.0}],
                    "source": "Chassis tab — gusset leg inputs",
                })
                st.success(
                    f"✓ Gusset locked in: legs {_gu_a:g} × {_gu_b:g} mm — the "
                    "Mesh & DXF panel will now draw the gusset plate.")
            except Exception as _gu_err:
                st.warning(f"Couldn't publish gusset geometry: {_gu_err}")
        else:
            st.info("Enter both gusset legs above to unlock the chassis DXF export.")

    st.markdown('<p class="hint">Any subteam in this workspace: load the shared chassis once as '
                'the reference, then load your part (caliper, radiator, battery box, '
                'wing mount, ECU tray — anything). You get the same collision / tight / '
                'clear verdict suspension gets. <b>If you can\'t out-spend another team, '
                'out-integrate them</b> — catch the interference here before the first '
                'cut, because rework is the tax for not integrating in CAD.</p>',
                unsafe_allow_html=True)


def _frame_audit(app):
    """An uploaded frame against the tube rules (mm)."""
    import html as _html
    import json
    import plotly.graph_objects as go
    import streamlit as st
    from suspension import analytics as _axn, rulebook as _rulebook, tubeframe as tf_mod
    from ui.shell import AMBER, RED
    _do_rerun, metric, unum = app.do_rerun, app.metric, app.unum

    # ==================== 🧱 FRAME PLANNER (tubeframe.py) ==================== #
    # Three expanders = the three 06/29 pain points: triangulation/load-path
    # legality, Size-C sourcing trade, and the four subteams' attachment briefs.
    st.markdown("#### 🧱 Frame Planner — triangulation · tube sourcing · attachments")
    st.markdown(
        '<p class="hint" style="margin:0 0 8px;">The chassis details computed: '
        'audit the frame graph for untriangulated bays and load-path interruptions, '
        'run the Size comparison sourcing trade with real Δmass/Δcost, and size '
        'every subteam\'s <b>panel &amp; attachment</b> brief (seat &amp; '
        'harness, floor, firewall, aero panels). ' +
        _html.escape(tf_mod.rules_disclaimer()) + '</p>', unsafe_allow_html=True)

    def _tf_frame():
        d = st.session_state.get("tf_frame")
        return tf_mod.FrameGraph.from_dict(d) if d else None

    def _tf_save(g):
        st.session_state["tf_frame"] = g.as_dict()

    _tf_verdict_cls = {"works": "good", "look closer": "warn", "attention": "bad"}

    # ---- 1 · triangulation & load-path audit + 3D wireframe --------------- #
    with st.expander("🔺 Triangulation & load-path audit — 3D frame view",
                     expanded=False):
        _lc = st.columns([1.2, 1.4, 1.4])
        if _lc[0].button("Load demo frame (slide-4 defects)", key="tf_demo"):
            _tf_save(tf_mod.demo_frame())
            try:
                _axn.engage("teamfit", "frame_planner")
            except Exception:
                pass
            _do_rerun()
        _nod_up = _lc[1].file_uploader("Nodes CSV — id,x,y,z,label",
                                       type=["csv", "txt"], key="tf_nodes_csv")
        _tub_up = _lc[2].file_uploader("Tubes CSV — name,a,b,class,size",
                                       type=["csv", "txt"], key="tf_tubes_csv")
        if _nod_up is not None and _tub_up is not None:
            if st.button("Build frame from CSVs", key="tf_build_csv"):
                try:
                    _tf_save(tf_mod.FrameGraph.from_csv(
                        _nod_up.getvalue().decode("utf-8"),
                        _tub_up.getvalue().decode("utf-8")))
                    _do_rerun()
                except Exception as _tfe:
                    st.error(f"Couldn't parse frame CSVs: {_tfe}")

        _g = _tf_frame()
        if _g is None:
            st.info("Load the demo frame (it reproduces the meeting's exact "
                    "defects) or upload your node/tube CSVs. Per-side frames "
                    "audit cleanly — model one side at a time.")
        else:
            # Cached across reruns on the frame geometry itself — widget churn
            # elsewhere in the app never re-walks the graph.
            _audit = _cached_frame_audit(
                json.dumps(st.session_state["tf_frame"], sort_keys=True), _rulebook.current().key)
            _quads, _lands, _tris = (_audit["quads"], _audit["landings"],
                                     _audit["tris"])

            # -- classify edges once; draw one None-separated trace per class -- #
            _bad_edges = set()
            for _q in _quads:
                _ring = _q["bay_nodes"] + [_q["bay_nodes"][0]]
                _bad_edges |= {frozenset((_ring[i], _ring[i + 1]))
                               for i in range(4)}
            _host_names = {_f["host_tube"] for _f in _lands}

            def _seg_xyz(pairs):
                xs, ys, zs = [], [], []
                for _a, _b in pairs:
                    pa, pb = _g.p(_a), _g.p(_b)
                    xs += [pa[0], pb[0], None]
                    ys += [pa[1], pb[1], None]
                    zs += [pa[2], pb[2], None]
                return xs, ys, zs

            _cls_pairs = {"ok": [], "quad": [], "host": []}
            for _t in _g.tubes:
                _k = ("host" if _t.name in _host_names else
                      "quad" if frozenset((_t.a, _t.b)) in _bad_edges else "ok")
                _cls_pairs[_k].append((_t.a, _t.b))
            _diag_pairs = [tuple(_q["suggested_diagonal"]) for _q in _quads]

            _figf = go.Figure()
            for _k, _col, _w, _lbl, _dash in [
                    ("ok",   "#5a8a7a", 4, "Tubes (OK)", "solid"),
                    ("quad", RED,       7, "Untriangulated bay ⚠", "solid"),
                    ("host", AMBER,     6, "Interrupted mid-span ⚠", "solid")]:
                if _cls_pairs[_k]:
                    xs, ys, zs = _seg_xyz(_cls_pairs[_k])
                    _figf.add_trace(go.Scatter3d(
                        x=xs, y=ys, z=zs, mode="lines", name=_lbl,
                        line=dict(color=_col, width=_w, dash=_dash),
                        hoverinfo="skip"))
            if _diag_pairs:
                xs, ys, zs = _seg_xyz(_diag_pairs)
                _figf.add_trace(go.Scatter3d(
                    x=xs, y=ys, z=zs, mode="lines",
                    name="Suggested diagonal (add this)",
                    line=dict(color=RED, width=4, dash="dash"),
                    hoverinfo="skip"))

            _nids = _frame_plot(app, _figf, _g, _lands, _quads, _tris)
            _fmt = lambda n: f"{n} — {_g.nodes[n].label}" if _g.nodes[n].label else n
            def _default_idx(needle, fallback):
                for _i, _n in enumerate(_nids):
                    if needle in _g.nodes[_n].label.lower():
                        return _i
                return fallback
            _pc = st.columns([1.5, 1.5, 1])
            _from = _pc[0].selectbox("From node", _nids, format_func=_fmt,
                                     index=_default_idx("main hoop support", 0),
                                     key="tf_path_from")
            _to = _pc[1].selectbox("To node", _nids, format_func=_fmt,
                                   index=_default_idx("lower side impact",
                                                      len(_nids) - 1),
                                   key="tf_path_to")
            if _pc[2].button("Audit path", key="tf_path_run") and _from != _to:
                _aud = _g.load_path_audit(_from, _to)
                try:
                    _axn.complete("teamfit", "frame_planner")
                except Exception:
                    pass
                st.markdown(metric("Path verdict", _aud["verdict"], "",
                                   _tf_verdict_cls[_aud["verdict"]]),
                            unsafe_allow_html=True)
                st.markdown(f'<p class="hint">{_html.escape(_aud["summary"])}</p>',
                            unsafe_allow_html=True)
                for _w in _aud["weak_nodes"]:
                    _fix = _w["fix"]
                    _fixtxt = (f'add diagonal {" → ".join(_fix["suggested_diagonal"])} '
                               f'({_fix["diagonal_length_mm"]:.0f} mm, size '
                               f'{_fix["diagonal_size"]}, '
                               f'{_fix["diagonal_mass_kg"]:.2f} kg, '
                               f'${_fix["diagonal_cost_usd"]:.2f})'
                               if "suggested_diagonal" in _fix else _fix["note"])
                    st.markdown(f'<p class="hint">⚠ <b>{_html.escape(_w["node"])}'
                                f'</b> ({_html.escape(_w["label"] or "unlabelled")}): '
                                f'{_html.escape(_w["why"])} — fix: '
                                f'{_html.escape(_fixtxt)}.</p>',
                                unsafe_allow_html=True)
                for _it in _aud["interrupted_tubes"]:
                    st.markdown(f'<p class="hint">⚠ <b>{_html.escape(_it["tube"])}'
                                f'</b>: {_html.escape(_it["why"])}.</p>',
                                unsafe_allow_html=True)

    # ---- 2 · tube sourcing trade study ------------------------------------ #
    with st.expander("🧮 Tube sizing & sourcing trade study (Size C → Size B?)",
                     expanded=False):
        _g = _tf_frame()
        if _g is None:
            st.info("Load or build a frame in the audit panel above — the BOM "
                    "and the consolidation trade run off the same frame graph.")
        else:
            _keys = sorted(_g.size_table)
            _cc = st.columns(len(_keys))
            _changed = False
            for _i, _k in enumerate(_keys):
                _sp = _g.size_table[_k]
                _new = _cc[_i].number_input(
                    f"Size {_k} ({_sp.od_mm:g}×{_sp.wall_mm:g}) $/ft",
                    min_value=0.0, max_value=200.0,
                    value=float(_sp.cost_per_ft_usd), step=0.25,
                    key=f"tf_cost_{_k}",
                    help=(_sp.sourcing_risk or "Judgement price — overwrite "
                          "with the Motivo / CSULA-supplier quote."))
                if abs(_new - _sp.cost_per_ft_usd) > 1e-9:
                    _sp.cost_per_ft_usd = _new
                    _sp.cost_is_estimate = False
                    _changed = True
            if _changed:
                _tf_save(_g)

            _tube_table(app, _g, _keys, _tf_save)
    return _tf_verdict_cls


def _frame_plot(app, _figf, _g, _lands, _quads, _tris):
    """The frame in 3D with its nodes and tubes (mm)."""
    import numpy as np
    import plotly.graph_objects as go
    import streamlit as st
    from ui.shell import CYAN, RED
    metric = app.metric

    _nids = list(_g.nodes)
    _npts = np.array([_g.p(n) for n in _nids])
    _ncol = [RED if n not in _tris else CYAN for n in _nids]
    _figf.add_trace(go.Scatter3d(
        x=_npts[:, 0], y=_npts[:, 1], z=_npts[:, 2],
        mode="markers+text", name="Nodes",
        marker=dict(size=5, color=_ncol),
        text=_nids, textposition="top center",
        textfont=dict(size=10, color="#cdd6df"),
        hovertext=[f"{n} — {_g.nodes[n].label or '(unlabelled)'}"
                   + ("" if n in _tris else " · NOT triangulated")
                   for n in _nids],
        hoverinfo="text"))
    _figf.update_layout(
        paper_bgcolor="rgba(0,0,0,0)",
        font=dict(family="JetBrains Mono, monospace",
                  color="#cdd6df", size=11),
        margin=dict(l=0, r=0, t=30, b=0), height=520,
        legend=dict(bgcolor="rgba(0,0,0,0)", font=dict(size=10)),
        scene=dict(aspectmode="data",
                   xaxis=dict(title="x (mm)", gridcolor="#1d242c",
                              backgroundcolor="rgba(0,0,0,0)"),
                   yaxis=dict(title="y (mm)", gridcolor="#1d242c",
                              backgroundcolor="rgba(0,0,0,0)"),
                   zaxis=dict(title="z (mm)", gridcolor="#1d242c",
                              backgroundcolor="rgba(0,0,0,0)")))
    st.plotly_chart(_figf, width="stretch")

    _mc = st.columns(3)
    _mc[0].markdown(metric("Untriangulated bays", str(len(_quads)), "",
                           "bad" if _quads else "good"),
                    unsafe_allow_html=True)
    _mc[1].markdown(metric("Mid-span landings", str(len(_lands)), "",
                           "bad" if _lands else "good"),
                    unsafe_allow_html=True)
    _mc[2].markdown(metric("Nodes off any triangle",
                           str(len(_g.nodes) - len(
                               set(_nids) & _tris)), "",
                           "bad" if len(set(_nids) - _tris) else "good"),
                    unsafe_allow_html=True)

    if _quads:
        st.markdown("###### Open bays — each with its fix")
        st.dataframe([{
            "Bay": " – ".join(_q["bay_nodes"]),
            "Add diagonal": " → ".join(_q["suggested_diagonal"]),
            "Length (mm)": _q["diagonal_length_mm"],
            "Size": _q["diagonal_size"],
            "Mass (kg)": _q["diagonal_mass_kg"],
            "Cost ($)": _q["diagonal_cost_usd"],
        } for _q in _quads], width="stretch", hide_index=True)
    if _lands:
        st.dataframe([{
            "Node": _f["end_node"], "Lands on": _f["host_tube"],
            "Along host": f'{_f["host_fraction"]:.0%}',
            "Arriving tubes": ", ".join(_f["tubes"]),
        } for _f in _lands], width="stretch", hide_index=True)

    # -- the meeting's exact question: node → node path audit -------- #
    st.markdown("###### Load-path audit (slide 4: main hoop support → "
                "lower side impact node)")
    return _nids


def _tube_table(app, _g, _keys, _tf_save):
    """The tubes with their rule size and what to change (mm)."""
    import html as _html
    import streamlit as st
    from suspension import rulebook as _rulebook, tubeframe as tf_mod
    _do_rerun, metric, unum = app.do_rerun, app.metric, app.unum

    _bom = _g.bom_by_spec()
    st.dataframe([{
        "Size": _r["size"],
        "OD×wall": f'{_r["od_mm"]:g}×{_r["wall_mm"]:g}',
        "Tubes": _r["n_tubes"],
        "Length (ft)": round(_r["length_ft"], 1),
        "Mass (kg)": round(_r["mass_kg"], 2),
        "Cost ($)": round(_r["cost_usd"], 2),
        "$/ft": _r["cost_per_ft_usd"],
        "Sourcing": _r["sourcing_risk"] or "—",
        "Price": "estimate" if _r["cost_is_estimate"] else "quoted",
    } for _r in _bom["by_spec"]], width="stretch", hide_index=True)
    _tc = st.columns(3)
    _tc[0].markdown(metric("Frame tube mass",
                           f'{_bom["total"]["mass_kg"]:.2f}', "kg"),
                    unsafe_allow_html=True)
    _tc[1].markdown(metric("Frame tube cost",
                           f'{_bom["total"]["cost_usd"]:.0f}', "$"),
                    unsafe_allow_html=True)
    _tc[2].markdown(metric("Tube count",
                           str(_bom["total"]["n_tubes"]), ""),
                    unsafe_allow_html=True)

    st.markdown("###### Consolidation what-if")
    _sc = st.columns([1, 1, 1.2])
    _f_key = _sc[0].selectbox("Re-spec every…", _keys,
                              index=_keys.index("C") if "C" in _keys else 0,
                              key="tf_cons_from")
    _t_key = _sc[1].selectbox("…into", _keys,
                              index=_keys.index("B") if "B" in _keys else 0,
                              key="tf_cons_to")
    if _f_key != _t_key:
        _trade = _g.consolidate_spec(_f_key, _t_key)
        _dm, _dc = _trade["delta_mass_kg"], _trade["delta_cost_usd"]
        _sc[2].markdown(metric(
            f"{_f_key} → {_t_key} over {_trade['n_tubes']} tubes",
            f"{_dm:+.2f} kg · {_dc:+.0f} $", "",
            "warn" if _dm > 0 else "good"), unsafe_allow_html=True)
        if _trade["rules_violations"]:
            st.error(f"{len(_trade['rules_violations'])} tube(s) would "
                     "fall BELOW their member class minimum — this "
                     "direction is not legal:")
            st.dataframe(_trade["rules_violations"], width="stretch",
                         hide_index=True)
        else:
            st.markdown(f'<p class="hint">{_html.escape(_trade["note"])}'
                        '</p>', unsafe_allow_html=True)
            if st.button(f"Apply: re-spec all Size {_f_key} tubes to "
                         f"{_t_key}", key="tf_cons_apply"):
                _g.apply_consolidation(_f_key, _t_key)
                _tf_save(_g)
                _do_rerun()

    st.markdown("###### Alternative-tubing equivalency screen")
    _ec = st.columns([1, 1, 1.6, 1])
    _e_od = unum(_ec[0], "OD (mm)", 10.0, 60.0, 28.0, 'mm', step=0.1, key="tf_eq_od")
    _e_wl = unum(_ec[1], "Wall (mm)", 0.5, 5.0, 1.6, 'mm', step=0.05, key="tf_eq_wall")
    _e_cls = _ec[2].selectbox(
        "Member class", list(tf_mod.MEMBER_CLASS_MIN_SIZE),
        index=list(tf_mod.MEMBER_CLASS_MIN_SIZE).index("side_impact"),
        format_func=lambda k: tf_mod.MEMBER_CLASS_LABELS[k],
        key="tf_eq_cls")
    _eq = tf_mod.equivalency_check(
        tf_mod.TubeSpec("cand", _e_od, _e_wl), _e_cls, _g.size_table)
    _ec[3].markdown(metric("Screens", "pass" if _eq["passes"] else "FAIL",
                           "", "good" if _eq["passes"] else "bad"),
                    unsafe_allow_html=True)
    st.markdown(
        f'<p class="hint">Size {_eq["size"]}, all must hold ({_rulebook.current().ref("tubes")}): '
        + ", ".join(f'{_n} {"ok" if _eq[_ok] else "<b>TOO SMALL</b>"} (at least {_eq[_lim]:g} {_un})'
                    for _n, _ok, _lim, _un in (
                        ("moment of inertia", "I_ok", "I_min_mm4", "mm⁴"), ("area", "area_ok", "area_min_mm2", "mm²"),
                        ("diameter", "od_ok", "od_min_mm", "mm"), ("wall", "wall_ok", "wall_floor_mm", "mm"))
                    if _eq[_lim])
        + f'. Next to your Size {_eq["size"]} tube: stiffness ×{_eq["EI_ratio"]:.2f}, '
        f'mass {_eq["mass_per_m_delta_kg"]:+.3f} kg/m. Pre-validation screen '
        f'— the rulebook text decides.</p>', unsafe_allow_html=True)


# Frame Planner: the triangulation / load-path audit walks every bay of the
# frame graph on every rerun (st.tabs executes the tab body regardless of which
# tab is visible). The audit depends ONLY on the frame dict, so key it on the
# canonical JSON of that dict: geometry edits recompute, every other widget
# interaction anywhere in the app is a cache hit and re-renders UI only.
def _cached_frame_audit(frame_json: str, rules: str='fsae'):
    import streamlit as st

    @st.cache_data(show_spinner=False, ttl=600, max_entries=8)
    def run(frame_json: str, rules: str='fsae'):
        import json
        from suspension import tubeframe as tf_mod
        _g = tf_mod.FrameGraph.from_dict(json.loads(frame_json))
        return {"quads": _g.untriangulated_quads(),
                "landings": _g.midspan_landings(),
                "tris": _g.triangulated_nodes()}

    return run(frame_json, rules)
