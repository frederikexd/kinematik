# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/compliance.py — the Compliance tab: how much the suspension bends under load
# ============================================================================
"""The Compliance tab: camber and toe change when the arms, tabs and joints give way. The math is in suspension/compliance.py and
suspension/generic_compliance.py."""
from __future__ import annotations


def render(app, _TOPO_LABELS, _topo, kin, rear_kin, veh):
    """Draw the tab. Loads in N, tube sizes in mm, stiffness in N/mm, angles in deg. `kin` and `rear_kin` are the suspension
    solutions."""
    import numpy as np
    import plotly.graph_objects as go
    import streamlit as st
    from suspension import units as units_mod
    from suspension._num import json_finite as _json_finite
    from suspension.generic_compliance import solve_generic_compliance
    from suspension import CompliantCorner, MATERIALS, MemberStiffness, corner_wheel_load, load_flex_body
    from ui.shell import AMBER, CYAN, DIM, PLOT_LAYOUT
    metric = app.metric
    record_activity = app.record_activity
    render_process_library = app.render_process_library
    unum = app.unum

    try:
      render_process_library("suspension", key_prefix="compliance_pl")
    except Exception:
      pass
    if _topo != "double_wishbone":
      # ---- Topology-agnostic compliance (re-iterated) --------------------- #
      # The wishbone path below runs the full iterative CompliantCorner. Every
      # other architecture is solved here by the architecture-agnostic engine,
      # which now runs the SAME re-iterated load↔geometry coupling: it takes the
      # SAME load case + link-stiffness inputs, resolves member axial forces by
      # virtual work through the real constraint solver, deflects each link with
      # per-member materials and non-linear joint compliance, re-solves the
      # mechanism at the deflected pose and iterates to convergence — then reports
      # compliance camber/toe + member force/deflection.
      st.caption(f"Architecture-agnostic flex analysis · {_TOPO_LABELS.get(_topo, _topo)}. "
                 "Member forces by virtual work through the real constraint solver, "
                 "with per-member materials and joint compliance; the load↔geometry "
                 "coupling is re-iterated to convergence — the same re-iterated solver "
                 "the double-wishbone model uses.")
      with st.expander("🧬 Model setup — load case & link stiffness", expanded=False):
          gcL, gcR = st.columns([1, 1])
          with gcL:
              st.markdown('<p class="hint" style="margin-bottom:4px;"><b>Load case</b>'
                          '</p>', unsafe_allow_html=True)
              g_comp_g = st.slider("Lateral acceleration (g)", 0.5, 2.5, 1.5, 0.1,
                                   key="gcomp_g")
              g_comp_axle = st.selectbox("Axle", ["front", "rear"], key="gcomp_axle")
              g_comp_long = st.slider("Longitudinal g (braking +, traction −)",
                                      -1.5, 1.5, 0.0, 0.1, key="gcomp_long")
          with gcR:
              st.markdown('<p class="hint" style="margin-bottom:4px;"><b>Link stiffness'
                          '</b> (applied to every link in this architecture)</p>',
                          unsafe_allow_html=True)
              g_comp_mat = st.selectbox("Tube material", list(MATERIALS.keys()),
                                        key="gcomp_mat")
              g_comp_od = st.number_input("Tube OD", 8.0, 40.0, 19.05, 0.05,
                                          key="gcomp_od")
              g_comp_wall = st.number_input("Tube wall", 0.4, 4.0, 0.9, 0.05,
                                            key="gcomp_wall")
              try:
                  record_activity("chassis", "material",
                                  f"Link tube material: {g_comp_mat} "
                                  f"(OD {g_comp_od:g} mm, wall {g_comp_wall:g} mm)")
              except Exception:
                  pass

      try:
          _gms = MemberStiffness(material=g_comp_mat, od_mm=g_comp_od,
                                 wall_mm=g_comp_wall)

          def _g_stiffness_for(label, a, b):
              return _gms

          g_load = corner_wheel_load(veh, g_comp_axle, g_comp_g, outer=True,
                                     long_g=g_comp_long)
          g_res = solve_generic_compliance(kin, g_load, _g_stiffness_for)
      except Exception as e:
          st.error(f"Compliance solve failed for this topology: {e}")
          g_res = None

      if g_res is not None:
          st.markdown(f'<p class="hint" style="margin-top:10px;"><b>Compliance at '
                      f'{g_comp_g:.1f} g — {g_comp_axle} outer wheel.</b> '
                      f'Contact-patch load: Fz {g_load.Fz:.0f} N, Fy {g_load.Fy:.0f} N.'
                      f'</p>', unsafe_allow_html=True)
          _linkage_result(app, _TOPO_LABELS, _topo, g_res)
    else:
     with st.expander("🧬 Model setup — load case, link stiffness, joints & FEA body",
                      expanded=False):
      comp_axle, comp_g, comp_ktab, comp_long, comp_mat, comp_od, comp_use_tab, comp_wall = _tube_inputs(app)

      comp_use_joints, joint_in_ui, joint_out_ui, tie_in_ui, tie_out_ui = _joint_inputs(app)
      flex_up = st.file_uploader("Flexible body (.flex.json)", type=["json", "flex"],
                                 key="comp_flex")
      flex_body = None
      flex_map = {}
      if flex_up is not None:
          try:
              _d = _json_finite(flex_up)
              flex_body = load_flex_body(_d)
              names = list(flex_body.names)
              st.success(f"Loaded flex body with interface nodes: {', '.join(names)}")
              fm1, fm2, fm3 = st.columns(3)
              fb_member = fm1.selectbox("Apply to member",
                                        ["UF", "UR", "LF", "LR", "TR"], key="fb_member")
              fb_out = fm2.selectbox("Outboard node", names, key="fb_out")
              fb_in = fm3.selectbox("Inboard node", names,
                                    index=min(1, len(names) - 1), key="fb_in")
              flex_map[fb_member] = (fb_out, fb_in)
          except NotImplementedError as e:
              st.error(str(e))
          except Exception as e:
              st.error(f"Could not read flex body: {e}")

     # ---- build the compliant corner and solve --------------------------- #
     try:
         comp_kin = kin if comp_axle == "front" else rear_kin
         stiff = {}
         for m in ("UF", "UR", "LF", "LR"):
             stiff[m] = MemberStiffness(material=comp_mat, od_mm=comp_od,
                                        wall_mm=comp_wall, k_tab=comp_ktab,
                                        joint_in=joint_in_ui, joint_out=joint_out_ui)
         stiff["TR"] = MemberStiffness(material=comp_mat, od_mm=comp_od,
                                       wall_mm=comp_wall,
                                       joint_in=tie_in_ui, joint_out=tie_out_ui)
         # overlay any FEA-backed members (keeping their joints)
         for m, (n_out, n_in) in flex_map.items():
             ji = tie_in_ui if m == "TR" else joint_in_ui
             jo = tie_out_ui if m == "TR" else joint_out_ui
             stiff[m] = MemberStiffness(flex_body=flex_body, node_out=n_out,
                                        node_in=n_in, joint_in=ji, joint_out=jo,
                                        k_tab=comp_ktab
                                        if (comp_use_tab and m != "TR") else None)
         corner = CompliantCorner(comp_kin.hp, stiff)
         load = corner_wheel_load(veh, comp_axle, comp_g, outer=True,
                                  long_g=comp_long)
         res = corner.solve(load)
     except Exception as e:
         st.error(f"Compliance solve failed: {e}")
         res = None

     if res is not None:
      with st.expander("📊 Results — compliance metrics & member axial force / deflection", expanded=False):
          st.markdown(f'<p class="hint" style="margin-top:14px;"><b>Compliance at '
                      f'{comp_g:.1f} g — {comp_axle} outer wheel.</b> '
                      f'Contact-patch load: Fz {load.Fz:.0f} N, Fy {load.Fy:.0f} N.'
                      f'</p>', unsafe_allow_html=True)
          _uL, cam, toe = _deflection_cards(app, res)

          # ---- joint-specific views: where the give is, the curve, the damping --- #
          if comp_use_joints and res.member_joint_deflection:
              bd = [m for m in ("UF", "UR", "LF", "LR", "TR")
                    if m in res.member_joint_deflection]
              link_d = [units_mod.from_metric(
                  res.member_joint_deflection[m]["link"], "mm") for m in bd]
              jin_d = [units_mod.from_metric(
                  res.member_joint_deflection[m]["joint_in"], "mm") for m in bd]
              jout_d = [units_mod.from_metric(
                  res.member_joint_deflection[m]["joint_out"], "mm") for m in bd]
              figB = go.Figure()
              figB.add_trace(go.Bar(x=bd, y=link_d, name="link", marker_color=DIM))
              figB.add_trace(go.Bar(x=bd, y=jin_d, name="inboard joint",
                                    marker_color=CYAN))
              figB.add_trace(go.Bar(x=bd, y=jout_d, name="outboard joint",
                                    marker_color=AMBER))
              figB.update_layout(**PLOT_LAYOUT, barmode="relative", height=320,
                                 title=f"Where the give is — link vs joints ({_uL})")
              figB.update_yaxes(title_text=units_mod.ulabel("axial give (mm, + stretch)"))
              st.plotly_chart(figB, width='stretch')

              jshow = tie_in_ui or joint_in_ui or joint_out_ui
              if jshow is not None:
                  dd = np.linspace(-0.6, 0.6, 161)
                  ff = [jshow.force(float(x)) for x in dd]
                  figJ = go.Figure(go.Scatter(
                      x=[units_mod.from_metric(float(x), "mm") for x in dd],
                      y=[units_mod.from_metric(float(v), "N") for v in ff],
                      mode="lines", line=dict(color=CYAN, width=3)))
                  figJ.update_layout(**PLOT_LAYOUT, height=300,
                                     title=f"Joint force–displacement curve "
                                           f"({jshow.label or jshow.kind})",
                                     xaxis_title=units_mod.ulabel("displacement (mm)"),
                                     yaxis_title=units_mod.ulabel("force (N, + tension)"))
                  st.plotly_chart(figJ, width='stretch')

              try:
                  dsum = corner.damping_summary(load, amplitude_mm=0.3, freq_hz=15.0)
                  st.markdown(
                      f'<p class="hint">Joint damping at 0.3&nbsp;mm / 15&nbsp;Hz '
                      f'dissipates <b>~{dsum["total_energy_per_cycle_mJ"]:.1f}&nbsp;mJ '
                      f'per cycle</b> across all joints. Damping does no work in this '
                      f'steady solve — it is reported here and exported (via '
                      f'<code>linearized_rates</code>) for the transient model, where it '
                      f'actually bites.</p>', unsafe_allow_html=True)
              except Exception:
                  pass


      with st.expander("📈 Compliance steer / camber vs lateral g", expanded=False):
          # compliance steer vs lateral g sweep
          gs_c = np.linspace(0.2, max(2.0, comp_g), 18)
          toes, cams = [], []
          for g in gs_c:
              try:
                  _ld = corner_wheel_load(veh, comp_axle, g, outer=True,
                                          long_g=comp_long)
                  _r = corner.solve(_ld)
                  toes.append(_r.compliance_toe if _r.converged else float("nan"))
                  cams.append(_r.compliance_camber if _r.converged else float("nan"))
              except Exception:
                  toes.append(float("nan")); cams.append(float("nan"))
          figS = go.Figure()
          figS.add_trace(go.Scatter(x=gs_c, y=toes, name="Compliance toe",
                                    line=dict(color=CYAN, width=3)))
          figS.add_trace(go.Scatter(x=gs_c, y=cams, name="Compliance camber",
                                    line=dict(color=AMBER, width=3)))
          figS.update_layout(**PLOT_LAYOUT,
                             title="Compliance steer / camber vs lateral g",
                             xaxis_title="lateral acceleration (g)",
                             yaxis_title="angle change (°)", height=320)
          st.plotly_chart(figS, width='stretch')

          sign_txt = ("toe-out" if toe > 0 else "toe-in")
          st.markdown(f'<p class="hint">At {comp_g:.1f} g this corner deflects into '
                      f'<b>{abs(toe):.3f}° {sign_txt}</b> and {cam:+.3f}° camber. '
                      f'Compliance steer changes the slip angle the tyre actually runs, '
                      f'so it shifts balance and can make the car feel vague or darty even '
                      f'when the kinematic bump steer is perfect. Stiffer tabs, larger '
                      f'tube, or a triangulated tie-rod pickup all pull it back toward '
                      f'zero.</p>', unsafe_allow_html=True)
          if abs(toe) < 1e-4:
              st.markdown('<p class="hint">Bare steel-tube axial stiffness is enormous, '
                          'so with rigid joints the compliance is tiny — which is the '
                          'honest answer. The dominant real-world give is in the joints '
                          'and chassis tabs: tick <b>"Model joint compliance"</b> to add '
                          'rubber/poly bushings or a spherical bearing with lash, tick '
                          '"chassis-tab compliance", or import an FEA body that captures '
                          'the bracket bending, to see realistic numbers.</p>',
                          unsafe_allow_html=True)
          st.markdown('<p class="hint" style="border-left:2px solid #5a4317;'
                      'padding-left:10px;"><b>Steady-state, quasi-static.</b> This is the '
                      'car held at one cornering load — the constraint-mode (static) '
                      'content an MNF carries, which is what governs load↔deflection mid- '
                      'corner. It is not a transient or NVH model: no damper dynamics, no '
                      'modal response, no kerb strikes.</p>', unsafe_allow_html=True)

    # --- Link loads: the force in every link per kN and per g (ui/link_loads.py). --- #
    if _topo == "double_wishbone":
      try:
        from ui import link_loads as _link_loads_ui
        _link_loads_ui.render(kin, rear_kin, veh.p, rear_is_own=rear_kin is not kin)
      except Exception as _ll_err:          # noqa: BLE001 — a broken panel must not kill the tab
        st.error(f"Link loads failed to render: {_ll_err}")
      # --- Check your own link forces: force balance and the tie rod by hand (ui/link_check.py). --- #
      try:
        from ui import link_check as _link_check_ui
        _link_check_ui.render(kin, rear_kin)
      except Exception as _lc_err:          # noqa: BLE001 — a broken panel must not kill the tab
        st.error(f"Link force check failed to render: {_lc_err}")


def _tube_inputs(app):
    """Axle, acceleration in g, tube sizes in mm and tab stiffness in N/mm. Returns what was entered."""
    import streamlit as st
    from suspension import MATERIALS
    record_activity = app.record_activity

    st.markdown('<p class="hint">The rigid model treats every link as infinitely '
                'stiff. Real control arms, pushrods and tie rods stretch under load, '
                'and the chassis tabs flex too — at 1.5 g that shows up as '
                '<b>compliance steer</b> and <b>compliance camber</b> you never asked '
                'for. This tab resolves the member loads at a cornering case, deflects '
                'each link by its axial stiffness, and re-solves the geometry to read '
                'off how much the wheel actually moves. Define link stiffness from tube '
                'size, or import a condensed FEA body (ADAMS&nbsp;Flex-style).</p>',
                unsafe_allow_html=True)

    csL, csR = st.columns([1, 1])
    with csL:
        st.markdown('<p class="hint" style="margin-bottom:4px;"><b>Load case</b></p>',
                    unsafe_allow_html=True)
        comp_g = st.slider("Lateral acceleration (g)", 0.5, 2.5, 1.5, 0.1,
                           key="comp_g")
        comp_axle = st.selectbox("Axle", ["front", "rear"], key="comp_axle")
        comp_long = st.slider("Longitudinal g (braking +, traction −)",
                              -1.5, 1.5, 0.0, 0.1, key="comp_long")
    with csR:
        st.markdown('<p class="hint" style="margin-bottom:4px;"><b>Link stiffness</b>'
                    '</p>', unsafe_allow_html=True)
        comp_mat = st.selectbox("Tube material", list(MATERIALS.keys()),
                                key="comp_mat")
        comp_od = st.number_input("Tube OD", 8.0, 40.0, 19.05, 0.05,
                                  key="comp_od")
        comp_wall = st.number_input("Tube wall", 0.4, 4.0, 0.9, 0.05,
                                    key="comp_wall")
        try:
            record_activity("chassis", "material",
                            f"Link tube material: {comp_mat} "
                            f"(OD {comp_od:g} mm, wall {comp_wall:g} mm)")
        except Exception:
            pass
        comp_use_tab = st.checkbox("Add chassis-tab compliance (series)",
                                   value=False, key="comp_use_tab")
        comp_ktab = None
        if comp_use_tab:
            comp_ktab = st.number_input("Tab stiffness per leg",
                                        500.0, 100000.0, 8000.0, 500.0,
                                        key="comp_ktab")
    return comp_axle, comp_g, comp_ktab, comp_long, comp_mat, comp_od, comp_use_tab, comp_wall


def _deflection_cards(app, res):
    """Toe and camber change at the wheel (deg), and wheel movement in mm."""
    import plotly.graph_objects as go
    import streamlit as st
    from plotly.subplots import make_subplots
    from suspension import units as units_mod
    from ui.shell import AMBER, CYAN, PLOT_LAYOUT
    metric, record_activity = app.metric, app.record_activity

    m1, m2, m3, m4 = st.columns(4)
    toe = res.compliance_toe
    cam = res.compliance_camber
    # FSAE rule of thumb: > ~0.15° compliance steer at the front is worth chasing.
    toe_cls = "good" if abs(toe) < 0.15 else ("warn" if abs(toe) < 0.4 else "bad")
    cam_cls = "good" if abs(cam) < 0.2 else ("warn" if abs(cam) < 0.5 else "bad")
    m1.markdown(metric("Compliance toe", f"{toe:+.3f}", "°", toe_cls),
                unsafe_allow_html=True)
    m2.markdown(metric("Compliance camber", f"{cam:+.3f}", "°", cam_cls),
                unsafe_allow_html=True)
    m3.markdown(metric("Patch lateral shift",
                       f"{res.contact_patch_lateral_shift_mm:+.2f}", "mm"),
                unsafe_allow_html=True)
    m4.markdown(metric("Converged",
                       "yes" if res.converged else "NO",
                       f"{res.summary()['iterations']} it",
                       "good" if res.converged else "bad"),
                unsafe_allow_html=True)

    try:
        record_activity(
            "chassis", "calculation",
            f"Corner compliance: toe {toe:+.3f}°, camber {cam:+.3f}°, "
            f"patch shift {res.contact_patch_lateral_shift_mm:+.2f} mm "
            f"({'converged' if res.converged else 'did NOT converge'})")
    except Exception:
        pass

    # member force / deflection bar chart
    _uF = units_mod.label("N")
    _uL = units_mod.label("mm")
    members = [m for m in ("UF", "UR", "LF", "LR", "TR", "PR")
               if m in res.member_forces]
    forces = [units_mod.from_metric(res.member_forces[m], "N") for m in members]
    defls = [units_mod.from_metric(res.member_deflection.get(m, float("nan")), "mm")
             for m in members]
    figF = make_subplots(specs=[[{"secondary_y": True}]])
    figF.add_trace(go.Bar(x=members, y=forces, name=f"Axial force ({_uF})",
                          marker_color=CYAN, opacity=0.85), secondary_y=False)
    figF.add_trace(go.Scatter(x=members, y=defls, name=f"Deflection ({_uL})",
                              mode="markers", marker=dict(color=AMBER, size=11)),
                   secondary_y=True)
    figF.update_layout(**PLOT_LAYOUT, title="Member axial force & deflection",
                       height=340, barmode="group")
    figF.update_yaxes(title_text=units_mod.ulabel("axial force (N, + tension)"),
                      secondary_y=False)
    figF.update_yaxes(title_text=units_mod.ulabel("deflection (mm, + stretch)"),
                      secondary_y=True)
    st.plotly_chart(figF, width='stretch')
    return _uL, cam, toe


def _joint_inputs(app):
    """Bushings, rod ends and bearings (stiffness in N/mm, play in mm). Returns what was entered."""
    import streamlit as st
    unum = app.unum

    # ---- Non-linear joints: bushings / rod ends / spherical bearings ----- #
    st.markdown('<p class="hint" style="margin-top:10px;border-left:2px solid #25506b;'
                'padding-left:10px;"><b>Joints (bushings / rod ends / spherical '
                'bearings).</b> The rigid model treats every joint as zero-play. Give '
                'the inboard pickups and outboard joints a real non-linear '
                'force–displacement curve — rubber or polyurethane bushings, or a '
                'spherical bearing with a little free-play (lash). On a tube car the '
                'joints, not the links, are usually the dominant give, and the tie-rod '
                'joint is what sets compliance steer.</p>',
                unsafe_allow_html=True)
    comp_use_joints = st.checkbox("Model joint compliance", value=False, key="cj_use")

    from suspension import JointCompliance as _JCui

    def _joint_from_ui(prefix, label, default_kind):
        kinds = ["None", "Rubber bushing", "Polyurethane bushing",
                 "Spherical bearing", "Custom (cubic)"]
        kind = st.selectbox(label, kinds, index=kinds.index(default_kind),
                            key=f"{prefix}_kind")
        if kind == "None":
            return None
        if kind in ("Rubber bushing", "Polyurethane bushing"):
            is_rub = kind.startswith("Rubber")
            c1, c2, c3 = st.columns(3)
            k = unum(c1, "radial rate k₁ (N/mm)", 100.0, 50000.0,
                     1500.0 if is_rub else 6000.0, "N/mm", step=100.0,
                     key=f"{prefix}_k")
            hard = unum(c2, "hardening ×k₁ (/mm²)", 0.0, 50.0,
                        8.0 if is_rub else 4.0, "/mm²", step=0.5,
                        key=f"{prefix}_h")
            loss = c3.number_input("loss factor η", 0.0, 0.5,
                                   0.12 if is_rub else 0.05, 0.01, key=f"{prefix}_l")
            return _JCui.cubic(k, hard * k, loss_factor=loss, label=kind)
        if kind == "Spherical bearing":
            c1, c2, c3 = st.columns(3)
            lash = unum(c1, "lash (mm)", 0.0, 0.5, 0.05, "mm", step=0.01,
                        key=f"{prefix}_lash")
            k = unum(c2, "engaged k (N/mm)", 10000.0, 500000.0, 120000.0,
                     "N/mm", step=5000.0, key=f"{prefix}_k")
            loss = c3.number_input("loss factor η", 0.0, 0.2, 0.01, 0.01,
                                   key=f"{prefix}_l")
            return _JCui.spherical_bearing(lash_mm=lash, k=k, loss_factor=loss)
        c1, c2, c3 = st.columns(3)   # Custom (cubic)
        k1 = unum(c1, "k₁ (N/mm)", 50.0, 200000.0, 3000.0, "N/mm", step=50.0,
                  key=f"{prefix}_k1")
        k3 = unum(c2, "k₃ (N/mm³)", 0.0, 500000.0, 0.0, "N/mm³", step=100.0,
                  key=f"{prefix}_k3")
        loss = c3.number_input("loss factor η", 0.0, 0.5, 0.05, 0.01, key=f"{prefix}_l")
        return _JCui.cubic(k1, k3, loss_factor=loss, label="custom")

    joint_in_ui = joint_out_ui = tie_in_ui = tie_out_ui = None
    if comp_use_joints:
        jc1, jc2 = st.columns(2)
        with jc1:
            st.markdown('<p class="hint"><b>Wishbone inboard</b> (chassis pickups)</p>',
                        unsafe_allow_html=True)
            joint_in_ui = _joint_from_ui("cj_wbi", "Inboard joint", "Rubber bushing")
        with jc2:
            st.markdown('<p class="hint"><b>Wishbone outboard</b> (ball joints)</p>',
                        unsafe_allow_html=True)
            joint_out_ui = _joint_from_ui("cj_wbo", "Outboard joint", "Spherical bearing")
        cj_tie_same = st.checkbox("Use the same joints on the tie rod", value=True,
                                  key="cj_tie_same")
        if cj_tie_same:
            tie_in_ui, tie_out_ui = joint_in_ui, joint_out_ui
        else:
            jt1, jt2 = st.columns(2)
            with jt1:
                tie_in_ui = _joint_from_ui("cj_ti", "Tie-rod inboard", "Rubber bushing")
            with jt2:
                tie_out_ui = _joint_from_ui("cj_to", "Tie-rod outboard", "Spherical bearing")

    # Optional FEA flex-body import (ADAMS Flex-equivalent). A loaded body replaces
    # the analytic tube stiffness for the members it names.
    st.markdown('<p class="hint" style="margin-top:10px;border-left:2px solid #25506b;'
                'padding-left:10px;"><b>FEA flex body (optional).</b> Import a condensed '
                'flexible body as <code>.flex.json</code> — either a beam/bar mesh we '
                'assemble and Guyan-reduce, or a pre-reduced superelement (the interface '
                'nodes + condensed stiffness an ADAMS&nbsp;Flex MNF carries). It is used '
                'for any member whose two endpoints you map to body nodes below.</p>',
                unsafe_allow_html=True)
    return comp_use_joints, joint_in_ui, joint_out_ui, tie_in_ui, tie_out_ui


def _linkage_result(app, _TOPO_LABELS, _topo, g_res):
    """Camber and toe change (deg) for a suspension type that is not a double wishbone."""
    import plotly.graph_objects as go
    import streamlit as st
    from plotly.subplots import make_subplots
    from suspension import units as units_mod
    from ui.shell import AMBER, CYAN, PLOT_LAYOUT
    metric, record_activity = app.metric, app.record_activity

    gm1, gm2, gm3, gm4 = st.columns(4)
    _gt = g_res.compliance_toe
    _gc = g_res.compliance_camber
    _gt_cls = "good" if abs(_gt) < 0.15 else ("warn" if abs(_gt) < 0.4 else "bad")
    _gc_cls = "good" if abs(_gc) < 0.2 else ("warn" if abs(_gc) < 0.5 else "bad")
    gm1.markdown(metric("Compliance toe", f"{_gt:+.3f}", "°", _gt_cls),
                 unsafe_allow_html=True)
    gm2.markdown(metric("Compliance camber", f"{_gc:+.3f}", "°", _gc_cls),
                 unsafe_allow_html=True)
    gm3.markdown(metric("Patch lateral shift",
                        f"{g_res.contact_patch_lateral_shift_mm:+.2f}", "mm"),
                 unsafe_allow_html=True)
    _g_wc = getattr(g_res, "well_conditioned", g_res.converged)
    gm4.markdown(metric("Confidence",
                        "ok" if _g_wc else "low",
                        f"{g_res.iterations} iter" if _g_wc else "near-singular",
                        "good" if _g_wc else "warn"),
                 unsafe_allow_html=True)

    if not _g_wc:
        st.caption("Low confidence: at least one member carries load through a "
                   "non-axial mode this axial model doesn't capture (e.g. "
                   "a twist-beam's torsion beam). Those members are excluded from "
                   "the compliance sum; treat the numbers as indicative.")
    elif not g_res.converged:
        st.caption(f"The load↔geometry loop did not fully settle in "
                   f"{g_res.iterations} iterations (deflections are sub-mm, so "
                   "the result is still useful — treat the last digit with care).")

    try:
        record_activity(
            "chassis", "calculation",
            f"Corner compliance ({_TOPO_LABELS.get(_topo, _topo)}): "
            f"toe {_gt:+.3f}°, camber {_gc:+.3f}°, "
            f"patch shift {g_res.contact_patch_lateral_shift_mm:+.2f} mm")
    except Exception:
        pass

    # member force / deflection bar chart
    _guF = units_mod.label("N")
    _guL = units_mod.label("mm")
    _gmembers = list(g_res.member_forces.keys())
    if _gmembers:
        _gforces = [units_mod.from_metric(g_res.member_forces[m], "N")
                    for m in _gmembers]
        _gdefls = [units_mod.from_metric(g_res.member_deflection.get(m, 0.0), "mm")
                   for m in _gmembers]
        gfigF = make_subplots(specs=[[{"secondary_y": True}]])
        gfigF.add_trace(go.Bar(x=_gmembers, y=_gforces,
                               name=f"Axial force ({_guF})",
                               marker_color=CYAN, opacity=0.85),
                        secondary_y=False)
        gfigF.add_trace(go.Scatter(x=_gmembers, y=_gdefls,
                                   name=f"Deflection ({_guL})", mode="markers",
                                   marker=dict(color=AMBER, size=11)),
                        secondary_y=True)
        gfigF.update_layout(**PLOT_LAYOUT,
                            title="Member axial force & deflection",
                            height=340, barmode="group")
        gfigF.update_yaxes(
            title_text=units_mod.ulabel("axial force (N, + tension)"),
            secondary_y=False)
        gfigF.update_yaxes(
            title_text=units_mod.ulabel("deflection (mm, + stretch)"),
            secondary_y=True)
        st.plotly_chart(gfigF, width='stretch')

    st.caption("Members are this architecture's own links (from the topology "
               "template). Edit their geometry in 📐 Kinematics → ✏️ Edit suspension geometry; "
               "the same tube material/OD/wall above sets every link's axial "
               "stiffness. Per-member materials and joint compliance are "
               "available on the double-wishbone model.")
