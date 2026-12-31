# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/brake_packaging.py — does the pedal box fit, balance bar and pedal travel, in the Brakes tab
# ============================================================================
"""Brakes view: pedal-box length, balance-bar authority and pedal travel. The math is in suspension/pedal_box.py."""
from __future__ import annotations


def render(app, _pb, _mass):
    """The Brakes ▸ Packaging & travel view.

    Three coupled questions the rest of the Brakes tab cannot answer:
      * the assembly is longer than the bay -- where does the length go, and which
        levers buy it back at what cost (the "we need to shorten the blue distance,
        any ideas?" problem, priced),
      * a dual-MC balance bar sets bias with HARDWARE -- can these bores even reach
        the bias the Bias & lock-up view asked for, and with trim left over,
      * every packaging fix is paid for in pedal travel, and travel is the budget
        nobody writes down.

    `_pb` is the imported pedal_box module (verified present by the caller).

    UNITS: the pedal_box engine is metric throughout (mm / N / bar / cc), like the
    rest of the package. EVERY user-facing string built here goes through
    `units_mod.usentence`, which rewrites number+unit pairs into the active system.
    That is deliberate rather than relying on the app's DeltaGenerator prettify
    patch: `st.error`/`st.warning`/`st.info` are bound at Streamlit import time, so
    module-level `st.*` calls never see that patch -- only calls on a container
    (a column or expander) do. Findings come out of the engine as metric prose, so
    they must be converted explicitly here or an imperial user reads millimetres.
    """
    import streamlit as st
    from suspension import units as units_mod
    unum = app.unum
    umetric = app.umetric
    uconv_series = app.uconv_series
    record_feature_activity = app.record_feature_activity

    # Local aliases: _uS converts "<number> <metric unit>" pairs inside prose,
    # _uL rewrites bare unit tokens in labels/titles. Both are no-ops in metric.
    _uS = units_mod.usentence
    _uL = units_mod.ulabel

    def _banner(f, container=None):
        """Render one Finding on the right channel, unit-converted."""
        _tgt = container if container is not None else st
        {"ok": _tgt.success, "warning": _tgt.warning, "fail": _tgt.error,
         "missing": _tgt.info}.get(f.severity.value, _tgt.info)(_uS(f.message))

    _capture = _make_capture(app)

    _pv = st.radio("View", ["Packaging stack-up", "Balance bar & bias",
                            "Pedal travel budget"],
                   horizontal=True, key="pedalbox_view",
                   label_visibility="collapsed")

    # Shared geometry, kept in session so the three views describe ONE pedal box.
    _ratio = float(st.session_state.get("brake_pedal_ratio", 5.0))
    _bore = float(st.session_state.get("brake_mc_bore_mm", 15.875))
    _pforce = float(st.session_state.get("brake_driver_pedal_force", 500.0))
    _rotor = float(st.session_state.get("brake_rotor_dia_mm", 220.0))

    # ==================================================================== #
    if _pv == "Packaging stack-up":
        _lever, _mcfam, _outlet, _rest, _stack, _tilt = _stack_inputs(app, _capture, _pb, _ratio, _uL, _uS)

        for _f in _stack.findings:
            _banner(_f)

        # ---- the "any ideas?" menu, priced -----------------------------
        if _stack.deficit_mm > 0:
            st.markdown("##### " + _uS(f"Where the {_stack.deficit_mm:.1f} mm "
                                       f"could come from"))
            _rank = st.select_slider(
                "How much are you willing to change?",
                options=["Adjustment only", "Parts, no performance cost",
                         "Trade pedal force or travel", "Re-layout"],
                value="Trade pedal force or travel", key="pbx_rank")
            _rank_n = {"Adjustment only": 0, "Parts, no performance cost": 1,
                       "Trade pedal force or travel": 2, "Re-layout": 3}[_rank]

            _opts = _pb.shorten_options(
                _stack, pedal_lever_mm=_lever, pedal_ratio=_ratio,
                pedal_rest_angle_deg=float(_rest), mc_bore_mm=_bore,
                mc_family=_mcfam, mc_outlet=_outlet, tilt_deg=float(_tilt))
            _plan = _pb.plan_shortening(_stack, _opts, max_cost_rank=_rank_n)

            _rank_options(_capture, _opts, _plan, _rank, _uS)

            for _f in _plan.findings:
                _banner(_f)

    # ==================================================================== #
    elif _pv == "Balance bar & bias":
        st.markdown(
            '<p class="hint" style="margin:-2px 0 8px;">The Bias &amp; lock-up view '
            'tells you what bias the car <i>wants</i>. This tells you what your '
            '<b>bores and calipers can actually make</b>. The bar only trims bias '
            '— the hardware sets it, and a bar sitting against its stop has no trim '
            'left for a test day.</p>', unsafe_allow_html=True)

        _bc = st.columns(4)
        _bf = unum(_bc[0], "Front MC bore (mm)", 12.0, 25.4, _bore, "mm",
                   step=0.397, key="pbx_bore_f")
        _br = unum(_bc[1], "Rear MC bore (mm)", 12.0, 25.4, 17.5, "mm",
                   step=0.397, key="pbx_bore_r")
        _barL = unum(_bc[2], "Bar clevis spacing (mm)", 30.0, 120.0, 60.0, "mm",
                     step=2.0, key="pbx_barL")
        _target = _bc[3].slider(
            "Target front bias (%)", 40, 85,
            int(st.session_state.get("brake_front_bias_pct", 65)), 1,
            key="pbx_target") / 100.0

        _bc2 = st.columns(4)
        _cpf = unum(_bc2[0], "Front caliper piston ⌀ (mm)", 15.0, 45.0, 30.0, "mm",
                    step=1.0, key="pbx_cpf")
        _cpr = unum(_bc2[1], "Rear caliper piston ⌀ (mm)", 15.0, 45.0, 25.0, "mm",
                    step=1.0, key="pbx_cpr")
        _rdf = unum(_bc2[2], "Front rotor ⌀ (mm)", 150.0, 320.0, _rotor, "mm",
                    step=5.0, key="pbx_rdf")
        _rdr = unum(_bc2[3], "Rear rotor ⌀ (mm)", 150.0, 320.0, 200.0, "mm",
                    step=5.0, key="pbx_rdr")

        _front = _pb.CircuitSpec(mc_bore_mm=_bf, caliper_piston_dia_mm=_cpf,
                                 pistons_per_side=2, opposed=True,
                                 rotor_dia_mm=_rdf, n_corners=2)
        _rear = _pb.CircuitSpec(mc_bore_mm=_br, caliper_piston_dia_mm=_cpr,
                                pistons_per_side=1, opposed=True,
                                rotor_dia_mm=_rdr, n_corners=2)

        _auth = _bias_bar_reach(app, _barL, _front, _pb, _pforce, _ratio, _rear, _target, _uL, _uS)

        for _f in _auth.findings:
            _banner(_f)

        _at = _pb.balance_bar_bias(
            pedal_force_N=_pforce, pedal_ratio=_ratio, front=_front, rear=_rear,
            bar_length_mm=_barL,
            bar_offset_mm=(_auth.offset_for_target_mm
                           if _auth.target_reachable else 0.0))
        _p = st.columns(4)
        umetric(_p[0], "Front line pressure", _at.pressure_front_bar, "bar")
        umetric(_p[1], "Rear line pressure", _at.pressure_rear_bar, "bar")
        umetric(_p[2], "Front axle torque", _at.torque_front_Nm, "N·m")
        umetric(_p[3], "Rear axle torque", _at.torque_rear_Nm, "N·m")
        st.caption(_uS(f"At {_pforce:.0f} N of pedal force through a "
                       f"{_ratio:.2f} pedal ratio")
                   + (_uS(f", bar at {_auth.offset_for_target_mm:+.2f} mm.")
                      if _auth.target_reachable else ", bar centred."))

        # Carry the achieved pressures forward so the travel view uses the
        # pressure this hardware ACTUALLY makes, not a round number.
        st.session_state["pbx_press_f"] = float(_at.pressure_front_bar)
        st.session_state["pbx_press_r"] = float(_at.pressure_rear_bar)

        _capture(
            "bias",
            dict(bias_min=_auth.bias_min, bias_max=_auth.bias_max,
                 bias_at_centre=_auth.bias_at_centre, target=_target,
                 reachable=_auth.target_reachable,
                 offset_mm=_auth.offset_for_target_mm,
                 per_turn=_auth.bias_per_turn,
                 bore_f=_bf, bore_r=_br, bar_len_mm=_barL,
                 press_f=_at.pressure_front_bar, press_r=_at.pressure_rear_bar,
                 torque_f=_at.torque_front_Nm, torque_r=_at.torque_rear_Nm),
            "calculation", "Balance-bar bias authority",
            f"reachable {_auth.bias_min*100:.1f}%–{_auth.bias_max*100:.1f}% front; "
            f"target {_target*100:.0f}% "
            + (_uS(f"reachable at {_auth.offset_for_target_mm:+.2f} mm bar offset")
               if _auth.target_reachable else "NOT reachable with these bores"))


    # ==================================================================== #
    else:   # Pedal travel budget
        _tr = _pedal_travel(app, _bore, _capture, _pb, _ratio, _rotor, _uL, _uS)

        for _f in _tr.findings:
            _banner(_f)

        with st.expander("What each consumer is, and why it is that size"):
            for _i in sorted(_tr.items, key=lambda x: -x.volume_cc):
                st.markdown(
                    _uS(f"**{_i.name}** — {_i.volume_cc:.3f} cc")
                    + ("  ·  scales with pressure" if _i.pressure_dependent
                       else "  ·  fixed geometry"))
                if _i.note:
                    st.caption(_uS(_i.note))


def _stack_inputs(app, _capture, _pb, _ratio, _uL, _uS):
    """The pedal, master cylinder and fittings that have to fit (mm, deg). Returns what was entered."""
    import streamlit as st
    unum = app.unum

    st.markdown(
        '<p class="hint" style="margin:-2px 0 8px;">Every millimetre of the '
        'installed length gets an owner. The segment CAD envelope checks most '
        'often miss is the <b>line exit behind the cylinders</b> — the fitting '
        'plus the bend radius the hardline needs to turn away. It is in here.</p>',
        unsafe_allow_html=True)

    _sc = st.columns(4)
    _avail = unum(_sc[0], "Space available (mm)", 120.0, 600.0, 290.0, "mm",
                  step=5.0, key="pbx_avail",
                  help="Bulkhead face to where the pedal pad has to sit.")
    _lever = unum(_sc[1], "Pedal lever, pad→pivot (mm)", 40.0, 250.0,
                  float(st.session_state.get("pedal_lever", 90.0)), "mm",
                  step=5.0, key="pbx_lever")
    _rest = _sc[2].slider("Pedal rest angle (° from X)", 5, 55, 25, 1,
                          key="pbx_rest",
                          help="A more upright pedal projects less length "
                               "onto X. Cheap length, paid for in ankle angle.")
    _tilt = _sc[3].slider("Cylinder tilt (°)", 0, 20, 0, 1, key="pbx_tilt",
                          help="Tilted cylinders only cost cos(tilt) of their "
                               "length along X — but load the bore sideways.")

    _sc2 = st.columns(4)
    _mcfam = _sc2[0].selectbox("Cylinder family", list(_pb.MC_FAMILIES.keys()),
                               index=1, key="pbx_fam")
    _measured = unum(_sc2[1], "Measured MC body length (mm · 0 = catalogue)",
                     0.0, 250.0, 0.0, "mm", step=1.0, key="pbx_mcmeas",
                     help="Put a caliper on the actual cylinder. Catalogue "
                          "lengths differ by 20.0 mm to 40.0 mm across families — often "
                          "most of the deficit.")
    _outlet = _sc2[2].selectbox("MC outlet / line exit",
                                list(_pb.FITTING_STACK_MM.keys()),
                                key="pbx_outlet",
                                help="Includes the hardline bend radius, not "
                                     "just the fitting.")
    _push = unum(_sc2[3], "Pushrod length (mm)", 20.0, 150.0, 55.0, "mm",
                 step=1.0, key="pbx_push")

    _stack = _pb.stack_up(
        available_mm=_avail, pedal_lever_mm=_lever, pedal_ratio=_ratio,
        pedal_rest_angle_deg=float(_rest), tilt_deg=float(_tilt),
        mc_family=_mcfam, mc_outlet=_outlet, pushrod_mm=_push,
        mc_body_mm=(_measured if _measured > 0 else None),
        mc_body_measured=bool(_measured > 0))

    _m = _stack_result(app, _capture, _mcfam, _measured, _outlet, _stack, _uL, _uS)
    return _lever, _mcfam, _outlet, _rest, _stack, _tilt


def _bias_bar_reach(app, _barL, _front, _pb, _pforce, _ratio, _rear, _target, _uL, _uS):
    """How far the balance bar can move the brake bias (lengths in mm, force in N)."""
    import plotly.graph_objects as go
    import streamlit as st
    from suspension import units as units_mod
    uconv_series = app.uconv_series

    _auth = _pb.bias_authority(pedal_force_N=_pforce, pedal_ratio=_ratio,
                               front=_front, rear=_rear,
                               bar_length_mm=_barL, target_bias=_target)

    _m = st.columns(4)
    _m[0].metric("Reachable band",
                 f"{_auth.bias_min*100:.0f}–{_auth.bias_max*100:.0f}%")
    _m[1].metric("Centred bar", f"{_auth.bias_at_centre*100:.1f}%")
    _m[2].metric("Target reachable?",
                 "Yes" if _auth.target_reachable else "No",
                 delta=(_uS(f"at {_auth.offset_for_target_mm:+.2f} mm")
                        if _auth.target_reachable else "change a bore"),
                 delta_color="normal" if _auth.target_reachable else "inverse")
    _m[3].metric("Bias per adjuster turn",
                 f"{_auth.bias_per_turn*100:.2f}%",
                 help="What the driver gets from one turn between runs.")

    _xs = uconv_series([s["offset_mm"] for s in _auth.sweep], "mm")
    _ys = [s["bias_front"]*100 for s in _auth.sweep]
    _figb = go.Figure()
    _figb.add_trace(go.Scatter(x=_xs, y=_ys, mode="lines", name="achievable",
                               line=dict(color="#ff9f2e", width=3)))
    _figb.add_hline(y=_target*100, line_dash="dash", line_color="#5ad17a",
                    annotation_text=f"target {_target*100:.0f}%")
    if _auth.target_reachable:
        _figb.add_vline(
            x=units_mod.from_metric(_auth.offset_for_target_mm, "mm"),
            line_dash="dot", line_color="#5ad17a")
    _figb.update_layout(
        title="Front bias vs balance-bar position", height=320,
        xaxis_title=_uL("bar offset toward the front cylinder (mm)"),
        yaxis_title="front torque bias (%)",
        paper_bgcolor="rgba(0,0,0,0)", plot_bgcolor="rgba(0,0,0,0)",
        font=dict(color="#cdd6df", size=11),
        margin=dict(l=0, r=0, t=36, b=0), showlegend=False)
    st.plotly_chart(_figb, width='stretch', key="pbx_bias_curve")
    return _auth


def _stack_result(app, _capture, _mcfam, _measured, _outlet, _stack, _uL, _uS):
    """Does the master cylinder stack fit? Lengths in mm."""
    import plotly.graph_objects as go
    import streamlit as st
    from suspension import units as units_mod
    uconv_series, umetric = app.uconv_series, app.umetric

    _m = st.columns(3)
    umetric(_m[0], "Installed length", _stack.installed_mm, "mm")
    umetric(_m[1], "Available", _stack.available_mm, "mm")

    _capture(
        "stack",
        dict(installed_mm=_stack.installed_mm,
             available_mm=_stack.available_mm,
             deficit_mm=_stack.deficit_mm, verdict=_stack.verdict,
             is_estimate=_stack.is_estimate, outlet=_outlet,
             mc_family=(_mcfam if _measured <= 0 else "measured part"),
             segments=[(s.name, s.length_mm) for s in
                       sorted(_stack.segments, key=lambda s: -s.length_mm)]),
        "calculation", "Pedal-box longitudinal stack-up",
        _uS(f"{_stack.installed_mm:.1f} mm installed vs "
            f"{_stack.available_mm:.1f} mm available — {_stack.verdict}"
            + (f", {_stack.deficit_mm:.1f} mm to find"
               if _stack.deficit_mm > 0 else "")))
    _m[2].metric("Verdict", _stack.verdict,
                 delta=(_uS(f"{_stack.deficit_mm:+.1f} mm")
                        if abs(_stack.deficit_mm) > 0.5 else None),
                 delta_color="inverse" if _stack.deficit_mm > 0 else "normal")

    # Where the length actually goes, longest-first.
    _segs = sorted(_stack.segments, key=lambda s: s.length_mm)
    _seg_x = uconv_series([s.length_mm for s in _segs], "mm")
    _fig = go.Figure(go.Bar(
        x=_seg_x, y=[s.name for s in _segs],
        orientation="h", marker_color="#ff9f2e",
        text=[f"{v:.1f}" if units_mod.is_us() else f"{v:.0f}"
              for v in _seg_x], textposition="outside"))
    _fig.update_layout(
        title=_uL("Where the length goes (mm)"), height=360,
        paper_bgcolor="rgba(0,0,0,0)", plot_bgcolor="rgba(0,0,0,0)",
        font=dict(color="#cdd6df", size=11),
        margin=dict(l=0, r=40, t=36, b=0), xaxis_title=_uL("mm"))
    st.plotly_chart(_fig, width='stretch', key="pbx_stack_bar")
    return _m


def _rank_options(_capture, _opts, _plan, _rank, _uS):
    """The packaging options side by side (lengths in mm)."""
    import streamlit as st

    if _plan.solved:
        st.success(_uS(
            f"✓ {_plan.total_gain_mm:.1f} mm recovered against the "
            f"{_plan.deficit_mm:.1f} mm needed, using "
            f"{len(_plan.chosen)} change(s)."))
    else:
        st.error(_uS(
            f"✗ The affordable menu returns {_plan.total_gain_mm:.1f} mm "
            f"of {_plan.deficit_mm:.1f} mm — {_plan.remaining_mm:.1f} mm "
            f"still to find.") + " Widen what you'll change, or this is a "
            "chassis conversation.")

    _chosen = {o.name for o in _plan.chosen}

    _capture(
        "plan",
        dict(deficit_mm=_plan.deficit_mm,
             total_gain_mm=_plan.total_gain_mm,
             remaining_mm=_plan.remaining_mm, solved=_plan.solved,
             appetite=_rank,
             chosen=[(o.name, o.gain_mm, o.cost) for o in _plan.chosen]),
        "optimisation", "Pedal-box shortening plan",
        _uS(f"{_plan.total_gain_mm:.1f} mm recovered of "
            f"{_plan.deficit_mm:.1f} mm needed")
        + (" — solved" if _plan.solved
           else _uS(f" — {_plan.remaining_mm:.1f} mm still to find"))
        + f" (appetite: {_rank})")

    for _o in _opts:
        _tag = "✅ in the plan" if _o.name in _chosen else (
            "—" if _o.feasible else "🚫 not feasible")
        with st.expander(_uS(f"{_o.gain_mm:+.1f} mm") +
                         f" · {_o.name} · {_tag}"):
            st.caption(f"Cost: {_o.cost}")
            for _k, _v in _o.side_effects.items():
                st.markdown(_uS(f"- **{_k}:** {_v}"))
            if _o.requires_recheck:
                st.caption("Re-check after this: "
                           + "; ".join(_o.requires_recheck))


def _make_capture(app):
    """The function that hands a result to the Documentation tab and the activity log (no units)."""
    import streamlit as st
    record_feature_activity = app.record_feature_activity

    def _capture(slot, payload, kind, summary, detail):
        """Stash a result for the Documentation tab AND log it as activity.

        Two separate pipelines, both of which this view has to feed or its work
        never reaches a report:

          * `st.session_state["pbx_doc_<slot>"]` is read by the Brakes ▸
            Documentation branch, the same way it reads brake_front_bias_pct and
            friends from the sibling views. Plain dicts, so they stay cheap and
            serialisable.
          * `record_feature_activity` drives the per-feature doc panel ("Nothing
            captured yet — the buttons light up once you've run something here").
            The generic auto-doc bridge only ever logs one vague "Produced a
            result" row per session, so a specific line has to be recorded here.

        Recording is skipped when the detail is unchanged, because
        record_feature_activity dedupes on (kind, summary) and bumps a counter --
        firing on every Streamlit rerun would show a meaningless "(x47)".
        """
        try:
            st.session_state[f"pbx_doc_{slot}"] = payload
        except Exception:
            pass
        try:
            _seen = f"_pbx_logged_{slot}"
            if st.session_state.get(_seen) != detail:
                record_feature_activity("brakes", kind, summary, detail=detail)
                st.session_state[_seen] = detail
        except Exception:
            pass       # documentation must never break the feature

    st.markdown(
        '<p class="hint"><b>Does it fit, can it reach the bias, and does the pedal '
        'stop before the floor?</b> Hydraulic sizing answers "can we make enough '
        'torque". These three answer whether the assembly that makes it can '
        'actually be built. They are computed together on purpose: a bigger bore '
        'shortens the cylinder and cuts travel but raises pedal effort by the '
        'square of the bore ratio, and a higher pedal ratio cuts effort but '
        'multiplies travel. Nothing here is free.</p>',
        unsafe_allow_html=True)
    return _capture


def _pedal_travel(app, _bore, _capture, _pb, _ratio, _rotor, _uL, _uS):
    """How far the pedal moves before the brakes bite (mm)."""
    import plotly.graph_objects as go
    import streamlit as st
    from suspension import units as units_mod
    uconv_series, umetric, unum = app.uconv_series, app.umetric, app.unum

    st.markdown(
        '<p class="hint" style="margin:-2px 0 8px;">Every part of the circuit '
        'swallows fluid before the pads bite: knockback, pad squash, caliper '
        'spread, hose stretch, the fluid itself. Add it up, divide by the '
        'cylinder area, multiply by the pedal ratio — that is your travel. This '
        'is also what <b>"brake lines mapped and calculated"</b> needs: routed '
        'length is fluid you have to move.</p>', unsafe_allow_html=True)

    _tc = st.columns(4)
    _tbore = unum(_tc[0], "MC bore (mm)", 12.0, 25.4, _bore, "mm", step=0.397,
                  key="pbx_t_bore")
    _tcp = unum(_tc[1], "Caliper piston ⌀ (mm)", 15.0, 45.0, 30.0, "mm",
                step=1.0, key="pbx_t_cp")
    _tnp = _tc[2].number_input("Pistons per side", 1, 4, 2, step=1,
                               key="pbx_t_np")
    _topp = _tc[3].checkbox("Opposed-piston caliper", value=True,
                            key="pbx_t_opp",
                            help="In an opposed caliper EVERY piston moves, so "
                                 "the fluid demand is double a floating "
                                 "caliper's — while the clamp force is the same.")

    _tc2 = st.columns(4)
    _those = _tc2[0].selectbox(
        "Flexible hose type",
        ["PTFE braided (steel)", "rubber hose"], key="pbx_t_hose")
    _thoseL = unum(_tc2[1], "Flex hose per corner (m)", 0.1, 2.0, 0.6, "m",
                   step=0.05, fmt="%.2f", key="pbx_t_hoseL")
    _thardL = unum(_tc2[2], "Routed hardline (m)", 0.2, 8.0, 1.8, "m",
                   step=0.1, fmt="%.2f", key="pbx_t_hardL",
                   help="Measure the ROUTED length off the CAD, not the "
                        "straight-line distance.")
    _tair = unum(_tc2[3], "Trapped air (cc)", 0.0, 5.0, 0.0, "cc", step=0.1,
                 fmt="%.2f", key="pbx_t_air",
                 help="Set >0 to see what a bad bleed costs. It dominates "
                      "everything else.")

    _tc3 = st.columns(3)
    _tavail = unum(_tc3[0], "Available pedal travel (mm)", 20.0, 150.0, 60.0,
                   "mm", step=5.0, key="pbx_t_avail")
    _tstroke = unum(_tc3[1], "MC stroke limit (mm)", 8.0, 40.0, 25.4, "mm",
                    step=0.5, key="pbx_t_stroke")
    _tpress = unum(_tc3[2], "Line pressure (bar)", 10.0, 150.0,
                   float(st.session_state.get("pbx_press_f", 60.0)), "bar",
                   step=5.0, key="pbx_t_press",
                   help="Pre-filled from the Balance bar view so travel is "
                        "computed at the pressure your hardware actually makes.")

    _circ = _pb.CircuitSpec(mc_bore_mm=_tbore, caliper_piston_dia_mm=_tcp,
                            pistons_per_side=int(_tnp), opposed=bool(_topp),
                            rotor_dia_mm=_rotor, n_corners=2)

    # A measured pedal turns every trade below from representative into
    # calibrated. One number, one bench session.
    _tp = _pb.TravelParams(hose_type=_those, air_cc=float(_tair))
    with st.expander("Calibrate against one bench measurement "
                     "(turns this from representative into yours)"):
        st.markdown(
            '<p class="hint" style="margin:-2px 0 8px;">Pump the pedal to a firm '
            'stop at a known line pressure and measure the travel at the pad. '
            'One measurement cannot separate hose stretch from pad squash — it '
            '<i>can</i> stop the total being a guess.</p>',
            unsafe_allow_html=True)
        _meas = unum(st, "Measured pedal travel at the pad (mm · 0 = skip)",
                     0.0, 200.0, 0.0, "mm", step=1.0, key="pbx_t_meas")
        if _meas > 0:
            try:
                _tp = _pb.calibrate_travel_params(
                    measured_pedal_travel_mm=float(_meas), circuit=_circ,
                    line_pressure_bar=float(_tpress), pedal_ratio=_ratio,
                    base=_tp, hose_length_m=float(_thoseL),
                    hardline_length_m=float(_thardL))
                st.success(_uS(f"Calibrated: {_tp.fitted_to}"))
            except ValueError as _ce:
                st.warning(_uS(str(_ce)))

    _tr = _pb.pedal_travel(
        circuit=_circ, line_pressure_bar=float(_tpress), pedal_ratio=_ratio,
        hose_length_m=float(_thoseL), hardline_length_m=float(_thardL),
        params=_tp, available_travel_mm=_tavail,
        mc_stroke_limit_mm=_tstroke)

    _m = st.columns(4)
    umetric(_m[0], "Fluid demanded", _tr.total_cc, "cc", fmt="{:.2f}")
    umetric(_m[1], "MC stroke", _tr.mc_stroke_mm, "mm", fmt="{:.1f}")
    umetric(_m[2], "Travel at the pad", _tr.pedal_travel_mm, "mm",
            fmt="{:.1f}")
    _m[3].metric("Verdict", _tr.verdict,
                 delta=f"{_tr.stroke_utilisation*100:.0f}% of stroke",
                 delta_color=("normal" if _tr.verdict == "PASS"
                              else "inverse"))

    _items = sorted(_tr.items, key=lambda i: i.volume_cc)

    _capture(
        "travel",
        dict(total_cc=_tr.total_cc, stroke_mm=_tr.mc_stroke_mm,
             travel_mm=_tr.pedal_travel_mm,
             available_mm=_tr.available_travel_mm,
             stroke_limit_mm=_tr.mc_stroke_limit_mm,
             utilisation=_tr.stroke_utilisation, verdict=_tr.verdict,
             calibrated=bool(_tp.calibrated), fitted_to=_tp.fitted_to,
             hose=_those, hose_m=_thoseL, hardline_m=_thardL,
             pressure_bar=_tpress,
             items=[(i.name, i.volume_cc) for i in
                    sorted(_tr.items, key=lambda x: -x.volume_cc)]),
        "calculation", "Pedal-travel budget",
        _uS(f"{_tr.pedal_travel_mm:.1f} mm at the pad of "
            f"{_tr.available_travel_mm:.1f} mm available")
        + f" — {_tr.verdict}, cylinder at {_tr.stroke_utilisation*100:.0f}% "
        + ("of stroke (calibrated)" if _tp.calibrated
           else "of stroke (representative parameters)"))

    _item_x = uconv_series([i.volume_cc for i in _items], "cc")
    _worst = max(_item_x) if _item_x else 0.0
    _figt = go.Figure(go.Bar(
        x=_item_x, y=[i.name for i in _items], orientation="h",
        marker_color=["#ff5a52" if v == _worst else "#ff9f2e"
                      for v in _item_x],
        text=[f"{v:.4f}" if units_mod.is_us() else f"{v:.3f}"
              for v in _item_x], textposition="outside"))
    _figt.update_layout(
        title=_uL("Where the fluid goes (cc) — go after the top bar first"),
        height=340, paper_bgcolor="rgba(0,0,0,0)",
        plot_bgcolor="rgba(0,0,0,0)", font=dict(color="#cdd6df", size=11),
        margin=dict(l=0, r=50, t=36, b=0), xaxis_title=_uL("cc"))
    st.plotly_chart(_figt, width='stretch', key="pbx_travel_bar")
    return _tr
