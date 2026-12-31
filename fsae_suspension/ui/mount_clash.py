# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/mount_clash.py — do the mounts hit each other? In the Integration tab
# ============================================================================
"""Mount-point clash: read the holes of an uploaded part, check they can be made, and compare them with the rest of the car."""
from __future__ import annotations


def render(app):
    """Draw the view. Coordinates, hole sizes and clearances in mm."""
    import streamlit as st
    from suspension import interfaces as interfaces_mod
    from suspension import units as units_mod
    get_store, publish_ledger, unum = app.get_store, app.publish_ledger, app.unum

    from suspension.mountpoints import MountPoint, KeepOut, propagate_mount_move
    _MP_EMOJI = {"aerodynamics": "💛", "brakes": "🧡", "chassis": "💜", "cooling": "🩵",
                 "data-acquisition": "💚", "electrics": "💙", "powertrain": "❤️",
                 "suspension": "🩷"}
    _SUBS = ["aerodynamics", "brakes", "chassis", "cooling",
             "data-acquisition", "electrics", "powertrain", "suspension"]

    st.markdown('<p class="hint">This is the move an aero member actually makes: drag '
                'a single <b>wing mounting point</b> and see, immediately, whether it '
                'now <b>clashes with a chassis keep-out</b> (the clearance check the '
                'chassis engineer would otherwise catch at assembly) and what it does '
                'to the car <b>CG</b> the vehicle-dynamics model uses. Points and '
                'keep-outs persist with the project. It is a <i>geometric</i> check on '
                'declared points and boxes — not a CAD kernel — so a point that bolts '
                'onto a structure is allowed to touch it; everything else it must '
                'clear.</p>', unsafe_allow_html=True)

    store = get_store()
    geom = store.geometry
    if geom is None:
        st.error("The mount-point / keep-out geometry layer is unavailable in "
                 "this deployment (its numpy-backed module failed to import). "
                 "Other tabs work; reinstall the app dependencies (numpy) to "
                 "restore the clash check.")
        return

    # Guided data entry first — the gate is only honest once the geometry is real,
    # so the friendliest door to the ledger leads. Then the whole-car verdict.
    render_geometry_intake(store, geom)
    render_manufacturing_readiness(geom)
    st.divider()

    # ---- editor: keep-outs and mount points ---- #
    ec = st.columns(2)
    with ec[0]:
        with st.expander("⚙️ Keep-out volumes (reserved by a subsystem's master file)", expanded=False):
          with st.expander("Add / replace a keep-out", expanded=not geom.keepouts):
              kname = st.text_input("Name", key="ko_name", value="main-hoop-tube")
              kowner = st.selectbox("Owned by", _SUBS, index=_SUBS.index("chassis"),
                                    key="ko_owner")
              kl = st.columns(3)
              lo = (unum(kl[0], "lo x (mm)", -10000.0, 10000.0, 1380.0, "mm", key="ko_lox"),
                    unum(kl[1], "lo y (mm)", -10000.0, 10000.0, -180.0, "mm", key="ko_loy"),
                    unum(kl[2], "lo z (mm)", -10000.0, 10000.0, 480.0, "mm", key="ko_loz"))
              kh = st.columns(3)
              hi = (unum(kh[0], "hi x (mm)", -10000.0, 10000.0, 1430.0, "mm", key="ko_hix"),
                    unum(kh[1], "hi y (mm)", -10000.0, 10000.0, 180.0, "mm", key="ko_hiy"),
                    unum(kh[2], "hi z (mm)", -10000.0, 10000.0, 1050.0, "mm", key="ko_hiz"))
              kest = st.checkbox("Estimated geometry", value=False, key="ko_est")
              if st.button("Save keep-out", key="ko_save"):
                  store.set_keepout(KeepOut(kname, kowner, lo_mm=lo, hi_mm=hi,
                                            is_estimate=kest))
                  store.save()
                  st.rerun()
          for name, ko in list(geom.keepouts.items()):
              est = " · est" if ko.is_estimate else ""
              kc = st.columns([5, 1])
              kc[0].markdown(
                  f'<div style="border-left:3px solid var(--line);padding:4px 10px;margin:3px 0;">'
                  f'{_MP_EMOJI.get(ko.owner_subsystem,"")} <b>{name}</b> '
                  f'<span style="color:#8d99a6;font-size:.8rem">{ko.owner_subsystem}{est}</span><br>'
                  f'<span style="font-size:.82rem;color:#8d99a6">'
                  f'{tuple(round(units_mod.from_metric(v,"mm")) for v in ko.lo_mm)} → {tuple(round(units_mod.from_metric(v,"mm")) for v in ko.hi_mm)} {units_mod.label("mm")}</span></div>',
                  unsafe_allow_html=True)
              if kc[1].button("✕", key=f"ko_del_{name}"):
                  store.remove_keepout(name); store.save(); st.rerun()

    with ec[1]:
        with st.expander("⚙️ Mount points (the hardpoints a subteam moves)", expanded=False):
          with st.expander("Add / replace a mount point", expanded=not geom.points):
              pname = st.text_input("Name", key="mp_name", value="rear-wing-upper-mount")
              powner = st.selectbox("Owned by", _SUBS,
                                    index=_SUBS.index("aerodynamics"), key="mp_owner")
              pmounts = st.selectbox("Mounts onto", _SUBS,
                                     index=_SUBS.index("chassis"), key="mp_mounts")
              pc = st.columns(3)
              pxyz = (unum(pc[0], "x (mm)", -10000.0, 10000.0, 1350.0, "mm", key="mp_x"),
                      unum(pc[1], "y (mm)", -10000.0, 10000.0, 120.0, "mm", key="mp_y"),
                      unum(pc[2], "z (mm)", -10000.0, 10000.0, 900.0, "mm", key="mp_z"))
              pclr = unum(st, "Required clearance (mm)", 0.0, 100.0, 8.0, "mm",
                          key="mp_clr")
              pest = st.checkbox("Estimated geometry", value=False, key="mp_est")
              if st.button("Save mount point", key="mp_save"):
                  store.set_mount_point(MountPoint(pname, xyz_mm=pxyz,
                                                   owner_subsystem=powner,
                                                   mounts_on=pmounts,
                                                   min_clearance_mm=pclr,
                                                   is_estimate=pest))
                  store.save()
                  st.rerun()
          for name, mp in list(geom.points.items()):
              est = " · est" if mp.is_estimate else ""
              pc = st.columns([5, 1])
              pc[0].markdown(
                  f'<div style="border-left:3px solid var(--line);padding:4px 10px;margin:3px 0;">'
                  f'{_MP_EMOJI.get(mp.owner_subsystem,"")} <b>{name}</b> '
                  f'<span style="color:#8d99a6;font-size:.8rem">{mp.owner_subsystem} '
                  f'→ {mp.mounts_on}{est}</span><br>'
                  f'<span style="font-size:.82rem;color:#8d99a6">'
                  f'{tuple(round(units_mod.from_metric(v,"mm")) for v in mp.xyz_mm)} {units_mod.label("mm")} · clr {units_mod.from_metric(mp.min_clearance_mm,"mm"):.0f}</span></div>',
                  unsafe_allow_html=True)
              if pc[1].button("✕", key=f"mp_del_{name}"):
                  store.remove_mount_point(name); store.save(); st.rerun()

    # ---- the live "drag a point" propagation ---- #
    if geom.points:
        with st.expander("⚙️ Move a mount point", expanded=False):
          led = interfaces_mod.IntegrationLedger.from_dict(st.session_state.ledger)
          mc = st.columns([2, 3, 1])
          which = mc[0].selectbox("Point", list(geom.points), key="mv_which")
          cur = geom.points[which].xyz_mm
          nx = mc[1].columns(3)
          new_xyz = (nx[0].number_input("→ x", value=float(cur[0]), key="mv_x"),
                     nx[1].number_input("→ y", value=float(cur[1]), key="mv_y"),
                     nx[2].number_input("→ z", value=float(cur[2]), key="mv_z"))
          also_cg = st.checkbox(
              "This point is the subsystem's mass location (shift its CG with the move)",
              value=False, key="mv_cg")
          if mc[2].button("Move →", key="mv_go"):
              res = propagate_mount_move(geom, led, which, new_xyz,
                                         set_by="integration-tab",
                                         update_interface_cg=also_cg)
              if also_cg:
                  publish_ledger(led.as_dict())
              store.save()
              st.session_state["_mp_last"] = res

          res = st.session_state.get("_mp_last")
          if res is not None and res.moved_point == which:
              # Surface the consequence of the move at the point of action: not just
              # "did THIS point clash" but what the move did to the WHOLE-CAR verdict,
              # so a subsystem dragging a mount sees instantly whether it just created
              # or cleared a build stop — without scrolling back to the banner.
              _post = geom.check_clashes()
              _has_interf = any(f.check == "clash-interference" for f in _post)
              _has_clear = any(f.check == "clash-clearance" for f in _post)
              if _has_interf:
                  _vtxt, _vcls = "DO NOT MANUFACTURE — interference", "bad"
              elif _has_clear:
                  _vtxt, _vcls = "BUILD WITH OPEN ITEMS — thin clearance", "warn"
              else:
                  _vtxt, _vcls = "CLEAR TO MANUFACTURE", "good"
              st.markdown(
                  f'<p class="hint">{res.summary()}</p>'
                  f'<div style="border-left:3px solid var(--line);padding:6px 12px;margin:4px 0;">'
                  f'<span class="tag {_vcls}">{_vtxt}</span> '
                  f'<span style="font-size:.86rem;color:#8d99a6">after this move '
                  f'(whole-car verdict — see the readiness board up top for the full '
                  f'open-items list)</span></div>',
                  unsafe_allow_html=True)

    # ---- the clash board (same render idiom as the ledger findings) ---- #
    with st.expander("⚙️ Clash board", expanded=False):
      findings = geom.check_clashes()
      # check_clashes() returns an empty list ONLY when there are no mount points at
      # all (a fresh project). Without this guard the board would render as a bare
      # header with nothing beneath it — indistinguishable from a broken tab. Show an
      # explicit empty state so the board always "appears".
      if not findings:
          if not geom.points and not geom.keepouts:
              _msg = ("No mount points or keep-out volumes declared yet. Add at least "
                      "one mount point and one keep-out above (the defaults in the "
                      "forms are a ready-to-save starting pair), then the clash board "
                      "checks every point against every keep-out it must clear.")
          elif not geom.points:
              _msg = ("Keep-out volumes are declared but no mount points exist to check "
                      "against them yet — add a mount point above.")
          else:
              _msg = ("No clashes to report.")
          st.markdown(
              f'<div style="border-left:3px solid var(--line);padding:6px 12px;margin:4px 0;">'
              f'<span class="tag">EMPTY</span> '
              f'<span style="font-size:.92rem;color:#8d99a6">{_msg}</span></div>',
              unsafe_allow_html=True)
      _SEV_CLS = {"fail": "bad", "warning": "warn", "missing": "warn",
                  "info": "", "ok": "good"}
      order = ["fail", "warning", "missing", "info", "ok"]
      for f in sorted(findings, key=lambda x: order.index(x.severity.value)):
          cls = _SEV_CLS.get(f.severity.value, "")
          who = " ↔ ".join(f"{_MP_EMOJI.get(x,'')}{x}" for x in f.subsystems) if f.subsystems else ""
          st.markdown(
              f'<div style="border-left:3px solid var(--line);padding:6px 12px;margin:4px 0;">'
              f'<span class="tag {cls}">{f.severity.value.upper()}</span> '
              f'<b>{f.check}</b> &nbsp;<span style="color:#8d99a6;font-size:.8rem">{who}</span><br>'
              f'<span style="font-size:.92rem">{f.message}</span></div>',
              unsafe_allow_html=True)


# --------- MOUNT-POINT CLASH (section of the merged INTEGRATION tab) -------- #
def render_geometry_intake(store, geom):
    """
    Low-friction, guided data entry so the clash gate has real geometry to judge.

    The readiness board is honest, which means it stays NOT-READY until every
    subsystem declares (a) the volume it reserves — its keep-out box — and (b)
    where it bolts to the car — its mount points. This form walks ONE subsystem
    at a time through both in plain language, with defaults pre-filled, a running
    roster of who has entered data and who hasn't, and an estimate toggle so a
    team can declare a rough box now and confirm it later. It writes through the
    same store.set_keepout / set_mount_point the detailed editor uses, so nothing
    here is a parallel data path — it is just a friendlier door to the same ledger.
    """
    import streamlit as st

    from suspension.mountpoints import MountPoint, KeepOut
    _SUBS = ["aerodynamics", "brakes", "chassis", "cooling",
             "data-acquisition", "electrics", "powertrain", "suspension"]
    _EMOJI = {"aerodynamics": "💛", "brakes": "🧡", "chassis": "💜", "cooling": "🩵",
              "data-acquisition": "💚", "electrics": "💙", "powertrain": "❤️",
              "suspension": "🩷"}

    # Who has declared anything yet — the roster that turns "enter your data" from
    # an abstract ask into a visible, finite checklist the team can close out.
    have_ko = {ko.owner_subsystem for ko in (geom.keepouts or {}).values()}
    have_mp = {mp.owner_subsystem for mp in (geom.points or {}).values()}
    entered = have_ko | have_mp
    missing = [s for s in _SUBS if s not in entered]

    with st.expander("① Start here — declare your subsystem's geometry "
                     f"({len(entered)}/8 teams in)",
                     expanded=bool(missing)):
        st.markdown(
            '<p class="hint">Two things make the clash gate work, and only your '
            'team knows them for your subsystem:<br>'
            '<b>1 · Your keep-out box</b> — the volume you reserve that nothing '
            'else may enter (your accumulator envelope, the cooling duct path, the '
            'roll-hoop tube, the driver\u2019s legroom). Give two opposite corners '
            'in car coordinates (x: rear\u2192front, y: left\u2192right, z: up), in mm.<br>'
            '<b>2 · Your mount points</b> — where your parts bolt to the car, and '
            'how much clearance they need. Each point names what it mounts onto.<br>'
            'Don\u2019t have exact numbers yet? Enter your best estimate and tick '
            '<i>estimated</i> \u2014 it still gets checked, just flagged as '
            'unconfirmed so you know to come back. The goal is to drive the '
            '\u201cstill estimated\u201d count to zero before anyone cuts material.</p>',
            unsafe_allow_html=True)

        # Roster line: green who's in, grey who's still missing.
        _in = " ".join(f"{_EMOJI[s]}{s}" for s in _SUBS if s in entered) or "—"
        _out = " ".join(f"{_EMOJI[s]}{s}" for s in missing) or "none 🎉 every team is in"
        st.markdown(
            f'<div style="border-left:3px solid var(--line);padding:6px 12px;margin:2px 0 8px;">'
            f'<span style="font-size:.84rem;color:#8d99a6;">entered:</span> '
            f'<span style="font-size:.86rem;">{_in}</span><br>'
            f'<span style="font-size:.84rem;color:#8d99a6;">still needed:</span> '
            f'<span style="font-size:.86rem;">{_out}</span></div>',
            unsafe_allow_html=True)

        # Pick the subsystem to enter — default to the first one still missing, so
        # the form naturally walks the team through the gaps.
        _default_idx = _SUBS.index(missing[0]) if missing else 0
        who = st.selectbox("Which subsystem are you entering?", _SUBS,
                           index=_default_idx, key="intake_who",
                           format_func=lambda s: f"{_EMOJI[s]} {s}")

        gi = st.columns(2)
        # ---- 1) keep-out box ---- #
        with gi[0]:
            st.markdown("**1 · Your keep-out box**")
            _kn = st.text_input("Name it", value=f"{who}-envelope",
                                key="intake_ko_name")
            lo_c = st.columns(3)
            lo = (lo_c[0].number_input("corner A — x", value=0.0, step=10.0, key="intake_lox"),
                  lo_c[1].number_input("y", value=-150.0, step=10.0, key="intake_loy"),
                  lo_c[2].number_input("z", value=0.0, step=10.0, key="intake_loz"))
            hi_c = st.columns(3)
            hi = (hi_c[0].number_input("corner B — x", value=200.0, step=10.0, key="intake_hix"),
                  hi_c[1].number_input("y", value=150.0, step=10.0, key="intake_hiy"),
                  hi_c[2].number_input("z", value=200.0, step=10.0, key="intake_hiz"))
            _ke = st.checkbox("These corners are estimated", value=True,
                              key="intake_ko_est",
                              help="Leave ticked until you've confirmed the volume "
                                   "from real CAD. Estimated boxes still get checked.")
            if st.button("Save my keep-out", key="intake_ko_save"):
                store.set_keepout(KeepOut(_kn, who, lo_mm=lo, hi_mm=hi,
                                          is_estimate=_ke))
                store.save()
                st.rerun()

        # ---- 2) a mount point ---- #
        with gi[1]:
            st.markdown("**2 · A mount point** (add one at a time)")
            _pn = st.text_input("Name it", value=f"{who}-mount-1",
                                key="intake_mp_name")
            _mo = st.selectbox("Bolts onto", _SUBS,
                               index=_SUBS.index("chassis"),
                               key="intake_mp_mounts",
                               format_func=lambda s: f"{_EMOJI[s]} {s}")
            p_c = st.columns(3)
            pxyz = (p_c[0].number_input("at — x", value=100.0, step=10.0, key="intake_px"),
                    p_c[1].number_input("y", value=0.0, step=10.0, key="intake_py"),
                    p_c[2].number_input("z", value=100.0, step=10.0, key="intake_pz"))
            _clr = st.number_input("Clearance it needs", 0.0, 100.0, value=8.0,
                                   step=1.0, key="intake_mp_clr",
                                   help="How far this point must stay from any other "
                                        "subsystem's keep-out. 5–10 mm is typical for "
                                        "a bolted bracket; more if a tool must reach in.")
            _pe = st.checkbox("This position is estimated", value=True,
                              key="intake_mp_est")
            if st.button("Save my mount point", key="intake_mp_save"):
                store.set_mount_point(MountPoint(_pn, xyz_mm=pxyz,
                                                 owner_subsystem=who,
                                                 mounts_on=_mo,
                                                 min_clearance_mm=_clr,
                                                 is_estimate=_pe))
                store.save()
                st.rerun()

        st.markdown(
            '<p class="hint" style="margin-top:6px;">Add as many mount points as '
            'your subsystem has. When every team has entered a box and its mounts, '
            'the readiness verdict below judges the real car \u2014 and the full '
            'editor under \u201cMount points / keep-out volumes\u201d lets you tweak '
            'or delete anything you\u2019ve saved.</p>', unsafe_allow_html=True)


def render_manufacturing_readiness(geom):
    """
    Whole-car go/no-go for a team that can only manufacture once.

    Consumes the SAME geom.check_clashes() findings as the clash board below — no
    parallel data path — and reshapes them into a single build-readiness verdict:

      * the ONLY hard STOP is physical interference (parts overlapping). It is
        owner-independent and needs no per-part tagging, so it stays zero-friction:
        the geometry itself decides.
      * thin-clearance shortfalls WARN, never stop — but a shortfall on ESTIMATED
        geometry is ranked above one on confirmed geometry, because a part that
        only just clears at a position you GUESSED is the one most likely to
        actually overlap once real dimensions land. The is_estimate flag already
        in the data does this for free — no one-shot list to maintain and rot.
      * estimates never block a green result; instead every row carries a separate
        confidence chip (confirmed vs est), and the pile of "est" chips IS the
        team's pre-manufacturing to-do list. When it's empty, the green is real.

    This is the lowest-friction design that still catches the collision that would
    cost the re-make: interference stops the build, everything else informs it.
    """
    import streamlit as st

    findings = geom.check_clashes()

    # Partition the real clash findings (ignore the synthetic OK/MISSING summary
    # rows check_clashes emits when there is nothing to check — the readiness
    # banner speaks to those states itself).
    interferences, clearances = [], []
    for f in findings:
        d = f.detail or {}
        if f.check == "clash-interference":
            interferences.append(f)
        elif f.check == "clash-clearance":
            clearances.append(f)

    n_pts = len(getattr(geom, "points", {}) or {})
    n_kos = len(getattr(geom, "keepouts", {}) or {})

    # ---- the single go/no-go banner ---- #
    if not n_pts or not n_kos:
        _verdict, _cls, _line = (
            "NOT READY — NO DATA", "warn",
            "No geometry to judge yet. Until every subsystem declares its mount "
            "points and keep-out volumes below, this board is green on a car that "
            "doesn't exist — the exact false confidence that loses a one-shot "
            "build. Populating the ledger is the highest-value thing the team can "
            "do; the gate is ready the moment the numbers are real.")
    elif interferences:
        _verdict, _cls = "DO NOT MANUFACTURE", "bad"
        _line = (f"{len(interferences)} hard interference(s) — parts physically "
                 "overlap. These will not assemble; fix the geometry before "
                 "anything is cut, drilled, or laid up.")
    elif clearances:
        _est_warn = sum(1 for f in clearances if (f.detail or {}).get("estimate"))
        _verdict, _cls = "BUILD WITH OPEN ITEMS", "warn"
        _line = (f"No interference. {len(clearances)} thin-clearance warning(s)"
                 + (f", {_est_warn} of them on geometry you marked estimated "
                    "(your highest real risk — confirm those positions first)"
                    if _est_warn else "")
                 + ". None of these stop the build, but each is a deliberate "
                 "decision, not an oversight.")
    else:
        _verdict, _cls = "CLEAR TO MANUFACTURE", "good"
        _line = (f"All {n_pts} mount point(s) clear every keep-out with margin and "
                 "no part overlaps another.")

    # ---- confidence: the to-do list that drains toward build day ---- #
    est_pts = [m.name for m in (geom.points or {}).values() if getattr(m, "is_estimate", False)]
    est_kos = [k.name for k in (geom.keepouts or {}).values() if getattr(k, "is_estimate", False)]
    n_est = len(est_pts) + len(est_kos)
    n_geo = n_pts + n_kos
    if n_geo:
        confirmed = n_geo - n_est
        if n_est == 0:
            _conf = (f"Confidence: all {n_geo} geometries confirmed — this verdict "
                     "rests on real numbers, not estimates.")
        else:
            _conf = (f"Confidence: {confirmed}/{n_geo} geometries confirmed · "
                     f"<b>{n_est} still estimated</b>. Those {n_est} are the "
                     "pre-manufacturing to-do list — a green result above is only "
                     "as trustworthy as these are real. Confirm them down to zero "
                     "before sign-off.")
    else:
        _conf = ""

    # ---- scope caveat: what the verdict CANNOT see yet -------------------- #
    # Framed as the check's blind spots, not a roster of who is late. A
    # subsystem that has declared no geometry is invisible to the clash check,
    # so any collision involving it is undetectable — that is a fact about the
    # VERDICT's coverage, not a judgement of the people. We deliberately do NOT
    # phrase this as "team X owes data": that pressures someone to enter a junk
    # estimate just to clear their name, which corrupts the ledger the whole gate
    # depends on. Naming the blind spots pressures the result's credibility (good)
    # without pressuring people to launder unknowns into fake-confirmed cells (bad).
    _ALL_SUBS = ["aerodynamics", "brakes", "chassis", "cooling",
                 "data-acquisition", "electrics", "powertrain", "suspension"]
    _EMOJI = {"aerodynamics": "💛", "brakes": "🧡", "chassis": "💜", "cooling": "🩵",
              "data-acquisition": "💚", "electrics": "💙", "powertrain": "❤️",
              "suspension": "🩷"}
    _declared = ({k.owner_subsystem for k in (geom.keepouts or {}).values()}
                 | {m.owner_subsystem for m in (geom.points or {}).values()})
    _blind = [s for s in _ALL_SUBS if s not in _declared]
    if _blind and n_geo:
        # Only meaningful once SOME data exists — when nothing is declared the
        # banner already says NO DATA, and repeating all eight names is noise.
        _names = " ".join(f"{_EMOJI[s]}{s}" for s in _blind)
        _scope = (
            f"Scope of this verdict: it covers {len(_declared)} of 8 subsystems. "
            f"It is <b>blind to {len(_blind)}</b> that have declared no geometry "
            f"yet \u2014 {_names}. Any collision involving those is undetectable "
            "here, so treat even a green result as provisional until they\u2019re "
            "in. This is a limit of what the check can see, not a tally of who\u2019s "
            "behind.")
    else:
        _scope = ""

    st.markdown(
        f'<div style="border:1px solid var(--line);border-left:5px solid var(--line);'
        f'border-radius:8px;padding:12px 16px;margin:6px 0 10px;">'
        f'<span class="tag {_cls}" style="font-size:.95rem;">{_verdict}</span><br>'
        f'<span style="font-size:.95rem;line-height:1.45;">{_line}</span>'
        + (f'<br><span style="font-size:.86rem;color:#8d99a6;line-height:1.4;">{_conf}</span>'
           if _conf else "")
        + (f'<br><span style="font-size:.86rem;color:#8d99a6;line-height:1.4;">{_scope}</span>'
           if _scope else "")
        + '</div>', unsafe_allow_html=True)

    # ---- ranked open items: interference first, then est-clearance, then rest -- #
    # Estimate-amplification: a shortfall on guessed geometry outranks the same
    # shortfall on confirmed geometry. Within each tier, tighter gaps come first.
    if interferences or clearances:
        def _rank(f):
            d = f.detail or {}
            if f.check == "clash-interference":
                return (0, -(d.get("penetration_mm") or 0.0))
            est = 1 if d.get("estimate") else 2     # estimated clearance before confirmed
            return (est, d.get("gap_mm") or 0.0)
        st.markdown('<p class="hint" style="margin:2px 0 4px;"><b>Open items</b>, '
                    'ranked by what most threatens the one-shot build:</p>',
                    unsafe_allow_html=True)
        _MP_EMOJI = {"aerodynamics": "💛", "brakes": "🧡", "chassis": "💜",
                     "cooling": "🩵", "data-acquisition": "💚", "electrics": "💙",
                     "powertrain": "❤️", "suspension": "🩷"}
        for f in sorted(interferences + clearances, key=_rank):
            d = f.detail or {}
            est = d.get("estimate")
            stop = f.check == "clash-interference"
            tag_cls = "bad" if stop else "warn"
            tag_txt = "STOP · INTERFERENCE" if stop else "WARN · CLEARANCE"
            conf_chip = ('<span class="tag warn" style="font-size:.7rem;">EST</span>'
                         if est else
                         '<span class="tag good" style="font-size:.7rem;">CONFIRMED</span>')
            who = " ↔ ".join(f"{_MP_EMOJI.get(x,'')}{x}" for x in f.subsystems) if f.subsystems else ""
            st.markdown(
                f'<div style="border-left:3px solid var(--line);padding:6px 12px;margin:4px 0;">'
                f'<span class="tag {tag_cls}">{tag_txt}</span> {conf_chip} '
                f'&nbsp;<span style="color:#8d99a6;font-size:.8rem">{who}</span><br>'
                f'<span style="font-size:.92rem">{f.message}</span></div>',
                unsafe_allow_html=True)
