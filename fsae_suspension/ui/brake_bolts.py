# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/brake_bolts.py — bolt preload and bracket factor of safety, in the Brakes tab
# ============================================================================
"""Brakes view: the torque a mounting bolt needs, and whether the bracket around it holds. The math is in
suspension/bolted_joint.py and suspension/bracket_fos.py."""
from __future__ import annotations


def render(app):
    """Draw the view: a choice between the bolt check and the bracket check."""
    import streamlit as st

    # ---------------------------------------------------------------- #
    #  THE "OLD WAY" KILLER.
    #  Every brakes member on this team has hit the same wall: a pedal,
    #  caliper bracket or pedal-box foot is held together by BOLT TORQUE,
    #  and when you drop it into Ansys the only stress you see is a red
    #  ring around the bolt holes — because the preload you typed in was a
    #  guess. "I need to figure out how much torque we will need" is the
    #  pain point verbatim. The old way is: guess a torque, mesh it, see
    #  red, guess again. This view replaces the GUESS with a VDI 2230 /
    #  Shigley hand calc that gives the torque spec, the bolt working
    #  stress, the joint-separation margin and the head-bearing crush
    #  check in closed form — so Ansys becomes a VERIFICATION of a number
    #  you already trust, not the place you discover it.
    # ---------------------------------------------------------------- #
    st.markdown(
        '<p class="hint">The recurring brakes problem: a pedal, caliper '
        'bracket or pedal-box foot is clamped by <b>bolt torque</b>, and the '
        'only stress Ansys shows is a red ring at the bolt holes — because '
        'the preload was a guess. This view computes the <b>torque spec</b> '
        'from first principles (VDI&nbsp;2230 / Shigley): preload from '
        'torque, the bolt working stress, the load at which the joint '
        '<i>gaps open</i>, and whether the head crushes the aluminium. Get '
        'the number here, then let Ansys <i>verify</i> it instead of '
        'discovering it.</p>', unsafe_allow_html=True)

    _bb_mode = st.radio(
        "Check", ["Bolt preload & torque", "Bracket Factor-of-Safety"],
        horizontal=True, key="brake_bolt_mode", label_visibility="collapsed")

    # The braking event that actually loads these joints comes from the
    # Bias & lock-up view: the per-corner lock-up torque the tyre can apply.
    # That torque reacts through the caliper-mount bolts as a tangential
    # force at the rotor effective radius — the external load these bolts see.
    _Tf_corner = float(st.session_state.get("brake_Tf", 380.0))
    _Tr_corner = float(st.session_state.get("brake_Tr", 180.0))
    _reff_m = (st.session_state.get("brake_rotor_dia_mm", 220.0) / 1000.0 / 2) * 0.92

    if _bb_mode == "Bolt preload & torque":
        _bolt_view(app, _Tf_corner, _Tr_corner, _reff_m)
    else:
        _bracket_view(app, _Tf_corner, _Tr_corner, _reff_m)


def _bolt_view(app, _Tf_corner, _Tr_corner, _reff_m):
    """Bolt preload from torque: working stress in MPa, forces in N, torque in N*m, sizes in mm."""
    import numpy as np
    import streamlit as st
    from suspension import bolted_joint as bolt_mod
    unum = app.unum
    umetric = app.umetric
    uval = app.uval
    publish_ledger = app.publish_ledger
    publish_export_geometry = app.publish_export_geometry

    st.markdown("##### 🔩 Bolt preload from torque")
    st.markdown(
        '<p class="hint" style="margin:-2px 0 8px;">Pick the bolt and the '
        'joint it clamps. The external tensile load is what one bolt\'s '
        'region must hold; you can seed it from the live brake-torque '
        'reaction below, or type the pull-off load your hand-calc/FEA '
        'gives.</p>', unsafe_allow_html=True)

    _bbc = st.columns(4)
    _b_grade = _bbc[0].selectbox(
        "Bolt grade", list(bolt_mod.BOLT_GRADES.keys()), index=1,
        help="ISO 898-1 property class. 10.9 is the usual motorsport "
             "socket-head choice.")
    _b_dia = _bbc[1].selectbox(
        "Thread", list(bolt_mod.METRIC_COARSE.keys()),
        index=1, format_func=lambda d: f"M{d:.0f}",
        help="Nominal diameter; the tensile stress-area comes from "
             "ISO 898-1 metric-coarse.")
    _b_K = _bbc[2].selectbox(
        "Nut factor K", [0.20, 0.15, 0.12],
        format_func=lambda k: {0.20: "0.20 — dry", 0.15: "0.15 — light oil",
                               0.12: "0.12 — anti-seize"}[k],
        help="The K in T = K·F·d. Lubrication state is the single biggest "
             "source of preload scatter, so it is exposed, not hidden.")
    _b_torque = unum(_bbc[3], "Assembly torque (N·m)", 2.0, 40.0,
                     float(st.session_state.get("brake_bolt_torque", 8.0)),
                     "N·m", step=0.5, key="brake_bolt_torque",
                     help="The torque the bolt is installed to. This is the "
                          "number you are trying to spec.")

    _bbc2 = st.columns(4)
    _b_base = _bbc2[0].selectbox(
        "Clamped base material", ["Aluminium 7075", "Aluminium 6061",
                                  "Steel 4130", "Steel mild"],
        help="The softer clamped face (pedal-box base / bracket). Sets the "
             "head-bearing crush limit.")
    _b_chassis = _bbc2[1].selectbox(
        "Chassis face material", ["Aluminium 6061", "Aluminium 7075",
                                  "Steel 4130", "Steel mild"], index=0)
    _b_grip = unum(_bbc2[2], "Grip / stack thickness (mm)", 3.0, 30.0, 8.0,
                   "mm", step=0.5,
                   help="Total clamped thickness between head and nut.")
    _b_headd = unum(_bbc2[3], "Head/washer ⌀ (mm)", 8.0, 24.0,
                    float(_b_dia) * 1.8, "mm", step=0.5,
                    help="Outer bearing diameter of the head or washer — a "
                         "bigger washer spreads the crush, exactly the fix "
                         "the chassis lead suggested.")

    # external tensile load — seedable from the brake-torque reaction
    _bbc3 = st.columns([1, 1, 2])
    _axle_pick = _bbc3[0].selectbox("Reaction from", ["Front corner",
                                                      "Rear corner"],
                                    key="brake_bolt_axle")
    _n_mount = _bbc3[1].number_input("Mount bolts / caliper", 2, 6, 2, 1,
                                     key="brake_bolt_nmount",
                                     help="Bolts sharing the caliper "
                                          "reaction.")
    _T_corner = _Tf_corner if _axle_pick.startswith("Front") else _Tr_corner

    # Publish the REAL caliper-mount bracket section for the DXF exporter.
    # Everything here is a live brakes number: bolt count and bolt ⌀ from
    # the joint inputs, torque from the bias view. The one dimension the
    # exporter still needs — the mount bolt-circle diameter — has no other
    # home in the app, so we ask for it here (seeded to a typical radial-
    # mount span) rather than invent it. Without a PCD the export honestly
    # stays gated, exactly like the other subsystems.
    _cal_pcd = unum(st.columns([1, 2])[0], "Caliper mount bolt PCD (mm)", 20.0, 200.0, float(st.session_state.get("brake_cal_pcd", 82.0)), 'mm', step=1.0, key="brake_cal_pcd", help="Centre-to-centre span of the caliper mounting bolts (the "
             "bolt-circle the bracket is drilled to). Measure it off your "
             "caliper — a typical FSAE radial mount is ~80–90 mm. This "
             "sizes the exported bracket blank in the Mesh & DXF panel.")
    try:
        _cal_bolt_d = float(_b_dia)
    except Exception:
        _cal_bolt_d = 8.0
    if _n_mount and _cal_pcd:
        try:
            publish_export_geometry("brakes", {
                "n_bolts": int(_n_mount),
                "pcd_mm": round(float(_cal_pcd), 1),
                "hole_d_mm": round(float(_cal_bolt_d), 1),
                "brake_torque_nm": round(float(_T_corner), 1),
                "source": f"brakes tab — caliper mount "
                          f"({_axle_pick.lower()})",
            })
        except Exception:
            pass
    _F_react = _T_corner / max(_reff_m, 1e-3)        # tangential N at rotor
    _F_perbolt_seed = _F_react / max(_n_mount, 1)
    _seed_lbl = (f"Seed from braking: {uval(_T_corner, 'N·m')} corner torque "
                 f"→ {uval(_F_react, 'N')} at the rotor → "
                 f"{uval(_F_perbolt_seed, 'N')}/bolt")
    if _bbc3[2].button("↻ " + _seed_lbl, key="brake_bolt_seed",
                       help="Pull the external load straight from the live "
                            "lock-up torque the Bias view computed."):
        st.session_state["brake_bolt_extN_val"] = float(round(_F_perbolt_seed, 0))
        st.session_state.pop("brake_bolt_extN", None)
        st.session_state.pop("_u_brake_bolt_extN", None)
        st.rerun()

    _b_extN = unum(st.columns(2)[0], "External tensile load / bolt (N)",
                   0.0, 20000.0,
                   float(st.session_state.get("brake_bolt_extN_val",
                                              _F_perbolt_seed)),
                   "N", step=50.0, key="brake_bolt_extN",
                   help="Pull-off / separating load this ONE bolt's region "
                        "reacts, before prying. Seed it from braking above, "
                        "or enter your hand-calc value.")
    _b_pry = st.columns(3)[0].slider(
        "Prying factor", 1.0, 3.0, 1.0, 0.1, key="brake_bolt_pry",
        help="1.0 = even share, no prying. >1 = a bending moment levers "
             "extra tension into the far-edge bolt (the peeling pedal-box "
             "base). This is the genuinely FEA-shaped input — any value "
             "above 1.0 flags the result as an estimate.")

    try:
        _fast = bolt_mod.Fastener(
            grade=_b_grade, nominal_d_mm=float(_b_dia), K_factor=float(_b_K),
            head_dia_mm=float(_b_headd),
            hole_dia_mm=float(_b_dia) * 1.1)
        _stack = bolt_mod.ClampedStack(
            base_material=_b_base, chassis_material=_b_chassis,
            grip_mm=float(_b_grip))
        _jr = bolt_mod.analyze_joint(
            _fast, _stack, assembly_torque_Nm=float(_b_torque),
            external_tensile_N=float(_b_extN),
            prying_factor=float(_b_pry))
    except Exception as _ejb:
        _jr = None
        st.error(f"Couldn't analyse the joint: {_ejb}")

    if _jr is not None:
        _preload_result(app, _axle_pick, _b_K, _b_dia, _b_extN, _b_grade, _b_torque, _jr, _n_mount)

        # torque sweep: stress & separation margin vs assembly torque, so
        # the team SEES the safe torque window instead of guessing inside it
        _Tsweep = np.linspace(2.0, 40.0, 60)
        _sig, _sepm = [], []
        for _Tt in _Tsweep:
            try:
                _rr = bolt_mod.analyze_joint(
                    _fast, _stack, assembly_torque_Nm=float(_Tt),
                    external_tensile_N=float(_b_extN),
                    prying_factor=float(_b_pry))
                _sig.append(_rr.sigma_bolt / _rr.sigma_proof * 100.0)
                _sepm.append(min(_rr.separation_safety, 10.0))
            except Exception:
                _sig.append(float("nan")); _sepm.append(float("nan"))
        _torque_sweep_plot(_Tsweep, _b_torque, _sepm, _sig)


def _torque_sweep_plot(_Tsweep, _b_torque, _sepm, _sig):
    """Bolt stress (MPa) against tightening torque (N*m)."""
    import plotly.graph_objects as go
    import streamlit as st
    from suspension import units as units_mod

    _Tdisp = [units_mod.from_metric(t, "N·m") for t in _Tsweep]
    _uT = units_mod.label("N·m")
    _fbt = go.Figure()
    _fbt.add_trace(go.Scatter(
        x=_Tdisp, y=_sig, name="bolt stress (% of proof)",
        line=dict(color="#ff9f43", width=3)))
    _fbt.add_trace(go.Scatter(
        x=_Tdisp, y=_sepm, name="separation margin (×, capped 10)",
        line=dict(color="#37e0d0", width=2, dash="dot"), yaxis="y2"))
    _fbt.add_hline(y=75, line=dict(color="#ff5a52", dash="dash"),
                   annotation_text="75% proof cap",
                   annotation_position="top left")
    _fbt.add_vline(
        x=units_mod.from_metric(float(_b_torque), "N·m"),
        line=dict(color="#6f7d8c", dash="dot"),
        annotation_text="your torque")
    _fbt.update_layout(
        title="Bolt stress & separation margin vs assembly torque",
        xaxis_title=f"assembly torque ({_uT})",
        yaxis=dict(title="bolt stress (% proof)", color="#ff9f43"),
        yaxis2=dict(title="separation ×", overlaying="y", side="right",
                    color="#37e0d0", range=[0, 10]),
        height=340, paper_bgcolor="rgba(0,0,0,0)",
        plot_bgcolor="rgba(0,0,0,0)",
        font=dict(color="#cdd6df", size=11),
        margin=dict(l=0, r=0, t=36, b=0),
        legend=dict(bgcolor="rgba(0,0,0,0)", orientation="h",
                    y=-0.25))
    st.plotly_chart(_fbt, width='stretch', key="brake_bolt_sweep")
    st.markdown(
        '<p class="hint">The window between "too loose" (low '
        'separation margin, left) and "yields at install" (crosses the '
        '75% proof line, right) <b>is</b> your torque spec. Pick the '
        'middle of it, then verify in Ansys with the preload set to the '
        'clamp force — the sim should be boring.</p>',
        unsafe_allow_html=True)


def _preload_result(app, _axle_pick, _b_K, _b_dia, _b_extN, _b_grade, _b_torque, _jr, _n_mount):
    """Preload from the torque and what the joint does under load: forces in N, torque in N*m, stress in MPa."""
    import streamlit as st
    from suspension import interfaces as interfaces_mod
    publish_ledger, umetric, uval = app.publish_ledger, app.umetric, app.uval

    _proof_frac = _jr.sigma_bolt / max(_jr.sigma_proof, 1e-6)
    m = st.columns(4)
    umetric(m[0], "Preload from torque", _jr.F_preload, "N",
            help="F = T/(K·d). This clamp force is what your Ansys "
                 "bolt-preload field should be set to.")
    m[1].metric("Bolt stress vs proof", f"{_proof_frac*100:.0f}%",
                delta=f"{(_proof_frac-0.75)*100:+.0f}% vs 75% cap",
                delta_color="inverse",
                help="Working stress as a fraction of proof. Stay under "
                     "~75% so the bolt doesn't yield at install + load.")
    m[2].metric("Joint separation margin",
                f"{_jr.separation_safety:.2f}×",
                help="External load to gap the joint ÷ load applied. "
                     ">1 means the clamp stays closed (good fatigue).",
                delta=("closed" if not _jr.separated else "GAPPED"),
                delta_color=("normal" if not _jr.separated else "inverse"))
    if _jr.sigma_bearing is not None:
        m[3].metric("Head bearing vs crush",
                    f"{_jr.sigma_bearing:.0f}/{_jr.bearing_allow:.0f} MPa",
                    delta=("OK" if not _jr.bearing_yield else "CRUSHES"),
                    delta_color=("normal" if not _jr.bearing_yield
                                 else "inverse"),
                    help="Bearing pressure under the head/washer vs the "
                         "base material allowance. A bigger washer or a "
                         "harder base fixes a crush.")

    # the verdict the team actually needs: a torque spec, or a fix
    if _jr.separated:
        st.error(
            f"✗ Joint SEPARATES at this load: the {uval(_b_extN,'N')} "
            f"pull-off exceeds the {uval(_jr.F_sep,'N')} gap-opening "
            "load, so the bolt takes the full raw load and spikes. "
            "Raise the torque, go up a bolt size, or add bolts — then "
            "re-check.")
    elif _proof_frac > 0.75:
        st.error(
            f"✗ Over-torqued: at {uval(_b_torque,'N·m')} the bolt sits "
            f"at {_proof_frac*100:.0f}% of proof before the brake load "
            "is fully on — it will yield at install. Drop the torque or "
            "use a higher grade. This is exactly the red ring Ansys "
            "shows; the fix is here, not in the mesh.")
    elif _jr.bearing_yield:
        st.error(
            f"✗ Head bearing crushes the base: "
            f"{_jr.sigma_bearing:.0f} MPa > "
            f"{_jr.bearing_allow:.0f} MPa allowable. Fit a hardened "
            "steel washer to spread the load (the chassis lead's tip), "
            "or use a harder base material.")
    else:
        _hi_t = _b_torque * (0.75 / max(_proof_frac, 1e-6))
        st.success(
            f"✓ Torque spec is sound: at {uval(_b_torque,'N·m')} the "
            f"preload is {uval(_jr.F_preload,'N')}, the bolt sits at "
            f"{_proof_frac*100:.0f}% of proof, the joint stays clamped "
            f"({_jr.separation_safety:.1f}× separation margin) and the "
            "head doesn't crush the base. You have head-room to "
            f"~{uval(_hi_t,'N·m')} before hitting the 75% proof cap. "
            "Set your Ansys bolt-preload to the clamp force above and "
            "the sim should confirm — not surprise — you.")
    if _jr.is_estimate:
        st.info(
            f"⚠ Prying factor {_jr.prying_factor:.1f} makes this an "
            "ESTIMATE — the true lever ratio comes from the bracket's "
            "stiffness/footprint (hand-calc or FEA). The bolt mechanics "
            "above are exact; only the load amplification is assumed.")
    if _jr.notes:
        st.caption(_jr.notes)

    # ---- DECLARE THE TORQUE SPEC INTO THE INTEGRATION LEDGER ---- #
    #  Mirrors the brake-torque declare in the Hydraulic view: once a
    #  defensible torque spec exists, push it to the ledger so the rest
    #  of the car (and the design-review board) sees the clamp force the
    #  structure must carry and the exact assembly torque + bolt spec —
    #  the provenance judges ask for, instead of a number in someone's
    #  head. Only offered when the joint is actually sound.
    _spec_ok = (not _jr.separated and _proof_frac <= 0.75
                and not (_jr.bearing_yield or False))
    if _spec_ok:
        _dc = st.columns([3, 2])
        if _dc[0].button(
                "📌 Declare this bolt torque spec in the INTEGRATION "
                "ledger", key="brake_bolt_declare",
                help="Writes the clamp force into the brakes interface "
                     "mount load, and records the torque + bolt spec in "
                     "the rationale so the board and the structures "
                     "member see the exact number, not a guess."):
            try:
                _led_bb = interfaces_mod.IntegrationLedger.from_dict(
                    st.session_state.ledger)
                _it_bb = (_led_bb.get("brakes")
                          or interfaces_mod.SubsystemInterface(
                              name="brakes"))
                _it_bb.mount_load_n = round(_jr.F_preload, 0)
                _it_bb.mount_points = int(_n_mount)
                _it_bb.mounts_on = "chassis"
                _it_bb.is_estimate = bool(_jr.is_estimate)
                _spec_txt = (
                    f"Caliper-mount bolt spec ({_axle_pick.lower()}): "
                    f"M{_b_dia:.0f} {_b_grade}, K={_b_K:.2f}, "
                    f"torque {uval(_b_torque,'N·m')} → preload "
                    f"{uval(_jr.F_preload,'N')}/bolt "
                    f"({_proof_frac*100:.0f}% of proof), "
                    f"separation margin {_jr.separation_safety:.1f}×. "
                    "Set ANSYS bolt-preload to the clamp force above.")
                _it_bb.rationale = _spec_txt
                _it_bb.updated_by = "brakes"
                _led_bb.set(_it_bb)
                publish_ledger(_led_bb.as_dict())
                st.success(
                    f"Declared {uval(_jr.F_preload,'N')}/bolt clamp "
                    f"force over {int(_n_mount)} mount bolts. The "
                    "structures member now sees the load the chassis "
                    "must carry, and the torque spec is on record.")
                st.rerun()
            except Exception as _edb:
                st.warning(f"Couldn't declare: {_edb}")
        _dc[1].caption("Keeps the spec out of someone's head and in "
                       "the shared ledger.")


def _bracket_view(app, _Tf_corner, _Tr_corner, _reff_m):
    """Bracket factor of safety on yield (unitless): stress in MPa, load in N, sizes in mm."""
    import plotly.graph_objects as go
    import streamlit as st
    from suspension import bracket_fos as bracket_mod
    unum, uval, record_activity = app.unum, app.uval, app.record_activity

    st.markdown("##### 📐 Bracket Factor-of-Safety (yield, FoS ≥ 1.5)")
    st.markdown(
        '<p class="hint" style="margin:-2px 0 8px;">The chassis-team rule '
        'is FoS&nbsp;≥&nbsp;1.5 on <b>yield</b> for every mount. Screen a '
        'caliper bracket or pedal tab here in five seconds and find which '
        'failure mode governs — root bending almost always wins, which is '
        'why the plate looks fine but the FEA lights up at the root. '
        'Passing here means the part is worth meshing; failing means fix '
        'it before you waste a sim.</p>', unsafe_allow_html=True)

    _kc = st.columns(4)
    _k_mat = _kc[0].selectbox(
        "Bracket material", list(bracket_mod.MATERIALS.keys()),
        help="Yield comes from this library — welded HAZ grades carry the "
             "knock-down already.")
    _k_w = unum(_kc[1], "Width (mm)", 8.0, 80.0, 30.0, "mm", step=1.0,
                help="Plate width across the bending section.")
    _k_t = unum(_kc[2], "Thickness (mm)", 1.0, 12.0, 3.175, "mm", step=0.25,
                help="Plate thickness. 1/8 in = 3.175 mm — the sheet the "
                     "team is already simulating.")
    _k_lever = unum(_kc[3], "Lever arm to root (mm)", 0.0, 80.0, 20.0, "mm",
                    step=1.0,
                    help="Distance from the load line to the welded/bolted "
                         "root. This arm is what creates the root bending "
                         "moment that governs.")

    _kc2 = st.columns(4)
    _k_hole = unum(_kc2[0], "Bolt-hole ⌀ (mm)", 3.0, 14.0, 6.6, "mm",
                   step=0.1, help="Clearance hole — sets bearing & tear-out.")
    _k_edge = unum(_kc2[1], "Edge distance (mm)", 4.0, 30.0, 10.0, "mm",
                   step=0.5, help="Hole centre to nearest free edge "
                                  "(tear-out path).")
    _k_nb = _kc2[2].number_input("Bolts in pattern", 1, 6, 2, 1,
                                 help="Bolts sharing the direct load.")
    _k_shear = _kc2[3].selectbox(
        "Direct load is", ["Shear (in-plane)", "Tension (pull-off)"],
        help="How the non-bending part of the load hits the section.")

    # seed the load from the live caliper reaction
    _kc3 = st.columns([1, 2])
    _k_axle = _kc3[0].selectbox("Load from", ["Front corner", "Rear corner"],
                                key="brake_brk_axle")
    _T_k = _Tf_corner if _k_axle.startswith("Front") else _Tr_corner
    _F_k_seed = _T_k / max(_reff_m, 1e-3)
    if _kc3[1].button(
            f"↻ Seed load from braking: {uval(_F_k_seed,'N')} caliper "
            "reaction", key="brake_brk_seed"):
        st.session_state["brake_brk_P_val"] = float(round(_F_k_seed, 0))
        st.session_state.pop("brake_brk_P", None)
        st.session_state.pop("_u_brake_brk_P", None)
        st.rerun()
    _k_P = unum(st.columns(2)[0], "Worst-case load on bracket (N)",
                0.0, 20000.0,
                float(st.session_state.get("brake_brk_P_val", _F_k_seed)),
                "N", step=50.0, key="brake_brk_P",
                help="The reaction the bracket carries. Seed from braking "
                     "or enter your own.")

    try:
        _brk = bracket_mod.Bracket(
            name="brake bracket", material=_k_mat,
            width_mm=float(_k_w), thickness_mm=float(_k_t),
            P_N=float(_k_P), lever_arm_mm=float(_k_lever),
            hole_dia_mm=float(_k_hole), edge_dist_mm=float(_k_edge),
            n_bolts=int(_k_nb),
            load_is_shear=_k_shear.startswith("Shear"))
        _kres = bracket_mod.screen_bracket(_brk, fos_target=1.5)
    except Exception as _ekb:
        _kres = None
        st.error(f"Couldn't screen the bracket: {_ekb}")

    if _kres is not None:
        _vmap = {"PASS": ("✓", st.success), "TIGHT": ("≈", st.warning),
                 "FAIL": ("✗", st.error), "INVALID": ("?", st.warning)}
        _vi, _vfn = _vmap.get(_kres.verdict, ("·", st.info))
        m = st.columns(3)
        m[0].metric("Min FoS (yield)", f"{_kres.min_fos:.2f}",
                    delta=f"{_kres.min_fos-1.5:+.2f} vs 1.5",
                    delta_color=("normal" if _kres.min_fos >= 1.5
                                 else "inverse"))
        m[1].metric("Governing mode", _kres.governing_mode.title())
        m[2].metric("Verdict", _kres.verdict)
        try:
            record_activity("brakes", "material",
                            f"Bracket material: {_k_mat}")
            record_activity(
                "brakes", "calculation",
                f"Bracket FoS: min {_kres.min_fos:.2f} in "
                f"{_kres.governing_mode} → {_kres.verdict}")
        except Exception:
            pass
        _vfn(f"{_vi} {_kres.verdict}: minimum FoS {_kres.min_fos:.2f} in "
             f"{_kres.governing_mode}. "
             + ("Worth meshing — Ansys should confirm this margin."
                if _kres.verdict in ("PASS", "TIGHT")
                else "Fix it before you mesh: thicken the plate, shorten "
                     "the lever arm, or widen the section. Root bending "
                     "scales with t², so a thicker plate pays off fast."))

        # per-mode FoS bar — shows WHICH mode governs at a glance
        _modes = [mm for mm in _kres.modes]
        if _modes:
            _fk = go.Figure()
            _fk.add_trace(go.Bar(
                x=[mm.fos if mm.fos < 20 else 20 for mm in _modes],
                y=[mm.mode for mm in _modes], orientation="h",
                marker_color=["#ff5a52" if mm.governs else "#5ad17a"
                              for mm in _modes],
                text=[f"{mm.fos:.2f}" for mm in _modes],
                textposition="auto"))
            _fk.add_vline(x=1.5, line=dict(color="#37e0d0", dash="dash"),
                          annotation_text="FoS 1.5")
            _fk.update_layout(
                title="Factor of Safety by failure mode (capped at 20)",
                xaxis_title="FoS on yield", height=300,
                paper_bgcolor="rgba(0,0,0,0)", plot_bgcolor="rgba(0,0,0,0)",
                font=dict(color="#cdd6df", size=11),
                margin=dict(l=0, r=0, t=36, b=0))
            st.plotly_chart(_fk, width='stretch', key="brake_brk_modes")
        if _kres.screening_only:
            st.caption("Screening only — closed-form hand calc, no stress "
                       "concentration or weld-toe HAZ. A PASS here earns "
                       "the Ansys run; it doesn't replace it.")
