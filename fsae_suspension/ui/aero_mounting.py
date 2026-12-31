# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/aero_mounting.py — where and how to attach aero parts to the car, in the Aero tab
# ============================================================================
"""Aero view: which part of the car a wing or floor mounts to, the load per mount, and whether the bolt, insert or bond takes it."""
from __future__ import annotations


def render(app, _aero_forces, _aero_area, _aero_ride, _aero_yaw, _aero_v):
    """Draw the view: reference area in m^2, ride height in mm, yaw in deg, speed in km/h. `_aero_forces` is the tab's force
    function (N)."""
    import numpy as np
    import streamlit as st
    from suspension import rulebook as _rulebook
    from suspension import units as units_mod
    unum, umetric, record_activity = app.unum, app.umetric, app.record_activity

    _MOUNT_PLAYBOOK = _mount_playbook()
    _mlc = st.columns(4)
    _uSpd = units_mod.label("km/h")
    _m_v = _mlc[0].number_input(
        f"Design speed ({_uSpd})", 40.0, 140.0, value=max(_aero_v, 100.0),
        step=5.0, key="aero_mnt_v",
        help="Size the mounts at the fastest thing the car does — the "
             "endurance straight — not the average corner.")
    _m_gust = _mlc[1].slider(
        "Gust / transient factor", 1.0, 2.5, 1.5, 0.1, key="aero_mnt_gust",
        help="Real cars see gusts, wake hits, kerb strikes and pitch "
             "transients above the steady CFD number. 1.5 is a common "
             "student-team choice.")
    _m_fos = _mlc[2].slider(
        "Safety factor on hardware", 1.0, 4.0, 2.0, 0.25, key="aero_mnt_fos",
        help="Applied on top of the gust factor when sizing the fastener/"
             "bond. Bonded joints usually get more than bolted ones.")
    _m_el = _mlc[3].selectbox(
        "Element to size", list(_MOUNT_PLAYBOOK.keys()), key="aero_mnt_el")
    _m_pd = _MOUNT_PLAYBOOK[_m_el]
    _m_n = st.slider(
        "Mount points on this element", 2, 12, int(_m_pd["mounts"]), 1,
        key="aero_mnt_n",
        help="Discrete attachment points sharing the load. Assumed evenly "
             "shared — a real bracket layout won't be perfectly even, which "
             "is part of what the safety factor covers.")

    _m_df, _m_dr, *_ = _aero_forces(_aero_ride, _aero_yaw, _m_v / 3.6,
                                    _aero_area)
    _m_share = float(_m_pd["share"])
    _el_down = _m_df * _m_share * _m_gust          # N, design vertical
    _el_drag = _m_dr * _m_share * _m_gust          # N, design longitudinal
    _per_v = _el_down / _m_n
    _per_d = _el_drag / _m_n
    _per_res = float(np.hypot(_per_v, _per_d))
    # rulebook push-test: 200 N at any point (Formula Student: on a 15 x 15 cm patch), so one mount can get all of it
    _per_rule = 200.0
    _per_gov = max(_per_res, _per_rule)
    _gov_src = ("aero load @ speed" if _per_res >= _per_rule
                else "rules push-test")

    _mm = st.columns(4)
    umetric(_mm[0], f"{_m_el} carries", _el_down, "N",
            delta=f"{_m_share*100:.0f}% of car × gust {_m_gust:g}",
            help="Design vertical load on the whole element at the design "
                 "speed, including the gust factor.")
    umetric(_mm[1], "Per-mount resultant", _per_res, "N",
            help="Vertical + drag combined at one attachment point, "
                 "evenly shared.")
    umetric(_mm[2], "Rules test per mount", _per_rule, "N",
            help="The 200 N inspection push can land right at one mount.")
    umetric(_mm[3], "Governing design load", _per_gov * _m_fos, "N",
            delta=f"{_gov_src} × FOS {_m_fos:g}",
            help="What each fastener/bond must carry: the larger of the "
                 "aero load and the rules test, times your safety factor.")

    # ---------------- 3) attachment method sizer ----------------------- #
    st.markdown("##### Will the hardware carry it?")
    _need = _per_gov * _m_fos  # N per mount, incl. FOS
    # Reference single-shear capacities, grade 8.8, through the thread
    # (0.6 × 800 MPa on the tensile stress area) — deliberately simple.
    _BOLT_CAP = {"M5": 6800.0, "M6": 9650.0, "M8": 17600.0}
    # Reference pull-out/bearing of the *soft side* — the actual weak links.
    _WEAK_CAP = {
        "Rivnut (Al, in 1.5 mm tube wall)": 900.0,
        "Rivnut (steel, in 1.5 mm tube wall)": 1800.0,
        "Potted insert in sandwich panel": 1500.0,
        "Quick-release pin (8 mm, double shear)": 12000.0,
    }
    _hc = st.columns([1.1, 1])
    with _hc[0]:
        _rows = []
        for _bn, _bc in _BOLT_CAP.items():
            _rows.append((f"{_bn} bolt, single shear (8.8)", _bc))
        _rows += list(_WEAK_CAP.items())
        for _hn, _hcapn in _rows:
            _ut = (_need / _hcapn) if _hcapn else 9.9
            _ok = _ut <= 1.0
            _col = "#5ad17a" if _ut <= 0.5 else ("#ffd93b" if _ok
                                                 else "#ff6b6b")
            _lbl = ("OK" if _ut <= 0.5 else
                    ("marginal" if _ok else "undersized"))
            st.markdown(
                f'<div style="display:flex;justify-content:space-between;'
                f'align-items:center;background:#10171e;border:1px solid '
                f'#242f3a;border-radius:8px;padding:.4rem .7rem;'
                f'margin:.18rem 0;">'
                f'<span style="font-size:.8rem;color:#c4cdd6;">{_hn}</span>'
                f'<span style="font-family:monospace;font-size:.76rem;'
                f'color:{_col};">{_ut*100:.0f}% used · {_lbl}</span></div>',
                unsafe_allow_html=True)
        st.caption(
            "Reference capacities for orientation, not certification — the "
            "bolt is almost never the weak link. What fails on student cars "
            "is the rivnut spinning/pulling out of a thin tube wall, the "
            "laminate crushing in bearing around an un-bushed hole, or an "
            "insert tearing out of a sandwich core. Size THOSE, pot inserts "
            "properly, and put large washers or bonded doublers behind "
            "composite panels.")
    with _hc[1]:
        st.markdown("**Bonded joint instead of (or with) bolts?**")
        _adh = unum(st, "Adhesive design allowable (MPa)", 0.2, 5.0, 1.5, 'MPa', step=0.1, key="aero_mnt_adh", help="Datasheet lap-shear for structural epoxies/methacrylates "
                 "is 10–25 MPa, but peel sensitivity, surface prep, "
                 "temperature and fatigue knock the usable design value "
                 "down to ~1–2 MPa. Never design a bond to the datasheet "
                 "number.")
        _area_mm2 = _need / _adh   # N / (N/mm²) = mm²
        _side = float(np.sqrt(_area_mm2))
        st.metric("Bond area needed per mount", f"{_area_mm2:,.0f} mm²",
                  delta=f"≈ {_side:.0f} × {_side:.0f} mm pad")
        st.markdown(
            '<p class="hint" style="font-size:.78rem;">Bond design rules of '
            'thumb: load the adhesive in <b>shear, never peel</b>; abrade + '
            'solvent-wipe both faces; control the bond-line to ~0.2–0.5 mm; '
            'and back every bonded aero mount up with a mechanical fastener '
            'or safety wire — scrutineers (and physics) like redundancy.</p>',
            unsafe_allow_html=True)

    # ---------------- copy-paste status update ------------------------- #
    with st.expander("📋 Copy-paste update for the team channel",
                     expanded=False):
        _upd = (
            f"Aero mounting plan — {_m_el}\n"
            f"• Mounts to: {_m_pd['to']}\n"
            f"• Hardware: {_m_pd['hw']}\n"
            f"• Design load: {_el_down:.0f} N downforce on the element at "
            f"{_m_v:.0f} km/h (incl. ×{_m_gust:g} gust), shared over "
            f"{_m_n} mounts → {_per_res:.0f} N per mount "
            f"({_per_gov*_m_fos:.0f} N with FOS {_m_fos:g}).\n"
            f"• Governing case: {_gov_src}.\n"
            f"• Rules check ({_rulebook.current().title}): {_rulebook.current().wing_push_short}.\n"
            + ("• Nose stack-up: nose-cone skin (cover) over the honeycomb "
               "impact attenuator → anti-intrusion plate → front bulkhead. "
               "Wing brackets route around the IA to the bulkhead; nothing "
               "mounts to the IA and the nose carries no wing load.\n"
               if _m_el == "Front wing" else "")
            + f"Source: KinematiK → Aerodynamics → Mounting & bonding designer.")
        st.code(_upd, language=None)
        st.caption("Paste this in the channel — it's the update, the "
                   "numbers, and where they came from, in one block.")

    # ---------------- see it on the car -------------------------------- #
    if st.button("⚓ Show these mount points on the 3D car",
                 key="aero_mnt_show3d",
                 help="Turns on the mount-point layer in the 3D MODEL tab: "
                      "gold diamonds at each attachment, dotted load-path "
                      "lines into the chassis. The element and mount count "
                      "you chose here are emphasised there."):
        st.session_state["car3d_aeromounts_req"] = True
        st.session_state["car3d_aeromounts_on"] = True
        st.success(
            f"Mount overlay is ON. Open the **🏎️ 3D Model** tab — "
            f"{_m_el} is highlighted with your {_m_n} mount points; the "
            "dotted lines show the load path into the chassis. Toggle it "
            "any time under Layers → “⚓ Aero mount points”.")

    try:
        record_activity(
            "aerodynamics", "calculation",
            f"Sized {_m_el} mounting: {_per_res:.0f} N/mount at "
            f"{_m_v:.0f} km/h over {_m_n} mounts (gov: {_gov_src}, "
            f"FOS {_m_fos:g})")
    except Exception:
        pass


def _mount_playbook():
    """The usual ways to mount each aero part, with bolt sizes in mm and loads in N."""
    import numpy as np
    import plotly.graph_objects as go
    import streamlit as st
    from suspension import rulebook as _rulebook

    st.markdown(
        '<p class="hint">Where — and how — the aero package <b>attaches to the '
        'car</b>. The short answer every experienced FSAE team converges on: '
        'mount every load-bearing aero device to the <b>chassis (primary '
        'structure)</b>, never to bodywork. Bodywork panels flex, so a wing '
        'hung off them loses angle-of-attack at speed, flutters, and fails the '
        'rules push-test; the chassis gives a stiff, known load path straight '
        'into the structure the suspension already reacts against. Below: the '
        'per-element playbook, the actual loads your mounts must carry, and '
        'sized hardware to carry them.</p>', unsafe_allow_html=True)

    # ---------------- 1) the playbook: what teams conventionally do ---- #
    _MOUNT_PLAYBOOK = {
        "Front wing": dict(
            icon="🛫", share=0.30, mounts=4,
            to="Chassis — front bulkhead / nose structure",
            never="The nose-cone skin alone — it's non-structural, flexes, "
                  "and pulls fasteners through under load",
            hw="Two machined-Al brackets or swan-necks off the front bulkhead, "
               "plus quick-release pins (or DZUS) so the nose still comes off "
               "fast at tech inspection without unbolting the wing",
            why="Downforce goes straight into primary structure; wing pitch "
                "stays fixed under load, which keeps the front axle's share of "
                "downforce (aero balance) where you designed it."),
        "Rear wing": dict(
            icon="🪽", share=0.40, mounts=4,
            to="Chassis — main hoop and/or rear bulkhead uprights",
            never="Engine cover or bodywork panels, and never into the "
                  "impact-attenuator crush zone",
            hw="Twin CNC'd Al uprights or swan-neck plates clamped/tabbed to "
               "the main hoop; a bolt-hole pattern or jack-screw for "
               "angle-of-attack changes between events",
            why="Largest single aero load on the car on a tall moment arm — it "
                "needs the stiffest structure available. A stiff mount is what "
                "keeps the aero map honest: no flutter, no AoA washout at the "
                "end of the straight."),
        "Undertray / floor + diffuser": dict(
            icon="🛹", share=0.25, mounts=8,
            to="Chassis — lower frame rails on ≥6 spread-out tabs, "
               "rubber-isolated",
            never="Hanging off the sidepods or off suspension members",
            hw="Bolted tabs with rubber grommets (or quarter-turns for "
               "service); pin the front edge, slot the rear holes so the "
               "panel can move thermally and in kerb strikes",
            why="The load is distributed suction plus point kerb strikes — "
                "many small mounts beat two big ones, and rubber isolation "
                "stops kerb hits cracking the laminate around a hard bolt."),
        "Sidepods / bodywork panels": dict(
            icon="🧩", share=0.05, mounts=6,
            to="Chassis tabs + adjacent panels (non-structural)",
            never="As a load path for wing or floor forces",
            hw="DZUS / quarter-turn fasteners or bonded studs; foam tape "
               "along free edges to stop buzzing",
            why="They carry mostly their own inertia and small pressure "
                "loads — fast removal for radiator/accumulator access "
                "matters more than stiffness here."),
    }
    _pb_cols = st.columns(2)
    for _pi, (_pel, _pd) in enumerate(_MOUNT_PLAYBOOK.items()):
        _pb_cols[_pi % 2].markdown(
            f'<div style="background:#141c24;border:1px solid #2a3743;'
            f'border-left:3px solid #ffd93b;border-radius:10px;'
            f'padding:.7rem .95rem;margin:.3rem 0;">'
            f'<div style="font-weight:700;color:#e7ecf1;font-size:.92rem;'
            f'margin-bottom:.3rem;">{_pd["icon"]} {_pel}</div>'
            f'<p style="margin:.15rem 0;font-size:.8rem;line-height:1.55;'
            f'color:#c4cdd6;"><b style="color:#5ad17a;">Mount to:</b> '
            f'{_pd["to"]}</p>'
            f'<p style="margin:.15rem 0;font-size:.8rem;line-height:1.55;'
            f'color:#c4cdd6;"><b style="color:#ff6b6b;">Never:</b> '
            f'{_pd["never"]}</p>'
            f'<p style="margin:.15rem 0;font-size:.8rem;line-height:1.55;'
            f'color:#c4cdd6;"><b style="color:#37e0d0;">Typical hardware:</b> '
            f'{_pd["hw"]}</p>'
            f'<p style="margin:.15rem 0 0;font-size:.78rem;line-height:1.5;'
            f'color:#a8b4bf;">{_pd["why"]}</p></div>',
            unsafe_allow_html=True)
    st.caption(
        _rulebook.current().wing_push + " Check the rulebook of your event before freezing the design.")

    # ---------------- front-end stack-up (nose vs IA) ------------------ #
    # The recurring nose question ("does the nose cone go in front of the
    # impact attenuator — the little honeycomb thing?") answered once, with
    # a picture, so it never has to be asked in the channel again.
    with st.expander(
            "🥅 Front-end stack-up — nose cone vs impact attenuator "
            "(what goes where)", expanded=False):
        st.markdown(
            '<p class="hint">Front-to-back order of the nose: '
            '<b>nose-cone skin</b> (outermost, non-structural bodywork) → '
            '<b>impact attenuator</b> (the honeycomb/foam crush block, '
            'mounted forward of the bulkhead) → <b>anti-intrusion plate</b> '
            '→ <b>front bulkhead</b> (primary structure). So yes — from the '
            'outside the nose cone is the front-most thing, and the '
            'honeycomb IA lives <i>inside</i> it. The nose is a cover, not '
            'a structure: it carries no wing load, and <b>nothing may be '
            'mounted to the IA</b> — it must be free to crush. The front '
            'wing\u2019s brackets route <b>around</b> the IA to the '
            'bulkhead.</p>', unsafe_allow_html=True)

        _fe = go.Figure()
        # chassis / monocoque stub
        _fe.add_shape(type="rect", x0=-560, x1=0, y0=120, y1=430,
                      fillcolor="#22303c", line=dict(color="#3a4a58"))
        # front bulkhead
        _fe.add_shape(type="rect", x0=0, x1=26, y0=100, y1=445,
                      fillcolor="#8fa3b5", line=dict(color="#c7d3de"))
        # anti-intrusion plate
        _fe.add_shape(type="rect", x0=26, x1=34, y0=108, y1=437,
                      fillcolor="#ff9f43", line=dict(color="#ffbd7a"))
        # impact attenuator (honeycomb block)
        _fe.add_shape(type="rect", x0=34, x1=234, y0=165, y1=360,
                      fillcolor="rgba(255,217,59,.28)",
                      line=dict(color="#ffd93b", width=2))
        for _hx in range(58, 234, 24):   # honeycomb hint lines
            _fe.add_shape(type="line", x0=_hx, x1=_hx, y0=165, y1=360,
                          line=dict(color="rgba(255,217,59,.45)", width=1))
        # nose-cone skin (curved cover over the IA)
        _t = np.linspace(0, 1, 40)
        _nx = 0 + _t * 330
        _nz_top = 445 - 205 * _t ** 1.6
        _nz_bot = 100 + 140 * _t ** 1.6
        _fe.add_trace(go.Scatter(
            x=np.concatenate([_nx, _nx[::-1]]),
            y=np.concatenate([_nz_top, _nz_bot[::-1]]),
            mode="lines", line=dict(color="#37e0d0", width=4),
            name="Nose-cone skin", hoverinfo="name"))
        # front wing + bracket routing AROUND the IA
        _fe.add_shape(type="rect", x0=140, x1=430, y0=55, y1=92,
                      fillcolor="#b48cff", line=dict(color="#d3bcff"))
        _fe.add_trace(go.Scatter(
            x=[240, 60, 18], y=[92, 148, 260], mode="lines",
            line=dict(color="#5ad17a", width=4),
            name="Wing bracket → bulkhead", hoverinfo="name"))
        # ground
        _fe.add_shape(type="line", x0=-560, x1=470, y0=0, y1=0,
                      line=dict(color="#3a4a58", width=2, dash="dot"))
        _ANN = [
            (340, 300, "① Nose-cone skin<br>(bodywork — a cover)", "#37e0d0"),
            (134, 395, "② Impact attenuator<br>(honeycomb — must crush free,"
                       "<br>mount NOTHING to it)", "#ffd93b"),
            (30, 470, "③ Anti-intrusion plate", "#ff9f43"),
            (-90, 470, "④ Front bulkhead<br>(primary structure)", "#c7d3de"),
            (330, 30, "Front wing — brackets route<br>AROUND the IA to ④",
             "#b48cff"),
        ]
        for _ax, _ay, _txt, _ac in _ANN:
            _fe.add_annotation(x=_ax, y=_ay, text=_txt, showarrow=False,
                               font=dict(color=_ac, size=11))
        _fe.update_layout(
            title="Nose stack-up, side view (forward →)",
            height=380, showlegend=False,
            paper_bgcolor="rgba(0,0,0,0)", plot_bgcolor="rgba(0,0,0,0)",
            font=dict(color="#cdd6df", size=11),
            margin=dict(l=0, r=0, t=36, b=0),
            xaxis=dict(visible=False, range=[-600, 520]),
            yaxis=dict(visible=False, range=[-30, 510],
                       scaleanchor="x", scaleratio=1))
        st.plotly_chart(_fe, width='stretch', key="aero_mnt_nose")
        st.markdown(
            '<p class="hint" style="font-size:.78rem;">Rules anchors '
            '(classic values — verify the current rulebook): the IA is at '
            'least <b>200 mm long × 200 mm wide × 100 mm high</b>, mounted '
            'forward of the bulkhead on an anti-intrusion plate (~1.5 mm '
            'steel or 4 mm aluminium), and must absorb ~<b>7350 J</b> with '
            'average deceleration ≤ 20 g and peak ≤ 40 g. Consequences for '
            'aero: leave <b>crush clearance</b> between the IA face and the '
            'nose skin (the nose must not stop the IA crushing), keep the '
            'nose <b>quick-release</b> so scrutineers can see the IA and '
            'wing brackets, and never react wing loads through the nose '
            'skin or the IA — bulkhead only.</p>',
            unsafe_allow_html=True)

    # ---------------- 2) mount-load calculator ------------------------- #
    st.markdown("##### What your mounts actually have to carry")
    return _MOUNT_PLAYBOOK
