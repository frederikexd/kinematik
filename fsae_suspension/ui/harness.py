# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/harness.py — the wiring harness in 3D, in the Electronics tab
# ============================================================================
"""The harness: connectors and wires on the car in 3D, checked for length, current and heat, with a drawing to build it from. The
math is in suspension/harness.py."""
from __future__ import annotations

# ---- harness UI: colours, caching, 3-D view, formboard, editors ---------- #
_HN_SEV_COLOR = {"fail": "#e05252", "warning": "#d9a441", "missing": "#8d99a6",
                 "ok": "#5cb85c"}
_HN_SUB_COLOR = {"aerodynamics": "#d9a441", "brakes": "#e1683c",
                 "chassis": "#b18ad6", "cooling": "#48b8b8",
                 "data-acquisition": "#5cb85c", "electrics": "#4aa3df",
                 "powertrain": "#e05252", "suspension": "#d76a8a",
                 "ecu": "#8d99a6"}


def render(app):
    """Draw the panel, on its own so a click here does not rerun the whole app. Coordinates in mm, wire lengths in mm, currents in A."""
    _render_harness_fragment(app)


def _parse_path3d(s: str):
    """Parse 'x,y,z; x,y,z; …' into a list of (x,y,z) float tuples. Tolerant of
    stray whitespace, trailing separators, and 2-D points (z defaults to 0)."""
    pts = []
    for chunk in str(s).replace("\n", ";").split(";"):
        chunk = chunk.strip()
        if not chunk:
            continue
        parts = chunk.replace(",", " ").split()
        if len(parts) >= 2:
            try:
                x = float(parts[0]); y = float(parts[1])
                z = float(parts[2]) if len(parts) >= 3 else 0.0
                pts.append((x, y, z))
            except ValueError:
                continue
    return pts


def _harness_check_cached(store, ledger=None, net_currents=None):
    """Run store.harness_check() only when the harness, the keep-outs, the
    integration ledger or the board's net loads actually changed. The check
    itself is cheap now (exact vectorised clearance), but on a Streamlit rerun
    *nothing* should be recomputed for free — this makes every slider drag /
    text keystroke in the section cost ~zero.

    The ledger and the net currents are part of the cache KEY, not just the
    call: the ampacity verdict is derived from a declared peak current and an
    installed ambient, so a cache keyed on the harness alone would keep showing
    yesterday's answer after someone changed either one."""
    import json
    import streamlit as st

    import hashlib
    harness = store._ensure_harness()
    geom = getattr(store, "geometry", None)
    keepouts = list(getattr(geom, "keepouts", {}).values()) if geom else []
    led_key = ()
    if ledger is not None:
        led_key = (float(getattr(ledger, "ambient_c", 0.0) or 0.0),
                   tuple(sorted(
                       (str(n), float(getattr(i, "peak_current_a", None) or 0.0))
                       for n, i in (getattr(ledger, "interfaces", {}) or {}).items())))
    payload = json.dumps(
        [harness.as_dict(),
         [(k.name, getattr(k, "owner_subsystem", ""),
           list(k.lo_mm), list(k.hi_mm)) for k in keepouts],
         led_key,
         sorted((net_currents or {}).items())],
        sort_keys=True, default=str)
    h = hashlib.md5(payload.encode(), usedforsecurity=False).hexdigest()
    cached = st.session_state.get("_hn_check_cache")
    if cached is not None and cached[0] == h:
        return cached[1], keepouts
    res = store.harness_check(ledger=ledger, net_currents=net_currents)
    st.session_state["_hn_check_cache"] = (h, res)
    return res, keepouts


def _harness_wire_severity(res) -> dict:
    """wire name -> worst finding severity ('fail' | 'warning' | None)."""
    rank = {"fail": 2, "warning": 1}
    out: dict = {}
    for f in res.findings:
        wname = (f.detail or {}).get("wire")
        sev = f.severity.value
        if wname and sev in rank:
            if rank[sev] > rank.get(out.get(wname, ""), 0):
                out[wname] = sev
    return out


def _hn_box_mesh(lo, hi, color, name, opacity=0.18):
    """A keep-out AABB as a translucent plotly Mesh3d."""
    import plotly.graph_objects as go

    x = [lo[0], hi[0], hi[0], lo[0], lo[0], hi[0], hi[0], lo[0]]
    y = [lo[1], lo[1], hi[1], hi[1], lo[1], lo[1], hi[1], hi[1]]
    z = [lo[2], lo[2], lo[2], lo[2], hi[2], hi[2], hi[2], hi[2]]
    tris = [(0, 1, 2), (0, 2, 3), (4, 6, 5), (4, 7, 6),
            (0, 1, 5), (0, 5, 4), (1, 2, 6), (1, 6, 5),
            (2, 3, 7), (2, 7, 6), (3, 0, 4), (3, 4, 7)]
    i, j, k = zip(*tris)
    return go.Mesh3d(x=x, y=y, z=z, i=i, j=j, k=k, color=color,
                     opacity=opacity, name=name, hovertext=name,
                     hoverinfo="text", showlegend=False, flatshading=True)


def _harness_fig3d(harness, res, keepouts, *, color_by='status', selected=None, show_keepouts=True, show_vertices=True,
                   show_labels=True, show_sag=False):
    """The loom, live in car coordinates: every routed conductor, every
    connector, every reserved keep-out volume, and a marker pinned on each
    violation exactly where it happens (tightest bend, deepest keep-out
    penetration, un-anchored endpoint)."""
    import numpy as np
    import plotly.graph_objects as go

    from suspension.harness import vertex_bend_radius_mm
    fig = go.Figure()
    wire_sev = _harness_wire_severity(res)

    # keep-outs, tinted red when some wire actually fouls them
    violated = {(f.detail or {}).get("keepout") for f in res.findings
                if f.check == "harness-clearance"
                and f.severity.value in ("fail", "warning")}
    if show_keepouts:
        for ko in keepouts:
            bad = ko.name in violated
            fig.add_trace(_hn_box_mesh(
                np.asarray(ko.lo_mm, float), np.asarray(ko.hi_mm, float),
                "#e05252" if bad else "#8d99a6",
                f"keep-out '{ko.name}' ({getattr(ko, 'owner_subsystem', '?')})",
                opacity=0.22 if bad else 0.12))

    # wires
    for w in sorted(harness.wires.values(), key=lambda x: x.name):
        path = w.as_polyline()
        if path.shape[0] < 2:
            continue
        sev = wire_sev.get(w.name)
        if color_by == "subsystem":
            col = _HN_SUB_COLOR.get(w.owner_subsystem, "#4aa3df")
        else:
            col = _HN_SEV_COLOR.get(sev, "#5cb85c" if not w.is_estimate
                                    else "#7d8c99")
        is_sel = (selected == w.name)
        hover = (f"<b>{w.name}</b> · AWG{w.gauge_awg} · {w.net or '—'}"
                 f"<br>{w.from_conn or '?'} → {w.to_conn or '?'}"
                 f"<br>cut {w.cut_length_mm():.0f} mm · "
                 f"min bend {w.min_bend_radius_mm:.0f} mm · "
                 f"{w.copper_mass_g():.1f} g Cu"
                 + (f"<br><b>{sev.upper()}</b>" if sev else "")
                 + (" · estimated route" if w.is_estimate else ""))
        fig.add_trace(go.Scatter3d(
            x=path[:, 0], y=path[:, 1], z=path[:, 2],
            mode="lines+markers" if show_vertices else "lines",
            line=dict(color=col,
                      width=float(np.clip(2.0 + w.outside_diameter_mm * 1.4,
                                          3.0, 11.0)) + (4.0 if is_sel else 0.0)),
            marker=dict(size=3.5 if is_sel else 2.5, color=col),
            name=w.name + (" ✏️" if is_sel else ""),
            hovertext=hover, hoverinfo="text",
            legendgroup=w.name))
        # supports: the clamp points holding the wire to the car
        sup = [i for i in (w.clamp_idx or []) if 0 < int(i) < path.shape[0] - 1]
        if sup:
            sp = path[[int(i) for i in sup]]
            fig.add_trace(go.Scatter3d(
                x=sp[:, 0], y=sp[:, 1], z=sp[:, 2], mode="markers",
                marker=dict(size=5, symbol="square", color="#e8edf2",
                            line=dict(color=col, width=2)),
                hovertext=[f"{w.name}: clamp / tie (support)"] * sp.shape[0],
                hoverinfo="text", showlegend=False, legendgroup=w.name))
        # draped shape: upper-bound sag at the declared vibration level
        if show_sag:
            from suspension.harness import sagged_polyline_mm
            drp = sagged_polyline_mm(
                w, vib_g=harness.vib_g,
                band_hz=(harness.excitation_lo_hz, harness.excitation_hi_hz))
            if drp is not None and drp.shape[0] >= 2:
                fig.add_trace(go.Scatter3d(
                    x=drp[:, 0], y=drp[:, 1], z=drp[:, 2], mode="lines",
                    line=dict(color=col, width=3, dash="dash"),
                    opacity=0.55,
                    hovertext=(f"{w.name}: drooped shape at "
                               f"{harness.vib_g:g} g (upper stiffness "
                               f"bound)"),
                    hoverinfo="text", showlegend=False, legendgroup=w.name))
        # tightest-bend markers where the route violates the wire's bend limit
        radii = vertex_bend_radius_mm(path)
        if radii.size:
            r_ok = w.min_bend_radius_mm
            for vi, r in enumerate(radii):
                if not np.isfinite(r) or r >= 1.5 * r_ok:
                    continue
                p = path[vi + 1]
                bad = r < r_ok
                fig.add_trace(go.Scatter3d(
                    x=[p[0]], y=[p[1]], z=[p[2]], mode="markers",
                    marker=dict(size=7, symbol="x",
                                color="#e05252" if bad else "#d9a441"),
                    hovertext=(f"{w.name}: formed radius {r:.0f} mm "
                               f"{'<' if bad else '≈'} min {r_ok:.0f} mm"),
                    hoverinfo="text", showlegend=False, legendgroup=w.name))

    # clearance / anchoring violation pins from the findings themselves
    for f in res.findings:
        d = f.detail or {}
        if f.check in ("harness-clearance", "harness-sag-clearance") \
                and d.get("at_mm") \
                and f.severity.value in ("fail", "warning"):
            p = d["at_mm"]
            fig.add_trace(go.Scatter3d(
                x=[p[0]], y=[p[1]], z=[p[2]], mode="markers",
                marker=dict(size=8, symbol="diamond-open",
                            color=_HN_SEV_COLOR[f.severity.value],
                            line=dict(width=3)),
                hovertext=f.message, hoverinfo="text", showlegend=False))
        elif f.check == "harness-anchor" and d.get("endpoint_mm"):
            p, c = d["endpoint_mm"], d.get("connector_mm")
            fig.add_trace(go.Scatter3d(
                x=[p[0]], y=[p[1]], z=[p[2]], mode="markers",
                marker=dict(size=7, symbol="circle-open", color="#d9a441",
                            line=dict(width=3)),
                hovertext=f.message, hoverinfo="text", showlegend=False))
            if c:
                fig.add_trace(go.Scatter3d(
                    x=[p[0], c[0]], y=[p[1], c[1]], z=[p[2], c[2]],
                    mode="lines", line=dict(color="#d9a441", width=2,
                                            dash="dot"),
                    hoverinfo="skip", showlegend=False))

    # connectors
    if harness.connectors:
        cs = sorted(harness.connectors.values(), key=lambda c: c.name)
        fig.add_trace(go.Scatter3d(
            x=[c.xyz_mm[0] for c in cs], y=[c.xyz_mm[1] for c in cs],
            z=[c.xyz_mm[2] for c in cs],
            mode="markers+text" if show_labels else "markers",
            text=[c.name for c in cs], textposition="top center",
            textfont=dict(size=11, color="#e8edf2"),
            marker=dict(size=6, symbol="diamond",
                        color=[_HN_SUB_COLOR.get(c.owner_subsystem, "#e8edf2")
                               for c in cs],
                        line=dict(color="#e8edf2", width=1)),
            hovertext=[f"<b>{c.name}</b> · {c.owner_subsystem}"
                       f"<br>{c.part_number or '—'} · {c.cavities} cav · "
                       f"SR {c.strain_relief_mm:.0f} mm" for c in cs],
            hoverinfo="text", name="connectors", showlegend=False))

    ax = dict(showbackground=False, gridcolor="#2a333c", zerolinecolor="#2a333c",
              color="#8d99a6")
    fig.update_layout(
        scene=dict(xaxis=dict(title="x mm (rearward)", **ax),
                   yaxis=dict(title="y mm (right)", **ax),
                   zaxis=dict(title="z mm (up)", **ax),
                   aspectmode="data",
                   camera=dict(eye=dict(x=1.6, y=-1.6, z=0.9))),
        paper_bgcolor="rgba(0,0,0,0)", plot_bgcolor="rgba(0,0,0,0)",
        margin=dict(l=0, r=0, t=10, b=0), height=540,
        legend=dict(font=dict(size=10), bgcolor="rgba(0,0,0,0)",
                    orientation="h", yanchor="bottom", y=1.0),
        uirevision="harness3d")   # keep the camera through fragment reruns
    return fig


def _formboard_svg(fb, wires=None, width_px: int=860, height_px: int=430, true_scale: bool=False) -> str:
    """Render a Formboard as an SVG nail-board drawing.

    Screen mode fits the panel (proportions true). `true_scale=True` emits the
    SVG with physical mm dimensions so it PRINTS 1:1 — the fabricator tapes the
    sheets to the bench and pins the loom straight onto it. Corners that bend
    tighter than the conductor's minimum radius are ringed on the drawing at the
    exact nail position; dashed grey links tie the branches that terminate at an
    already-placed connector back to its single node."""
    ext_w, ext_h = fb.extent_mm
    ext_w = max(ext_w, 1.0)
    ext_h = max(ext_h, 1.0)
    if true_scale:
        pad = 30.0                       # mm of quiet border
        W, H = ext_w + 2 * pad, ext_h + 2 * pad
        head = (f'<svg xmlns="http://www.w3.org/2000/svg" width="{W:.1f}mm" '
                f'height="{H:.1f}mm" viewBox="0 0 {W:.1f} {H:.1f}" '
                f'style="background:#ffffff;">')
        s = 1.0
        ink, sub, bg_line = "#111820", "#5a6672", "#c9d2da"
        fs, lw = 4.0, 0.9
    else:
        pad = 30.0
        sx = (width_px - 2 * pad) / ext_w
        sy = (height_px - 2 * pad) / ext_h
        s = min(sx, sy)                  # uniform: proportions preserved
        W, H = width_px, height_px
        head = (f'<svg viewBox="0 0 {W} {H}" '
                f'style="width:100%;height:auto;background:#0e1419;'
                f'border:1px solid var(--line);border-radius:8px;">')
        ink, sub, bg_line = "#e8edf2", "#8d99a6", "#1a222b"
        fs, lw = 10.0, 2.4

    def tx(p):
        return pad + p[0] * s, pad + (ext_h - p[1]) * s   # flip y for screen

    parts = [head]
    # 100 mm grid so lengths read off the board directly
    gx = 0.0
    while gx <= ext_w + 1e-6:
        x0, _ = tx((gx, 0))
        parts.append(f'<line x1="{x0:.1f}" y1="{pad:.1f}" x2="{x0:.1f}" '
                     f'y2="{pad + ext_h * s:.1f}" stroke="{bg_line}" '
                     f'stroke-width="{lw * 0.3:.2f}"/>')
        gx += 100.0
    gy = 0.0
    while gy <= ext_h + 1e-6:
        _, y0 = tx((0, gy))
        parts.append(f'<line x1="{pad:.1f}" y1="{y0:.1f}" '
                     f'x2="{pad + ext_w * s:.1f}" y2="{y0:.1f}" '
                     f'stroke="{bg_line}" stroke-width="{lw * 0.3:.2f}"/>')
        gy += 100.0
    # scale bar (redundant in true-scale mode but harmless)
    bar = 100.0 * s
    parts.append(f'<line x1="{pad:.1f}" y1="{H - pad * 0.4:.1f}" '
                 f'x2="{pad + bar:.1f}" y2="{H - pad * 0.4:.1f}" '
                 f'stroke="{sub}" stroke-width="{lw:.1f}"/>'
                 f'<text x="{pad:.1f}" y="{H - pad * 0.4 - fs * 0.5:.1f}" '
                 f'fill="{sub}" font-size="{fs:.1f}">100 mm'
                 f'{" — prints 1:1" if true_scale else ""}</text>')

    # same-connector ties first (under the branches)
    for t in getattr(fb, "ties", []) or []:
        (ax_, ay_), (bx_, by_) = tx(t["a_xy"]), tx(t["b_xy"])
        parts.append(f'<line x1="{ax_:.1f}" y1="{ay_:.1f}" x2="{bx_:.1f}" '
                     f'y2="{by_:.1f}" stroke="{sub}" '
                     f'stroke-width="{lw * 0.45:.2f}" '
                     f'stroke-dasharray="{lw * 2:.1f},{lw * 2:.1f}"/>')
        mx, my = (ax_ + bx_) / 2, (ay_ + by_) / 2
        parts.append(f'<text x="{mx:.1f}" y="{my - fs * 0.4:.1f}" fill="{sub}" '
                     f'font-size="{fs * 0.85:.1f}" font-style="italic">'
                     f'= {t["connector"]}</text>')

    palette = ["#4aa3df", "#e1683c", "#5cb85c", "#b18ad6", "#d9a441",
               "#48b8b8", "#d76a8a", "#7d8c99"]
    if true_scale:
        palette = ["#1665a7", "#b34a1f", "#2e7d32", "#6a3fa0", "#9c7414",
                   "#0f7c7c", "#a83a5e", "#4c5a66"]
    for i, b in enumerate(fb.branches):
        col = palette[i % len(palette)]
        pts = " ".join(f"{tx(p)[0]:.1f},{tx(p)[1]:.1f}" for p in b.points_mm)
        parts.append(f'<polyline points="{pts}" fill="none" stroke="{col}" '
                     f'stroke-width="{lw:.1f}" stroke-linejoin="round" '
                     f'stroke-linecap="round" opacity="0.92"/>')
        # ring the corners that bend tighter than the conductor allows
        radii = getattr(b, "corner_radii_mm", None) or []
        r_ok = getattr(b, "min_bend_radius_mm", 0.0) or 0.0
        for vi, r in enumerate(radii):
            if r is None or vi + 1 >= len(b.points_mm):
                continue
            if r_ok > 0 and r < 1.5 * r_ok:
                cx_, cy_ = tx(b.points_mm[vi + 1])
                bad = r < r_ok
                parts.append(
                    f'<circle cx="{cx_:.1f}" cy="{cy_:.1f}" r="{fs * 0.55:.1f}" '
                    f'fill="none" stroke="{"#e05252" if bad else "#d9a441"}" '
                    f'stroke-width="{lw * 0.7:.2f}"/>')
        if b.points_mm:
            mid = b.points_mm[len(b.points_mm) // 2]
            mx, my = tx(mid)
            parts.append(f'<text x="{mx + fs * 0.4:.1f}" y="{my - fs * 0.4:.1f}" '
                         f'fill="{col}" font-size="{fs:.1f}" font-weight="600">'
                         f'{b.wire} · AWG{b.gauge_awg} · cut '
                         f'{b.cut_length_mm:g} mm</text>')
    for name, (x, y) in fb.nodes.items():
        nx, ny = tx((x, y))
        parts.append(f'<circle cx="{nx:.1f}" cy="{ny:.1f}" r="{fs * 0.5:.1f}" '
                     f'fill="{ink}" stroke="{sub}" '
                     f'stroke-width="{lw * 0.6:.2f}"/>'
                     f'<text x="{nx + fs * 0.7:.1f}" y="{ny + fs * 0.3:.1f}" '
                     f'fill="{ink}" font-size="{fs:.1f}" font-weight="700">'
                     f'{name}</text>')
    parts.append("</svg>")
    return "".join(parts)


def _hn_seed_demo(store):
    """Onboarding: one click drops a small but real example loom in, so the 3-D
    view, checks and formboard all show something meaningful immediately."""
    from suspension.harness import Connector, WireRun
    for c in (Connector("ECU", "electrics", xyz_mm=(0, 0, 250), cavities=24,
                        part_number="DTM-24", strain_relief_mm=25.0,
                        mass_g=32.0, is_estimate=False),
              Connector("MOT", "powertrain", xyz_mm=(1500, 0, 220),
                        cavities=8, part_number="HDP-8", strain_relief_mm=40.0,
                        mass_g=85.0, is_estimate=False),
              Connector("DASH", "data-acquisition", xyz_mm=(-350, 0, 480),
                        cavities=12, part_number="DTM-12",
                        strain_relief_mm=25.0, mass_g=18.0),
              Connector("BSPD", "electrics", xyz_mm=(700, 280, 180),
                        cavities=6, part_number="DT-6", strain_relief_mm=25.0,
                        mass_g=12.0)):
        store.set_connector(c)
    for w in (WireRun("MOT_PWR", "powertrain", gauge_awg=10, net="hv_pwr",
                      from_conn="ECU", to_conn="MOT", service_loop_mm=60.0,
                      path_mm=[(0, 0, 250), (120, 0, 250), (700, 0, 240),
                               (1350, 0, 225), (1500, 0, 220)],
                      clamp_idx=[1, 2, 3],
                      carries_current_a=45.0, is_estimate=False),
              WireRun("DASH_CAN", "data-acquisition", gauge_awg=22, net="can1",
                      from_conn="ECU", to_conn="DASH",
                      path_mm=[(0, 0, 250), (-60, 0, 280), (-200, 0, 400),
                               (-350, 0, 480)], clamp_idx=[2]),
              WireRun("BSPD_SIG", "electrics", gauge_awg=22, net="bspd",
                      from_conn="ECU", to_conn="BSPD",
                      path_mm=[(0, 0, 250), (40, 30, 245), (400, 200, 200),
                               (700, 280, 180)]),
              WireRun("MOT_TEMP", "electrics", gauge_awg=24, net="ntc_mot",
                      from_conn="BSPD", to_conn="MOT",
                      path_mm=[(700, 280, 180), (1050, 160, 200),
                               (1500, 0, 220)])):
        store.set_wire(w)


def _hn_rerun():
    """Rerun just the harness fragment when possible (snappy), falling back to
    a full-app rerun when the fragment is executing inside a full run (where
    scope="fragment" is not permitted)."""
    import streamlit as st

    try:
        st.rerun(scope="fragment")
    except Exception:
        st.rerun()


def _render_harness_fragment(app):
    """Runs the harness on its own, so a click in it does not rerun the whole app (no units)."""
    import streamlit as st

    @st.fragment
    def run():
        _harness_panel(app)

    run()


def _harness_panel(app):
    """Draw the harness: connectors, wires, checks and the build drawing. Coordinates and lengths in mm, currents in A."""
    import streamlit as st
    import numpy as np
    from suspension import units as units_mod
    get_store, save_store, unum, uval = app.get_store, app.save_store, app.unum, app.uval
    from suspension.harness import WireRun
    import pandas as pd

    # deferred widget resets (a widget key cannot be written after the widget
    # instantiated in the same run, so deletions queue the reset for here)
    if st.session_state.pop("_hn_wire_reset", False):
        st.session_state.pop("hn_wire_sel", None)
    if st.session_state.pop("_hn_conn_reset", False):
        st.session_state.pop("hn_conn_sel", None)
    for _k, _v in (st.session_state.pop("_hn_apply_preset", None) or {}).items():
        st.session_state[_k] = _v

    _MP_EMOJI = {"aerodynamics": "💛", "brakes": "🧡", "chassis": "💜",
                 "cooling": "🩵", "data-acquisition": "💚", "electrics": "💙",
                 "powertrain": "❤️", "suspension": "🩷", "ecu": "🖥️"}
    _SUBS = ["aerodynamics", "brakes", "chassis", "cooling",
             "data-acquisition", "electrics", "powertrain", "suspension"]

    st.markdown("---")
    bom, harness, keepouts, md, res, store = _store_and_check(app, _MP_EMOJI)

    tab3d, tab_edit, tab_chk, tab_flex, tab_mfg, tab_fb = st.tabs(
        ["🧭 3-D loom", "✏️ Edit loom", "✅ Pre-cut check", "🪢 Flex & sag",
         "🏭 Manufacturing", "📐 Formboard"])

    _view_3d(harness, keepouts, res, tab3d)

    # ------------------------------ editors ------------------------------- #
    with tab_edit:
        ec = st.columns(2)

        # ---- connector editor ---- #
        with ec[0]:
            _connector_editor(app, _SUBS, harness, store)
            for name, c in list(harness.connectors.items()):
                est = " · est" if c.is_estimate else ""
                mtxt = uval(c.mass_g, "g_mass") if c.mass_g is not None else "mass —"
                st.markdown(
                    f'<div style="border-left:3px solid var(--line);'
                    f'padding:4px 10px;margin:3px 0;">'
                    f'{_MP_EMOJI.get(c.owner_subsystem, "")} <b>{name}</b> '
                    f'<span style="color:#8d99a6;font-size:.8rem">'
                    f'{c.owner_subsystem} · {c.part_number or "—"}{est}</span><br>'
                    f'<span style="font-size:.82rem;color:#8d99a6">'
                    f'({units_mod.from_metric(c.xyz_mm[0], "mm"):.0f}, '
                    f'{units_mod.from_metric(c.xyz_mm[1], "mm"):.0f}, '
                    f'{units_mod.from_metric(c.xyz_mm[2], "mm"):.0f}) '
                    f'{units_mod.label("mm")} · {c.cavities} cav · {mtxt} · '
                    f'SR {units_mod.from_metric(c.strain_relief_mm, "mm"):.0f} '
                    f'{units_mod.label("mm")}</span></div>',
                    unsafe_allow_html=True)

        # ---- wire editor ---- #
        with ec[1]:
            st.markdown("**Wire runs** *(3-D routed conductors)*")
            conn_names = [""] + list(harness.connectors.keys())
            wire_sel = st.selectbox(
                "Wire", ["➕ New wire"] + list(harness.wires),
                key="hn_wire_sel")
            wn, wown = _wire_form(_SUBS, conn_names, harness, wire_sel)
            wg = st.columns(3)
            wawg = wg[0].number_input("Gauge (AWG)", 8, 30, key="wr_awg",
                                      help="Wire thickness. SMALLER number = "
                                           "THICKER wire. 10 ≈ jumper-cable "
                                           "core, 22 ≈ headphone wire.")
            wnet = wg[1].text_input("Net", key="wr_net")
            wod = unum(wg[2], "OD (mm, 0=AWG nom)", 0.0, 30.0, None, 'mm', key="wr_od")
            wg2 = st.columns(2)
            wfrom = wg2[0].selectbox("From connector", conn_names, key="wr_from")
            wto = wg2[1].selectbox("To connector", conn_names, key="wr_to")
            wg3 = st.columns(3)
            wmult = wg3[0].number_input("Min bend ×OD", 1.0, 20.0, key="wr_mult")
            wloop = unum(wg3[1], "Service loop (mm)", 0.0, 1000.0, None, 'mm', key="wr_loop")
            wstrip = unum(wg3[2], "Strip/end (mm)", 0.0, 100.0, None, 'mm', key="wr_strip")
            wg4 = st.columns(2)
            wcur = wg4[0].number_input("Carries current (A, 0=from net)",
                                       0.0, 1000.0, key="wr_cur")
            west = wg4[1].checkbox("Estimated route", key="wr_est")

            _clamp_idx, _pts_from_editor, edited, nonce = _route_editor(wire_sel)

            with st.expander("Paste a route instead (x,y,z; x,y,z; …)"):
                wpath_txt = st.text_input("Route string", key="wr_path_txt",
                                          value="")
                if st.button("↪ Import into the table", key="wr_path_import"):
                    pts = _parse_path3d(wpath_txt)
                    if pts:
                        st.session_state["_hn_path_pts"] = [list(p) for p in pts]
                        st.session_state["_hn_path_clamp"] = [False] * len(pts)
                        st.session_state["_hn_path_nonce"] = nonce + 1
                        _hn_rerun()

            bc = st.columns(4)
            if bc[0].button("💾 Save wire", key="wr_save", type="primary"):
                pts, clamps = _pts_from_editor(edited)
                store.set_wire(WireRun(
                    name=wn.strip(), owner_subsystem=wown, gauge_awg=int(wawg),
                    path_mm=pts, from_conn=wfrom, to_conn=wto, net=wnet,
                    od_mm=(None if wod == 0.0 else wod),
                    bundle_min_radius_mult=wmult, service_loop_mm=wloop,
                    strip_mm=wstrip,
                    carries_current_a=(None if wcur == 0.0 else wcur),
                    clamp_idx=_clamp_idx(pts, clamps),
                    is_estimate=west))
                save_store(store)
                st.session_state["_hn_wire_loaded"] = None
                _hn_rerun()
            if bc[1].button("✨ Auto-route", key="wr_auto",
                            help="No coordinates needed: lays a clean route "
                                 "from the 'from' plug to the 'to' plug — a "
                                 "straight lead out of each connector (long "
                                 "enough for its strain relief) and a clamped "
                                 "midpoint you can then drag around things."):
                cf = harness.connectors.get(wfrom)
                ct = harness.connectors.get(wto)
                if cf is None or ct is None:
                    st.warning("Pick both a 'from' and a 'to' connector "
                               "first — auto-route draws between them.")
                else:
                    p0 = np.asarray(cf.xyz_mm, float)
                    p3 = np.asarray(ct.xyz_mm, float)
                    d = float(np.linalg.norm(p3 - p0))
                    if d < 1.0:
                        st.warning("Those two connectors sit on top of each "
                                   "other — move one first.")
                    else:
                        u = (p3 - p0) / d
                        ld0 = max(float(cf.strain_relief_mm), 25.0)
                        ld1 = max(float(ct.strain_relief_mm), 25.0)
                        if ld0 + ld1 > 0.6 * d:
                            ld0 = ld1 = 0.3 * d
                        pts = [p0, p0 + u * ld0, (p0 + p3) / 2.0,
                               p3 - u * ld1, p3]
                        st.session_state["_hn_path_pts"] = \
                            [[float(v) for v in p] for p in pts]
                        st.session_state["_hn_path_clamp"] = \
                            [False, False, True, False, False]
                        st.session_state["_hn_path_nonce"] = nonce + 1
                        _hn_rerun()
            if bc[2].button("🧲 Snap ends to connectors", key="wr_snap",
                            help="Move the first route point onto the 'from' "
                                 "connector and the last onto the 'to' "
                                 "connector, so the cut length is measured "
                                 "plug-to-plug."):
                pts, clamps = _pts_from_editor(edited)
                pts = [list(p) for p in pts]
                cf = harness.connectors.get(wfrom)
                ct = harness.connectors.get(wto)
                if pts and cf is not None:
                    pts[0] = [float(v) for v in cf.xyz_mm]
                if pts and ct is not None:
                    pts[-1] = [float(v) for v in ct.xyz_mm]
                st.session_state["_hn_path_pts"] = pts
                st.session_state["_hn_path_clamp"] = clamps
                st.session_state["_hn_path_nonce"] = nonce + 1
                _hn_rerun()
            if bc[3].button("✕ Delete wire", key="wr_del",
                            disabled=wire_sel not in harness.wires):
                store.remove_wire(wire_sel)
                save_store(store)
                st.session_state["_hn_wire_loaded"] = None
                st.session_state["_hn_wire_reset"] = True
                _hn_rerun()

            for name, w in list(harness.wires.items()):
                est = " · est" if w.is_estimate else ""
                st.markdown(
                    f'<div style="border-left:3px solid var(--line);'
                    f'padding:4px 10px;margin:3px 0;">'
                    f'{_MP_EMOJI.get(w.owner_subsystem, "")} <b>{name}</b> '
                    f'<span style="color:#8d99a6;font-size:.8rem">'
                    f'AWG{w.gauge_awg} · {w.net or "—"}{est}</span><br>'
                    f'<span style="font-size:.82rem;color:#8d99a6">'
                    f'{w.from_conn or "?"} → {w.to_conn or "?"} · '
                    f'cut {units_mod.from_metric(w.cut_length_mm(), "mm"):.0f} '
                    f'{units_mod.label("mm")} · '
                    f'{uval(w.copper_mass_g(), "g_mass", fmt="{:.1f}")} Cu · '
                    f'min bend '
                    f'{units_mod.from_metric(w.min_bend_radius_mm, "mm"):.0f} '
                    f'{units_mod.label("mm")} · '
                    f'{len([i for i in (w.clamp_idx or []) if 0 < int(i) < max(len(w.path_mm) - 1, 1)]) or "no"}'
                    f' clamp(s)</span></div>',
                    unsafe_allow_html=True)

    # --------------------------- the pre-cut gate -------------------------- #
    with tab_chk:
        if res.findings:
            st.markdown(f'<p class="hint">{res.summary()}</p>',
                        unsafe_allow_html=True)
        else:
            st.caption("Add connectors and at least one routed wire to run "
                       "the check.")
        _SEV_CLS = {"fail": "bad", "warning": "warn", "missing": "warn",
                    "info": "", "ok": "good"}
        order = ["fail", "warning", "missing", "info", "ok"]
        for f in sorted(res.findings,
                        key=lambda x: order.index(x.severity.value)):
            cls = _SEV_CLS.get(f.severity.value, "")
            who = " ↔ ".join(f"{_MP_EMOJI.get(x, '')}{x}"
                             for x in f.subsystems) if f.subsystems else ""
            st.markdown(
                f'<div style="border-left:3px solid var(--line);'
                f'padding:6px 12px;margin:4px 0;">'
                f'<span class="tag {cls}">{f.severity.value.upper()}</span> '
                f'<b>{f.check}</b> &nbsp;'
                f'<span style="color:#8d99a6;font-size:.8rem">{who}</span><br>'
                f'<span style="font-size:.92rem">{f.message}</span></div>',
                unsafe_allow_html=True)

    # --------------------- cable flex: sag & resonance --------------------- #
    with tab_flex:
        spans = list(res.flex or [])
        if not harness.wires:
            st.caption("Route at least one wire to solve its sag.")
        elif not spans:
            st.caption("No solvable spans yet — each wire needs a route with "
                       "at least 2 points.")
        else:
            st.markdown(
                f'<p class="hint">Every stretch of wire between two supports '
                f'(the connectors at the ends + every point you ticked '
                f'<b>clamp</b>) is solved as a clamped-clamped elastic beam '
                f'under its own exactly-known weight. Because a stranded '
                f'wire\'s stiffness genuinely depends on how freely its '
                f'strands slip, every answer is an honest <b>low–high '
                f'range</b>: the two ends of the range are the physically '
                f'real limits (fused-solid ↔ {19}-strand free-slip). '
                f'Screened at <b>{harness.vib_g:g} g</b> against the '
                f'<b>{harness.excitation_lo_hz:.0f}–'
                f'{harness.excitation_hi_hz:.0f} Hz</b> excitation band '
                f'(change both under ⚙ limits). Slack a route carries hangs '
                f'geometrically no matter how stiff the wire is — the solver '
                f'adds it in. The drooped shape is also re-checked against '
                f'every keep-out the taut route cleared.</p>',
                unsafe_allow_html=True)

            def _span_issues(sf):
                iss = []
                if sf.chord_mm > harness.max_span_mm:
                    iss.append("too long unsupported")
                if sf.sag_total_hi_mm > harness.max_sag_mm:
                    iss.append("sags past limit")
                if sf.resonant:
                    iss.append("can resonate")
                if sf.chord_mm > 0 and sf.slack_mm / sf.chord_mm > 0.02:
                    iss.append("loose slack (whips)")
                return iss

            rows = []
            for sf in spans:
                iss = _span_issues(sf)
                _cap = sf.chord_mm / 4.0            # same "hangs limp" scale
                _lo1 = min(sf.sag_slack_mm + sf.sag_beam_1g_lo_mm, _cap)
                _hi1 = min(sf.sag_slack_mm + sf.sag_beam_1g_hi_mm, _cap)
                rows.append(dict(
                    wire=sf.wire, span=sf.span + 1,
                    free_span_mm=sf.chord_mm, slack_mm=sf.slack_mm,
                    sag_1g_mm=f"{_lo1:.1f}–{_hi1:.1f}",
                    sag_at_vib_mm=f"{sf.sag_total_lo_mm:g}–"
                                  f"{sf.sag_total_hi_mm:g}"
                                  + ("" if sf.beam_valid else " ⚠ limp"),
                    f1_hz=f"{sf.f1_lo_hz:g}–{sf.f1_hi_hz:g}",
                    resonant=("🔔 yes" if sf.resonant else "no"),
                    verdict=("✅ fine" if not iss else "🟡 " + ", ".join(iss)),
                ))
            _fx_df = pd.DataFrame(rows).rename(columns={
                "free_span_mm": "free span (mm)", "slack_mm": "slack (mm)",
                "sag_1g_mm": "sag @1 g (mm)",
                "sag_at_vib_mm": f"sag @{harness.vib_g:g} g (mm)",
                "f1_hz": "f₁ (Hz)"})
            st.dataframe(_fx_df, hide_index=True, width="stretch")
            st.caption("⚠ limp = drooped beyond small-deflection validity — "
                       "the high number is a stated upper bound, not a "
                       "solution. 🔔 = the span's natural frequency lands "
                       "inside the band the car actually shakes in, so "
                       "vibration can pump it up (assumed amplification "
                       "Q = 15, stated, not measured).")

            bad = [sf for sf in spans if _span_issues(sf)]
            if bad:
                st.markdown("**Fix it in one click** — adding a support "
                            "(cable tie / P-clip) at the middle of a span "
                            "halves it, which cuts sag ~16× and roughly "
                            "quadruples its natural frequency:")
                fx = st.columns([3, 2])
                _lbl = {f"{sf.wire} · span {sf.span + 1} "
                        f"({sf.chord_mm:.0f} mm)": sf for sf in bad}
                pick = fx[0].selectbox("Span to support", list(_lbl),
                                       key="hn_fx_pick",
                                       label_visibility="collapsed")
                if fx[1].button("➕ Add a support at midspan",
                                key="hn_fx_add", type="primary"):
                    sf = _lbl[pick]
                    w = harness.wires.get(sf.wire)
                    if w is not None:
                        path = w.as_polyline()
                        sub = path[sf.i0:sf.i1 + 1]
                        seg = np.linalg.norm(np.diff(sub, axis=0), axis=1)
                        half = float(np.sum(seg)) / 2.0
                        acc, j, t = 0.0, 0, 0.5
                        for k, L in enumerate(seg):
                            if acc + L >= half:
                                j, t = k, ((half - acc) / L if L > 0 else 0.5)
                                break
                            acc += L
                        gi = sf.i0 + j          # global segment start index
                        newp = (sub[j] * (1 - t) + sub[j + 1] * t)
                        pts = [list(map(float, p)) for p in w.path_mm]
                        pts.insert(gi + 1, [float(v) for v in newp])
                        old = set(int(i) for i in (w.clamp_idx or []))
                        w.clamp_idx = sorted(
                            {i if i <= gi else i + 1 for i in old} | {gi + 1})
                        w.path_mm = [tuple(p) for p in pts]
                        store.set_wire(w)
                        save_store(store)
                        st.session_state["_hn_wire_loaded"] = None
                        _hn_rerun()
            with st.expander("What exactly is being solved (and what isn't)"):
                st.markdown(
                    "* **Sag** — each free span is a clamped-clamped "
                    "Euler-Bernoulli beam: δ = qL⁴/384EI, with q from the "
                    "wire's exact copper + jacket mass and EI at both "
                    "stranding bounds. Slack (route longer than the straight "
                    "line) hangs as an inextensible cable, δ ≈ "
                    "c·√(3·slack/8c), regardless of stiffness.\n"
                    "* **Vibration** — the declared g-level is applied "
                    "quasi-statically; **f₁** is the span's first "
                    "clamped-clamped mode. A span whose f₁ range overlaps the "
                    "excitation band gets a resonance warning with a "
                    "screening amplitude at an assumed Q of 15.\n"
                    "* **Not solved** (and never faked): large-deflection "
                    "drape past sag ≈ span/8 (reported as a capped upper "
                    "bound and flagged *limp*), and true modal dynamics of "
                    "the whole assembled loom with bundle interaction.")

    _drawing_and_lists(app, bom, harness, md, res, tab_fb, tab_mfg)


def _route_editor(wire_sel):
    """The points a wire runs through, and where it is clamped (mm). Returns the edited points."""
    import pandas as pd
    import streamlit as st

    st.caption("3-D route (car coordinates, mm) — add / delete / edit "
               "points directly. Tick **clamp** wherever a cable tie / "
               "clip will hold the wire to the car; the flex solver "
               "sags every stretch between supports:")
    nonce = st.session_state.get("_hn_path_nonce", 0)
    _rows = st.session_state.get("_hn_path_pts") or [[0.0, 0.0, 0.0]]
    _cl = list(st.session_state.get("_hn_path_clamp") or [])
    _cl = (_cl + [False] * len(_rows))[:len(_rows)]
    pdf = pd.DataFrame(
        [[*map(float, p), bool(c)] for p, c in zip(_rows, _cl)],
        columns=["x", "y", "z", "clamp"])
    edited = st.data_editor(
        pdf, num_rows="dynamic", width="stretch",
        key=f"wr_pts_{wire_sel}_{nonce}",
        column_config={
            **{c: st.column_config.NumberColumn(c, format="%.1f")
               for c in ("x", "y", "z")},
            "clamp": st.column_config.CheckboxColumn(
                "clamp", default=False,
                help="Tie / clip fixing the wire to the car here. The "
                     "two ends are always held by their connectors.")})

    def _pts_from_editor(df):
        pts, clamps = [], []
        for row in df.itertuples(index=False):
            try:
                if any(pd.isna(v) for v in (row.x, row.y, row.z)):
                    continue
                pts.append((float(row.x), float(row.y), float(row.z)))
                c = getattr(row, "clamp", False)
                clamps.append(bool(c) and not pd.isna(c))
            except (TypeError, ValueError):
                continue
        return pts, clamps

    def _clamp_idx(pts, clamps):
        return [i for i, c in enumerate(clamps)
                if c and 0 < i < len(pts) - 1]
    return _clamp_idx, _pts_from_editor, edited, nonce


def _wire_form(_SUBS, conn_names, harness, wire_sel):
    """Name, ends, gauge and current of one wire (A). Returns its name and owner."""
    import streamlit as st

    if st.session_state.get("_hn_wire_loaded") != wire_sel:
        st.session_state["_hn_wire_loaded"] = wire_sel
        st.session_state["_hn_path_nonce"] = \
            st.session_state.get("_hn_path_nonce", 0) + 1
        w0 = harness.wires.get(wire_sel)
        st.session_state["wr_name"] = w0.name if w0 else "MOT_PWR"
        st.session_state["wr_own"] = (
            w0.owner_subsystem if w0 and w0.owner_subsystem in _SUBS
            else "electrics")
        st.session_state["wr_awg"] = int(w0.gauge_awg) if w0 else 10
        st.session_state["wr_net"] = w0.net if w0 else "hv_pwr"
        st.session_state["wr_od"] = float(w0.od_mm or 0.0) if w0 else 0.0
        st.session_state["wr_from"] = (
            w0.from_conn if w0 and w0.from_conn in conn_names else "")
        st.session_state["wr_to"] = (
            w0.to_conn if w0 and w0.to_conn in conn_names else "")
        st.session_state["wr_mult"] = \
            float(w0.bundle_min_radius_mult) if w0 else 6.0
        st.session_state["wr_loop"] = float(w0.service_loop_mm) if w0 else 0.0
        st.session_state["wr_strip"] = float(w0.strip_mm) if w0 else 8.0
        st.session_state["wr_cur"] = \
            float(w0.carries_current_a or 0.0) if w0 else 0.0
        st.session_state["wr_est"] = bool(w0.is_estimate) if w0 else False
        st.session_state["_hn_path_pts"] = (
            [list(map(float, p)) for p in w0.path_mm] if w0 and w0.path_mm
            else [[0.0, 0.0, 0.0], [200.0, 0.0, 0.0],
                  [600.0, 0.0, 100.0], [1200.0, 0.0, 100.0]])
        _n_pts = len(st.session_state["_hn_path_pts"])
        _ci = set(int(i) for i in ((w0.clamp_idx if w0 else None) or []))
        st.session_state["_hn_path_clamp"] = [
            i in _ci for i in range(_n_pts)]

    wn = st.text_input("Name", key="wr_name")
    wown = st.selectbox("Owned by", _SUBS, key="wr_own")
    _WIRE_PRESETS = {
        "⚡ Power feed — thick (AWG 10)":
            dict(wr_awg=10, wr_mult=6.0, wr_strip=10.0, wr_net="power"),
        "🔋 Power branch (AWG 16)":
            dict(wr_awg=16, wr_mult=6.0, wr_strip=8.0, wr_net="power"),
        "🕸 CAN / data pair (AWG 22 — gentle bends)":
            dict(wr_awg=22, wr_mult=8.0, wr_strip=6.0, wr_net="can"),
        "🌡 Sensor signal — thin (AWG 24)":
            dict(wr_awg=24, wr_mult=6.0, wr_strip=6.0, wr_net="sensor"),
        "🛰 Shielded / coax (AWG 22 — stiff, 10× bends)":
            dict(wr_awg=22, wr_mult=10.0, wr_strip=8.0, wr_net="shielded"),
    }
    _pr = st.columns([3, 1])
    _pick = _pr[0].selectbox(
        "Wire type preset (optional — fills the numbers below)",
        list(_WIRE_PRESETS), key="wr_preset",
        help="Not sure what gauge or bend limit to use? Pick the "
             "closest description and hit Apply — you can still edit "
             "everything afterwards.")
    if _pr[1].button("Apply", key="wr_preset_go"):
        st.session_state["_hn_apply_preset"] = _WIRE_PRESETS[_pick]
        _hn_rerun()
    return wn, wown


def _view_3d(harness, keepouts, res, tab3d):
    """The harness on the car in 3D (mm)."""
    import streamlit as st

    # ------------------------------ 3-D view ------------------------------ #
    with tab3d:
        if not harness.wires and not harness.connectors:
            st.caption("The 3-D view appears once something is routed.")
        elif not st.toggle("Show the 3-D loom", value=False, key="hn3d_show",
                           help="Drawn on request. Tabs render every body on each run, so an always-on 3-D view "
                                "landed in every Electronics (PCB) feature report as an untitled chart that cannot "
                                "be exported to PDF, whether or not anyone looked at it."):
            st.caption("Switch on to draw the loom in car coordinates: every conductor, connector, keep-out and "
                       "violation marker.")
        else:
            oc = st.columns([1.6, 1, 1, 1, 1])
            color_by = oc[0].radio("Colour by", ["status", "subsystem"],
                                   horizontal=True, key="hn3d_color",
                                   label_visibility="collapsed")
            show_ko = oc[1].toggle("Keep-outs", value=True, key="hn3d_ko")
            show_pts = oc[2].toggle("Route points", value=True, key="hn3d_pts")
            show_lab = oc[3].toggle("Labels", value=True, key="hn3d_lab")
            show_sag = oc[4].toggle(
                "Sagged shape", value=False, key="hn3d_sag",
                help=f"Dashed: how far each unsupported stretch droops at "
                     f"{harness.vib_g:g} g (upper stiffness bound). Squares "
                     f"mark the clamps holding the wire.")
            sel_wire = st.session_state.get("hn_wire_sel")
            fig = _harness_fig3d(
                harness, res, keepouts, color_by=color_by,
                selected=(sel_wire if sel_wire in harness.wires else None),
                show_keepouts=show_ko, show_vertices=show_pts,
                show_labels=show_lab, show_sag=show_sag)
            st.plotly_chart(fig, width="stretch", key="hn3d_plot",
                            config=dict(displaylogo=False))
            st.caption("✕ = bend tighter than the wire can take · ◇ = closest "
                       "approach / penetration of a keep-out · dotted ○ = route "
                       "endpoint floating off its connector · ▢ = clamp/tie "
                       "support · dashed line = drooped shape under vibration. "
                       "The wire being edited is drawn heavier.")


def _connector_editor(app, _SUBS, harness, store):
    """Add, move or remove a connector (mm)."""
    import streamlit as st
    from suspension.harness import Connector
    save_store, unum = app.save_store, app.unum

    st.markdown("**Connectors** *(end-points / branch nodes)*")
    conn_sel = st.selectbox(
        "Connector", ["➕ New connector"] + list(harness.connectors),
        key="hn_conn_sel")
    if st.session_state.get("_hn_conn_loaded") != conn_sel:
        st.session_state["_hn_conn_loaded"] = conn_sel
        c0 = harness.connectors.get(conn_sel)
        st.session_state["cn_name"] = c0.name if c0 else "ECU"
        st.session_state["cn_own"] = (
            c0.owner_subsystem if c0 and c0.owner_subsystem in _SUBS
            else "electrics")
        st.session_state["cn_x"] = float(c0.xyz_mm[0]) if c0 else 0.0
        st.session_state["cn_y"] = float(c0.xyz_mm[1]) if c0 else 0.0
        st.session_state["cn_z"] = float(c0.xyz_mm[2]) if c0 else 0.0
        st.session_state["cn_cav"] = int(c0.cavities) if c0 else 12
        st.session_state["cn_sr"] = float(c0.strain_relief_mm) if c0 else 25.0
        st.session_state["cn_mass"] = float(c0.mass_g or 0.0) if c0 else 0.0
        st.session_state["cn_pn"] = c0.part_number if c0 else "DTM-12"
        st.session_state["cn_est"] = bool(c0.is_estimate) if c0 else False
    cn = st.text_input("Name", key="cn_name")
    cown = st.selectbox("Owned by", _SUBS, key="cn_own")
    cg = st.columns(3)
    cx = unum(cg[0], "x (mm)", -5000.0, 5000.0, None, 'mm', key="cn_x", help="Toward the back of the car.")
    cy = unum(cg[1], "y (mm)", -5000.0, 5000.0, None, 'mm', key="cn_y", help="To the driver's right.")
    cz = unum(cg[2], "z (mm)", -5000.0, 5000.0, None, 'mm', key="cn_z", help="Up from the ground/reference.")
    cg2 = st.columns(3)
    ccav = cg2[0].number_input("Cavities", 1, 200, key="cn_cav",
                               help="How many pin slots the plug has "
                                    "(counts crimp contacts in the "
                                    "BOM).")
    csr = unum(cg2[1], "Strain relief (mm)", 0.0, 200.0, None, 'mm', key="cn_sr", help="Wire must leave this plug "
                                   "STRAIGHT for this long before "
                                   "its first bend, or it fatigues "
                                   "at the crimp. 25 mm is typical.")
    cmass = cg2[2].number_input("Mass (g, 0=unknown)", 0.0, 2000.0,
                                key="cn_mass")
    cpn = st.text_input("Part number", key="cn_pn")
    cest = st.checkbox("Estimated", key="cn_est")
    fb_cols = st.columns(2)
    do_save_c = fb_cols[0].button("💾 Save connector", key="cn_save",
                                  type="primary")
    do_del_c = fb_cols[1].button(
        "✕ Delete", key="cn_delete",
        disabled=conn_sel not in harness.connectors)
    if do_save_c and cn.strip():
        store.set_connector(Connector(
            name=cn.strip(), owner_subsystem=cown, xyz_mm=(cx, cy, cz),
            cavities=int(ccav), part_number=cpn, strain_relief_mm=csr,
            mass_g=(None if cmass == 0.0 else cmass), is_estimate=cest))
        save_store(store)
        st.session_state["_hn_conn_loaded"] = None
        _hn_rerun()
    if do_del_c and conn_sel in harness.connectors:
        store.remove_connector(conn_sel)
        save_store(store)
        st.session_state["_hn_conn_loaded"] = None
        st.session_state["_hn_conn_reset"] = True
        _hn_rerun()


def _drawing_and_lists(app, bom, harness, md, res, tab_fb, tab_mfg):
    """The build drawing, cut list and parts list (mm, g)."""
    import pandas as pd
    import streamlit as st
    from suspension import units as units_mod
    uval = app.uval

    # ---------- manufacturing artefacts: cut list + BOM + mass ------------- #
    with tab_mfg:
      if not harness.wires:
        st.caption("Route at least one wire to roll up the cut list, BOM and "
                   "mass.")
      else:
        mc = st.columns([3, 2])
        with mc[0]:
            st.markdown("**Cut list (to the millimetre)**")
            if res.cut_list:
                df = pd.DataFrame(res.cut_list)[
                    ["wire", "net", "gauge_awg", "from_conn", "to_conn",
                     "routed_mm", "bend_allowance_mm", "service_loop_mm",
                     "strip_both_ends_mm", "cut_length_mm"]]
                st.dataframe(df, hide_index=True, width="stretch")
                st.download_button(
                    "⬇ Cut list (CSV)", df.to_csv(index=False),
                    "harness_cut_list.csv", "text/csv", key="hn_dl_cut")
            st.markdown("**Bill of materials (automated)**")
            if bom.get("wire"):
                st.caption("Wire by gauge")
                _wdf = pd.DataFrame(bom["wire"])
                st.dataframe(_wdf, hide_index=True, width="stretch")
            if bom.get("connectors"):
                st.caption("Connectors")
                _cdf = pd.DataFrame(bom["connectors"])
                st.dataframe(_cdf, hide_index=True, width="stretch")
            if bom.get("wire") or bom.get("connectors"):
                _bom_csv = ""
                if bom.get("wire"):
                    _bom_csv += "# wire by gauge\n" + \
                        pd.DataFrame(bom["wire"]).to_csv(index=False)
                if bom.get("connectors"):
                    _bom_csv += "# connectors\n" + \
                        pd.DataFrame(bom["connectors"]).to_csv(index=False)
                st.download_button("⬇ BOM (CSV)", _bom_csv, "harness_bom.csv",
                                   "text/csv", key="hn_dl_bom")
            st.markdown(
                f'<p class="hint">Totals: '
                f'<b>{uval(bom.get("total_wire_m", 0), "m", fmt="{:.2f}")}</b> '
                f'wire · <b>{uval(bom.get("total_copper_g", 0), "g_mass")}</b> '
                f'copper · <b>{bom.get("contacts_total", 0)}</b> crimp '
                f'contacts.</p>', unsafe_allow_html=True)
        with mc[1]:
            st.markdown("**Copper mass & distribution**")
            st.markdown(
                f'<div style="border-left:3px solid var(--line);'
                f'padding:6px 12px;margin:3px 0;">'
                f'<span style="font-size:.95rem">'
                f'<b>{uval(md.get("total_copper_g", 0), "g_mass", fmt="{:.1f}")}</b> '
                f'copper · '
                f'<b>{uval(md.get("total_harness_g", 0), "g_mass", fmt="{:.1f}")}</b> '
                f'total harness</span><br>'
                f'<span style="font-size:.85rem;color:#8d99a6">harness CG: '
                f'{tuple(round(units_mod.from_metric(float(v), "mm"), 1) for v in md.get("harness_cg_mm")) if md.get("harness_cg_mm") is not None else md.get("harness_cg_mm")} '
                f'{units_mod.label("mm")} (x rearward, y right, z up)</span></div>',
                unsafe_allow_html=True)
            if md.get("connectors_without_declared_mass"):
                st.caption("Excluded from CG (mass not declared): " +
                           ", ".join(md["connectors_without_declared_mass"]))
            if md.get("per_wire"):
                _pw_df = pd.DataFrame(md["per_wire"])[
                    ["wire", "gauge_awg", "copper_g", "total_g"]].copy()
                _mass_u = units_mod.label("g_mass")
                for _c in ("copper_g", "total_g"):
                    _pw_df[_c] = _pw_df[_c].map(
                        lambda v: units_mod.from_metric(float(v), "g_mass"))
                _pw_df = _pw_df.rename(columns={
                    "copper_g": f"copper ({_mass_u})",
                    "total_g": f"total ({_mass_u})"})
                st.dataframe(_pw_df, hide_index=True, width="stretch")
            st.caption("Sag of unsupported runs under vibration is solved in "
                       "the **🪢 Flex & sag** tab — bounded, per span, with "
                       "the drooped shape re-checked against the keep-outs.")

    # --------------------------- the 1:1 formboard ------------------------- #
    with tab_fb:
        fb = res.formboard
        if fb and fb.branches:
            st.markdown(
                f'<p class="hint">The harness unfolded to a length-true 2-D '
                f'nail-board: every connector appears once, every branch '
                f'segment is the exact length of its 3-D run, corners that '
                f'bend tighter than the conductor allows are ringed at their '
                f'nail position, and dashed links mark a second branch '
                f'terminating at an already-placed plug. Board extent '
                f'~{units_mod.from_metric(fb.extent_mm[0], "mm"):.0f} × '
                f'{units_mod.from_metric(fb.extent_mm[1], "mm"):.0f} '
                f'{units_mod.label("mm")}.</p>', unsafe_allow_html=True)
            st.markdown(_formboard_svg(fb), unsafe_allow_html=True)
            st.download_button(
                "⬇ 1:1 SVG — prints true scale for the bench",
                _formboard_svg(fb, true_scale=True),
                "harness_formboard_1to1.svg", "image/svg+xml",
                key="hn_dl_fb")
        else:
            st.caption("Route at least one wire with ≥2 points to generate "
                       "the formboard.")


def _store_and_check(app, _MP_EMOJI):
    """Load the harness from the project and check it (mm, A). Returns the harness, its results and the parts list."""
    import streamlit as st
    from suspension import electronics as electronics_mod, interfaces as interfaces_mod
    get_store, save_store, unum, uval = app.get_store, app.save_store, app.unum, app.uval

    st.markdown("### 🧵 Harness — the physical loom in 3-D car space")
    st.markdown(
        '<p class="hint">The board above is the copper <i>on the PCB</i>; this '
        'is the copper <i>between the boxes</i>. Route each conductor through '
        'the <b>same car coordinates</b> the mount-points and keep-outs live '
        'in, watch it live in 3-D, and read off — before a single wire is cut '
        '— the exact cut length, the 1:1 printable formboard, the automated '
        'BOM, and the copper mass and where it sits. It measures the route you '
        'declare — <b>and</b> flex-solves it: every unsupported stretch '
        'between clamp points is sagged under its own weight and the declared '
        'vibration level (honest low–high stiffness bounds, stranding '
        'assumption stated), its resonant frequency is screened against the '
        'excitation band, and the <i>drooped</i> shape is re-checked against '
        'the same keep-outs the taut route cleared.</p>',
        unsafe_allow_html=True)

    with st.expander("🙋 New here? How this works in 3 steps (no engineering "
                     "background needed)", expanded=False):
        st.markdown(
            "**1 — Place the boxes.**  A *connector* is just \"a plug on a "
            "box\" — the ECU, a sensor, the dash. Give it a name and where it "
            "sits in the car (x = toward the back, y = to the right, z = up, "
            "all in millimetres — measure from the front axle if unsure). "
            "Don't know a number? Guess and tick *Estimated*; every result "
            "will honestly say it came from a guess.\n\n"
            "**2 — Draw the wires.**  Pick which plug a wire starts and ends "
            "at, pick a *wire type preset* (thick power wire, thin sensor "
            "wire…), and press **✨ Auto-route** — the app lays a clean "
            "straight route for you. Drag the numbers in the little table to "
            "steer it around things. Tick **clamp** on a point wherever a "
            "cable tie or clip will hold the wire to the car.\n\n"
            "**3 — Read the answers.**  The coloured banner tells you if "
            "you're ready to cut wire. **Pre-cut check** lists anything wrong "
            "in plain sentences. **Flex & sag** shows how far each "
            "unsupported stretch will droop and shake — with a one-click "
            "*add a support* fix. **Manufacturing** gives cut lengths, the "
            "shopping list (BOM) and the weight; **Formboard** prints a 1:1 "
            "template to build the loom on. Nothing here needs re-typing — "
            "it's all derived from the route you drew.")

    store = get_store()
    harness = store._ensure_harness()
    # The loom inherits the car's ambient and, where a wire continues a board
    # net, the very current that net's copper was sized for — so the two halves
    # of one circuit can't be checked against two different numbers.
    _hn_led = interfaces_mod.IntegrationLedger.from_dict(st.session_state.ledger)
    _hn_board = getattr(store, "board", None)
    _hn_nets = {}
    if _hn_board is not None and getattr(_hn_board, "traces", None):
        _hn_scn = {}
        for _tn in _hn_board.traces:
            _picks = st.session_state.get(f"pcb_scn_{_tn}") or []
            if _picks:
                _hn_scn[_tn] = list(_picks)
        if _hn_scn:
            _hn_nets = electronics_mod.net_currents(_hn_board, _hn_led, _hn_scn)
    res, keepouts = _harness_check_cached(store, ledger=_hn_led,
                                          net_currents=_hn_nets)

    # ---- always-visible status strip ---- #
    n_fail = sum(1 for f in res.findings if f.severity.value == "fail")
    n_warn = sum(1 for f in res.findings if f.severity.value == "warning")
    bom = res.bom or {}
    md = res.mass or {}
    worst_cls = "bad" if n_fail else ("warn" if n_warn else "good")
    worst_txt = "FAIL" if n_fail else ("WARN" if n_warn else "OK")
    plain_txt = (f"🔴 {n_fail} blocker{'s' if n_fail != 1 else ''} to fix "
                 f"before cutting wire" if n_fail else
                 (f"🟡 cuttable, but {n_warn} thing{'s' if n_warn != 1 else ''} "
                  f"worth fixing" if n_warn else
                  ("✅ ready to cut wire" if harness.wires else "")))
    chip_row = st.columns([5, 1])
    chip_row[0].markdown(
        f'<div style="display:flex;gap:14px;flex-wrap:wrap;align-items:center;'
        f'margin:2px 0 6px 0;">'
        f'<span class="tag {worst_cls}">{worst_txt}</span>'
        f'<span style="font-size:.85rem;color:#e8edf2">{plain_txt}</span>'
        f'<span style="font-size:.85rem;color:#8d99a6">{n_fail} fail · '
        f'{n_warn} warn</span>'
        f'<span style="font-size:.85rem;color:#8d99a6">'
        f'{len(harness.wires)} wires · {len(harness.connectors)} connectors'
        f'</span>'
        f'<span style="font-size:.85rem;color:#8d99a6">'
        f'<b>{uval(bom.get("total_wire_m", 0), "m", fmt="{:.2f}")}</b> wire · '
        f'<b>{uval(md.get("total_copper_g", 0), "g_mass", fmt="{:.0f}")}</b> '
        f'copper</span></div>', unsafe_allow_html=True)
    with chip_row[1].popover("⚙ limits"):
        _amb0 = float(harness.ambient_c)
        _cw0 = float(harness.clearance_warn_mm)
        _cf0 = float(harness.clearance_fail_mm)
        _v0 = (float(harness.vib_g), float(harness.excitation_lo_hz),
               float(harness.excitation_hi_hz), float(harness.max_span_mm),
               float(harness.max_sag_mm))
        harness.ambient_c = unum(st, "Ambient (°C)", -20.0, 150.0, _amb0, '°C', key="hn_amb")
        harness.clearance_warn_mm = unum(st, "Clearance WARN (mm)", 0.0, 100.0, _cw0, 'mm', key="hn_cw")
        harness.clearance_fail_mm = unum(st, "Clearance FAIL (mm)", 0.0, 50.0, _cf0, 'mm', key="hn_cf")
        st.markdown("**Vibration / flex screen**")
        harness.vib_g = st.number_input(
            "Vibration level (g)", 0.5, 30.0, value=_v0[0], step=0.5,
            key="hn_vg", help="How hard the car shakes the loom, as a "
            "multiple of gravity. 3 g is a sane chassis-mounted default; "
            "engine-mounted runs see 10 g+.")
        _b = st.columns(2)
        harness.excitation_lo_hz = _b[0].number_input(
            "Shake band from (Hz)", 1.0, 2000.0, value=_v0[1], key="hn_bl",
            help="The frequency range the car actually excites (road input + "
            "engine orders). A span whose natural frequency lands inside it "
            "can resonate.")
        harness.excitation_hi_hz = _b[1].number_input(
            "to (Hz)", 5.0, 5000.0, value=_v0[2], key="hn_bh")
        harness.max_span_mm = unum(st, "Max unsupported span (mm)", 50.0, 2000.0, _v0[3], 'mm', key="hn_ms", help="Longest run allowed between two supports "
            "(cable ties / clips). 300 mm is common loom practice.")
        harness.max_sag_mm = unum(st, "Max allowed sag (mm)", 1.0, 200.0, _v0[4], 'mm', key="hn_sag", help="How far a span may droop at the vibration level before "
            "it's flagged.")
        if (harness.ambient_c, harness.clearance_warn_mm,
                harness.clearance_fail_mm) != (_amb0, _cw0, _cf0) or \
                (harness.vib_g, harness.excitation_lo_hz,
                 harness.excitation_hi_hz, harness.max_span_mm,
                 harness.max_sag_mm) != _v0:
            save_store(store)
            _hn_rerun()

    if not harness.wires and not harness.connectors:
        qc = st.columns([3, 2])
        qc[0].info("Nothing routed yet. Add connectors and wires in the "
                   "**Edit loom** tab — or drop in the example loom to see "
                   "the whole workflow at once.")
        if qc[1].button("🚀 Seed an example loom", key="hn_seed"):
            _hn_seed_demo(store)
            save_store(store)
            _hn_rerun()

    if keepouts:
        st.caption(f"Routing against {len(keepouts)} keep-out volume(s) from "
                   f"the geometry ledger: " +
                   ", ".join(f"{_MP_EMOJI.get(getattr(k, 'owner_subsystem', '?'), '')}"
                             f"{k.name}" for k in keepouts))
    else:
        st.caption("No keep-out volumes declared yet — add them in the "
                   "geometry / mount-point tab to clearance-check the loom "
                   "against reserved space.")
    return bom, harness, keepouts, md, res, store
