# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/accumulator.py — the Accumulator tab: size the pack and check its mounts
# ============================================================================
"""The Accumulator tab: cells in series and parallel, mass, energy and the bolts that hold the pack. The math is in
suspension/bolted_joint.py and suspension/module_crush.py."""
from __future__ import annotations


def render(app):
    """Draw the tab. Voltage in V, energy in kWh, mass in kg, loads in N, sizes in mm."""
    import streamlit as st
    from suspension import rulebook as _rulebook
    _subsystem_cad_import = app.subsystem_cad_import
    metric = app.metric
    publish_export_geometry = app.publish_export_geometry
    publish_ledger = app.publish_ledger
    record_activity = app.record_activity
    render_process_library = app.render_process_library
    umetric = app.umetric
    unum = app.unum
    uval = app.uval

    try:
      render_process_library("electrics", key_prefix="accum_pl")
    except Exception:
      pass

    try:
      _subsystem_cad_import("electrics", key_prefix="accum")
      st.markdown(
          '<p class="hint" style="margin:0 0 6px;">Build the <b>HV accumulator</b> from the '
          'cell up and clear the rules in one place. Pick a cell, choose how many in '
          '<b>series</b> (sets voltage) and <b>parallel</b> (sets capacity & shares current), '
          'and KinematiK sizes the pack and checks the hard FSAE-EV limits: tractive system '
          '< 600 V, ≤ 80 kW, and every isolatable segment < 120 V and < 6 MJ. '
          '<span style="opacity:0.5;">(build: pack-v2)</span></p>',
          unsafe_allow_html=True)

      _n_segments, _pack_mass, ac = _pack_sizing(app)
      ac[1].caption("Per-cell transient thermal — which cell cooks first and where to put "
                    "the fan — runs from this layout via KinematiK's pack-thermal model "
                    "(see the pack_thermal module / demo_pack_thermal).")

      # ---- ACCUMULATOR MOUNT BOLTS ------------------------------------------- #
      #  The Discord thread flagged that the acc mounts hit the SAME bolt-torque
      #  wall the brakes pedal did ("an issue that acc mounts are facing"). The
      #  accumulator is heavy and the rules demand its mounts survive big decel
      #  loads, so the same VDI 2230 check belongs here — same tool, same honesty.
      with st.expander("🔩 Accumulator mount-bolt torque & FoS "
                       "(the bolt-preload check, same as Brakes)"):
          try:
              _acc_mass = float(st.session_state.get("accum_pack_mass_est",
                                                     _pack_mass if "_pack_mass" in
                                                     dir() else 8.0))
          except Exception:
              _acc_mass = 8.0
          # Formula SAE, F.10.5: 40 g on a quarter of the pack at each corner, or 15 kN on each attachment.
          # Formula Student, EV 5.5.8: 40 g on the whole pack, shared by its attachments.
          from suspension import module_crush as _mcr
          _mc4 = st.columns(4)
          _acc_kg = unum(_mc4[0], "Whole pack with container (kg)", 1.0, 200.0, round(_acc_mass * 1.4, 1), "kg", step=0.5,
                         key="accum_pack_total", help="Starts at the cells plus 40 % for the housing. Use your own number.")
          if _rulebook.current().key == "fsae":
              _acc_corner = _mc4[1].radio("How the pack is attached", ["At the corners", "Load based"],
                                          key="accum_mount_method",
                                          help="At the corners: at least eight, within 50 mm of the corners of the modules. "
                                               "Load based: fewer or more by weight, but each carries 15 kN.") == "At the corners"
              _acc_nmin, _acc_load = _mcr.pack_attachment(_acc_kg, _acc_corner)
              _acc_any = "in any direction"
          else:
              _acc_n = int(_mc4[1].number_input("Number of attachments", _mcr.FS_ATTACHMENTS, 40, 4, 1, key="accum_mount_n",
                                                help="At least two. The load is shared evenly here; a mount closer to the "
                                                     "center of mass takes more."))
              _acc_nmin, _acc_load = _mcr.pack_attachment(_acc_kg, False, _acc_n)
              _acc_any = "lengthwise and sideways, and half of it up and down"
          _acc_nbolt = _mc4[2].number_input("Bolts per attachment", 1, 6, 1, 1, key="accum_bolt_per",
                                            help="Bolts closer together than 50 mm count as one attachment.")
          _mc4[3].markdown(metric(f"{_acc_nmin} attachments or more, each", f"{round(_acc_load)}", "N"),
                           unsafe_allow_html=True)
          st.markdown(f'<p class="hint">{_rulebook.current().ref("pack")}: every attachment, with its bracket, insert and '
                      f'bolt, must withstand this load {_acc_any}. The bolt check below looks at tension only.</p>',
                      unsafe_allow_html=True)
          _acc_extN = _acc_load / _acc_nbolt
          _render_mount_bolt_check(app,
              f"accum_bolt_{round(_acc_extN)}", default_ext_n=float(round(_acc_extN, 0)),
              default_base="Aluminium 6061", ledger_subsys="electrics",
              context_label=f"one attachment of the {_acc_kg:.0f} kg battery pack "
                            f"({round(_acc_extN)} N per bolt)")

      # ---- MODULE STRUCTURE AT 40 g (F.10.3) ------------------------------- #
      from ui import module_crush as _mcrush
      _mcrush.render(cells_kg_per_module=float(_pack_mass) / max(int(_n_segments), 1))
    except Exception as _eac:
      st.error(f"Could not build the accumulator workspace: {_eac}")


def _pack_sizing(app):
    """Pick the cell and the layout, and show the pack: voltage in V, energy in kWh, mass in kg."""
    import streamlit as st
    from suspension import rulebook as _rulebook
    publish_export_geometry = app.publish_export_geometry
    publish_ledger = app.publish_ledger
    record_activity = app.record_activity
    umetric = app.umetric
    unum = app.unum
    uval = app.uval

    # ---- cell chooser: presets + custom -------------------------------- #
    # Representative datasheet-scale numbers for cells FSAE-EV teams actually use.
    # (nominal V, capacity Ah, mass g, internal R mΩ, max continuous discharge A)
    _CELLS = {
        "Molicel P28A (21700)": (3.6, 2.8, 70.0, 14.0, 35.0),
        "Molicel P42A (21700)": (3.6, 4.2, 70.0, 10.0, 45.0),
        "Samsung 40T (21700)":  (3.6, 4.0, 70.0, 12.0, 35.0),
        "Sony/Murata VTC6 (18650)": (3.6, 3.0, 47.0, 13.0, 30.0),
        "LG HG2 (18650)":       (3.6, 3.0, 48.0, 20.0, 20.0),
        "Custom…": None,
    }
    cc = st.columns(4)
    _cell_name = cc[0].selectbox("Cell", list(_CELLS.keys()),
                                 help="Representative datasheet-scale specs; set Custom to type your own.")
    _spec = _CELLS[_cell_name]
    if _spec is None:
        _cv = cc[1].number_input("Cell nominal V", 2.5, 4.2, value=3.6, step=0.1)
        _cah = cc[2].number_input("Cell capacity (Ah)", 1.0, 8.0, value=4.0, step=0.1)
        _cg = cc[3].number_input("Cell mass (g)", 20.0, 120.0, value=70.0, step=1.0)
        cc2 = st.columns(4)
        _cr = cc2[0].number_input("Internal R (mΩ)", 5.0, 60.0, value=12.0, step=1.0)
        _cmax_a = cc2[1].number_input("Max cont. discharge (A)", 5.0, 60.0, value=35.0, step=1.0)
    else:
        _cv, _cah, _cg, _cr, _cmax_a = _spec
        cc[1].metric("Nominal", f"{_cv:.1f} V")
        cc[2].metric("Capacity", f"{_cah:.1f} Ah")
        cc[3].metric("Max cont.", f"{_cmax_a:.0f} A/cell")

    # ---- topology ------------------------------------------------------- #
    tc = st.columns(4)
    _series = tc[0].number_input("Series (sets voltage)", 1, 200, value=140, step=1,
                                 key="accum_series",
                                 help="Cells in series. Pack nominal V = series × cell V.")
    _parallel = tc[1].number_input("Parallel (sets capacity)", 1, 20, value=5, step=1,
                                   key="accum_parallel",
                                   help="Cells in parallel per series group. Pack Ah = parallel × cell Ah; "
                                        "per-cell current = pack current / parallel.")
    _power_cap_kw = unum(tc[2], "Power cap (kW)", 20, 80, 80, "kW", step=5.0,
                         key="accum_power_cap",
                         help="FSAE caps tractive power at 80 kW; the pack must deliver it.")
    _auto_peak = tc[3].checkbox("Auto peak current", value=True, key="accum_auto_peak",
                                help="Derive peak pack current from the power cap at pack "
                                     "voltage. Uncheck to type it in.")

    # ---- derived pack numbers ------------------------------------------ #
    _pack_v = _series * _cv
    _pack_ah = _parallel * _cah
    _pack_wh = _pack_v * _pack_ah
    _pack_kwh = _pack_wh / 1000.0
    _n_cells = int(_series * _parallel)
    _pack_mass = _n_cells * (_cg / 1000.0)
    if _auto_peak:
        _peak_pack_a = (_power_cap_kw * 1000.0) / max(_pack_v, 1.0)
    else:
        _derived = (_power_cap_kw * 1000.0) / max(_pack_v, 1.0)
        _peak_pack_a = st.number_input(
            "Peak pack current (A)", 50.0, 600.0,
            value=float(min(600.0, max(50.0, _derived))), step=10.0,
            key="accum_peak_a_v2",
            help="Peak current the pack must deliver.")
    _per_cell_a = _peak_pack_a / max(_parallel, 1)
    _c_rate = _per_cell_a / max(_cah, 1e-6)
    _max_power_kw = (_pack_v * _peak_pack_a) / 1000.0
    # I²R heat in the pack at peak (all cells): per-cell I²·R × n_cells
    _pack_heat_w = _n_cells * (_per_cell_a ** 2) * (_cr / 1000.0)

    m = st.columns(5)
    m[0].metric("Pack voltage", f"{_pack_v:.0f} V")
    m[1].metric("Pack energy", f"{_pack_kwh:.2f} kWh")
    m[2].metric("Pack capacity", f"{_pack_ah:.1f} Ah")
    m[3].metric("Cell count", f"{_n_cells}", f"{_series}s{_parallel}p")
    umetric(m[4], "Pack mass", _pack_mass, "kg", fmt="{:.1f}",
            help="Cells only — add ~30–50% for housing, BMS, bus bars, cooling.")

    try:
        record_activity(
            "electrics", "calculation",
            f"Accumulator: {_series}s{_parallel}p, {_pack_v:.0f} V, "
            f"{_pack_kwh:.2f} kWh, {_pack_ah:.1f} Ah, {_n_cells} cells, "
            f"{_pack_mass:.1f} kg (cells), C-rate {_c_rate:.1f}")
    except Exception:
        pass

    # Publish the REAL segment-box section for the DXF exporter. Segment = one
    # isolatable < 120 V block; cells laid out as a series×parallel grid on an
    # 18650 footprint (18 mm pitch) with a housing wall. This is the container
    # cross-section a member extrudes to segment length, then meshes.
    try:
        _seg_series = max(1, int(140.0 / max(_cv, 1e-6)))     # cells to stay <120 V
        _seg_series = min(_seg_series, _series)
        _cell_pitch = 20.0    # mm, 18650 ⌀18 + 2 mm holder web
        _wall = 8.0
        _cols_grid = _seg_series
        _rows_grid = _parallel
        _seg_w = _cols_grid * _cell_pitch + 2 * _wall
        _seg_h = _rows_grid * _cell_pitch + 2 * _wall
        publish_export_geometry("electrics", {
            "seg_w_mm": round(_seg_w, 1), "seg_h_mm": round(_seg_h, 1),
            "wall_mm": _wall, "n_cells": _n_cells,
            "config": f"{_series}s{_parallel}p "
                      f"(segment {_seg_series}s{_parallel}p)",
            "source": f"accumulator {_series}s{_parallel}p",
        })
    except Exception:
        pass

    m2 = st.columns(4)
    m2[0].metric("Per-cell current", f"{_per_cell_a:.0f} A",
                 help="Pack current shared across the parallel cells — this drives I²R heat.")
    m2[1].metric("Cell C-rate", f"{_c_rate:.1f} C",
                 delta=("within cell limit" if _per_cell_a <= _cmax_a else "OVER cell limit"),
                 delta_color=("normal" if _per_cell_a <= _cmax_a else "inverse"))
    umetric(m2[2], "Deliverable power", _max_power_kw, "kW")
    umetric(m2[3], "Pack I²R heat @ peak", _pack_heat_w / 1000, "kW", fmt="{:.1f}",
                 help="Resistive heat the whole pack makes at peak current — the cooling load.")

    # ---- FSAE-EV rules checks ------------------------------------------ #
    st.markdown('<p class="hint" style="margin:10px 0 2px;"><b>FSAE-EV rules check</b> '
                '(EV1 / EV3.3.3):</p>', unsafe_allow_html=True)
    _checks = []
    # 600 V system limit (use max charge voltage ~4.2 V/cell as worst case)
    _pack_v_max = _series * 4.2
    _checks.append((
        _pack_v_max < 600.0,
        f"System voltage < 600 V — pack tops out at {_pack_v_max:.0f} V "
        f"(at 4.2 V/cell full charge).",
        f"Pack reaches {_pack_v_max:.0f} V at full charge, over the 600 V limit. "
        f"Reduce series count below {int(600/4.2)}."))
    # 80 kW power
    _checks.append((
        _max_power_kw <= 80.0 + 1e-6,
        f"Tractive power ≤ 80 kW — deliverable {uval(_max_power_kw, 'kW')} at peak current.",
        f"Deliverable power {uval(_max_power_kw, 'kW')} exceeds the 80 kW cap; "
        f"the BMS/inverter must limit current."))
    if _rulebook.current().max_current_a and _pack_v_max > 0:
        _i_lim = _rulebook.current().max_current_a
        _i_pack = _peak_pack_a
        _checks.append((
            _i_pack <= _i_lim + 1e-6,
            f"Pack current {round(_i_pack)} A ≤ {_i_lim:g} A ({_rulebook.current().cite['current']}).",
            f"Pack current {round(_i_pack)} A exceeds the {_i_lim:g} A limit ({_rulebook.current().cite['current']}): "
            f"raise the voltage or limit the current."))
    # cell current within rating
    _checks.append((
        _per_cell_a <= _cmax_a + 1e-6,
        f"Per-cell current {_per_cell_a:.0f} A ≤ cell rating {_cmax_a:.0f} A.",
        f"Per-cell current {_per_cell_a:.0f} A exceeds the cell's {_cmax_a:.0f} A "
        f"rating — add parallel cells (more p) to share the load."))
    # segmentation: each segment < 120 V and < 6 MJ
    # smallest number of segments that satisfies both limits
    import math as _math
    _seg_by_v = _math.ceil(_pack_v_max / 120.0)
    _seg_energy_mj = (_pack_wh * 3600.0 / 1e6)
    _seg_by_e = _math.ceil(_seg_energy_mj / 6.0)
    _n_segments = max(_seg_by_v, _seg_by_e, 1)
    _seg_v = _pack_v_max / _n_segments
    _seg_mj = _seg_energy_mj / _n_segments
    _checks.append((
        _seg_v < 120.0 and _seg_mj < 6.0,
        f"Segments: split into {_n_segments} → {_seg_v:.0f} V & {_seg_mj:.2f} MJ each "
        f"(both under the 120 V / 6 MJ segment limits).",
        f"Need at least {_n_segments} isolatable segments to stay under 120 V & 6 MJ each."))

    _all_ok = all(ok for ok, _, _ in _checks)
    for ok, ok_msg, bad_msg in _checks:
        if ok:
            st.success("✓ " + ok_msg)
        else:
            st.error("✗ " + bad_msg)
    if _all_ok:
        st.markdown(
            f'<p class="hint">This pack is rules-legal as configured: <b>{_series}s{_parallel}p</b>, '
            f'<b>{_pack_v:.0f} V</b> nominal, <b>{_pack_kwh:.2f} kWh</b>, <b>{uval(_pack_mass, "kg")}</b> '
            f'of cells, in <b>{_n_segments} segments</b>. Build the accumulator container around this '
            f'and the structural/SES work follows.</p>', unsafe_allow_html=True)

    # ---- pack grid visual, coloured by segment ------------------------- #
    st.markdown('<p class="hint" style="margin:10px 0 2px;"><b>Pack layout</b> — '
                f'{_n_cells} cells in {_n_segments} segments:</p>', unsafe_allow_html=True)
    return _pack_layout_plot(app, _n_segments, _pack_heat_w, _pack_mass, _pack_v, _parallel, _series)


def _pack_layout_plot(app, _n_segments, _pack_heat_w, _pack_mass, _pack_v, _parallel, _series):
    """Draw the cells from above, one color per segment (positions in mm)."""
    import math as _math
    import plotly.graph_objects as go
    import streamlit as st
    from suspension import interfaces as interfaces_mod, units as units_mod
    publish_ledger, uval = app.publish_ledger, app.uval

    # lay series groups left→right, parallel stacked vertically; colour by segment
    _groups_per_seg = max(1, _math.ceil(_series / _n_segments))
    gx, gy, gc, gt = [], [], [], []
    _seg_palette = ["#37e0d0", "#ffb02e", "#ff5a52", "#9b8cff", "#5ad17a",
                    "#ff9f43", "#6cc4ff", "#e06cff", "#c2410c", "#33d6a6"]
    for s in range(int(_series)):
        seg_idx = s // _groups_per_seg
        for p in range(int(_parallel)):
            gx.append(s)
            gy.append(p)
            gc.append(_seg_palette[seg_idx % len(_seg_palette)])
            gt.append(f"series {s+1}, parallel {p+1} · segment {seg_idx+1}")
    fgrid = go.Figure(go.Scatter(
        x=gx, y=gy, mode="markers",
        marker=dict(size=max(4, min(13, 700 // max(_series, 1))),
                    color=gc, line=dict(width=0)),
        text=gt, hoverinfo="text"))
    fgrid.update_layout(
        title=f"{_series}s × {_parallel}p — colour = isolatable segment (<120 V, <6 MJ each)",
        xaxis_title="series position (→ voltage)", yaxis_title="parallel",
        height=260, paper_bgcolor="rgba(0,0,0,0)", plot_bgcolor="rgba(0,0,0,0)",
        font=dict(color="#cdd6df", size=10), margin=dict(l=0, r=0, t=36, b=0),
        showlegend=False)
    fgrid.update_yaxes(dtick=1)
    st.plotly_chart(fgrid, width='stretch', key="accum_grid")

    # ---- actions: write to ledger / thermal --------------------------- #
    ac = st.columns(2)
    if ac[0].button("Declare this pack in the INTEGRATION ledger",
                    key="accum_declare",
                    help="Writes pack voltage and mass into the electrics interface and "
                         "the accumulator system voltage, so the heatmap, mass roll-up "
                         "and electrical checks all use it."):
        try:
            _led_ac = interfaces_mod.IntegrationLedger.from_dict(st.session_state.ledger)
            _it = _led_ac.get("electrics") or interfaces_mod.SubsystemInterface(name="electrics")
            _it.mass_kg = round(float(_pack_mass) * 1.4, 1)  # +40% for housing/BMS/bus bars
            _it.voltage_v = float(_pack_v)
            _it.heat_reject_w = round(float(_pack_heat_w), 0)
            _led_ac.set(_it)
            _led_ac.accumulator_voltage_v = float(_pack_v)
            publish_ledger(_led_ac.as_dict())
            st.success(f"Declared: {_pack_v:.0f} V, "
                       f"{units_mod.from_metric(_pack_mass*1.4, 'kg'):.0f} "
                       f"{units_mod.label('kg')} (incl. housing), "
                       f"{uval(_pack_heat_w/1000, 'kW', fmt='{:.1f}')} heat. The heatmap, mass roll-up and "
                       "electrical checks now use this pack.")
            st.rerun()
        except Exception as _e3:
            st.warning(f"Couldn't declare: {_e3}")
    return _n_segments, _pack_mass, ac


def _render_mount_bolt_check(app, key_prefix, *, default_ext_n=2000.0, default_base='Aluminium 6061',
                             ledger_subsys=None, context_label='this mount'):
    """A self-contained preloaded-bolt check for ANY mounting joint — the same
    VDI 2230 / Shigley solver the Brakes ▸ Bolt view uses, factored out so the
    pedal-box, accumulator and other mount tabs get the identical tool instead of
    each member re-deriving bolt torque in a spreadsheet and meshing a guess.

    `key_prefix` namespaces the widgets so several copies coexist. If
    `ledger_subsys` is given, a declare-button writes the clamp force + torque
    spec into that subsystem's interface, exactly like the brakes view.
    """
    import streamlit as st
    from suspension import bolted_joint as bolt_mod
    from suspension import interfaces as interfaces_mod
    from suspension import units as units_mod
    publish_ledger, umetric, unum, uval = app.publish_ledger, app.umetric, app.unum, app.uval

    st.markdown(
        f'<p class="hint" style="margin:0 0 6px;">Same wall the brakes team hit: '
        f'<b>{context_label}</b> is clamped by bolt torque, and the only stress the '
        'FEA shows is a ring at the holes because the preload was a guess. Spec the '
        'torque here first (preload, bolt stress vs proof, joint separation, head '
        'crush) — then let the sim <i>verify</i> it.</p>', unsafe_allow_html=True)

    c = st.columns(4)
    g = c[0].selectbox("Bolt grade", list(bolt_mod.BOLT_GRADES.keys()), index=1,
                       key=f"{key_prefix}_grade")
    d = c[1].selectbox("Thread", list(bolt_mod.METRIC_COARSE.keys()), index=1,
                       format_func=lambda x: f"M{x:.0f}", key=f"{key_prefix}_dia")
    K = c[2].selectbox("Nut factor K", [0.20, 0.15, 0.12],
                       format_func=lambda k: {0.20: "0.20 — dry",
                                              0.15: "0.15 — light oil",
                                              0.12: "0.12 — anti-seize"}[k],
                       key=f"{key_prefix}_K",
                       help="Lubrication state — the biggest preload scatter source.")
    T = unum(c[3], "Assembly torque (N·m)", 2.0, 40.0,
             float(st.session_state.get(f"{key_prefix}_torque", 8.0)), "N·m",
             step=0.5, key=f"{key_prefix}_torque")

    c2 = st.columns(4)
    base = c2[0].selectbox("Clamped base material",
                           ["Aluminium 6061", "Aluminium 7075", "Steel 4130",
                            "Steel mild"],
                           index=["Aluminium 6061", "Aluminium 7075", "Steel 4130",
                                  "Steel mild"].index(default_base)
                           if default_base in ["Aluminium 6061", "Aluminium 7075",
                                               "Steel 4130", "Steel mild"] else 0,
                           key=f"{key_prefix}_base",
                           help="Softer clamped face — sets the head-bearing crush "
                                "limit.")
    chas = c2[1].selectbox("Other face material",
                           ["Aluminium 6061", "Aluminium 7075", "Steel 4130",
                            "Steel mild"], key=f"{key_prefix}_chas")
    grip = unum(c2[2], "Grip / stack (mm)", 3.0, 30.0, 8.0, "mm", step=0.5,
                key=f"{key_prefix}_grip")
    headd = unum(c2[3], "Head/washer ⌀ (mm)", 8.0, 24.0, float(d) * 1.8, "mm",
                 step=0.5, key=f"{key_prefix}_headd",
                 help="A bigger washer spreads the crush — the hardened-washer fix.")

    c3 = st.columns([1, 1, 1])
    extN = unum(c3[0], "External tensile load / bolt (N)", 0.0, 20000.0,
                float(default_ext_n), "N", step=50.0, key=f"{key_prefix}_extN",
                help="Pull-off load this ONE bolt's region reacts, before prying.")
    pry = c3[1].slider("Prying factor", 1.0, 3.0, 1.0, 0.1,
                       key=f"{key_prefix}_pry",
                       help="1.0 = even share. >1 = a moment levers extra tension "
                            "into the far-edge bolt (a peeling base). >1 flags the "
                            "result as an estimate.")
    shank = unum(c3[2], "Unthreaded shank in grip (mm)", 0.0, 30.0, 0.0, "mm", step=0.5,
                 key=f"{key_prefix}_shank",
                 help="The plain, unthreaded part of the bolt inside the clamped stack. "
                      "0 = threaded all the way through. A partly threaded bolt is stiffer, "
                      "so it takes more of the external load.")

    try:
        fast = bolt_mod.Fastener(grade=g, nominal_d_mm=float(d), K_factor=float(K),
                                 head_dia_mm=float(headd),
                                 hole_dia_mm=float(d) * 1.1,
                                 shank_in_grip_mm=float(shank))
        stack = bolt_mod.ClampedStack(base_material=base, chassis_material=chas,
                                      grip_mm=float(grip))
        jr = bolt_mod.analyze_joint(fast, stack, assembly_torque_Nm=float(T),
                                    external_tensile_N=float(extN),
                                    prying_factor=float(pry))
    except Exception as _e:
        st.error(f"Couldn't analyse the joint: {_e}")
        return

    pf = jr.sigma_bolt / max(jr.sigma_proof, 1e-6)
    m = st.columns(4)
    umetric(m[0], "Preload from torque", jr.F_preload, "N",
            help="Set the FEA bolt-preload to this clamp force.")
    m[1].metric("Bolt stress vs proof", f"{pf*100:.0f}%",
                delta=f"{(pf-0.75)*100:+.0f}% vs 75% cap", delta_color="inverse")
    m[2].metric("Separation margin", f"{jr.separation_safety:.2f}×",
                delta=("closed" if not jr.separated else "GAPPED"),
                delta_color=("normal" if not jr.separated else "inverse"))
    if jr.sigma_bearing is not None:
        m[3].metric("Head bearing vs crush",
                    f"{jr.sigma_bearing:.0f}/{jr.bearing_allow:.0f} MPa",
                    delta=("OK" if not jr.bearing_yield else "CRUSHES"),
                    delta_color=("normal" if not jr.bearing_yield else "inverse"))

    sound = (not jr.separated and pf <= 0.75 and not (jr.bearing_yield or False))
    if jr.separated:
        st.error(f"✗ Joint separates: {uval(extN,'N')} pull-off exceeds the "
                 f"{uval(jr.F_sep,'N')} gap-opening load. Raise torque, go up a "
                 "bolt size, or add bolts.")
    elif pf > 0.75:
        st.error(f"✗ Over-torqued: the bolt sits at {pf*100:.0f}% of proof before "
                 "the load is fully on — it yields at install. This is the red "
                 "ring the FEA shows; fix it here.")
    elif jr.bearing_yield:
        st.error(units_mod.usentence(
                 f"✗ Head crushes the base: {jr.sigma_bearing:.0f} MPa > "
                 f"{jr.bearing_allow:.0f} MPa.") + " Fit a hardened steel washer "
                 "or a harder base.")
    else:
        st.success(f"✓ Sound spec: preload {uval(jr.F_preload,'N')}, "
                   f"{pf*100:.0f}% of proof, {jr.separation_safety:.1f}× "
                   "separation margin, no crush. Set the FEA preload to the clamp "
                   "force and the sim should confirm it.")
    if jr.is_estimate:
        st.info(f"⚠ Prying factor {jr.prying_factor:.1f} → ESTIMATE. The bolt "
                "mechanics are exact; only the load amplification is assumed "
                "(comes from the bracket stiffness / a hand-calc or FEA).")
    if jr.notes:
        st.caption(jr.notes)

    if sound and ledger_subsys:
        if st.button(f"📌 Declare this torque spec into the INTEGRATION ledger",
                     key=f"{key_prefix}_declare",
                     help="Records the clamp force as the mount load and the torque "
                          "+ bolt spec in the rationale, so the structures member "
                          "sees the real number."):
            try:
                _led = interfaces_mod.IntegrationLedger.from_dict(
                    st.session_state.ledger)
                _it = (_led.get(ledger_subsys)
                       or interfaces_mod.SubsystemInterface(name=ledger_subsys))
                _it.mount_load_n = round(jr.F_preload, 0)
                _it.mounts_on = "chassis"
                _it.is_estimate = bool(jr.is_estimate)
                _it.rationale = (
                    f"{context_label} bolt spec: M{d:.0f} {g}, K={K:.2f}, "
                    f"torque {uval(T,'N·m')} → preload {uval(jr.F_preload,'N')}/bolt "
                    f"({pf*100:.0f}% of proof), separation {jr.separation_safety:.1f}×. "
                    "Set FEA bolt-preload to the clamp force.")
                _it.updated_by = ledger_subsys
                _led.set(_it)
                publish_ledger(_led.as_dict())
                st.success(f"Declared {uval(jr.F_preload,'N')}/bolt clamp force for "
                           f"{ledger_subsys}.")
                st.rerun()
            except Exception as _e:
                st.warning(f"Couldn't declare: {_e}")
