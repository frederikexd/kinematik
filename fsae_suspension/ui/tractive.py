# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/tractive.py — the Tractive tab: fuses, precharge, insulation and pack heat
# ============================================================================
"""The Tractive System tab: the safety numbers of the high-voltage side, and how warm the pack gets. The math is in
suspension/tractive_system.py, suspension/pack_thermal.py and suspension/pcm_cooling.py."""
from __future__ import annotations


def render(app):
    """Draw the tab. Voltage in V, current in A, resistance in ohm, temperature in C, time in s."""
    import numpy as np
    import streamlit as st
    from suspension import pack_thermal as pack_mod
    from suspension import pcm_cooling as pcm_mod
    from suspension import rulebook as _rulebook
    from suspension import tractive_system as tract_mod
    _tab_should_run, render_process_library, unum = app.tab_should_run, app.render_process_library, app.unum

    if _tab_should_run("tractive"):
      _render_findings, _rules, _safe_v, _t_pcm, _t_pre, _t_shut = _intro_and_tabs(app)

      # ---- PRECHARGE / DISCHARGE (slides 4 & 5) ----------------------------- #
      with _t_pre:
          pc, tr = _precharge_section(app, _safe_v)
          for _w in tr.warnings:
              st.caption("⚠ " + _w)

          st.divider()
          _render_findings(tract_mod.check_precharge(pc, _rules))

      # ---- SHUTDOWN CHAIN + TSAL + BSPD (slides 3 & 8) ---------------------- #
      with _t_shut:
          st.markdown("**The series safety loop, checked for rule-completeness and "
                      "fail-safe wiring.** Tick the nodes your shutdown circuit "
                      "actually has (MSD/accumulator/inverter interlocks included).")
          _present = {}
          _cc = st.columns(4)
          _labels = {
              "master_switch": "Master switch(es)", "bspd": "BSPD",
              "ams": "AMS / BMS", "imd": "IMD",
              "interlock": "HV interlocks (MSD/accum/inverter)",
              "inertia": "Inertia / crash switch", "estop": "E-stops (cockpit + sides)"}
          for _i, (_k, _lab) in enumerate(_labels.items()):
              _present[_k] = _cc[_i % 4].checkbox(_lab, value=True, key=f"sd_{_k}")
          _nc = st.checkbox("All nodes wired normally-CLOSED (open-to-trip)",
                            value=True, key="sd_nc")

          _chain = tract_mod.ShutdownChain()
          for _k, _on in _present.items():
              if _on:
                  _chain.add(tract_mod.ShutdownNode(
                      name=_k, kind=_k, normally_closed=_nc,
                      set_by="glv", is_estimate=False))
          _render_findings(tract_mod.check_shutdown_chain(_chain, _rules))

          st.divider()
          _tc = st.columns(2)
          with _tc[0]:
              st.markdown("**Tractive system light**")
              _fsae_light = _rulebook.current().status_light == "TSSI"
              st.caption("Formula SAE's TSSI: red flashes on a fault." if _fsae_light else
                         "Formula Student's TSAL: red flashes whenever high voltage is on.")
              _flash = st.number_input("Flash rate (Hz)", 0.1, 20.0, 3.0,
                                       key="tsal_hz")
              if _fsae_light:
                  _duty = st.number_input("Red on, share of the time (%)", 1.0, 100.0, 50.0, 1.0, key="tssi_duty")
                  _tssi_g = st.checkbox("Green stays on when there is no fault, also with high voltage on", value=True,
                                        key="tssi_green")
                  _tssi_f = st.checkbox("Green goes off on a BMS or IMD fault", value=True, key="tssi_fault")
                  _render_findings(tract_mod.check_tssi(_flash, green_steady_without_fault=_tssi_g,
                                                        green_off_on_fault=_tssi_f, duty_pct=_duty, rules=_rules))
              else:
                  _tsal_v = st.number_input("Indicates 'safe' below (V)", 1.0, 600.0,
                                            55.0, key="tsal_v")
                  _render_findings(tract_mod.check_tsal(
                      tract_mod.TSAL(flash_hz=_flash, safe_threshold_v=_tsal_v), _rules))
          with _tc[1]:
              st.markdown("**BSPD**")
              _react = st.number_input("Reaction time (ms)", 1.0, 2000.0, 300.0,
                                       key="bspd_ms")
              _bp = unum(st, "Trip power threshold (W)", 0.0, 1e5, 5000.0, 'W', key="bspd_w")
              _render_findings(tract_mod.check_bspd(
                  tract_mod.BSPD(brake_threshold=10.0, power_threshold_w=_bp,
                                 reaction_time_s=_react / 1000.0), _rules))

      # ---- PCM COOLING BUFFER (slides 3 & 7) ------------------------------- #
      with _t_pcm:
          st.markdown("**How hot the cells get with air through the pack or still air, and how long wax "
                      "(PCM) holds them.** The wax takes up the corner-exit spikes; this tells you when it "
                      "runs out and the air has to take over.")
          _wc = st.columns(4)
          _series = _wc[0].number_input("Series (s)", 1, 400, 140, key="pcm_s")
          _par = _wc[1].number_input("Parallel (p)", 1, 50, 3, key="pcm_p")
          _mass_g = _wc[2].number_input("Wax per cell (g)", 0.0, 500.0, 15.0,
                                        key="pcm_g")
          _ambient = unum(_wc[3], "Inlet air (°C)", 0.0, 60.0, 35.0, '°C', key="pcm_amb")
          _wc2 = st.columns(4)
          _tmelt = unum(_wc2[0], "Wax melt temp (°C)", 20.0, 90.0, 45.0, '°C', key="pcm_tm")
          _lheat = unum(_wc2[1], "Latent heat (J/g)", 50.0, 400.0, 200.0, 'J/g', key="pcm_l")
          _stint = _wc2[2].number_input("Endurance stint (s)", 60.0, 3000.0, 1500.0,
                                        key="pcm_stint")
          _peakA = _wc2[3].number_input("Pack current peak (A)", 10.0, 800.0, 60.0,
                                        key="pcm_a",
                                        help="The load is a repeating pulse: it rests at 0.4 times this "
                                             "value and rises to 1.4 times it at the top of each pulse.")

          _cool = st.radio(
              "Cooling air", ["Ducted fan: air pushed through the pack", "Still air: no fan"],
              horizontal=True, key="pcm_cool",
              help="Ducted cooling comes from the Zukauskas tube-bank correlation and still air from "
                   "natural-convection correlations, both benchmarked (BENCHMARK.md). Neither is a "
                   "measured pack, so the hottest cell is shown with a ±20 % cooling band.")
          _ducted = _cool.startswith("Ducted")
          from suspension import cell_library as _cl
          _wc3 = st.columns(4)
          _cell_name = _wc3[2].selectbox("Cell (datasheet)", ["Generic 21700 (defaults)", *_cl.CELL_LIBRARY],
                                         key="pcm_cell")
          _r_meas = _wc3[3].number_input("Measured DC resistance (mΩ, 0 = datasheet)", 0.0, 200.0, 0.0,
                                         key="pcm_rdc") / 1000.0
          _pitch = unum(_wc3[0], "Cell pitch (mm)", 10.0, 80.0, 27.0, 'mm', key="pcm_pitch")
          _from_fan = _ducted and st.radio(
              "Airflow", ["Measured in the duct", "From the fan's datasheet"], horizontal=True, key="pcm_flow_src",
              help="A fan's rated airflow is measured with nothing in front of it. The cells are in the way, so the "
                   "pack gets less. Pick the datasheet option to work out how much less.").startswith("From")
          _cfm = (_wc3[1].number_input("Duct airflow (cfm)", 1.0, 1000.0, 40.0, key="pcm_cfm",
                                       help="The airflow through the whole pack, not the fan's rating.")
                  if _ducted and not _from_fan else 0.0)
          _fan_cfm, _fan_pa, _fan_n, _fan_pts, _fan_ok = 100.0, 150.0, 1, (), True
          if _from_fan:
              from suspension import pack_fan as _pf
              _full = st.radio(
                  "Fan data", ["Rated airflow and highest pressure", "Full fan curve (better)"], horizontal=True,
                  key="pcm_fan_data",
                  help="Most fan datasheets have a curve of pressure against airflow. Read 5 to 10 points off it. With "
                       "only the two numbers, a straight line is drawn between them, and real curves bend away "
                       "from it.").startswith("Full")
              _fc = st.columns(4)
              if _full:
                  _fan_n = _fc[0].number_input("Fans side by side", 1, 20, 1, key="pcm_fan_n")
                  _qu = _fc[1].selectbox("Airflow in", list(_pf.CFM_PER), key="pcm_fan_qu")
                  _pu = _fc[2].selectbox("Pressure in", list(_pf.PA_PER), key="pcm_fan_pu")
                  _txt = st.text_area(
                      "Curve of one fan: airflow and static pressure, one point per line, up to zero pressure",
                      "0 150\n20 120\n40 90\n60 60\n80 30\n100 0", height=160, key="pcm_fan_curve",
                      help="The example is a straight line, not a real fan. Replace it with your fan's points.")
                  try:
                      _fan_pts = _pf.parse_curve(_txt, _qu, _pu)
                  except ValueError as _bad:
                      _fan_ok = False
                      st.error(f"Fan curve: {_bad}")
              else:
                  _fan_cfm = _fc[0].number_input("Fan rated airflow (cfm, each)", 1.0, 1000.0, 100.0, key="pcm_fan_cfm")
                  _fan_pa = unum(_fc[1], "Fan highest static pressure (Pa)", 1.0, 2000.0, 150.0, 'Pa', key="pcm_fan_pa")
                  _fan_n = _fc[2].number_input("Fans side by side", 1, 20, 1, key="pcm_fan_n")
          _ch_n, _ch_w, _across, _open_cm2 = 0, 0.0, 0, 0.0
          if _ducted:
              _oc = st.columns(4)
              _across = _oc[2].number_input(
                  "Cells side by side across the air (0 = square pack)", 0, 400, 0, key="pcm_across",
                  help="How many cells the air meets side by side. The rest of the cells stand behind them. If the air "
                       "comes in from two sides, count both sides, and if cells are stacked in layers, count every layer.")
              if _from_fan:
                  _open_cm2 = _oc[3].number_input(
                      "Smallest opening (cm², 0 = left out)", 0.0, 5000.0, 0.0, key="pcm_open_cm2",
                      help="The area all the air has to pass: the inlet holes together, or the slot in front of the "
                           "fans if that is smaller. A small opening can cost more air than the cells do.")
              _ch_n = _oc[0].number_input(
                  "Open channels in the pack", 0, 20, 0, key="pcm_ch_n",
                  help="Empty channels along the airflow, beside or between the cell blocks. Air takes them instead of "
                       "the gaps between the cells, so the cells get less. Leave out the half gap every outer cell "
                       "has to its wall.")
              if _ch_n:
                  _ch_w = unum(_oc[1], "Width of each channel (mm)", 0.5, 200.0, 5.0, 'mm', key="pcm_ch_w")
          _r_link = st.number_input(
              "Resistance between neighbouring cells of a parallel group (mΩ, each busbar; 0 = stiff copper)",
              0.0, 20.0, 0.0, step=0.1, key="pcm_rlink",
              help="Nickel strip and long links put resistance between cells, so the cells nearest the terminals "
                   "carry more current. Measured on 54 modules: with 1 mΩ the worst cell was a median 37 % off an "
                   "equal share, with 3 mΩ 63 % (BENCHMARK.md, parallel split).") / 1000.0

          _ncells = int(_series) * int(_par)
          # square-ish packaging grid for the n cells
          _rows = min(int(_across), _ncells) or max(int(round(_ncells ** 0.5)), 1)
          _cols = max(-(-_ncells // _rows) if _across else int(round(_ncells / _rows)), 1)
          try:
              _cell = pack_mod.default_cell_params()
              _cell.pitch_mm = float(_pitch)
              _layout = pack_mod.PackLayout(rows=_rows, cols=_cols,
                                            series=int(_series), parallel=int(_par),
                                            cell=_cell, ambient_c=_ambient, r_interconnect_ohm=_r_link)
              if _ducted:
                  from suspension import pack_fan as _pf
                  from suspension.provenance import graded as _graded
                  _gap = _pf.Bypass(float(_ch_w), int(_ch_n)) if _ch_n else None
                  _air = _cl.duct_air(_cell_name)
                  if _from_fan and not _fan_ok:
                      raise ValueError("correct the fan curve above first")
                  if _from_fan:
                      _fan = _pf.PackFan(float(_fan_cfm), float(_fan_pa), points=_fan_pts, count=int(_fan_n),
                                         air_c=float(_ambient))
                      _free, _bare_fan = float(_fan.curve()[0][-1]), _fan
                      _fan = _fan.through_opening(float(_open_cm2))
                      _flow = _pf.pack_airflow(_layout, _fan, _air, bypass=_gap)
                      _total, _cfm, _share_c = _flow.cfm + _flow.bypass_cfm, _flow.cfm, _flow.cfm / max(_free, 1e-9)
                  else:
                      _total = _cfm
                      _cfm = _pf.cells_share_cfm(_total, _layout, _gap, _air) if _gap else _cfm
                  if _cfm > 0 and (_from_fan or _gap):
                      _am = st.columns(2)
                      _am[0].metric("Air between the cells", _graded(round(_cfm), "estimate", "cfm", digits=3),
                                    help="The part that cools them.")
                      if _gap:
                          _am[1].metric("Air around them, through open channels",
                                        _graded(round(_total) - round(_cfm), "estimate", "cfm", digits=3))
                      if _from_fan:
                          from ui import pack_fan_chart as _pfc
                          _pfc.render(_layout, _fan, _gap, free_cfm=_free, opening_cm2=float(_open_cm2),
                                      air=_air)
                  if _from_fan and _cfm > 0:
                      st.caption("The cells get " + _graded(_cfm, "estimate", "cfm", digits=3, limited_by="fan curve")
                                 + ", " + _graded(round(100.0 * _share_c), "estimate", "%", digits=3) + " of the fans' "
                                 "free airflow. Worked out from tube-bank charts and "
                                 + ("the fan curve you entered. " if _fan_pts else "a straight line between the fan's "
                                    "two datasheet numbers. A real fan's curve bends away from that line, so use the full "
                                    "curve if you have it. ")
                                 + ("" if _open_cm2 else "The inlet holes are left out. ")
                                 + "Filters, grilles and bends are not included, so expect less. Measured airflow is "
                                 "better.")
                  if _gap and _total > 0:
                      st.caption("⚠ " + _graded(round(100.0 * (1.0 - _cfm / _total)), "estimate", "%", digits=3,
                                                limited_by="smooth channel")
                                 + " of the air goes through the open channels and does not pass the cells. Blocking "
                                 "them sends it between the cells.")
                  for _w in (_flow.warnings if _from_fan else []):
                      st.caption(f"⚠ {_w}")
              _t = np.linspace(0, 120, 800)
              _cur = 0.4 * _peakA + _peakA * np.clip(np.sin(2 * np.pi * _t / 8), 0, 1)
              _band = _pcm_cooling_band(_rows, _cols, int(_series), int(_par), float(_ambient),
                                        float(_pitch), _ducted, float(_cfm), float(_peakA), _cell_name, _r_meas,
                                        _r_link, float(_stint))
              _band_lo, *_, _band_hi = sorted(_band[_k] for _k in ("peak_low_c", "peak_c", "peak_high_c"))
              from suspension.pack_report import MORE_RESISTANCE as _more_r, resistance_note as _more_r_note
              _band_r = _pcm_cooling_band(_rows, _cols, int(_series), int(_par), float(_ambient),
                                          float(_pitch), _ducted, float(_cfm), float(_peakA), _cell_name, _r_meas,
                                          _r_link, float(_stint), _more_r)
              _hot_r = max(_band_r[_k] for _k in ("peak_low_c", "peak_c", "peak_high_c"))
              _spec = _cl.CELL_LIBRARY.get(_cell_name)
              _defaults = (_cl.cell_params(_cell_name, r_dc_ohm=_r_meas or None)[1] if _spec
                           else ["every cell property (generic 21700)"])
              if _defaults:
                  st.caption("Not from a datasheet or a measurement, so left at KinematiK's generic value: "
                             + ", ".join(_defaults) + ".")
              _res = _band["result"]
              from suspension.provenance import graded as _graded
              if _from_fan:
                  from suspension import pack_report as _prep
                  from ui import pack_report as _prep_ui
                  _used = (_cl.cell_params(_cell_name, r_dc_ohm=_r_meas or None)[0] if _spec else _cell).r_internal_ohm
                  _prep_run = _prep.PackRun(
                      "", _layout, _bare_fan, _air, _cell_name, round(1000.0 * _used, 3), float(_peakA), float(_stint),
                      float(_band_hi), float(_open_cm2), _gap, hottest_more_r_c=float(_hot_r))
              st.metric("Hottest cell in the stint, before the wax takes any heat (design to this)",
                        _graded(_band_hi, "estimate", "°C", digits=3, limited_by="cooling correlation"),
                        help="Cooling from benchmarked correlations, at the end of their scatter that comes out hottest. "
                             "Not validated against a measured pack: use it to compare layouts and as a "
                             "pre-validation flag, not as a sign-off temperature. The wax results below start from this "
                             "run and show how long the wax holds the cells at its melting point instead.")
              st.caption("Nominal " + _graded(_band["peak_c"], "estimate", "°C", digits=3) + "; range for cooling "
                         "at 1.2x to 0.8x (the correlations' own scatter against measurements): "
                         + _graded(_band_lo, "estimate", "°C", digits=3) + " to "
                         + _graded(_band_hi, "estimate", "°C", digits=3) + ". A ranking and "
                         "pre-validation figure, not a sign-off number: confirm with a measured pack.")
              st.caption(_more_r_note(_hot_r))
              if _from_fan and _cfm > 0:
                  _prep_ui.render(_prep_run)
                  from ui import fan_gap as _fan_gap_ui
                  _fan_gap_ui.render(_prep_run)
              _share = _layout.cell_current_share()
              _icell = float(np.max(_cur)) * (float(np.max(_share)) if _share is not None
                                              else 1.0 / max(int(_par), 1))
              if int(_par) > 1 and _share is None:
                  st.caption("⚠ Equal current split assumed: right only for stiff busbars and matched cells. With "
                             "nickel strip or other resistive links the cell nearest the terminals carries more and "
                             "runs hotter (measured: a median 37 % off at 1 mΩ, 63 % at 3 mΩ). Enter the resistance "
                             "between cells above.")
              elif _share is not None:
                  st.caption("Nearest cell carries " + _graded(float(np.max(_share)) * int(_par), "estimate", "×",
                             digits=3) + " an equal share (resistive ladder). Against 36 measured modules with "
                             "resistive links, the nearest cell's current was a median 3 % low and at worst 20 % low: "
                             "an estimate, so keep a 20 % current margin on that cell.")
              _rating = _spec.max_continuous_a if _spec else 45.0
              if _rating and _icell > _rating:
                  st.caption("⚠ " + _graded(_icell, "modelled", "A", digits=3) + " per cell at the peak is past "
                             "the cell's continuous rating (" + _graded(_rating, "measured" if _spec else "estimate", "A", digits=3)
                             + (", datasheet" if _spec else ", typical 21700") + "): check the pack current or "
                             "the parallel count before reading the temperatures.")
              for _w in _res.warnings:
                  st.caption(f"⚠ {_w}")
              _mat = pcm_mod.PCMMaterial(t_melt_c=_tmelt, latent_heat_j_per_g=_lheat)
              _alloc = pcm_mod.PCMAllocation(material=_mat, mass_per_cell_g=_mass_g,
                                             set_by="cooling")
              _pr = pcm_mod.evaluate_pcm_buffer(_res, _layout, _alloc)

              _mm = st.columns(4)
              _mm[0].metric("Cells (grid)", f"{_layout.n_cells}")
              _hold = ("holds full stint" if _pr.hold_time_s is None
                       else f"{_pr.hold_time_s:.0f} s")
              _mm[1].metric("Wax hold time", _hold)
              _mm[2].metric("Pack wax mass", f"{_pr.total_pcm_mass_kg:.1f} kg")
              _mm[3].metric("Pack wax volume", f"{_pr.total_pcm_volume_cc:.0f} cc")

              _render_findings(pcm_mod.check_pcm(_pr, endurance_time_s=_stint))

              st.divider()
              st.markdown("**Inverse sizing** — wax needed to hold the full stint:")
              _sz = pcm_mod.size_pcm_for_hold(_res, _layout, _mat, hold_time_s=_stint)
              if _sz.get("ok"):
                  _sc = st.columns(3)
                  _sc[0].metric("Per cell", f"{_sz['pcm_mass_per_cell_g']:.0f} g")
                  _sc[1].metric("Pack mass", f"{_sz['pack_pcm_mass_kg']:.1f} kg")
                  _sc[2].metric("Pack volume", f"{_sz['pack_pcm_volume_cc']:.0f} cc")
                  if _sz["pack_pcm_mass_kg"] > 10:
                      st.caption("⚠ That much wax to hold the *whole* stint on "
                                 "latent heat alone is impractical — the honest read "
                                 "is: PCM buffers the spikes, the fan carries the "
                                 "steady load. Size the wax for the burst, not the "
                                 "stint.")
              if _pr.synthesized:
                  st.caption("⚠ Synthesized: energy balances are exact, but cell and "
                             "wax properties are representative (uncalibrated). Use "
                             "for ranking layouts and finding where the wax runs out; "
                             "confirm absolute °C in Ansys.")
          except Exception as _e:
              st.error(f"PCM model couldn't run: {_e}")
          try:
              from ui import cell_temp_log as _ctl_ui
              _ctl_ui.render()
          except Exception as _ctl_err:     # noqa: BLE001 — a broken panel must not kill the tab
              st.error(f"Temperature from a log failed to render: {_ctl_err}")


def _intro_and_tabs(app):
    """The rules, the tabs and the helpers of this screen (V). Returns them."""
    import streamlit as st
    from suspension import rulebook as _rulebook, tractive_system as tract_mod
    render_process_library = app.render_process_library

    try:
      render_process_library("electrics", key_prefix="tractive_pl")
    except Exception:
      pass
    st.header("⚡ Tractive-System Safety & Battery Cooling")
    st.caption("The pre-tech gate: precharge/discharge, the shutdown chain "
               "(TSAL · BSPD · AMS · IMD · MSD), and battery cooling with air and wax — "
               "the safety checks use the season's rules, no SPICE required.")

    def _render_findings(findings):
        """Render typed Findings with the same severity vocabulary as the board."""
        _icon = {"ok": "✅", "info": "ℹ️", "warning": "⚠️",
                 "fail": "❌", "missing": "◻️"}
        for f in findings:
            sev = f.severity.value if hasattr(f.severity, "value") else str(f.severity)
            who = (" · " + ", ".join(f.subsystems)) if f.subsystems else ""
            st.markdown(f"{_icon.get(sev,'•')} **{f.check}**{who} — {f.message}")

    # season/series rule limits (editable — they move year to year)
    with st.expander("Rule limits for this season/series", expanded=False):
        _rc = st.columns(4)
        _safe_v = _rc[0].number_input("Safe-to-touch voltage (V)", 1.0, 600.0,
                                      60.0, key="tr_safe_v")
        _disc_t = _rc[1].number_input("Discharge time limit (s)", 0.1, 60.0,
                                      5.0, key="tr_disc_t")
        _pre_frac = _rc[2].number_input("Precharge fraction", 0.5, 0.99, _rulebook.current().precharge_fraction,
                                        key=f"tr_pre_frac_{_rulebook.current().key}")
        _pre_t = _rc[3].number_input("Precharge time limit (s)", 0.1, 30.0,
                                     5.0, key="tr_pre_t")
        _rules = tract_mod.Rules(safe_voltage_v=_safe_v, discharge_time_s=_disc_t,
                                 precharge_fraction=_pre_frac,
                                 precharge_max_time_s=_pre_t)

    _t_pre, _t_shut, _t_pcm = st.tabs(
        ["🔌 Precharge / Discharge", "🛑 Shutdown chain · TSAL · BSPD",
         "🧊 Battery cooling (air and wax)"])
    return _render_findings, _rules, _safe_v, _t_pcm, _t_pre, _t_shut


def _precharge_section(app, _safe_v):
    """Precharge: voltage in V, current in A, resistor energy in J."""
    import streamlit as st
    from suspension import tractive_system as tract_mod
    unum = app.unum

    st.markdown("**The slide-5 experiment, solved in closed form.** Declare "
                "the R-C and (optionally) the instant a switch shorts the "
                "precharge resistor; read V_cap, inrush and resistor energy.")
    _pc1 = st.columns(4)
    _vpack = _pc1[0].number_input("Pack voltage (V)", 1.0, 600.0, 400.0,
                                  key="pc_v")
    _clink_uf = _pc1[1].number_input("DC-link capacitance (µF)", 1.0, 1e5,
                                     600.0, key="pc_c")
    _rpre = _pc1[2].number_input("Precharge R (Ω)", 0.1, 1e5, 30.0,
                                 key="pc_rpre")
    _rdis = _pc1[3].number_input("Discharge R (Ω, 0 = none)", 0.0, 1e7,
                                 15000.0, key="pc_rdis")
    _pc2 = st.columns(3)
    _e_rate = unum(_pc2[0], "Resistor energy rating (J, 0 = unknown)", 0.0, 1e5, 100.0, 'J', key="pc_erate")
    _tsw = _pc2[1].number_input("Switch shorts R at t = (s, 0 = never)",
                                0.0, 30.0, 2.0, key="pc_tsw")

    pc = tract_mod.PrechargeCircuit(
        pack_voltage_v=_vpack, link_capacitance_f=_clink_uf * 1e-6,
        precharge_r_ohm=_rpre,
        discharge_r_ohm=(_rdis if _rdis > 0 else None),
        resistor_energy_rating_j=(_e_rate if _e_rate > 0 else None),
        set_by="electrics", is_estimate=False)

    _m = st.columns(4)
    _m[0].metric("τ precharge", f"{pc.tau_precharge_s*1000:.1f} ms")
    _m[1].metric("Peak inrush", f"{pc.peak_inrush_a:.0f} A")
    _m[2].metric("Pulse energy ½CV²", f"{pc.precharge_pulse_energy_j:.1f} J")
    _tts = pc.time_to_safe_s(_safe_v)
    _m[3].metric(f"Bleed to {_safe_v:.0f} V",
                 "—" if _tts is None else f"{_tts:.2f} s")

    tr = tract_mod.simulate_precharge(
        pc, t_switch_s=(_tsw if _tsw > 0 else None))
    if tr.ok:
        try:
            import plotly.graph_objects as _go
            _fig = _go.Figure()
            _fig.add_trace(_go.Scatter(x=tr.time_s, y=tr.v_cap_v,
                                       name="V_cap (V)", mode="lines"))
            _fig.add_trace(_go.Scatter(x=tr.time_s, y=tr.i_a,
                                       name="I_resistor (A)", mode="lines",
                                       yaxis="y2"))
            if _tsw > 0:
                _fig.add_vline(x=_tsw, line_dash="dash",
                               annotation_text="switch shorts R")
            _fig.update_layout(
                height=320, margin=dict(l=10, r=10, t=30, b=10),
                yaxis=dict(title="V_cap (V)"),
                yaxis2=dict(title="I (A)", overlaying="y", side="right"),
                legend=dict(orientation="h", y=1.15))
            st.plotly_chart(_fig, width='stretch')
        except Exception:
            st.line_chart({"V_cap (V)": tr.v_cap_v}, x=None)
    return pc, tr


def _pcm_cooling_band(rows, cols, series, par, ambient_c, pitch_mm, ducted, cfm, peak_a, cell_name='', r_dc_ohm=0.0, r_link_ohm=0.0, stint_s=1500.0, r_scale=1.0):
    """The PCM tab's pack run over the stint at nominal, 1.2x and 0.8x cooling (three runs, so cached on the inputs). r_scale
    multiplies the cells' resistance."""
    import streamlit as st

    @st.cache_data(show_spinner=False, max_entries=8)
    def run(rows, cols, series, par, ambient_c, pitch_mm, ducted, cfm, peak_a, cell_name='', r_dc_ohm=0.0, r_link_ohm=0.0, stint_s=1500.0, r_scale=1.0):
        from suspension import pack_thermal as pack_mod
        from suspension import cell_library as _cl
        if cell_name in _cl.CELL_LIBRARY:
            cell, _ = _cl.cell_params(cell_name, r_dc_ohm=r_dc_ohm or None, pitch_mm=pitch_mm)
        else:
            cell = pack_mod.default_cell_params()
            cell.pitch_mm = pitch_mm
        cell.r_internal_ohm *= r_scale
        layout = pack_mod.PackLayout(rows=rows, cols=cols, series=series, parallel=par, cell=cell, ambient_c=ambient_c,
                                     r_interconnect_ohm=r_link_ohm)
        from suspension.pack_report import stint_load
        t, cur = stint_load(peak_a, stint_s)
        air = _cl.duct_air(cell_name, cfm) if ducted else pack_mod.AirflowParams()
        return pack_mod.cooling_band(layout, t, cur, airflow=air)

    return run(rows, cols, series, par, ambient_c, pitch_mm, ducted, cfm, peak_a, cell_name, r_dc_ohm, r_link_ohm, stint_s, r_scale)
