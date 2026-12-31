# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/car_fit_forecast.py — will this CAD assemble? In the Car tab
# ============================================================================
"""Fit forecast: what SolidWorks will complain about when this file goes into the assembly, from the mesh and the car's own envelopes. A
forecast from the mesh, not a mate solver. The checks are in suspension/fit_forecast.py."""
from __future__ import annotations


def render(app, lib, _cad_store):
    """Draw the panel. Masses in kg, sizes and clearances in mm, loads in N."""
    import streamlit as st
    from suspension import chassis as chassis_mod
    from suspension import fit_forecast as fitfc_mod
    from suspension import interfaces as interfaces_mod
    _lib_parseable = lib.lib_parseable
    _lib_slot_for = lib.lib_slot_for
    _cad_slot_target = lib.cad_slot_target
    _fitfc_car_boxes = lib.fitfc_car_boxes
    _store_cad_files = lib.store_cad_files

    with st.expander("🔮 Fit forecast — will this CAD assemble in SolidWorks?",
                     expanded=False):
        st.markdown(
            '<p class="hint" style="margin:0 0 6px;">The quick <b>what-if</b> '
            'for a library part: instead of eyeballing the 3D preview, this '
            'reads the geometry itself, assembles the whole car in the '
            'background, and predicts what the SolidWorks '
            'master assembly will say — fit realism, interference against '
            'every body on the car, mirrored-'
            'part risk — plus how it will behave under a design load case. '
            'Millimetre-level mesh forecast in milliseconds; the real mate '
            'solve and FEA stay the sign-off.</p>', unsafe_allow_html=True)

        _fc_files = [f for f in _store_cad_files(_cad_store, None)
                     if _lib_parseable(f)]
        if not _fc_files:
            st.info("No meshable CAD in the library yet — publish a STEP / "
                    "STL / OBJ / GLB above and the forecast runs on it here.")
        else:
            _fc_by = {f"{f.name}  ·  {f.subsystem}": f for f in _fc_files}
            _fc_c = st.columns([2.6, 1.6, 1.5, 1.0])
            _fc_pick = _fc_c[0].selectbox("Library file", list(_fc_by.keys()),
                                          key="fitfc_file")
            _fc_mat = _fc_c[1].selectbox(
                "Material (mass)", list(fitfc_mod.MATERIAL_DENSITY.keys()),
                index=1, key="fitfc_mat")
            _fc_case = _fc_c[2].selectbox(
                "Load case", list(fitfc_mod.LOAD_CASES.keys()), key="fitfc_case")
            _fc_nm = int(_fc_c[3].number_input("Mounts", 1, 16, 4, 1,
                                               key="fitfc_mounts"))
            _fc_run = st.button("Run fit forecast", type="primary",
                                key="fitfc_run")

            if _fc_run:
                _cfp = _fc_by[_fc_pick]
                try:
                    # mesh payload — session cache so re-running with a new
                    # load case / material doesn't re-tessellate the STEP.
                    _mc = st.session_state.setdefault("fitfc_mesh_cache", {})
                    _pay = _mc.get(_cfp.id)
                    if _pay is None:
                        import tempfile as _tf, os as _os
                        _sfx = "." + _cfp.name.rsplit(".", 1)[-1].lower()
                        with _tf.NamedTemporaryFile(delete=False,
                                                    suffix=_sfx) as _f:
                            _f.write(_cad_store.cad_bytes(_cfp) or b"")
                            _pth = _f.name
                        try:
                            with st.spinner("Reading the geometry…"):
                                _pay = chassis_mod.load_part_mesh(
                                    _pth, max_faces=6000)
                        finally:
                            try:
                                _os.unlink(_pth)
                            except Exception:
                                pass
                        if len(_mc) >= 4:          # cap the RAM this holds
                            _mc.pop(next(iter(_mc)))
                        _mc[_cfp.id] = _pay

                    # this car's slot for the part + neighbours. The car is
                    # assembled HEADLESSLY right here (same builder as the 3D
                    # view, figure discarded, boxes kept), so the forecast
                    # always reasons on fresh, accurate geometry — no visit
                    # to the 3D tab required. Per-instance boxes are strongly
                    # preferred: they give one box per COPY of a body (each
                    # tire separately) and let a plate-like dummy (the 8 mm
                    # radiator core) resolve to its CONTAINER's interior — the
                    # space a real part must actually fit. Merged boxes are
                    # the fallback; a failed background build falls back to
                    # the caches from any prior render rather than silently
                    # dropping the clearance checks.
                    _slot = _lib_slot_for(_cfp)
                    _ctr, _env, _ssub, _dummy = _cad_slot_target(_slot)
                    with st.spinner("Assembling the car in the background…"):
                        try:
                            _inst, _mrg = _fitfc_car_boxes()
                        except Exception:
                            _inst, _mrg = {}, {}
                    if not _inst:
                        _inst = dict(st.session_state
                                     .get("car3d_part_instances") or {})
                    if not _mrg:
                        _mrg = dict(st.session_state
                                    .get("car3d_part_boxes") or {})
                    _rslot = fitfc_mod.resolve_slot(
                        _dummy, _inst, fallback_env=_env, fallback_centre=_ctr)
                    _env2, _ctr2 = _rslot["env"], _rslot["centre"]
                    _nbx = _inst or _mrg
                    _skip = {_dummy or "", _rslot.get("container") or "",
                             _cfp.name.rsplit(".", 1)[0],
                             _cfp.name.rsplit(".", 1)[0] + " (awaiting CAD)"}
                    _base_kg = 220.0
                    try:
                        _base_kg = float(interfaces_mod.IntegrationLedger
                                         .from_dict(st.session_state.ledger)
                                         .mass_rollup().get("total_kg", 0)
                                         or 220.0)
                    except Exception as _me:
                        st.caption(f"The car's mass could not be read from the ledger ({_me}); 220 kg is used.")
                    st.session_state["fitfc_result"] = dict(
                        file=_cfp.name, slot=_slot, had_nbx=bool(_nbx),
                        container=_rslot.get("container"),
                        res=fitfc_mod.full_forecast(
                            _pay, _env2, _ctr2, _nbx, exclude=tuple(_skip),
                            material=_fc_mat, load_case=_fc_case,
                            n_mounts=_fc_nm, base_mass_kg=_base_kg,
                            subsys=_ssub))
                except Exception as _fe:
                    st.session_state.pop("fitfc_result", None)
                    st.error(f"Couldn't forecast {_cfp.name} ({_fe}). STEP is "
                             "the most reliable SolidWorks export.")

            _fr = st.session_state.get("fitfc_result")
            if _fr and _fr.get("file") == _fc_pick.split("  ·  ")[0]:
                _R = _fr["res"]
                _rs, _fit, _msh = _R["realism"], _R["fit"], _R["mesh"]
                _pf = _R["performance"]
                _scol = ("#5ad17a" if _rs["score"] >= 85 else
                         "#ffd166" if _rs["score"] >= 65 else "#ff5a52")
                st.markdown(
                    f'<div style="border:1px solid var(--line);border-left:5px '
                    f'solid {_scol};border-radius:12px;padding:10px 14px;'
                    f'margin:6px 0;"><span style="font-family:JetBrains Mono;'
                    f'font-size:1.6rem;font-weight:600;color:{_scol};">'
                    f'{_rs["score"]:.0f}<span style="font-size:.9rem;"> / 100'
                    f'</span></span> &nbsp;<b>{_rs["grade"]}</b>'
                    f'<span class="hint"> — {_fr["slot"]} slot, placed size '
                    f'{_fit["placed_mm"][0]:.0f}×{_fit["placed_mm"][1]:.0f}×'
                    f'{_fit["placed_mm"][2]:.0f} mm in a '
                    f'{_fit["slot_mm"][0]:.0f}×{_fit["slot_mm"][1]:.0f}×'
                    f'{_fit["slot_mm"][2]:.0f} mm space '
                    f'({_fit["fill"]*100:.0f}% fill, best orientation)</span>'
                    '</div>', unsafe_allow_html=True)
                if _rs["deductions"]:
                    st.markdown('<p class="hint" style="margin:2px 0;">' +
                                " &nbsp;·&nbsp; ".join(
                                    f"−{p} {r}" for p, r in _rs["deductions"])
                                + '</p>', unsafe_allow_html=True)

                st.markdown("**What SolidWorks will say:**")
                for _m in _R["solidworks"]:
                    _mc2 = {"stop": "#ff5a52", "warn": "#ffd166",
                            "ok": "#5ad17a"}[_m["severity"]]
                    _ic = {"stop": "⛔", "warn": "⚠️", "ok": "✅"}[_m["severity"]]
                    st.markdown(
                        f'<div style="border:1px solid var(--line);'
                        f'border-left:4px solid {_mc2};border-radius:8px;'
                        f'padding:6px 10px;margin:3px 0;font-size:.88rem;">'
                        f'{_ic} {_m["text"]}</div>', unsafe_allow_html=True)
                if not _fr.get("had_nbx"):
                    # Should essentially never happen: the forecast assembles
                    # the car itself in the background. Only reachable if that
                    # build failed AND no prior geometry was cached.
                    st.caption("Clearance / interference checks were skipped "
                               "this run — the background car assembly failed "
                               "and no cached geometry was available. Re-run "
                               "the forecast to try again.")
                else:
                    _bits = []
                    if _fr.get("container"):
                        _bits.append(f"space taken as the {_fr['container']} "
                                     "interior (the dummy is a thin stand-in)")
                    if _fit.get("contained_in"):
                        _bits.append("nested inside "
                                     + ", ".join(_fit["contained_in"])
                                     + " — by design")
                    if _fit.get("tightest_neighbors"):
                        _bits.append("closest neighbours: " + ", ".join(
                            f"{n} ({g:.0f} mm)" for n, g in
                            _fit["tightest_neighbors"][:4]))
                    if _bits:
                        st.caption("  ·  ".join(_bits) + ".")

                st.markdown(f"**Under {_pf['load_case']}:**")
                _pm = st.columns(4)
                _pm[0].metric("Part mass", f"{_pf['mass_kg']:.2f} kg",
                              help=_pf["mass_note"])
                _dc = _pf["cg_shift_mm"]
                _pm[1].metric("Car CG shift",
                              f"{_dc[0]:+.1f}/{_dc[1]:+.1f}/{_dc[2]:+.1f} mm",
                              help="x/y/z shift of the whole-car CG when this "
                                   "mass lands at its slot centre.")
                _pm[2].metric("Per-mount load",
                              f"{_pf['per_mount_n']:.0f} N",
                              help=f"{_pf['inertial_force_n']:.0f} N inertial "
                                   f"over {_pf['n_mounts']} mounts.")
                _pm[3].metric("Lap-time feel", f"+{_pf['lap_delta_s']:.2f} s",
                              help=_pf["lap_note"])
                _ut = float(_pf["fastener_util"])
                st.progress(min(1.0, _ut),
                            text=f"Fastener utilisation {_ut*100:.0f}% — "
                                 + _pf["fastener_note"]
                                 + ("  ·  OVER — add mounts or step up the "
                                    "bolt" if _ut > 1.0 else ""))
                if _pf.get("capacity_proxy"):
                    _cx = _pf["capacity_proxy"]
                    st.caption(f"**{_cx['label']}:** {_cx['value']} — "
                               f"{_cx['note']}.")
