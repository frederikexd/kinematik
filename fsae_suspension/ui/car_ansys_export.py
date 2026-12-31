# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/car_ansys_export.py — suspension points and a torsion deck for Ansys
# ============================================================================
"""Hardpoints as CSV and a BEAM188 torsion deck for Ansys APDL."""
from __future__ import annotations


def render(app, lib, _cad_store):
    """Draw the panel. Coordinates in mm; the deck lists its own units."""
    import base64 as _b64
    import streamlit as st
    from suspension import MATERIALS
    from suspension import cad_share as cadshare_mod
    from suspension import project as project_mod
    from suspension import tubeframe as tf_mod
    save_store = app.save_store
    _cad_download = lib.cad_download
    _do_rerun = lib.do_rerun
    _store_cad_files = lib.store_cad_files

    with st.expander("🧮 Suspension → Ansys export — hardpoints CSV + BEAM188 "
                     "APDL torsion deck", expanded=False):
        st.caption("Live hardpoints CSV plus a generated APDL .inp deck "
                   "(BEAM188 line bodies, tube section & material from the "
                   "Compliance tab, frame tubes auto-included if a Frame "
                   "Planner frame is loaded).")

        _hp_now = st.session_state.get("hp", {}) or {}
        if not _hp_now:
            st.info("No hardpoints in the session yet — set geometry on the "
                    "suspension tabs first.")
        else:
            # Section + material from the Compliance tab (fallback to the FSAE
            # default 3/4\" 4130, 0.9 mm if that tab hasn't been visited).
            _mat_name = st.session_state.get("comp_mat", "Steel 4130")
            _od_mm = float(st.session_state.get("comp_od", 19.05))
            _wall_mm = float(st.session_state.get("comp_wall", 0.9))
            _mat = MATERIALS.get(_mat_name)
            _E_pa = (float(_mat.E) * 1e6) if _mat else 205e9   # MPa -> Pa
            _rho = float(getattr(_mat, "rho", 7850.0)) if _mat else 7850.0

            _section = cadshare_mod.BeamSection(od_m=_od_mm * 1e-3,
                                                wall_m=_wall_mm * 1e-3)
            _material = cadshare_mod.BeamMaterial(
                name=_mat_name, E_pa=_E_pa, rho_kg_m3=_rho)

            # Frame Planner frame, if one is loaded (shared session state).
            _frame_obj = None
            _fd = st.session_state.get("tf_frame")
            if _fd:
                try:
                    _frame_obj = tf_mod.FrameGraph.from_dict(_fd)
                except Exception:
                    _frame_obj = None

            _counts = cadshare_mod.apdl_counts(_hp_now, frame=_frame_obj)
            _msg = (f"Section: {_mat_name}, OD {_od_mm:g} mm × {_wall_mm:g} mm "
                    f"wall. Will generate **{_counts['links']} suspension links**")
            if _counts["frame_tubes"]:
                _msg += f" + **{_counts['frame_tubes']} frame tubes**"
            else:
                _msg += " (no frame loaded — load one in Frame Planner to include it)"
            _msg += f", {_counts['keypoints']} keypoints."
            st.markdown(_msg)

            _hp_csv = cadshare_mod.hardpoints_csv(_hp_now)
            try:
                _deck = cadshare_mod.build_apdl_deck(
                    _hp_now, _section, _material, frame=_frame_obj,
                    title=f"KinematiK torsional stiffness — {_cad_store.team_name}")
            except Exception as _ae:
                _deck = None
                st.error(f"Couldn't build the APDL deck: {_ae}")

            _ec = st.columns(2)
            _ec[0].download_button("Download hardpoints CSV", data=_hp_csv,
                                   file_name="hardpoints.csv", key="ans_hp_dl")
            if _deck is not None:
                _ec[1].download_button("Download APDL deck (.inp)", data=_deck,
                                       file_name="torsional_stiffness.inp",
                                       key="ans_inp_dl")

            _pc = st.columns(2)
            if _pc[0].button("Publish hardpoints CSV to library (suspension)",
                             key="ans_hp_pub"):
                _cad_store.add_cad_file(project_mod.CADFile(
                    name="hardpoints.csv", subsystem="suspension", kind="file",
                    data_b64=_b64.b64encode(_hp_csv.encode()).decode("ascii"),
                    size_bytes=len(_hp_csv), note="live hardpoints export"))
                save_store(_cad_store)
                st.success("Published hardpoints.csv under suspension.")
                _do_rerun()
            if _deck is not None and _pc[1].button(
                    "Publish APDL deck to library (suspension)", key="ans_inp_pub"):
                _cad_store.add_cad_file(project_mod.CADFile(
                    name="torsional_stiffness.inp", subsystem="suspension",
                    kind="file",
                    data_b64=_b64.b64encode(_deck.encode()).decode("ascii"),
                    size_bytes=len(_deck), note="BEAM188 torsion deck"))
                save_store(_cad_store)
                st.success("Published torsional_stiffness.inp under suspension.")
                _do_rerun()

            if _deck is not None:
                with st.expander("Preview the APDL deck", expanded=False):
                    st.code(_deck, language="text")

            st.markdown("**Suspension CAD feed** (library, filtered to suspension):")
            _susp_files = _store_cad_files(_cad_store, "suspension")
            if not _susp_files:
                st.caption("No suspension CAD shared yet — publish the CSV/deck "
                           "above, or drop a wishbone STEP in the Team CAD library.")
            else:
                for _sf in _susp_files:
                    _sr = st.columns([3.5, 1.4, 1.1])
                    _sr[0].markdown(f"**{_sf.name}**"
                                    + (f" · _{_sf.note}_" if _sf.note else ""))
                    if _sf.kind == "link":
                        _sr[1].markdown(f"[open link]({_sf.link})")
                    else:
                        _sr[1].caption(cadshare_mod.human_size(_sf.size_bytes))
                        try:
                            _cad_download(_sr[2], _cad_store, _sf, f"ans_feed_dl_{_sf.id}")
                        except Exception:
                            _sr[2].caption("—")
