# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/car_library.py — the shared CAD library, in the Car tab
# ============================================================================
"""The team's CAD library: publish a file, find and download everyone else's, and put it on the 3D car."""
from __future__ import annotations


def render(app, lib, _cad_store):
    """Draw the panel. `_cad_store` is the store all workspaces share. File sizes in MB, positions in mm."""
    import base64 as _b64
    import streamlit as st
    from suspension import cad_share as cadshare_mod
    from suspension import project as project_mod
    save_store = app.save_store
    _lib_autosync = lib.lib_autosync
    _cad_download = lib.cad_download
    _do_rerun = lib.do_rerun
    _lib_eject_cad = lib.lib_eject_cad
    _lib_inject_cad = lib.lib_inject_cad
    _lib_injected_ids = lib.lib_injected_ids
    _lib_is_sld = lib.lib_is_sld
    _lib_parseable = lib.lib_parseable
    _store_cad_files = lib.store_cad_files
    _store_cad_subsystems = lib.store_cad_subsystems

    with st.expander("🗄️ Team CAD library — a place to find everyone else's "
                     "SolidWorks files", expanded=False):
        st.caption("Publish STEP / SLDPRT / SLDASM / STL / DXF / PNG etc. "
                   f"(up to {cadshare_mod.CAD_EMBED_LIMIT_BYTES // (1024*1024)} MB "
                   "embedded, or share a link for big assemblies). Everyone can "
                   "browse, filter, and download.")

        _SUBSYS_TAGS = ["general", "suspension", "chassis", "aero", "ev",
                        "accumulator", "electronics", "SES", "powertrain",
                        "brakes", "bodywork"]

        _pub = st.columns([2.2, 1.3, 1.5])
        _up = _pub[0].file_uploader(
            "File to publish",
            type=["step", "stp", "sldprt", "sldasm", "stl", "dxf", "dwg",
                  "igs", "iges", "png", "jpg", "jpeg", "pdf", "x_t", "x_b",
                  "f3d", "3mf", "obj"],
            key="cad_pub_file")
        _pub_sub = _pub[1].selectbox("Subsystem", _SUBSYS_TAGS, key="cad_pub_sub")
        _pub_who = _pub[2].text_input("Your name", key="cad_pub_who")
        _pub_note = st.text_input("Note (optional)", key="cad_pub_note",
                                  placeholder="e.g. rev C, matches drawing 204-A")

        _big_link = st.text_input(
            "…or share a LINK to a big assembly (GrabCAD / Drive / OneDrive)",
            key="cad_pub_link",
            placeholder="https://…  (use this when the file is over the size cap)")

        if st.button("Publish to library", type="primary", key="cad_pub_btn"):
            try:
                if _up is not None:
                    _bytes = _up.getvalue()
                    if not cadshare_mod.within_embed_limit(len(_bytes)):
                        st.error(
                            f"{_up.name} is {cadshare_mod.human_size(len(_bytes))} — "
                            f"over the {cadshare_mod.CAD_EMBED_LIMIT_BYTES//(1024*1024)} MB "
                            "embed cap. Share it as a link instead (paste a URL above "
                            "and publish without a file).")
                    else:
                        _new_cad = project_mod.CADFile(
                            name=_up.name, subsystem=_pub_sub,
                            uploader=_pub_who.strip(), kind="file",
                            data_b64=_b64.b64encode(_bytes).decode("ascii"),
                            size_bytes=len(_bytes), note=_pub_note.strip())
                        _cad_store.add_cad_file(_new_cad)
                        # Adding a file can't overwrite anyone's work, so a
                        # version conflict is resolved by reloading the latest
                        # project and adding the file on top of it, once.
                        _first_ok = _cad_store.save()
                        if not _first_ok and _cad_store.save_conflict:
                            _cad_store.reload_latest()
                            _cad_store.add_cad_file(_new_cad)
                        _persisted = _first_ok or save_store(_cad_store)
                        # Library ⇄ 3D model bridge: place it on the car too.
                        _msg3d = ""
                        try:
                            _newest = _store_cad_files(_cad_store, None)[0]
                            _ok3d, _msg3d = _lib_inject_cad(_newest)
                            _msg3d = "  \n" + _msg3d
                        except Exception:
                            pass
                        _tail = ("" if _persisted else
                                 "  \n_In the library for everyone this session; "
                                 "the cross-session save is degraded (see the "
                                 "warning above) but your file is not lost._")
                        if getattr(_cad_store, "cad_offload_error", None):
                            _tail += ("  \n_Stored inside the project rather than in "
                                      "file storage (" + _cad_store.cad_offload_error
                                      + "); run docs/sql/cad_storage.sql once to "
                                      "enable it._")
                        st.success(f"Published {_up.name} "
                                   f"({cadshare_mod.human_size(len(_bytes))})."
                                   + _msg3d + _tail)
                        _do_rerun()
                elif _big_link.strip():
                    _nm = _big_link.strip().rstrip("/").split("/")[-1] or "assembly link"
                    _cad_store.add_cad_file(project_mod.CADFile(
                        name=_nm, subsystem=_pub_sub, uploader=_pub_who.strip(),
                        kind="link", link=_big_link.strip(), size_bytes=0,
                        note=_pub_note.strip()))
                    save_store(_cad_store)
                    st.success("Shared the link in the library.")
                    _do_rerun()
                else:
                    st.warning("Choose a file or paste a link first.")
            except Exception as _ce:
                st.error(f"Couldn't publish: {_ce}")

        st.markdown("##### Library")
        _all_files = _store_cad_files(_cad_store, None)
        if not _all_files:
            st.info("Nothing shared yet. Be the first to publish a file above.")
        else:
            try:
                _lib_autosync(_cad_store)   # model mirrors the library
            except Exception:
                pass
            _injected = _lib_injected_ids()
            _meshable = [f for f in _all_files if _lib_parseable(f)]
            _pending = [f for f in _meshable if f.id not in _injected]
            st.caption("🧩 **Quick assembly:** every meshable file here "
                       "(STEP/STL/OBJ/GLB) can be placed on the full-car 3D "
                       "model — it snaps into its subsystem's slot, replaces "
                       "that dummy, and the remaining dummies keep the car "
                       "whole until their CAD arrives. A chassis upload "
                       "re-proportions the entire car around the real tub. "
                       "Preview only — it feeds no calculation.")
            if _pending and st.button(
                    f"🧩 Assemble library on the 3D model "
                    f"({len(_pending)} file(s) to place)",
                    key="cad_lib_assemble_all"):
                _oks, _fails = 0, []
                for _pf in _pending:
                    _okp, _msgp = _lib_inject_cad(_pf)
                    if _okp:
                        _oks += 1
                    else:
                        _fails.append(_msgp)
                if _oks:
                    st.success(f"Placed {_oks} part(s) on the 3D model — open "
                               "the 3D Model tab to see the assembly.")
                for _fm in _fails:
                    st.warning(_fm)
                if _oks:
                    _do_rerun()
            _subs = ["(all)"] + _store_cad_subsystems(_cad_store)
            _filt = st.selectbox("Filter by subsystem", _subs, key="cad_lib_filter")
            _files_shown = (_all_files if _filt == "(all)"
                      else _store_cad_files(_cad_store, _filt))
            st.caption(f"{len(_files_shown)} of {len(_all_files)} file(s)")
            for _cf in _files_shown:
                _row = st.columns([2.8, 1.2, 1.1, 1.0, 1.1, 0.8])
                _meta = f"`{_cf.subsystem}`"
                if _cf.uploader:
                    _meta += f" · {_cf.uploader}"
                if _cf.note:
                    _meta += f" · _{_cf.note}_"
                _row[0].markdown(f"**{_cf.name}**  \n{_meta}")
                _row[1].caption(str(getattr(_cf, "ts", "") or "").replace("T", " "))
                if _cf.kind == "link":
                    _row[2].markdown(f"[open link]({_cf.link})")
                else:
                    _row[2].caption(cadshare_mod.human_size(_cf.size_bytes))
                    try:
                        _cad_download(_row[3], _cad_store, _cf, f"cad_dl_{_cf.id}")
                    except Exception:
                        _row[3].caption("—")
                # Library ⇄ 3D bridge controls for this file.
                if _cf.id in _injected:
                    if _row[4].button("On car ✓ (remove)",
                                      key=f"cad_3d_off_{_cf.id}",
                                      help="Take this part off the 3D model — "
                                           "its dummy placeholder returns."):
                        _lib_eject_cad(_cf.id)
                        _do_rerun()
                elif _lib_parseable(_cf):
                    if _row[4].button("→ 3D model", key=f"cad_3d_on_{_cf.id}",
                                      help="Snap this part into its slot on "
                                           "the full-car 3D model."):
                        _ok1, _msg1 = _lib_inject_cad(_cf)
                        (st.success if _ok1 else st.warning)(_msg1)
                        if _ok1:
                            _do_rerun()
                elif _lib_is_sld(_cf):
                    _row[4].caption("SLDPRT/SLDASM — export STEP "
                                    "(File ▸ Save As) for the real shape")
                elif _cf.kind != "link":
                    _row[4].caption("STEP to view in 3D")
                if _row[5].button("Remove", key=f"cad_rm_{_cf.id}"):
                    _lib_eject_cad(_cf.id)
                    _cad_store.remove_cad_file(_cf.id)
                    save_store(_cad_store)
                    _do_rerun()
