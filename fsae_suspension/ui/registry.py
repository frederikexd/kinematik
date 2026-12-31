# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/registry.py — the Registry tab: every part, its CAD and its status
# ============================================================================
"""The Registry tab: the list of parts of the car, their CAD and whether they are ready. The rules are in suspension/registry.py."""
from __future__ import annotations

import os

#  🗂️  REGISTRY — the component "Source of Truth"                              #
#  Replaces the "here's a Drive link, sorry the folder's a mess" workflow with #
#  a dashboard that always shows the CURRENT, verified version of each part,   #
#  the numbers that matter (offset, mass, material…), who signed it off, and a #
#  one-click pull of the exact released file. Ingest parses real provenance    #
#  out of the CAD itself instead of just storing a blob.                       #
REGISTRY_PATH = os.path.join(os.getcwd(), "registry.json")


def render():
    """Draw the tab. Masses in kg, sizes in mm."""
    import json
    import os
    import streamlit as st
    from suspension import analytics as _axn

    st.markdown(
        '<div class="brand"><span class="mark">Registry</span>'
        '<span class="sub">Source of truth · released CAD</span></div>',
        unsafe_allow_html=True)

    st.markdown(
        '<div class="wt-intro"><div class="ic">◢</div><div>'
        '<p>One table, always current. Each component shows its <b>latest '
        'verified version</b>, the numbers that matter, who signed it off, and '
        'a one-click pull of the exact released file — so a part lives here, not '
        'in a Drive link buried in a chat.</p>'
        '<p>Add a version by dropping the CAD/assembly bundle (or pasting a '
        'link). KinematiK reads the provenance straight out of the file — model '
        'name, units, CAD system, author, FEA mesh — instead of just storing a '
        'blob.</p></div></div>',
        unsafe_allow_html=True)

    try:
        reg = _registry()
        rows = reg.summary_rows()

        # ----- headline metrics ------------------------------------------- #
        _verified = sum(1 for r in rows if r["status"] == "verified")
        _unver = sum(1 for r in rows if r["status"] in ("unverified", "empty"))
        _m1, _m2, _m3 = st.columns(3)
        _m1.markdown(
            f'<div class="metric"><div class="k">Components</div>'
            f'<div class="v">{len(rows)}</div></div>', unsafe_allow_html=True)
        _m2.markdown(
            f'<div class="metric"><div class="k">Verified current</div>'
            f'<div class="v" style="color:var(--cyan)">{_verified}</div></div>',
            unsafe_allow_html=True)
        _m3.markdown(
            f'<div class="metric"><div class="k">Needs sign-off</div>'
            f'<div class="v" style="color:var(--amber)">{_unver}</div></div>',
            unsafe_allow_html=True)

        st.markdown("")

        # ----- the dashboard table ---------------------------------------- #
        if not rows:
            st.markdown(
                '<div class="card"><b>No components yet.</b><br>'
                '<span class="hint">Add your first one below — start with the '
                'part everyone keeps re-sharing (the diff mount is a good '
                'first row).</span></div>', unsafe_allow_html=True)
        else:
            st.markdown("#### Current versions")
            for r in rows:
                cur = reg.get(r["comp_id"]).current()
                with st.container():
                    c_name, c_ver, c_status, c_act = st.columns([3, 2.4, 1.8, 1.4])
                    with c_name:
                        st.markdown(
                            f'**{r["name"]}**  '
                            f'<span class="tag">{r["subteam"]}</span>',
                            unsafe_allow_html=True)
                        if r["owner"]:
                            st.caption(f'Owner · {r["owner"]}')
                    with c_ver:
                        st.markdown(f'`{r["version"]}`')
                        # the specs that matter — shown inline as the golden record
                        if r["specs"]:
                            _spec_txt = "  ·  ".join(
                                f"**{k}** {v}" for k, v in r["specs"].items())
                            st.markdown(
                                f'<span class="hint">{_spec_txt}</span>',
                                unsafe_allow_html=True)
                    with c_status:
                        st.markdown(_status_tag(r["status"]),
                                    unsafe_allow_html=True)
                        if r["verified_by"]:
                            st.caption(f'{r["verified_by"]} · '
                                       f'{r["verified_on"][:10]}')
                    with c_act:
                        # one-click export: pull the verified bytes or open link
                        _bp = reg.blob_path(cur) if cur else None
                        if _bp and os.path.exists(_bp):
                            with open(_bp, "rb") as _fh:
                                if st.download_button(
                                    "⬇ Get file", _fh.read(),
                                    file_name=cur.blob_name or os.path.basename(_bp),
                                    key=f"dl_{r['comp_id']}",
                                    width='stretch'):
                                    _axn.engage("registry", "pull_file")
                                    _axn.complete("registry", "pull_file")
                        elif r["link"]:
                            st.link_button("↗ Open link", r["link"],
                                           width='stretch')
                        else:
                            st.caption("no file")
                    st.markdown(
                        '<hr style="border:none;border-top:1px solid var(--line);'
                        'margin:.35rem 0;">', unsafe_allow_html=True)

        _manage_component(reg, rows)

        # ----- export the whole registry ---------------------------------- #
        st.markdown("---")
        _ex1, _ex2 = st.columns([1, 3])
        with _ex1:
            _reg_json = json.dumps(
                {"components": [c.to_dict() for c in reg.components]}, indent=2)
            st.download_button("⬇ Registry (.json)", _reg_json,
                               file_name="registry.json",
                               mime="application/json",
                               key="reg_export",
                               width='stretch')
        with _ex2:
            st.caption("The registry persists to `registry.json` in the project "
                       "folder — commit it to the repo and the table travels "
                       "with the car. Stored CAD blobs live alongside it in "
                       "`registry_blobs/`.")

    except Exception as _reg_e:
        _axn.error("registry", _reg_e)
        st.error(f"The Registry hit an error: {_reg_e}")
        with st.expander("Details"):
            st.exception(_reg_e)


def _manage_component(reg, rows):
    """One component: its numbers, rules, versions and CAD (each number has its own unit)."""
    import streamlit as st
    from suspension import analytics as _axn, cad_ingest as ingest_mod

    # ----- per-component management ----------------------------------- #
    if rows:
        st.markdown("#### Manage a component")
        _names = {r["name"]: r["comp_id"] for r in rows}
        _sel_name = st.selectbox("Component", list(_names.keys()),
                                 key="reg_manage_sel")
        _cid = _names[_sel_name]
        _comp = reg.get(_cid)
        _cur = _comp.current()

        _mc1, _mc2 = st.columns([1.3, 1])
        with _mc1:
            # --- the golden-record specs editor ----------------------- #
            st.markdown("**Declared numbers** — the golden record")
            st.caption("These show on the dashboard. The diff-mount offset "
                       "lives here so nobody re-reads it off a chat message.")
            if _cur:
                _sk1, _sk2, _sk3 = st.columns([1.3, 1.3, .6])
                _new_k = _sk1.text_input("Name", key=f"spec_k_{_cid}",
                                         placeholder="Offset")
                _new_v = _sk2.text_input("Value", key=f"spec_v_{_cid}",
                                         placeholder="42.0 mm")
                _sk3.markdown("<div style='height:1.7rem'></div>",
                              unsafe_allow_html=True)
                if _sk3.button("Set", key=f"spec_set_{_cid}",
                               width='stretch'):
                    if _new_k.strip():
                        reg.set_spec(_cid, _cur.id, _new_k.strip(),
                                     _new_v.strip())
                        reg.save()
                        st.rerun()
                if _cur.specs:
                    for _k, _v in list(_cur.specs.items()):
                        _r1, _r2 = st.columns([4, .8])
                        _r1.markdown(f"`{_k}` → **{_v}**")
                        if _r2.button("✕", key=f"spec_del_{_cid}_{_k}"):
                            reg.set_spec(_cid, _cur.id, _k, "")
                            reg.save()
                            st.rerun()
            else:
                st.caption("Add a version first.")

            _val = _pass_fail_rules(_cid, _comp, _cur, reg)

        with _mc2:
            # --- sign-off -------------------------------------------- #
            st.markdown("**Sign-off**")
            if _cur:
                st.markdown(_status_tag(_cur.status),
                            unsafe_allow_html=True)
                _who = st.text_input("Verified by (lead)",
                                     value=_cur.verified_by,
                                     key=f"verby_{_cid}")
                if st.button("✓ Mark current version verified",
                             key=f"verify_{_cid}",
                             width='stretch'):
                    if _who.strip():
                        reg.verify_version(_cid, _cur.id, _who.strip())
                        reg.save()
                        st.success("Signed off and timestamped.")
                        st.rerun()
                    else:
                        st.warning("Name the lead who checked it first.")
                st.caption("Confirm with the subsystem lead before relying "
                           "on a part — sign-off records that you did.")

        # --- provenance + FEA read-out (ingest payoff) ---------------- #
        if _cur and (_cur.provenance or _cur.manifest):
            with st.expander("What KinematiK read out of this file", True):
                _prov = _cur.provenance or {}
                if _prov:
                    _pcols = st.columns(2)
                    _fields = [
                        ("Model", _prov.get("model_name")),
                        ("CAD system", _prov.get("cad_system")),
                        ("Units", _prov.get("units")),
                        ("Author", _prov.get("author")),
                        ("Exported", _prov.get("exported")),
                        ("Source folder", _prov.get("source_dir")),
                    ]
                    for _i, (_lab, _val) in enumerate(
                            [f for f in _fields if f[1]]):
                        _pcols[_i % 2].markdown(
                            f'<span class="hint">{_lab}</span><br>'
                            f'<code>{_val}</code>', unsafe_allow_html=True)
                # FEA studies found inside the bundle
                _man = _cur.manifest or {}
                _fea = [f for f in _man.get("files", [])
                        if f.get("parsed", {}).get("format", "").startswith(
                            "SW Simulation")]
                if _fea:
                    st.markdown("**FEA studies in this bundle**")
                    for _f in _fea:
                        _p = _f["parsed"]
                        if "nodes" in _p:
                            st.markdown(
                                f'<span class="tag good">{_f["name"]}</span> '
                                f'<span class="hint">{_p.get("nodes","?")} '
                                f'nodes · {_p.get("elements","?")} elements · '
                                f'solve {_p.get("solve_time","?")}</span>',
                                unsafe_allow_html=True)
                        else:
                            st.markdown(
                                f'<span class="tag">{_f["name"]}</span> '
                                f'<span class="hint">'
                                f'{_p.get("study","study")} · '
                                f'{_p.get("solver_mode","")}</span>',
                                unsafe_allow_html=True)
                if _man.get("kinds"):
                    _kt = " · ".join(f"{v} {k}"
                                     for k, v in _man["kinds"].items())
                    st.caption(f"Bundle · {_man.get('file_count', 0)} files "
                               f"· {ingest_mod.human_size(_man.get('total_bytes', 0))} "
                               f"· {_kt}")

        # --- version history ------------------------------------------ #
        _hist = _comp.history()
        if _hist:
            with st.expander(f"Version history ({len(_hist)} older)"):
                for _v in _hist:
                    _h1, _h2 = st.columns([4, 1])
                    _h1.markdown(
                        f'`{_v.label}` {_status_tag(_v.status)} '
                        f'<span class="hint">{_v.created[:16]}</span>',
                        unsafe_allow_html=True)
                    if _h2.button("Make current", key=f"mc_{_v.id}",
                                  width='stretch'):
                        reg.set_current(_cid, _v.id)
                        reg.save()
                        st.rerun()

    st.markdown("---")

    _link, _target, _upload, _ver_label, _ver_notes = _new_version_form(rows)

    if st.button("Add to registry", type="primary", key="reg_commit",
                 width='stretch'):
        # resolve / create the component
        if _target == "➕ New component…":
            _nm = (st.session_state.get("reg_new_name") or "").strip()
            if not _nm:
                st.warning("Name the component first.")
                st.stop()
            _comp_obj = reg.get_by_name(_nm) or reg.add_component(
                _nm,
                subteam=st.session_state.get("reg_new_team", "suspension"),
                owner=st.session_state.get("reg_new_owner", ""))
        else:
            _comp_obj = reg.get_by_name(_target)

        _kw = dict(label=_ver_label, notes=_ver_notes)
        if _upload is not None:
            _data = _upload.getvalue()
            _man = ingest_mod.ingest_bundle(_upload.name, _data)
            reg.store_blob(_data, _man["bundle_sha"], _upload.name)
            _kw.update(blob_sha=_man["bundle_sha"], blob_name=_upload.name,
                       provenance=_man["provenance"], manifest=_man)
            # auto-seed obvious specs from provenance so the row isn't empty
            _seed = {}
            _p = _man["provenance"]
            if _p.get("units"):
                _seed["Units"] = _p["units"]
            if _man.get("file_count"):
                _seed["Files"] = str(_man["file_count"])
            _kw["specs"] = _seed
        elif _link.strip():
            _kw.update(link=_link.strip())
        else:
            st.warning("Add a file or a link.")
            st.stop()

        _v = reg.add_version(_comp_obj.id, **_kw)
        reg.save()
        _axn.engage("registry", "add_version")
        _axn.complete("registry", "add_version")
        if _upload is not None and _v and _v.provenance.get("model_name"):
            st.success(f"Added — read “{_v.provenance['model_name']}” "
                       f"({_v.provenance.get('cad_system', 'CAD')}, "
                       f"{_man['file_count']} files). Set the verified "
                       f"offset above, then sign it off.")
        else:
            st.success("Added to the registry.")
        st.rerun()


def _new_version_form(rows):
    """Add a component or a new version of one (no units). Returns what was entered."""
    import datetime as _datetime
    import streamlit as st

    # ----- add a component / version ---------------------------------- #
    st.markdown("#### Add a version")
    _ac1, _ac2 = st.columns(2)
    with _ac1:
        _existing = ["➕ New component…"] + [r["name"] for r in rows]
        _target = st.selectbox("Component", _existing, key="reg_add_target")
        if _target == "➕ New component…":
            _new_name = st.text_input("New component name",
                                      placeholder="Differential Mount",
                                      key="reg_new_name")
            _new_team = st.selectbox(
                "Subteam",
                ["suspension", "powertrain", "aero", "electrics",
                 "cooling", "brakes", "chassis", "dataacq", "cost"],
                key="reg_new_team")
            _new_owner = st.text_input("Owner (optional)",
                                       key="reg_new_owner")
        _ver_label = st.text_input(
            "Version label",
            value="Rev " + _datetime.date.today().strftime("%b %d %Y"),
            key="reg_ver_label")
        _ver_notes = st.text_area("Notes (optional)", key="reg_ver_notes",
                                  height=70)

    with _ac2:
        _mode = st.radio("Where's the file?",
                         ["Upload CAD bundle", "Just a link"],
                         key="reg_file_mode", horizontal=True)
        _upload = None
        _link = ""
        if _mode == "Upload CAD bundle":
            _upload = st.file_uploader(
                "Drop a .zip of the folder, or a single CAD file",
                type=["zip", "sldprt", "sldasm", "slddrw", "igs", "iges",
                      "step", "stp", "stl", "obj", "glb", "x_t", "x_b"],
                key="reg_upload",
                help="A zip of the whole released folder is ideal — "
                     "KinematiK parses every file inside it.")
            st.caption("Bytes are stored locally (content-addressed) so the "
                       "exact released file is always one click away.")
        else:
            _link = st.text_input("Link (Drive, etc.)",
                                  placeholder="https://drive.google.com/…",
                                  key="reg_link")
    return _link, _target, _upload, _ver_label, _ver_notes


def _pass_fail_rules(_cid, _comp, _cur, reg):
    """The rules that decide the status on the front page (each in the unit of its number)."""
    import re
    import streamlit as st

    # --- status-dashboard rules (the metadata validator) ------ #
    st.markdown("**Pass/fail rules** — drives the front-page status")
    st.caption("Declare what “OK” means for the numbers above. No "
               "CAD parsing — just number-vs-threshold. These turn "
               "the home page red or green.")
    from suspension import status_dashboard as _sd_mod
    _rules = list(_comp.rules or [])
    # existing rules with delete
    for _ri, _rule in enumerate(_rules):
        _rc1, _rc2 = st.columns([5, .8])
        _tgt = _rule.get("value")
        _tgt_s = (f"[{_tgt[0]}, {_tgt[1]}]"
                  if isinstance(_tgt, (list, tuple)) else _tgt)
        _rc1.markdown(
            f'`{_rule.get("param")}` **{_rule.get("op")}** '
            f'{_tgt_s} {_rule.get("unit","")}')
        if _rc2.button("✕", key=f"rule_del_{_cid}_{_ri}"):
            _rules.pop(_ri)
            reg.set_rules(_cid, _rules)
            reg.save()
            st.rerun()
    # add a rule
    #
    # The Parameter used to be a bare text box, matched against the
    # spec keys with an exact, case-sensitive lookup. Typing "mass"
    # here when the spec says "Mass" produced a check that could
    # never resolve — permanently amber, with the number sitting in
    # the row above. Offer the declared keys instead, so the common
    # path can't mistype; keep a free-text escape for rules written
    # before the number exists.
    _declared = sorted((_cur.specs or {}).keys()) if _cur else []
    _NEW = "➕ other (type it)"
    _rk1, _rk2, _rk3, _rk4 = st.columns([1.5, .9, 1.2, .7])
    if _declared:
        _pick = _rk1.selectbox(
            "Parameter", _declared + [_NEW],
            key=f"rule_pick_{_cid}", label_visibility="collapsed")
        _param = ("" if _pick == _NEW else _pick)
        if _pick == _NEW:
            _param = st.text_input(
                "Parameter name", key=f"rule_p_{_cid}",
                placeholder="Weight",
                help="No number declared for this yet — the check "
                     "stays amber until one is entered under "
                     "Declared numbers with this exact name.")
    else:
        _param = _rk1.text_input("Parameter", key=f"rule_p_{_cid}",
                                 placeholder="Weight",
                                 label_visibility="collapsed")
    _op = _rk2.selectbox("op", ["<=", "<", ">=", ">", "==", "between"],
                         key=f"rule_op_{_cid}",
                         label_visibility="collapsed")
    _val = _rk3.text_input("value", key=f"rule_v_{_cid}",
                           placeholder="2.5  or  41,43",
                           label_visibility="collapsed")
    _rk4.markdown("<div style='height:.1rem'></div>",
                  unsafe_allow_html=True)
    if _rk4.button("Add", key=f"rule_add_{_cid}",
                   width='stretch'):
        if _param.strip() and _val.strip():
            if _op == "between":
                _parts = [p for p in re.split(r"[,\s]+", _val.strip())
                          if p]
                try:
                    _value = [float(_parts[0]), float(_parts[1])]
                except (ValueError, IndexError):
                    _value = None
            else:
                _value = _sd_mod.coerce_number(_val)
            if _value is not None:
                _rules.append({
                    "param": _param.strip(), "op": _op,
                    "value": _value, "unit": "",
                    "label": _param.strip()})
                reg.set_rules(_cid, _rules)
                reg.save()
                st.rerun()
            else:
                st.warning("Enter a number (or two for 'between').")
    # quick-add from templates
    _tpl = st.selectbox(
        "Quick-add a standard rule",
        ["—"] + list(_sd_mod.DEFAULT_RULE_TEMPLATES.keys()),
        key=f"rule_tpl_{_cid}")
    if _tpl != "—" and st.button("Add standard rule",
                                 key=f"rule_tpl_add_{_cid}"):
        _rules.append(_sd_mod.template_for(_tpl))
        reg.set_rules(_cid, _rules)
        reg.save()
        st.rerun()
    return _val


def _registry():
    """Load (once per rerun) the on-disk registry into session state."""
    from suspension import registry as registry_mod

    reg = registry_mod.Registry(REGISTRY_PATH)
    return reg


def _status_tag(status):
    cls = {"verified": "good", "unverified": "warn",
           "superseded": "bad", "empty": "tag"}.get(status, "tag")
    label = {"verified": "✓ Verified", "unverified": "● Unverified",
             "superseded": "↩ Superseded", "empty": "○ No file"}.get(
                 status, status)
    return f'<span class="tag {cls}">{label}</span>'
