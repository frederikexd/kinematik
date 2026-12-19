# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/datum_check.py — the datum check in the hardpoint importer
# ============================================================================
"""Datum check on an imported corner. All checks live in suspension/datum_check.py; this module reads the three
stated numbers, shows the findings and applies the shift when asked."""
from __future__ import annotations

from suspension import datum_check as _dc


def render(res, hpi_mod, key: str = "_hpi"):
    """Check the imported corner's height and lateral datums, and shift the points in place when asked.

    Loaded tire radius, ride height and track are in mm; 0 means unknown, so a check that needs it is skipped. A
    shift changes res.mapped and res.details, so the preview table and the Apply button both use the shifted points.
    key prefixes the widget keys, one per importer.
    """
    import streamlit as st
    st.session_state.setdefault(key + "_radius", 0.0)
    st.session_state.setdefault(key + "_ride", 0.0)
    st.session_state.setdefault(key + "_track", 0.0)
    _d1, _d2, _d3 = st.columns(3)
    _radius = _d1.number_input("Loaded tire radius (mm, 0 = unknown)", min_value=0.0, step=1.0, key=key + "_radius",
                               help="Wheel centre to ground with the car at static load.")
    _ride = _d2.number_input("Static ride height (mm, 0 = unknown)", min_value=0.0, step=1.0, key=key + "_ride",
                             help="Ground to the chassis floor at static load.")
    _track = _d3.number_input("Track of this axle (mm, 0 = unknown)", min_value=0.0, step=1.0, key=key + "_track",
                              help="Contact patch to contact patch, for the axle this corner is on.")
    _rep = _dc.check(res.mapped, loaded_radius_mm=_radius, ride_height_mm=_ride, track_mm=_track)
    for _lvl, _pt, _msg, _fix in _rep.findings:
        _show = {"fail": st.error, "warn": st.warning}.get(_lvl, st.success)
        _show(" ".join(s for s in ("Datum check:", _msg, _fix) if s))
    st.caption(_dc.PROVENANCE)
    if _rep.z_shift_mm is not None or _rep.y_shift_mm is not None:
        if st.checkbox("Apply the suggested datum shift to these points", key=key + "_datum_fix"):
            res.mapped = _dc.shift(res.mapped, _rep.z_shift_mm, _rep.y_shift_mm)
            res.details = [hpi_mod.MappedPoint(d.key, d.raw, tuple(res.mapped[d.key])) for d in res.details]
            res.warnings.append(_dc.shift_note(_rep.z_shift_mm, _rep.y_shift_mm))
            st.caption(res.warnings[-1])
