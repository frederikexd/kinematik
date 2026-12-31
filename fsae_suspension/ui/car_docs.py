# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/car_docs.py — the shared CAD and export panels under the 3D car
# ============================================================================
"""The foot of the Car tab: the shared CAD library, the fit forecast, the SES location pack and the Ansys export."""
from __future__ import annotations


def render(app, lib):
    """Draw the panels. `lib` is the team's CAD library (ui/shell.py)."""
    import streamlit as st
    get_shared_store = app.get_shared_store

    st.markdown("---")
    st.markdown("### 🗃️ CHASSIS DOCS & SHARED CAD")
    st.warning("⚠️ **LEADS ONLY** — To preserve stability, access restricted to LEADS ONLY",
               icon="🔒")
    st.caption("Everyone's CAD in one place, the SES location pack, and a "
               "ready-to-run ANSYS torsion deck — all from the shared 3D model.")

    # The Team CAD library is a CROSS-WORKSPACE shared surface: uploads,
    # deletions, and reads below (including the torsion-deck / SES exports
    # further down that reuse this handle) all go through the shared-scope
    # store, so a file dropped in one workspace shows up in every workspace's
    # library.
    _cad_store = get_shared_store()

    #  1 · Team CAD library
    from ui import car_library
    car_library.render(app, lib, _cad_store)

    #  1b · Fit forecast — will this CAD assemble, before anyone opens
    #       SolidWorks? The fast alternative to the 3D preview: pick a
    #       library file and get (a) a 0–100 "assembles-as-is" realism
    #       score with the deductions itemised, (b) the concrete messages
    #       SolidWorks will produce (Interference Detection hits, surface-
    #       body imports, mirrored parts, clearance flags) predicted from
    #       the mesh + this car's live slot envelopes — the car is
    #       assembled headlessly in the background on every run, so the
    #       checks never depend on the 3D tab having been opened — and (c) a
    #       performance overview under a chosen load case — mass, whole-car
    #       CG shift, per-mount fastener utilisation, lap-time feel, and a
    #       subsystem capacity proxy. Mesh-level forecast, not a mate
    #       solver: provenance is printed on every number.
    from ui import car_fit_forecast
    car_fit_forecast.render(app, lib, _cad_store)

    #  2 · SES location pack
    from ui import car_ses_pack
    car_ses_pack.render(app, lib, _cad_store)

    #  3 · Suspension → Ansys export
    from ui import car_ansys_export
    car_ansys_export.render(app, lib, _cad_store)
