# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/car.py — the Car tab: the 3D car, its heatmap and the shared CAD panels
# ============================================================================
"""The Car tab: the full 3D car (ui/car3d.py) or its heatmap (ui/car_heatmap.py), and below it the shared CAD panels (ui/car_docs.py)."""
from __future__ import annotations


def render(app, lib, kin, topo_labels):
    """Draw the tab. `lib` is the team's CAD library (ui/shell.py), `kin` the suspension solution, `topo_labels` the names of the
    suspension types."""
    import streamlit as st

    view = st.session_state.get("model3d_view", "Full car")
    if view == "Full car":
        from ui import car3d
        car3d.render(app, lib, kin, topo_labels)
    if view == "Heatmap":
        from ui import car_heatmap
        car_heatmap.render(app, kin, topo_labels)
    from ui import car_docs
    car_docs.render(app, lib)
