# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/shell.py — what a tab still needs from the app file
# ============================================================================
"""The few helpers and colors that tabs share. The helpers still live in streamlit_app.py; the app passes them in as one `Shell`, so
a tab in ui/ never has to import the app file. Not a screen itself."""
from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass

#: Plot colors and layout shared by every tab.
PLOT_LAYOUT = dict(
    paper_bgcolor="rgba(0,0,0,0)", plot_bgcolor="#0e1216",
    font=dict(family="JetBrains Mono, monospace", color="#cdd6df", size=11),
    margin=dict(l=55, r=20, t=40, b=45),
    xaxis=dict(gridcolor="#1d242c", zerolinecolor="#33414e"),
    yaxis=dict(gridcolor="#1d242c", zerolinecolor="#33414e"),
    legend=dict(bgcolor="rgba(0,0,0,0)", font=dict(size=10)),
)
AMBER, CYAN, RED, DIM = "#ffb02e", "#37e0d0", "#ff5a52", "#8d99a6"


@dataclass(frozen=True)
class Shell:
    """The app's own helpers, by name (functions, unitless)."""
    #: the menu of tools at the top of a tab; returns the picked name
    feature_menu: Callable
    #: number box that follows the unit switch
    unum: Callable
    #: metric card that follows the unit switch
    umetric: Callable
    #: value with its unit, as text, in the chosen units
    uval: Callable
    #: a whole data series in the chosen units, for plots
    uconv_series: Callable
    #: save the integration ledger and share it
    publish_ledger: Callable
    #: hand report sections to the Documentation tab
    publish_doc_sections: Callable
    #: offer a part to the mesh and DXF export
    publish_export_geometry: Callable
    #: log an action for a subsystem
    record_activity: Callable
    #: log an action for one tool
    record_feature_activity: Callable
    #: the myth-buster note about what it can and cannot tell
    mb_disclaimer_banner: Callable
    #: one-line coordinate convention for exports
    kk_frame_tag: Callable
