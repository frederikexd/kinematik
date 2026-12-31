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
    #: metric card with a label, a value and its unit
    metric: Callable
    #: the project store of this session
    get_store: Callable
    #: the store the whole team shares
    get_shared_store: Callable
    #: save the store, and say so when that fails
    save_store: Callable
    #: write a decision to the project log
    log_decision_now: Callable
    #: the shop and process library of a subsystem
    render_process_library: Callable
    #: slider that follows the unit switch
    uslider: Callable
    #: the CAD upload of a subsystem
    subsystem_cad_import: Callable
    #: is this tab open, or does its data still have to be set up?
    tab_should_run: Callable
    #: the integration document of this session
    doc_ledger: Callable
    #: load the integration document once per session
    load_doc_ledger_from_store: Callable
    #: the plots that go into a report
    collect_report_figures: Callable
    #: a file name for a report
    report_slug: Callable
    #: what the verdicts can and cannot tell
    vc_disclaimer: Callable
    #: loads on the rocker mounts (N)
    rocker_mount_table: Callable
    #: the hardpoint editor (mm)
    render_geometry_editor: Callable
    #: leave the rocker table out of the report
    drop_rocker_table_capture: Callable
    #: the verdict of every subsystem
    vc_collect: Callable
    #: the myth check of one subsystem
    render_myth_check: Callable
    #: rerun the app
    do_rerun: Callable
    #: open the team's shared store
    make_shared_store: Callable
    #: open this workspace's store
    make_store: Callable
    #: short fingerprint of some text
    hashlib_sig: Callable
    #: the team name on a report
    report_org_name: Callable
    #: the few car numbers a tab needs, editable in place
    render_car_basics: Callable
    #: the workspace that is open
    active_workspace_ctx: Callable
    #: is there a store the whole team shares?
    shared_scope_active: Callable
    #: what was logged for a subsystem, as report sections
    activity_sections: Callable
    #: the title of a report
    report_title: Callable


@dataclass(frozen=True)
class CadLibrary:
    """The team's CAD library, by name (functions, unitless unless noted). Saving and loading stays in streamlit_app.py."""
    #: container for the part tools; hidden when they are switched off
    part_tools_slot: Callable
    #: put new library files on the car, take deleted ones off
    lib_autosync: Callable
    #: line the drawn car up with the CAD on it
    lib_snap_overrides: Callable
    #: download button that keeps the file bytes out of the session
    cad_download: Callable
    #: rerun the app
    do_rerun: Callable
    #: take a library file off the car
    lib_eject_cad: Callable
    #: put a library file on the car
    lib_inject_cad: Callable
    #: which library files are on the car
    lib_injected_ids: Callable
    #: is it a SolidWorks file?
    lib_is_sld: Callable
    #: can this file be drawn?
    lib_parseable: Callable
    #: which part of the car a file stands for
    lib_slot_for: Callable
    #: size and position of a slot on the car (mm)
    cad_slot_target: Callable
    #: the drawn car as boxes (mm)
    fitfc_car_boxes: Callable
    #: the files in a store
    store_cad_files: Callable
    #: the subsystems that have files in a store
    store_cad_subsystems: Callable
