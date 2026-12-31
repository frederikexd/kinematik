# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================

"""
KinematiK — open-source Formula SAE suspension design studio.

Edit hardpoints live for any suspension topology — double wishbone, MacPherson,
multi-link, trailing/semi-trailing arm, solid axle, twist-beam, truck steer, or a
free-form linkage — and watch the kinematics (camber gain, bump steer, caster,
KPI, scrub) and the vehicle-level consequences (roll-centre migration, lateral
load transfer, grip balance) update together. Built for the FSAE garage where
OptimumK / ADAMS budgets don't reach.

Run:  streamlit run app.py
"""

import gc
import copy
import json
import os
import re
import html as _html
import tempfile
import importlib
import datetime as _datetime
import streamlit as st

# First Streamlit command — the page frame (title, layout, sidebar chrome) is
# on screen before ANY engineering package is evaluated.
st.set_page_config(page_title="KinematiK · FSAE Vehicle Design Studio",
                   page_icon="◢", layout="wide",
                   initial_sidebar_state="expanded")

gc.collect()


def _drop_stale_suspension_modules() -> bool:
    """After a code update the server can keep the old `suspension` and `ui` modules in
    memory, so a name the new app imports looks missing (ImportError). If any loaded
    module's file changed since the last run, drop both packages so they are re-imported
    as one consistent version, and clear the caches built from the old code."""
    import sys
    stamps = {}
    for name, mod in list(sys.modules.items()):
        if name.split(".")[0] in ("suspension", "ui"):
            path = getattr(mod, "__file__", None)
            try:
                stamps[name] = os.path.getmtime(path) if path else None
            except OSError:
                stamps[name] = None
    previous = getattr(sys, "_kinematik_module_stamps", None)
    # Stamps without "ui watched" come from a version that did not look at ui/: start fresh once.
    stale = previous is not None and ("ui watched" not in previous or any(
        name in previous and previous[name] != stamp for name, stamp in stamps.items()))
    if stale:
        for name in stamps:
            sys.modules.pop(name, None)
        st.cache_data.clear()
        st.cache_resource.clear()
        stamps = {}
    sys._kinematik_module_stamps = {**stamps, "ui watched": None}
    return stale


_drop_stale_suspension_modules()

# Private mode (`kinematik-local`, suspension/private_mode.py): before anything else can open a connection, refuse
# every connection and name lookup that is not for this computer. A no-op unless KINEMATIK_PRIVATE=1.
from suspension import private_mode as _private_mode   # noqa: E402  stdlib only
_PRIVATE = _private_mode.install_network_guard()

# --------------------------------------------------------------------------- #
#  Feature flag: part-import / part-drop tools.
#
#  Hides the per-subsystem "Import … CAD / sketch — shows on the full car
#  instantly" expanders AND the two PART TOOLS expanders ("Drop your part on
#  the car …" and "Waiting on a part? Place a stand-in …"). Off by default.
#  Set env KINEMATIK_SHOW_PART_TOOLS=1 (or st.secrets["show_part_tools"]=true)
#  to bring them back without touching code.
# --------------------------------------------------------------------------- #
def _part_tools_enabled():
    if os.environ.get("KINEMATIK_SHOW_PART_TOOLS", "").strip().lower() in (
            "1", "true", "yes", "on"):
        return True
    try:
        return bool(st.secrets.get("show_part_tools", False))
    except Exception:
        return False


_PART_TOOLS_HIDE_CSS_DONE = False


def _part_tools_slot(key):
    """Keyed container for a PART TOOLS block; hidden via CSS when the flag is
    off (body still runs, so shared session_state stays intact)."""
    global _PART_TOOLS_HIDE_CSS_DONE
    slot = st.container(key=key)
    if not _part_tools_enabled() and not _PART_TOOLS_HIDE_CSS_DONE:
        st.markdown(
            "<style>"
            ".st-key-parttool_drop, .st-key-parttool_wait, "
            ".st-key-parttool_heading{display:none !important;}"
            "</style>", unsafe_allow_html=True)
        _PART_TOOLS_HIDE_CSS_DONE = True
    return slot

# --------------------------------------------------------------------------- #
#  Lazy import layer.
#
#  Every heavyweight dependency (numpy, plotly, and the ~35 suspension.*
#  subsystem modules) is bound to a proxy that performs the real import on
#  FIRST attribute access, then delegates forever after via sys.modules — a
#  single extra __getattr__ hop, no re-import. Nothing below this block pays
#  an import cost at script-parse time, so the UI shell paints instantly and a
#  rerun only loads the modules the touched code path actually exercises.
#  Every existing call site (`tf_mod.FrameGraph`, `go.Scatter3d`,
#  `VehicleParams(**kw)`, `MATERIALS.keys()`…) keeps its exact spelling.
# --------------------------------------------------------------------------- #
class _LazyModule:
    """Import-on-first-touch stand-in for `import name as alias`."""
    __slots__ = ("_name", "_mod", "_post")

    def __init__(self, name, post=None):
        object.__setattr__(self, "_name", name)
        object.__setattr__(self, "_mod", None)
        object.__setattr__(self, "_post", post)

    def _load(self):
        mod = object.__getattribute__(self, "_mod")
        if mod is None:
            mod = importlib.import_module(object.__getattribute__(self, "_name"))
            object.__setattr__(self, "_mod", mod)
            post = object.__getattribute__(self, "_post")
            if post is not None:
                object.__setattr__(self, "_post", None)  # run exactly once
                try:
                    post(mod)
                except Exception:
                    pass
        return mod

    def __getattr__(self, item):
        # Never let a missing dunder trigger a real import: attribute probes for
        # special methods (e.g. copy/pickle/inspect doing hasattr(mod, "__x__"))
        # must raise AttributeError cheaply, not import a possibly-broken module.
        if item.startswith("__") and item.endswith("__"):
            raise AttributeError(item)
        return getattr(self._load(), item)

    def __repr__(self):
        return f"<lazy module {object.__getattribute__(self, '_name')!r}>"


class _LazySymbol:
    """Import-on-first-touch stand-in for `from module import name`.
    Forwards call / attribute / item / containment / iteration, which covers
    every usage pattern of these symbols in this file (class construction,
    classmethod access, dict .keys()/[]/in)."""
    __slots__ = ("_modname", "_attr", "_obj")

    def __init__(self, modname, attr):
        object.__setattr__(self, "_modname", modname)
        object.__setattr__(self, "_attr", attr)
        object.__setattr__(self, "_obj", None)

    def _load(self):
        obj = object.__getattribute__(self, "_obj")
        if obj is None:
            mod = importlib.import_module(object.__getattribute__(self, "_modname"))
            obj = getattr(mod, object.__getattribute__(self, "_attr"))
            object.__setattr__(self, "_obj", obj)
        return obj

    def __call__(self, *a, **kw):      return self._load()(*a, **kw)
    def __getattr__(self, item):       return getattr(self._load(), item)
    def __getitem__(self, key):        return self._load()[key]
    def __contains__(self, key):       return key in self._load()
    def __iter__(self):                return iter(self._load())
    def __len__(self):                 return len(self._load())
    def __repr__(self):
        return f"<lazy symbol {object.__getattribute__(self, '_modname')}.{object.__getattribute__(self, '_attr')}>"


np = _LazyModule("numpy")
go = _LazyModule("plotly.graph_objects")
make_subplots = _LazySymbol("plotly.subplots", "make_subplots")


def _purge_stale_proclib(proclib):
    """Delete stale persisted process-library files once per process so they
    are regenerated from the current seed data. Runs as a post-import hook the
    first time the process-library module is actually touched — never at page
    load."""
    for _stale in (proclib.default_xlsx_path(), proclib.default_csv_path()):
        try:
            if os.path.exists(_stale):
                os.remove(_stale)
        except Exception:
            pass


_SUSP_MODULES = dict(
    topo_mod="topologies",          fullcar_mod="fullcar3d",
    compliance_mod="compliance",    flex_mod="flex",
    chassis_mod="chassis",          integ_mod="integration",
    project_mod="project",          tire_mod="tiremodel",
    setup_mod="setup",              lap_mod="laptime",
    corr_mod="correlation",         ev_mod="ev_powertrain",
    lapsim_mod="lapsim",            elec_check_mod="ev_electrical_check",
    roundtrip_mod="ev_excel_roundtrip", pack_mod="pack_thermal",
    damper_mod="damper",            interfaces_mod="interfaces",
    electronics_mod="electronics",
    transient_mod="transient",      ggv_mod="ggv",
    thermal_mod="tire_thermal",     units_mod="units",
    bracket_mod="bracket_fos",      bolt_mod="bolted_joint",
    tf_mod="tubeframe",             tract_mod="tractive_system",
    pcm_mod="pcm_cooling",          dfmea_mod="dfmea",
    riskprop_mod="risk_propagation", pti_mod="pt_integration",
    fitfc_mod="fit_forecast",
    registry_mod="registry",        ingest_mod="cad_ingest",
    cadshare_mod="cad_share",       _simh="sim_handoff",
    _axn="analytics",
    _mem="mem_utils",               # RAM hygiene: keep under the 1 GB cloud limit
)
globals().update({alias: _LazyModule(f"suspension.{sub}")
                  for alias, sub in _SUSP_MODULES.items()})


def _heal_units_module(mod):
    """Guarantee the units module always exposes the label AND widget helpers.

    The app calls ``units_mod.ulabel`` / ``.usentence`` / ``.label`` at ~40 sites
    and the unit-aware WIDGETS ``.uslider`` / ``.unum`` / ``.uselect_slider`` at a
    handful more (plus the scalar converters). If a stale or partially deployed
    ``suspension/units.py`` is missing any of them, that call raises
    ``AttributeError`` and white-screens the whole page — which is exactly the
    ``uslider`` crash seen on Streamlit Cloud when the deployed units.py predated
    those helpers. This post-import hook backfills EVERY name the app depends on
    with a safe metric-mode fallback, so an out-of-date deploy degrades to working
    metric-only controls instead of crashing. (The real fix is to redeploy so the
    module is current; this just stops a stale deploy from taking the page down.)
    """
    try:
        # --- string/label helpers: identity in metric mode ---
        if not callable(getattr(mod, "ulabel", None)):
            mod.ulabel = lambda text: text
        if not callable(getattr(mod, "usentence", None)):
            mod.usentence = lambda text: text
        if not callable(getattr(mod, "label", None)):
            mod.label = lambda unit: unit

        # --- scalar converters: identity in metric mode ---
        if not callable(getattr(mod, "from_metric", None)):
            mod.from_metric = lambda value, unit: value
        if not callable(getattr(mod, "to_metric", None)):
            mod.to_metric = lambda value, unit: value
        if not callable(getattr(mod, "from_metric_delta", None)):
            mod.from_metric_delta = lambda value, unit: value
        if not callable(getattr(mod, "is_us", None)):
            mod.is_us = lambda: False
        if not callable(getattr(mod, "current_system", None)):
            mod.current_system = lambda: "metric"

        # --- unit-aware widgets: fall back to plain metric-labelled widgets ---
        # These ignore unit conversion (metric only) and keep the unit visible in
        # the label so the control still reads sensibly. Signature mirrors the
        # real helpers: (container, label_with_unit, lo, hi, val, unit, ...).
        def _plain_slider(container, label_with_unit, lo, hi, val, unit,
                          *, step=None, key=None, is_delta=False, **kw):
            extra = {}
            if step is not None:
                extra["step"] = step
            if key is not None:
                extra["key"] = key
            v = min(max(val, lo), hi)
            return container.slider(label_with_unit, lo, hi, v, **extra, **kw)

        def _plain_num(container, label_with_unit, lo, hi, val, unit,
                       *, step=None, key=None, fmt=None, is_delta=False, **kw):
            extra = {}
            if step is not None:
                extra["step"] = step
            if key is not None:
                extra["key"] = key
            return container.number_input(label_with_unit, lo, hi, val, **extra, **kw)

        def _plain_select_slider(container, label_with_unit, options, value, unit,
                                 *, key=None, **kw):
            extra = {}
            if key is not None:
                extra["key"] = key
            return container.select_slider(label_with_unit, options=options,
                                           value=value, **extra, **kw)

        if not callable(getattr(mod, "uslider", None)):
            mod.uslider = _plain_slider
        if not callable(getattr(mod, "unum", None)):
            mod.unum = _plain_num
        if not callable(getattr(mod, "uselect_slider", None)):
            mod.uselect_slider = _plain_select_slider
    except Exception:
        pass


# Replace the plain lazy units module with a self-healing one.
units_mod = _LazyModule("suspension.units", post=_heal_units_module)

proclib_mod = _LazyModule("suspension.process_library", post=_purge_stale_proclib)
wt_mod = _LazyModule("suspension.aero.windtunnel")

# powertrain package — lazy-loaded just like every suspension submodule.
# `import powertrain` is inert; powertrain.engine (and all its re-exports)
# load only when the Powertrain Drive & Thermal tab is actually rendered.
pt_engine_mod = _LazyModule("powertrain.engine")
# Convenience lazy symbols for the most-called engine API:
MotorCurve         = _LazySymbol("powertrain.engine", "MotorCurve")
DrivetrainParams   = _LazySymbol("powertrain.engine", "DrivetrainParams")
DrivetrainResult   = _LazySymbol("powertrain.engine", "DrivetrainResult")
GearSweepResult    = _LazySymbol("powertrain.engine", "GearSweepResult")
simulate_launch    = _LazySymbol("powertrain.engine", "simulate_launch")
optimize_gear_ratio = _LazySymbol("powertrain.engine", "optimize_gear_ratio")
CoolantProps       = _LazySymbol("powertrain.engine", "CoolantProps")
CoolingNetwork     = _LazySymbol("powertrain.engine", "CoolingNetwork")
PipeSegment        = _LazySymbol("powertrain.engine", "PipeSegment")
YBranch            = _LazySymbol("powertrain.engine", "YBranch")
STANDARD_Y_BRANCHES = _LazySymbol("powertrain.engine", "STANDARD_Y_BRANCHES")
PumpCurve          = _LazySymbol("powertrain.engine", "PumpCurve")
Radiator           = _LazySymbol("powertrain.engine", "Radiator")
JunctionAudit      = _LazySymbol("powertrain.engine", "JunctionAudit")
ThermalResult      = _LazySymbol("powertrain.engine", "ThermalResult")
simulate_lap_thermal = _LazySymbol("powertrain.engine", "simulate_lap_thermal")
total_mass_from_ledger = _LazySymbol("powertrain.engine", "total_mass_from_ledger")
publish_to_ledger  = _LazySymbol("powertrain.engine", "publish_to_ledger")

# `from suspension import X` / `from suspension.aero import Y` equivalents.
for _sym in ("SuspensionKinematics", "Hardpoints", "VehicleDynamics",
             "VehicleParams", "MATERIALS", "MemberStiffness", "CompliantCorner",
             "load_flex_body", "corner_wheel_load", "WheelLoad",
             "GenericKinematics", "list_templates"):
    globals()[_sym] = _LazySymbol("suspension", _sym)
# Import solve_generic_compliance directly from its submodule to avoid
# the suspension package __getattr__ chain failing under Streamlit hot-reload
# when sys.modules has a stale suspension module state.
solve_generic_compliance = _LazySymbol("suspension.generic_compliance",
                                       "solve_generic_compliance")
topo_example = _LazySymbol("suspension", "example")
for _sym in ("ScaleSpec", "SimilitudePlan", "ToleranceBudget",
             "MountAlignment", "ScaledRunPlan"):
    globals()[_sym] = _LazySymbol("suspension.aero", _sym)
_AeroRefModel = _LazySymbol("suspension.aero", "ReferenceAeroModel")
_AeroAttitude = _LazySymbol("suspension.aero", "Attitude")
del _sym


# --------------------------------------------------------------------------- #
#  _do_rerun — defined EARLY (right after imports) on purpose.                 #
#                                                                              #
#  Streamlit runs this script top-to-bottom. Several tab helpers call          #
#  _do_rerun() while rendering — feature_menu (menu navigation) and the        #
#  documentation template picker (quick-start bundle buttons) — and those tabs #
#  execute long before the middle of the file. If _do_rerun were defined       #
#  further down, those call sites would raise NameError at click time and the  #
#  surrounding view would collapse to its fallback. Keeping the definition up  #
#  here guarantees every caller can see it.                                    #
# --------------------------------------------------------------------------- #
def _do_rerun():
    """Streamlit rerun that works across versions."""
    try:
        st.rerun()
    except Exception:
        try:
            st.experimental_rerun()
        except Exception:
            pass

# --------------------------------------------------------------------------- #
#  Central auto-instrumentation of ENGAGEMENT.
#
#  Many tabs never called ax.engage() manually, so their adoption funnel sat at
#  0% even when people clearly used them. Rather than hand-instrument ~250
#  scattered inputs, we wrap Streamlit's numeric-entry widgets once here: the
#  first time a user puts a number into whichever tab is active, it counts as
#  engagement for that feature (deduped once-per-session inside auto_engage).
#  Wrapping is idempotent and fully guarded — telemetry can never break a
#  widget or change its return value.
# --------------------------------------------------------------------------- #
def _ax_arg_label(args):
    """First string positional — a Streamlit widget's label, when not by kwarg."""
    for _a in args:
        if isinstance(_a, str):
            return _a
    return None


def _ax_engage_cb(_feature, _user_cb, _user_args, _user_kwargs,
                  _widget_key=None, _label=None):
    """on_change/on_click handler: Streamlit calls this ONLY when the widget's
    value actually changes (a real user edit), not on every rerun — so it's an
    accurate engagement signal free of the cross-tab contamination that plagues
    compare-on-render. Fires engagement for the feature the widget belongs to,
    then calls through to any user-supplied callback."""
    try:
        if _feature:
            _axn.auto_engage(_feature, action="input")
    except Exception:
        pass
    # Record WHAT changed, for the rationale prompt. This is the only moment
    # the old and new values both exist, and it is the reason the prompt can
    # ask "why did you change ride height from 10 to 12 mm" instead of the
    # useless "what did you change?" — a question the member has to do work to
    # answer and the tool already knew.
    try:
        if _feature and _widget_key:
            # Local import on purpose. Streamlit runs on_change callbacks
            # BEFORE re-executing the script body, so a module-scope import
            # further down this file is not guaranteed to have been bound on
            # the path that reaches here first. The module is cached, so this
            # costs a dict lookup.
            from suspension import rationale as _rat_l
            _prev = st.session_state.setdefault("_ax_widget_last", {})
            _new = st.session_state.get(_widget_key)
            _old = _prev.get(_widget_key)
            _prev[_widget_key] = _new
            if _old is not None and _old != _new and _rat_l.is_design_input(_widget_key):
                _rat_l.record_change(st.session_state, _feature, _label,
                                     _old, _new)
    except Exception:
        pass
    if _user_cb is not None:
        return _user_cb(*(_user_args or ()), **(_user_kwargs or {}))


def _ax_wrap_input(_orig):
    def _wrapped(*args, **kwargs):
        # Attach an on_change callback that fires engagement for the ACTIVE tab
        # only when the user genuinely changes this widget. Streamlit fires
        # on_change on real edits, not on rerun, so this is contamination-free.
        # A key is required to attach the callback; when the widget has none we
        # mint one that is STABLE across reruns (feature + label + widget type),
        # so Streamlit keeps the widget's state correctly. Keyless widgets have
        # no external session_state consumer, so adding a key is safe.
        try:
            _af = st.session_state.get("_ax_last_active_tab")
            if _af:
                if not kwargs.get("key"):
                    _lbl = kwargs.get("label")
                    if _lbl is None:
                        for _a in args:
                            if isinstance(_a, str):
                                _lbl = _a
                                break
                    kwargs["key"] = f"_axk_{_af}_{_orig.__name__}_{_lbl}"
                _user_cb = kwargs.get("on_change")
                _user_args = kwargs.get("args")
                _user_kwargs = kwargs.get("kwargs")
                kwargs["on_change"] = _ax_engage_cb
                kwargs["args"] = (_af, _user_cb, _user_args, _user_kwargs,
                                  kwargs.get("key"),
                                  kwargs.get("label") or _ax_arg_label(args))
                kwargs["kwargs"] = None
        except Exception:
            pass
        try:
            return _orig(*args, **kwargs)
        except Exception as _e:
            # Streamlit forbids callbacks on widgets inside st.form (only the submit button may have one): drop the
            # engagement callback, restore the caller's own, and render the widget plainly
            if kwargs.get("on_change") is not _ax_engage_cb or "form" not in str(_e).lower():
                raise
            _a = kwargs.get("args") or (None, None, None, None)
            kwargs["on_change"], kwargs["args"], kwargs["kwargs"] = _a[1], _a[2], _a[3]
            if kwargs["on_change"] is None:
                for _k in ("on_change", "args", "kwargs"):
                    kwargs.pop(_k, None)
            return _orig(*args, **kwargs)
    return _wrapped


def _ax_wrap_button(_orig):
    def _wrapped(*args, **kwargs):
        _res = _orig(*args, **kwargs)
        # A button click is a deliberate action on the active tab.
        #  • Always count it as engagement (the user did something here).
        #  • If the tab was ALREADY engaged this session (the user had entered/
        #    changed inputs first), treat the click as running those inputs —
        #    i.e. a completion. This captures "input a number, then click Run"
        #    on tabs that compute inline with no spinner or chart (e.g.
        #    Integration's mass/CG push). require_engaged=True keeps pure-nav
        #    buttons (reset, discard) on a fresh tab from fabricating a
        #    completion, since those fire before any input engagement.
        try:
            if _res is True:
                _af = st.session_state.get("_ax_last_active_tab")
                if _af:
                    _already = _axn.has_engaged(_af)
                    _axn.auto_engage(_af, action="click")
                    if _already:
                        _axn.auto_complete(_af, action="run",
                                           require_engaged=True)
                        _ax_autodoc(_af, "run")
        except Exception:
            pass
        return _res
    return _wrapped


def _ax_wrap_download(_orig):
    def _wrapped(*args, **kwargs):
        _res = _orig(*args, **kwargs)
        # A download click means a useful artifact was produced and taken away —
        # a genuine completion for the active tab (also back-fills engagement).
        try:
            if _res is True:
                _af = st.session_state.get("_ax_last_active_tab")
                if _af:
                    _axn.auto_complete(_af, action="export", require_engaged=False)
                    _ax_autodoc(_af, "export")
        except Exception:
            pass
        return _res
    return _wrapped


import inspect as _ax_inspect

# Per-rerun counter so multiple unkeyed charts emitted from the SAME source line
# (e.g. inside a loop) each get a distinct-but-stable key. Streamlit reruns the
# script top-to-bottom deterministically, so (lineno, nth-hit-this-run) is the
# same key for the same chart on every rerun — which is exactly what lets
# Streamlit reuse the existing iframe/WebGL context instead of minting a new one.
_AX_PLOT_KEY_COUNTS = {}
_AX_PLOT_RUN_TOKEN = [None]


def _ax_auto_plot_key():
    """Deterministic key for an unkeyed plotly_chart, based on the call site.

    WHY THIS EXISTS — the WebGL/RAM leak fix:
    Every Plotly 3D chart (go.Mesh3d / go.Scatter3d) spins up its own WebGL
    context inside Streamlit's iframe. Without a stable `key`, Streamlit treats
    each rerun's chart as a brand-new element, so switching tabs and back leaves
    the previous context orphaned (browsers cap live WebGL contexts, and the
    Python-side figures pile up too). A stable key makes Streamlit reuse the
    same element, so the context is recycled rather than re-allocated — this is
    the Plotly/Streamlit analogue of a Three.js dispose() on unmount.
    """
    try:
        # Reset the per-line counters once per script run. We detect a new run
        # via Streamlit's script run context id; fall back to id(session_state).
        try:
            from streamlit.runtime.scriptrunner import get_script_run_ctx as _grc
            _tok = getattr(_grc(), "script_run_id", None) or id(st.session_state)
        except Exception:
            _tok = id(st.session_state)
        if _AX_PLOT_RUN_TOKEN[0] != _tok:
            _AX_PLOT_RUN_TOKEN[0] = _tok
            _AX_PLOT_KEY_COUNTS.clear()
        # Walk out of this module's wrapper frames to the real call site.
        _frame = _ax_inspect.currentframe()
        _lineno = None
        while _frame is not None:
            _co = _frame.f_code
            if _co.co_name not in ("_ax_auto_plot_key", "_wrapped"):
                _lineno = _frame.f_lineno
                break
            _frame = _frame.f_back
        if _lineno is None:
            return None
        _n = _AX_PLOT_KEY_COUNTS.get(_lineno, 0)
        _AX_PLOT_KEY_COUNTS[_lineno] = _n + 1
        return f"axplot_L{_lineno}_{_n}"
    except Exception:
        return None


def _ax_wrap_result(_orig):
    def _wrapped(*args, **kwargs):
        # A result render (chart/plot) means the entered numbers ran and
        # produced output. Count it as completion for the active tab, but ONLY
        # if the user already engaged this tab this session (require_engaged) —
        # so a tab that draws a default chart on open, before any input, doesn't
        # fabricate a completion. Fully guarded; never affects the render.
        try:
            _af = st.session_state.get("_ax_last_active_tab")
            if _af:
                _axn.auto_complete(_af, action="result", require_engaged=True)
                _ax_autodoc(_af, "result")
        except Exception:
            pass
        # Leak fix: if the caller didn't pass an explicit key, inject a stable
        # one so Streamlit reuses the chart's iframe/WebGL context across reruns
        # instead of orphaning it on every tab switch. Never override an
        # explicit key, and stay fully guarded so a render never fails here.
        try:
            if "key" not in kwargs or kwargs.get("key") is None:
                _k = _ax_auto_plot_key()
                if _k:
                    kwargs["key"] = _k
        except Exception:
            pass
        return _orig(*args, **kwargs)
    return _wrapped

if not getattr(st, "_ax_input_patched", False):
    # Most widgets in this app are called as CONTAINER methods —
    # `col.number_input(...)`, `tab.button(...)`, `_ac[0].number_input(...)` —
    # which resolve through the DeltaGenerator CLASS, so patching the class
    # covers all of those. BUT `st.number_input(...)` and friends are methods
    # already BOUND to the root container at import time, so they do NOT go
    # through the class lookup — those we must patch on the `st` module too.
    # We therefore patch BOTH: the class (for container calls) and the module
    # (for direct st.* calls).
    from streamlit.delta_generator import DeltaGenerator as _AxDG

    _ax_input_names = ("number_input", "slider", "selectbox", "radio",
                       "multiselect", "select_slider", "checkbox", "toggle",
                       "text_input", "text_area", "date_input", "time_input",
                       "color_picker")
    for _mname in _ax_input_names:
        if hasattr(_AxDG, _mname):
            setattr(_AxDG, _mname, _ax_wrap_input(getattr(_AxDG, _mname)))
        # module-level st.<widget> is a separately-bound reference — patch it too
        if hasattr(st, _mname):
            setattr(st, _mname, _ax_wrap_input(getattr(st, _mname)))
    # Buttons: a click is deliberate engagement (and completion if already
    # engaged) on the active tab.
    if hasattr(_AxDG, "button"):
        _AxDG.button = _ax_wrap_button(_AxDG.button)
    if hasattr(st, "button"):
        st.button = _ax_wrap_button(st.button)
    # Download/export: a genuine completion — a useful result was produced.
    if hasattr(_AxDG, "download_button"):
        _AxDG.download_button = _ax_wrap_download(_AxDG.download_button)
    if hasattr(st, "download_button"):
        st.download_button = _ax_wrap_download(st.download_button)
    # Result render (chart/plot) = the entered numbers ran and produced output.
    # For reactive tabs (EV, Cost, Roll, Tire, …) that recompute on input change
    # without a spinner, this is the "the number ran" completion signal, gated
    # on prior engagement so a default chart on open doesn't fabricate one.
    if hasattr(_AxDG, "plotly_chart"):
        _AxDG.plotly_chart = _ax_wrap_result(_AxDG.plotly_chart)
    if hasattr(st, "plotly_chart"):
        st.plotly_chart = _ax_wrap_result(st.plotly_chart)

    st._ax_input_patched = True

# --------------------------------------------------------------------------- #
#  Central auto-instrumentation of COMPLETION.
#
#  "Completion" = the entered numbers actually ran and produced a result. Heavy
#  tabs run their compute inside `st.spinner(...)`, so entering (and exiting)
#  a spinner is a reliable, universal "a computation ran" signal. We wrap it to
#  auto_complete the active feature once per session. auto_complete also
#  back-fills engagement, so completions can never sit below engagements.
#  Fully guarded; the spinner still behaves exactly as before.
# --------------------------------------------------------------------------- #
# --------------------------------------------------------------------------- #
#  Auto-documentation bridge.
#
#  The completion wrappers below (spinner / result-render / button / download)
#  already fire once per genuine "the numbers ran" event for the active
#  feature. This helper piggy-backs on that single signal to ALSO drop a
#  per-feature activity row, so EVERY calculation, simulation, or feature run
#  is documented automatically — no per-tab wiring needed. Tabs that want a
#  rich, specific line still call record_feature_activity() directly; those
#  layer on top of this generic capture (dedupe keeps them from doubling).
#
#  record_feature_activity is defined much later in the file, but this only
#  runs at call time (inside a running app), by which point it exists — so the
#  forward reference is safe. Fully guarded; documentation must never break a
#  feature.
# --------------------------------------------------------------------------- #
_AX_AUTODOC_LABELS = {
    "run":    "Ran a calculation / simulation",
    "result": "Produced a result",
    "export":  "Exported a result",
}


def _ax_autodoc(feature, action="run"):
    try:
        _fn = globals().get("record_feature_activity")
        if _fn is None or not feature:
            return
        # Once-per-session-per-feature-per-action: the completion signal can
        # fire on many reruns while the user stays on a tab; we only want ONE
        # generic "this feature was run" row, not one per rerun. Rich explicit
        # record_feature_activity() calls are unaffected (different summaries).
        _seen_key = f"_ax_autodoc_{feature}_{action}"
        if st.session_state.get(_seen_key):
            return
        _lbl = _AX_AUTODOC_LABELS.get(action, "Used this feature")
        _fn(feature, "note", _lbl)
        st.session_state[_seen_key] = True
    except Exception:
        pass


if not getattr(st, "_ax_spinner_patched", False):
    import contextlib as _ax_ctxlib
    _ax_orig_spinner = st.spinner

    @_ax_ctxlib.contextmanager
    def _ax_spinner(*args, **kwargs):
        with _ax_orig_spinner(*args, **kwargs):
            yield
        # runs only if the spinner body completed without raising — i.e. the
        # computation finished and a result was produced.
        try:
            _af = st.session_state.get("_ax_last_active_tab")
            if _af:
                _axn.auto_complete(_af, action="run", require_engaged=True)
                _ax_autodoc(_af, "run")
        except Exception:
            pass

    st.spinner = _ax_spinner
    st._ax_spinner_patched = True


# --------------------------------------------------------------------------- #
#  Generic RESULT + VERDICT capture.
#
#  The auto-documentation bridge above logs that a feature ran ("Produced a
#  result"). That is enough to stop a feature's doc panel reading "nothing
#  captured", but it carries no NUMBERS, so every subsystem report except brakes
#  was a list of verbs with no findings in it.
#
#  Rather than hand-wire ~38 features (unmaintainable, and it would drift the
#  moment anyone adds a tool), this captures the two things every feature already
#  renders and that genuinely ARE its headline output:
#
#    * st.metric  -> the numbers a view puts at the top. label + value, verbatim
#                    as the user saw them, so units are already correct.
#    * success / warning / error -> the verdict banners. These are how every
#                    module surfaces its Findings, so capturing them captures the
#                    PASS/WARN/FAIL story without knowing any feature's physics.
#
#  Attribution uses `_ax_rendering_tab` (set per tab body in _TabOpenProxy), not
#  `_ax_last_active_tab`, because every tab body runs on every script-run.
#  Capture is gated on the feature having been genuinely OPENED this session
#  (`_ax_open_<feature>`), so tabs whose bodies execute invisibly in the
#  background never fabricate content the user never looked at.
#
#  Fully guarded and capped. Documentation must never break — or bloat — a
#  feature.
# --------------------------------------------------------------------------- #
_FEATURE_RESULTS_KEY = "_kinematik_feature_results"
_MAX_CAPTURED_METRICS = 40
_MAX_CAPTURED_VERDICTS = 24
# 48, not 24: InverseGenesis after a run draws about 26 tables, and the design
# review is drawn last, so at 24 the one table a reviewer reads first was the
# one the cap dropped.
_MAX_CAPTURED_ARTIFACTS = 48
_VERDICT_MIN_CHARS = 12          # skip one-word chrome like "Saved"
# Screen confirmations that are not findings. They passed the length test and reached a team's PDF as ticked
# "checks": "Saved — it's in this feature's report now." under checks & verdicts, and the PCB tab's default
# 80 x 60 mm board footprint reported as locked in for a board nobody had entered.
_UI_CHROME_PREFIXES = ("Saved — it's in this feature's report", "✓ Board footprint locked in")
# 1000, not 400: a finding longer than the cap was dropped whole and silently, which is worse than a long line.
_VERDICT_MAX_CHARS = 1000

# The container class, captured at patch time. Used to tell a bound-class call
# (`col.plotly_chart(fig)` -> args are (self, fig)) from an already-bound module
# call (`st.plotly_chart(fig)` -> args are (fig,)) for wrappers whose first real
# argument is an OBJECT rather than a string, where the string heuristic used by
# the metric/alert wrappers cannot apply.
_AX_DG_CLASS = None


def _ax_positional_args_obj(args):
    """Drop a leading container when the first real argument isn't a string."""
    _a = list(args)
    try:
        if _a and _AX_DG_CLASS is not None and isinstance(_a[0], _AX_DG_CLASS):
            return _a[1:]
        # Fallback when the class isn't resolvable: a Streamlit container has no
        # figure/table-ish surface, so if the first arg looks like neither a
        # figure nor tabular data, treat it as `self`.
        if _a and not any(hasattr(_a[0], _attr) for _attr in
                          ("data", "layout", "shape", "columns", "to_dict")):
            return _a[1:]
    except Exception:
        pass
    return _a


#: Session keys a tab body sets to steer capture (see suspension/report_capture.py,
#: which holds the same strings for the tabs; tests pin that the two agree).
_CAPTURE_PAUSED_KEY = "_ax_capture_paused"
_CAPTURE_HEADING_KEY = "_ax_next_heading"


def _ax_take_heading():
    """The heading a tab set for the table or chart it renders next, taken so
    it cannot land on a later one. '' when none was set."""
    try:
        return " ".join(str(st.session_state.pop(_CAPTURE_HEADING_KEY, "")
                            or "").split())[:120]
    except Exception:
        return ""


def _ax_capture_feature():
    """The feature whose body is rendering right now, if it may be captured."""
    try:
        # A tab pauses capture around what it shows but does not report: an
        # example a user has not replaced with their own numbers, or a whole
        # body while a loaded file has not been run. Without this, every table
        # on screen is a result in the document, whoever's numbers it holds.
        if st.session_state.get(_CAPTURE_PAUSED_KEY):
            return None
        _f = st.session_state.get("_ax_rendering_tab")
        if not _f:
            return None
        # Only features the user was actually AT this session. Every tab body
        # executes on every run; without this, a background tab would silently
        # fill the report with numbers nobody looked at.
        #
        # Two independent signals, either sufficient:
        #   _ax_open_<f>    — the tab was opened. Derived from the container's
        #                     `.open`, which is a real-browser signal only.
        #   _ax_engaged_<f> — the user touched a widget in this tab. Comes from
        #                     the widget wrappers, a completely different
        #                     mechanism.
        # Requiring only the first would mean that if `.open` is ever
        # unavailable — an older Streamlit, a deployment where the category
        # container never reports open — NOTHING captures anywhere and every
        # document silently goes empty again. Two mechanisms, either of which
        # proves presence, is what stops one upstream quirk taking documentation
        # offline app-wide.
        if not (st.session_state.get(f"_ax_open_{_f}")
                or st.session_state.get(f"_ax_engaged_{_f}")):
            return None
        return str(_f)
    except Exception:
        return None


def _ax_store(feature, bucket):
    _all = st.session_state.setdefault(_FEATURE_RESULTS_KEY, {})
    _feat = _all.setdefault(str(feature), {"metrics": [], "verdicts": []})
    return _feat.setdefault(bucket, [])


def capture_metric(label, value, *, feature=None, delta=None, quality=None):
    """Record one headline number for a feature's documentation. Never raises.

    Deduped by label with last-value-wins, because a metric is re-rendered on
    every rerun and the report wants the CURRENT value, not a history of every
    intermediate one the user scrubbed through on a slider.

    ``quality`` carries the card's own status class ("good" / "warn" / "bad")
    where the call site had one. The app already colours these numbers on
    screen; passing the class through means the report can show the same
    judgement instead of flattening a failing number into a neutral one.
    """
    try:
        _f = feature or _ax_capture_feature()
        if not _f:
            return
        _lbl = str(label).strip()
        _val = str(value).strip()
        if not _lbl or not _val:
            return
        _q = str(quality).strip().lower() if quality else ""
        _rows = _ax_store(_f, "metrics")
        for _r in _rows:
            if _r.get("label") == _lbl:
                _r["value"] = _val
                if delta:
                    _r["delta"] = str(delta)
                _r["quality"] = _q
                return
        if len(_rows) >= _MAX_CAPTURED_METRICS:
            return
        _row = {"label": _lbl, "value": _val, "quality": _q}
        if delta:
            _row["delta"] = str(delta)
        _rows.append(_row)
    except Exception:
        pass


def capture_verdict(text, severity="info", *, feature=None):
    """Record one verdict/finding banner for a feature's documentation.

    Deduped on the text itself: a banner re-renders every run, and the report
    wants the set of live findings, not one row per rerun.
    """
    try:
        _f = feature or _ax_capture_feature()
        if not _f:
            return
        _t = " ".join(str(text).split())
        # Banners are authored as Markdown for the screen, so their text
        # arrives carrying "### " and "**". Those render as literal characters
        # in a PDF bullet — the reports showed "### BLOCKED — 11 hard
        # failure(s)". Strip the syntax, keep the words.
        _t = re.sub(r"(?:^|(?<=\s))#{1,6}\s+", "", _t)
        _t = _t.replace("**", "").replace("__", "")
        _t = " ".join(_t.split())
        if not (_VERDICT_MIN_CHARS <= len(_t) <= _VERDICT_MAX_CHARS):
            return
        if _t.startswith("<") or "</" in _t:      # raw HTML chrome, not a finding
            return
        if _t.startswith(_UI_CHROME_PREFIXES):    # a screen confirmation, not a finding
            return
        # A rolling summary banner ("BLOCKED — 11 hard failure(s)") changes its
        # numbers as the plan changes, so exact-text dedup kept every historical
        # version — one PDF carried both "11 hard failure(s)" and "2 hard
        # failure(s)", which reads as two contradictory verdicts on one plan.
        # Compare with digits masked so a re-count REPLACES the old figure.
        _sig = re.sub(r"\d+([.,]\d+)?", "#", _t)
        _rows = _ax_store(_f, "verdicts")
        for _r in _rows:
            if _r.get("sig", _r.get("text")) == _sig:
                _r["text"] = _t
                _r["sig"] = _sig
                _r["severity"] = str(severity)
                return
        if len(_rows) >= _MAX_CAPTURED_VERDICTS:
            return
        _rows.append({"text": _t, "sig": _sig, "severity": str(severity)})
    except Exception:
        pass


def capture_artifact(kind, title, detail="", *, feature=None, figure=None,
                     table=None, heading=""):
    """Record that a feature produced a chart / table / other visual result.

    Many features' real output is a plot or a table, not a metric — a lap-time
    trace, a GG-V envelope, a tyre curve, a BOM. Those documented as "Ran a
    calculation" and nothing else. This records WHAT was produced and its shape
    (axes, series, row/column counts), which is what a design-review reader needs
    to know a plot exists and what it showed.

    When a plotly ``figure`` is supplied we ALSO keep a compacted copy of its
    spec, so the PDF can draw the actual chart rather than only naming it. What
    is stored is a plain dict with long series decimated (see
    report_figures.compact_spec) — not the live figure object, which would pin
    numpy buffers alive for the session and could be mutated underneath us.

    Rasterization is NOT done here. It happens once, lazily, when a member asks
    for a PDF (report_figures.figure_png). Rendering on capture would put an
    image encode on every rerun of every chart, which is the kind of always-on
    cost that gets a documentation layer switched off.

    Deduped on (kind, title): a chart re-renders on every rerun, and the report
    wants the latest version of each chart, so a repeat refreshes the spec.

    A table's title is its shape line, so two different tables of the same
    shape used to be one row: the later one replaced the earlier, and a
    15-row motion-ratio table was printed where the 15-row kinematics table
    belonged. A ``heading`` names the table; headed artifacts dedupe on
    (kind, heading) and never match an unheaded one, and the heading is
    printed above the table in the report.
    """
    try:
        _f = feature or _ax_capture_feature()
        if not _f:
            return
        _t = " ".join(str(title).split())[:160]
        if not _t:
            return
        _spec = None
        if figure is not None:
            try:
                from suspension import report_figures as _rfg
                _spec = _rfg.compact_spec(figure)
            except Exception:
                _spec = None       # a chart with no spec still gets its name
        _h = " ".join(str(heading or "").split())[:120]
        _rows = _ax_store(_f, "artifacts")
        for _r in _rows:
            if _r.get("kind") == kind and (
                    _r.get("heading") == _h if (_h or _r.get("heading"))
                    else _r.get("title") == _t):
                _r["title"] = _t
                if detail:
                    _r["detail"] = str(detail)[:200]
                if _spec is not None:
                    _r["spec"] = _spec
                if table is not None:
                    _r["table"] = table
                return
        if len(_rows) >= _MAX_CAPTURED_ARTIFACTS:
            return
        _row = {"kind": str(kind), "title": _t,
                "detail": str(detail)[:200] if detail else ""}
        if _h:
            _row["heading"] = _h
        if _spec is not None:
            _row["spec"] = _spec
        if table is not None:
            _row["table"] = table
        _rows.append(_row)
        # A chart or table produced by a feature the user has actually
        # interacted with is a completed workflow. `require_engaged=True` is
        # the guard analytics already provides for exactly this: every tab body
        # runs on every script-run, so without it a background render would
        # fabricate a completion for a tab nobody touched. Engagement comes
        # from _ax_engage_cb — the on_change callback the app already attaches
        # to every input widget.
        try:
            _axn.auto_complete(_f, action=str(kind), require_engaged=True)
        except Exception:
            pass
    except Exception:
        pass


def figure_ref(feature, index):
    """Stable Markdown target for one captured figure.

    Kept free of spaces and parentheses so it survives the Markdown link
    grammar, and prefixed with the feature id so refs from different features
    can share one document (the Integration Document) without colliding.
    """
    return f"{str(feature).replace(' ', '_')}~{int(index)}"


def collect_report_figures(features=None):
    """``{ref: png_bytes}`` for every captured chart that can actually be drawn.

    This is the expensive step, and it runs exactly once per PDF export — never
    on a rerun. Charts that no renderer can handle (3-D models, the full-car
    view) are simply absent from the mapping; render_pdf then prints an honest
    "figure not exported" line rather than a gap.

    ``features`` is an iterable of feature ids, or None for every feature that
    captured something this session (what the Integration Document needs).
    """
    _out = {}
    try:
        from suspension import report_figures as _rfg
    except Exception:
        return _out
    try:
        _all = st.session_state.get(_FEATURE_RESULTS_KEY, {}) or {}
        _feats = list(_all.keys()) if features is None else [
            str(f) for f in features]
        for _f in _feats:
            _arts = (_all.get(_f) or {}).get("artifacts") or []
            for _i, _r in enumerate(_arts):
                _spec = _r.get("spec")
                if not _spec:
                    continue
                try:
                    _png = _rfg.figure_png(_spec)
                except Exception:
                    _png = None
                if _png:
                    _out[figure_ref(_f, _i)] = _png
    except Exception:
        pass
    return _out


def _ax_plot_summary(fig):
    """(title, 'x vs y · N series') for a plotly figure, best-effort.

    Reads only public attributes and tolerates every shape a caller might pass
    (go.Figure, a dict spec, or something else entirely), because this runs
    inside a render path that must never fail.
    """
    _title = _x = _y = ""
    _n = 0
    try:
        _lay = getattr(fig, "layout", None)
        if _lay is None and isinstance(fig, dict):
            _lay = fig.get("layout")
        if _lay is not None:
            _t = getattr(_lay, "title", None)
            if _t is None and isinstance(_lay, dict):
                _t = _lay.get("title")
            _title = (getattr(_t, "text", None)
                      or (_t.get("text") if isinstance(_t, dict) else None)
                      or (_t if isinstance(_t, str) else "") or "")
            for _ax, _dst in (("xaxis", "x"), ("yaxis", "y")):
                _a = getattr(_lay, _ax, None)
                if _a is None and isinstance(_lay, dict):
                    _a = _lay.get(_ax)
                if _a is None:
                    continue
                _at = getattr(_a, "title", None)
                if _at is None and isinstance(_a, dict):
                    _at = _a.get("title")
                _txt = (getattr(_at, "text", None)
                        or (_at.get("text") if isinstance(_at, dict) else None)
                        or (_at if isinstance(_at, str) else "") or "")
                if _dst == "x":
                    _x = _txt
                else:
                    _y = _txt
    except Exception:
        pass
    try:
        _data = getattr(fig, "data", None)
        if _data is None and isinstance(fig, dict):
            _data = fig.get("data")
        _n = len(_data or ())
    except Exception:
        _n = 0
    _bits = []
    # Only describe the axes we actually know. Emitting "? vs cost ($)" puts a
    # question mark in a design-review document, which reads like a defect
    # rather than a chart that simply didn't label one axis.
    if _y and _x:
        _bits.append(f"{_y} vs {_x}")
    elif _y or _x:
        _bits.append(f"{_y or _x} axis")
    if _n:
        _bits.append(f"{_n} series" if _n != 1 else "1 series")
    _title = (_title or "").strip()
    if not _title:
        # An untitled plot still evidences work. Prefer naming it by its axes —
        # "toe vs travel" is a real description; "(untitled chart)" is not.
        _title = (f"{_y} vs {_x}" if (_y and _x) else (_y or _x or ""))
    return _title, " · ".join(_bits)


def _ax_wrap_chart(_orig):
    def _wrapped(*args, **kwargs):
        try:
            _h = _ax_take_heading()
            _a = _ax_positional_args_obj(args)
            _fig = kwargs.get("figure_or_data", _a[0] if _a else None)
            if _fig is not None:
                _title, _shape = _ax_plot_summary(_fig)
                # A plot with neither a title nor labelled axes still evidences
                # that work was done, so record it rather than dropping it.
                if _title or _shape or _h:
                    capture_artifact("chart", _title or _h or "(untitled chart)",
                                     _shape, figure=_fig, heading=_h)
        except Exception:
            pass
        return _orig(*args, **kwargs)
    return _wrapped


def _ax_plural(n, word):
    """'1 row' / '2 rows' — a report that says '1 rows' looks unproofed."""
    return f"{n} {word}" if n == 1 else f"{n} {word}s"


def _ax_table_summary(data):
    """'R rows x C cols' plus a few column names, for a dataframe-ish object."""
    try:
        _shape = getattr(data, "shape", None)
        _cols = getattr(data, "columns", None)
        if _shape and len(_shape) == 2:
            _bits = f"{_ax_plural(_shape[0], 'row')} x " \
                    f"{_ax_plural(_shape[1], 'col')}"
        elif isinstance(data, (list, tuple)):
            _bits = _ax_plural(len(data), "row")
        elif isinstance(data, dict):
            _bits = _ax_plural(len(data), "column")
        else:
            return ""
        if _cols is not None:
            try:
                _names = [str(c) for c in list(_cols)[:5]]
                if _names:
                    _bits += " · " + ", ".join(_names)
                    if len(list(_cols)) > 5:
                        _bits += ", …"
            except Exception:
                pass
        return _bits
    except Exception:
        return ""


#: Caps on a captured table. A DAQ per-message breakdown is 40 rows; a BOM can
#: be hundreds. Enough to be the actual answer, bounded enough that session
#: state and the PDF stay sane. Truncation is always stated in the report —
#: a table silently showing its first 60 of 300 rows is worse than one that
#: says so, because the reader cannot tell.
_MAX_TABLE_ROWS = 60
_MAX_TABLE_COLS = 16
#: A cell longer than this is cut, and the cut is marked. 60 cut the review's "why it matters" and "what to change"
#: sentences, and a property label, mid-word in every report: a judge read half a reason.
_MAX_CELL_CHARS = 400


def _ax_cell(v):
    """One cell as report text: short, unambiguous, safe inside a MD table."""
    try:
        if v is None:
            return ""
        if isinstance(v, bool):
            return "yes" if v else "no"
        if isinstance(v, float):
            if v != v:                                  # NaN
                return ""
            if v in (float("inf"), float("-inf")):
                return "inf" if v > 0 else "-inf"
            av = abs(v)
            # Scientific only where it genuinely helps. The previous ",.4g"
            # rendered a 115200 baud rate as "1.152e+05" and a 500000 bit/s
            # bus as "5e+05" — four significant digits is simply too few for
            # the round numbers that fill an engineering table.
            if av and (av < 1e-4 or av >= 1e12):
                return f"{v:.4g}"
            if v == int(v):
                return f"{int(v):,}"                    # 115200.0 -> 115,200
            return f"{v:,.6g}"
        s = str(v)
        # Pipes would split the cell; newlines would break the row.
        s = s.replace("|", "/").replace("\n", " ").replace("\r", " ")
        return s if len(s) <= _MAX_CELL_CHARS else s[:_MAX_CELL_CHARS - 1] + "…"
    except Exception:
        return ""


def _ax_table_rows(data):
    """Header + rows for a dataframe-ish object, or None.

    This is the table analogue of report_figures.compact_spec: capture the
    ANSWER, not a description of its shape. Reports used to say
    "40 rows x 7 cols · Message, ID, DLC, …" — which tells a design-review
    reader that a CAN message breakdown exists and nothing whatsoever about
    what it said. For a table-heavy feature like Data Acquisition, whose entire
    output is tables, that made the document close to worthless.

    Handles what the app actually passes to st.dataframe / st.table: pandas
    DataFrames, list-of-dicts, dict-of-lists, and list-of-lists.
    """
    try:
        header, rows = None, None

        # pandas DataFrame (duck-typed, so pandas is never imported for this)
        if hasattr(data, "columns") and hasattr(data, "itertuples"):
            header = [str(c) for c in list(data.columns)[:_MAX_TABLE_COLS]]
            rows = []
            for i, tup in enumerate(data.itertuples(index=False, name=None)):
                if i >= _MAX_TABLE_ROWS:
                    break
                rows.append([_ax_cell(v) for v in tup[:_MAX_TABLE_COLS]])
            total = len(data)

        elif isinstance(data, dict):
            # dict of column -> sequence
            header = [str(c) for c in list(data)[:_MAX_TABLE_COLS]]
            cols = [data[c] for c in list(data)[:_MAX_TABLE_COLS]]
            total = max((len(c) for c in cols if hasattr(c, "__len__")),
                        default=0)
            rows = [[_ax_cell(c[r]) if hasattr(c, "__getitem__")
                     and r < len(c) else "" for c in cols]
                    for r in range(min(total, _MAX_TABLE_ROWS))]

        elif isinstance(data, (list, tuple)) and data:
            total = len(data)
            if isinstance(data[0], dict):
                seen = []
                for r in data[:_MAX_TABLE_ROWS]:
                    for k in r:
                        if k not in seen:
                            seen.append(k)
                header = [str(k) for k in seen[:_MAX_TABLE_COLS]]
                rows = [[_ax_cell(r.get(k)) for k in seen[:_MAX_TABLE_COLS]]
                        for r in data[:_MAX_TABLE_ROWS]]
            elif isinstance(data[0], (list, tuple)):
                width = min(max(len(r) for r in data), _MAX_TABLE_COLS)
                header = [f"col {i+1}" for i in range(width)]
                rows = [[_ax_cell(v) for v in list(r)[:width]]
                        for r in data[:_MAX_TABLE_ROWS]]
            else:
                header = ["value"]
                rows = [[_ax_cell(v)] for v in data[:_MAX_TABLE_ROWS]]
        else:
            return None

        if not header or not rows:
            return None
        return {"header": header, "rows": rows, "total_rows": int(total),
                "truncated": int(total) > len(rows)}
    except Exception:
        return None


def _ax_wrap_table(_orig, kind="table"):
    def _wrapped(*args, **kwargs):
        try:
            _h = _ax_take_heading()
            _a = _ax_positional_args_obj(args)
            _data = kwargs.get("data", _a[0] if _a else None)
            if _data is not None:
                _sum = _ax_table_summary(_data)
                if _sum:
                    capture_artifact(kind, _sum, table=_ax_table_rows(_data),
                                     heading=_h)
        except Exception:
            pass
        return _orig(*args, **kwargs)
    return _wrapped


def get_feature_results(feature):
    """{'metrics': [...], 'verdicts': [...], 'artifacts': [...]} for a feature.

    Always returns all three buckets, so callers can index them unconditionally
    and a session recorded before artifacts existed still reads cleanly.
    """
    _empty = {"metrics": [], "verdicts": [], "artifacts": []}
    try:
        _got = dict(st.session_state.get(_FEATURE_RESULTS_KEY, {}).get(
            str(feature), {}))
        for _k, _v in _empty.items():
            _got.setdefault(_k, list(_v))
        return _got
    except Exception:
        return {"metrics": [], "verdicts": [], "artifacts": []}


def _ax_positional_args(args):
    """Drop a leading `self` when a wrapper is invoked through the class.

    `col.metric(...)` resolves via DeltaGenerator so args are (self, label, ...),
    while `st.metric(...)` is already bound so args are (label, ...). The label
    is ALWAYS a string in both shapes, so a non-string first argument is the
    container -- a far sturdier test than sniffing a private Streamlit
    attribute, which would silently stop matching on an upgrade and take the
    whole capture layer quietly offline.
    """
    _a = list(args)
    if _a and not isinstance(_a[0], str):
        _a = _a[1:]
    return _a


def _ax_wrap_metric(_orig):
    def _wrapped(*args, **kwargs):
        try:
            # signature: metric(label, value, delta=None, ...)
            _a = _ax_positional_args(args)
            _lbl = kwargs.get("label", _a[0] if len(_a) > 0 else None)
            _val = kwargs.get("value", _a[1] if len(_a) > 1 else None)
            _dlt = kwargs.get("delta", _a[2] if len(_a) > 2 else None)
            if _lbl is not None and _val is not None:
                capture_metric(_lbl, _val, delta=_dlt)
        except Exception:
            pass
        return _orig(*args, **kwargs)
    return _wrapped


def _ax_wrap_alert(_orig, severity):
    def _wrapped(*args, **kwargs):
        try:
            _a = _ax_positional_args(args)
            _body = kwargs.get("body", _a[0] if _a else None)
            if isinstance(_body, str):
                capture_verdict(_body, severity)
        except Exception:
            pass
        return _orig(*args, **kwargs)
    return _wrapped


# Custom status chips -> the same verdict store as st.warning/error/success.
#
# Same defect class as the metric() card leak: a findings banner rendered as
# `<span class="tag warn">…</span>` through st.markdown is invisible to the
# alert wrappers, so those verdicts never reached any report. 21 of them across
# the app — including "linkage does not close over full travel", which is
# exactly the kind of finding a design-review document must not omit.
#
# Patching st.markdown rather than adding a helper means call sites need no
# edit and future chips are captured automatically. st.markdown runs thousands
# of times per rerun, so the fast substring test comes first and the regex only
# runs on the handful of strings that are actually chips.
_AX_TAG_SEV = {"bad": "fail", "warn": "warning", "good": "ok"}
_AX_TAG_RE = re.compile(
    r'<span[^>]*class="tag\s+(bad|warn|good)"[^>]*>(.*?)</span>',
    re.DOTALL | re.IGNORECASE)
_AX_HTML_TAG_RE = re.compile(r"<[^>]+>")


def _ax_wrap_markdown(_orig):
    def _wrapped(*args, **kwargs):
        try:
            _a = _ax_positional_args(args)
            _body = kwargs.get("body", _a[0] if _a else None)
            if isinstance(_body, str) and 'class="tag ' in _body:
                for _sev, _inner in _AX_TAG_RE.findall(_body):
                    # unescape too: chips written as HTML carry entities ("Pushrod &amp; rocker") that the report printed raw
                    _txt = _html.unescape(_AX_HTML_TAG_RE.sub("", _inner))
                    capture_verdict(_txt, _AX_TAG_SEV.get(_sev, "info"))
        except Exception:
            pass
        return _orig(*args, **kwargs)
    return _wrapped


#: What the capture layer wraps, on the DeltaGenerator class and on the st module.
_AX_PATCHED_NAMES = ("metric", "success", "warning", "error", "plotly_chart", "dataframe", "table", "markdown")


def _ax_patch_id():
    """Which source the wrappers on ``st`` were built from. Streamlit reruns this script on every interaction, but
    ``st`` and its class outlive a redeploy: wrappers built by the old script kept its helpers (a report kept cutting
    cells at the old 60 characters after the limit was raised to 400). A new id re-wraps from the originals."""
    try:
        s = os.stat(__file__)
        return f"{s.st_mtime_ns}:{s.st_size}"
    except Exception:
        return "1"


def _ax_unpatch():
    """Put back the functions the capture layer wrapped, so the current source can wrap them afresh."""
    from streamlit.delta_generator import DeltaGenerator as _dg
    for (owner, nm), fn in (getattr(st, "_ax_capture_originals", None) or {}).items():
        setattr(_dg if owner == "dg" else st, nm, fn)
    st._ax_capture_patched = False


if getattr(st, "_ax_capture_patched", False) and st._ax_capture_patched != _ax_patch_id():
    try:
        _ax_unpatch()
    except Exception:
        pass
if not getattr(st, "_ax_capture_patched", False):
    try:
        from streamlit.delta_generator import DeltaGenerator as _AxCapDG

        _AX_DG_CLASS = _AxCapDG
        if getattr(st, "_ax_capture_originals", None) is None:
            st._ax_capture_originals = {(o, nm): getattr(obj, nm)
                                        for o, obj in (("dg", _AxCapDG), ("st", st))
                                        for nm in _AX_PATCHED_NAMES if hasattr(obj, nm)}

        if hasattr(_AxCapDG, "metric"):
            _AxCapDG.metric = _ax_wrap_metric(_AxCapDG.metric)
        if hasattr(st, "metric"):
            st.metric = _ax_wrap_metric(st.metric)
        for _nm, _sev in (("success", "ok"), ("warning", "warning"),
                          ("error", "fail")):
            if hasattr(_AxCapDG, _nm):
                setattr(_AxCapDG, _nm,
                        _ax_wrap_alert(getattr(_AxCapDG, _nm), _sev))
            # st.<alert> is bound at import time, so patch the module too —
            # this is the same reason unit conversion had to be explicit.
            if hasattr(st, _nm):
                setattr(st, _nm, _ax_wrap_alert(getattr(st, _nm), _sev))
        # Charts and tables: for many features the plot IS the result, and a
        # document that omits it reads as though nothing was produced.
        # NB plotly_chart is already wrapped upstream by _ax_wrap_result (for
        # completion telemetry + the plot-key leak fix); wrapping the wrapper is
        # fine — each layer does its own guarded work and delegates.
        if hasattr(_AxCapDG, "plotly_chart"):
            _AxCapDG.plotly_chart = _ax_wrap_chart(_AxCapDG.plotly_chart)
        if hasattr(st, "plotly_chart"):
            st.plotly_chart = _ax_wrap_chart(st.plotly_chart)
        for _nm, _kind in (("dataframe", "table"), ("table", "table")):
            if hasattr(_AxCapDG, _nm):
                setattr(_AxCapDG, _nm,
                        _ax_wrap_table(getattr(_AxCapDG, _nm), _kind))
            if hasattr(st, _nm):
                setattr(st, _nm, _ax_wrap_table(getattr(st, _nm), _kind))
        # Custom status chips rendered through markdown (see _ax_wrap_markdown).
        if hasattr(_AxCapDG, "markdown"):
            _AxCapDG.markdown = _ax_wrap_markdown(_AxCapDG.markdown)
        if hasattr(st, "markdown"):
            st.markdown = _ax_wrap_markdown(st.markdown)
        st._ax_capture_patched = _ax_patch_id()
    except Exception:
        pass       # capture is best-effort; never block the app

# --------------------------------------------------------------------------- #
#  Cached compute layer.
#
#  Streamlit re-executes this entire script top-to-bottom on EVERY widget
#  interaction, and it runs the body of every `with tab:` block regardless of
#  which tab is visible. Without caching, that meant the thermal warm-up
#  integration (~30 s) and the GGV envelope (~2 s) were recomputed on every
#  rerun — that is why the app "took forever". These wrappers memoize the heavy
#  physics on their actual inputs, so they only recompute when something that
#  affects the result changes. Args are kept hashable (dicts/tuples/floats) so
#  cache_data can key on them.
# --------------------------------------------------------------------------- #

# RAM watchdog: below the soft limit this is one cheap file read; as the session
# approaches the 1 GB Community-Cloud ceiling it sheds Streamlit's data cache
# (recomputable results only) so a viewer never hits the "over its resource
# limits" page. Runs once per rerun, near the top. (First touch of `_mem`
# imports only suspension.mem_utils via the lazy layer — not the whole stack.)
_mem.memory_guard()

# --------------------------------------------------------------------------- #
#  Aesthetic: technical instrument panel. Dark carbon, amber/cyan telemetry,
#  monospace data, a single high-contrast accent. No generic dashboard look.
# --------------------------------------------------------------------------- #
# Web fonts come from Google; private mode leaves them out and the system fonts below take over.
_GOOGLE_FONTS = ("@import url('https://fonts.googleapis.com/css2?family=Archivo:wght@400;600;800"
                 "&family=JetBrains+Mono:wght@400;600&display=swap');")
st.markdown("""
<style>
__FONT_IMPORT__

:root{
  --bg:#0b0d10; --panel:#13171c; --panel2:#171c22;
  --line:#262d36; --ink:#e7ecf1; --dim:#8d99a6;
  --amber:#ffb02e; --cyan:#37e0d0; --red:#ff5a52; --grid:#1d242c;
}
.stApp{ background:
  radial-gradient(1200px 600px at 80% -10%, #14202655 0%, transparent 60%),
  var(--bg); color:var(--ink); }
section[data-testid="stSidebar"]{ background:var(--panel); border-right:1px solid var(--line); }
h1,h2,h3,h4{ font-family:'Archivo',sans-serif!important; letter-spacing:-.02em; }
body, p, span, div, label{ font-family:'Archivo',sans-serif; }
.mono, .stMetric, code{ font-family:'JetBrains Mono',monospace!important; }

.brand{ display:flex; align-items:baseline; gap:.6rem; border-bottom:1px solid var(--line);
        padding-bottom:.5rem; margin-bottom:.2rem;}
.brand .mark{ font-family:'Archivo'; font-weight:800; font-size:2.1rem;
        background:linear-gradient(90deg,var(--amber),var(--cyan)); -webkit-background-clip:text;
        -webkit-text-fill-color:transparent; }
.brand .sub{ color:var(--dim); font-family:'JetBrains Mono'; font-size:.78rem; letter-spacing:.18em; text-transform:uppercase;}

.card{ background:linear-gradient(180deg,var(--panel2),var(--panel));
       border:1px solid var(--line); border-radius:14px; padding:1.0rem 1.1rem; }
.metric{ display:flex; flex-direction:column; gap:.15rem; padding:.7rem .9rem;
         border:1px solid var(--line); border-radius:12px; background:var(--panel2);}
.metric .v{ font-family:'JetBrains Mono'; font-weight:600; font-size:1.45rem; line-height:1; }
.metric .k{ color:var(--dim); font-size:.7rem; letter-spacing:.12em; text-transform:uppercase;}
.metric .u{ color:var(--dim); font-size:.85rem; font-weight:400;}
.tag{ display:inline-block; font-family:'JetBrains Mono'; font-size:.7rem; padding:.18rem .5rem;
      border-radius:6px; border:1px solid var(--line); color:var(--dim);}
.good{ color:var(--cyan); border-color:#1f4d49;}
.warn{ color:var(--amber); border-color:#5a4317;}
.bad{ color:var(--red); border-color:#5a2422;}
/* Streamlit >=1.5x puts tabs on a horizontal scroll rail (role="tablist"
   with overflow-x:auto) plus chevron buttons; that rail is what "overflows".
   Force every layer to wrap and drop the scroll, then style each tab as a
   self-contained pill. Verified against the Streamlit 1.59 DOM. */
[data-testid="stTabs"] > div,
[data-testid="stTabs"] [role="tablist"],
[data-testid="stTabs"] [data-baseweb="tab-list"]{
      display:flex!important; flex-wrap:wrap!important;
      overflow:visible!important; overflow-x:visible!important;
      width:auto!important; gap:6px;
      border-bottom:1px solid var(--line); padding-bottom:8px; margin-bottom:2px; }
[data-testid="stTabsScrollLeft"], [data-testid="stTabsScrollRight"]{ display:none!important; }
[data-testid="stTabs"] [role="tab"],
[data-testid="stTab"]{
      background:var(--panel); border:1px solid var(--line);
      border-radius:8px; color:var(--dim); font-family:'JetBrains Mono'; font-size:.78rem;
      flex:0 0 auto!important; white-space:nowrap; height:auto!important; min-height:0!important;
      padding:6px 12px!important; line-height:1.1; margin:0!important; }
[data-testid="stTabs"] [role="tab"]:hover{ border-color:#34507c; color:var(--ink); }
[data-testid="stTabs"] [data-baseweb="tab-highlight"],
[data-testid="stTabs"] [data-baseweb="tab-border"]{ display:none!important; }
[data-testid="stTabs"] [role="tab"][aria-selected="true"]{ color:var(--ink); background:var(--panel2); border-color:#34507c; font-weight:600;}
.hint{ color:var(--dim); font-size:.82rem; }

/* --- 💬 KinematiK Guide: the chat bubble, fixed bottom right ------------- */
/* bottom 4.5rem: clear of Streamlit Community Cloud's "Manage app" button in the corner */
.st-key-kk_guide_fab{ position:fixed !important; right:1.4rem; bottom:4.5rem; z-index:999990;
  width:auto !important; }
.st-key-kk_guide_fab [data-testid="stPopover"] > div > button,
.st-key-kk_guide_fab [data-testid="stPopoverButton"]{ border-radius:999px; padding:.55rem 1.1rem;
  background:#34507c; color:#fff; border:0; box-shadow:0 6px 22px rgba(0,0,0,.4); font-weight:600; }
[data-testid="stPopoverBody"]{ width:min(440px, 94vw) !important; max-width:94vw; }
.kk-typing{ letter-spacing:.2em; color:var(--dim); animation:kkblink 1s infinite; }
@keyframes kkblink{ 0%,100%{opacity:.25} 50%{opacity:1} }

/* --- Sidebar: the read-only 'Your car' card ---------------------------- */
.kk-car{ border:1px solid var(--line); border-radius:8px; padding:.65rem .8rem .6rem; margin:.5rem 0 .4rem;
  background:var(--panel2); }
.kk-car-eyebrow{ font-family:'JetBrains Mono'; font-size:.66rem; letter-spacing:.2em; color:var(--dim);
  margin-bottom:.15rem; }
.kk-car-row{ padding:.32rem 0; border-bottom:1px solid var(--line); }
.kk-car-row:last-of-type{ border-bottom:0; }
.kk-car-k{ font-size:.72rem; color:var(--dim); }
.kk-car-v{ color:var(--ink); font-size:.9rem; font-variant-numeric:tabular-nums; line-height:1.3; }
.kk-car-foot{ font-size:.72rem; color:var(--dim); line-height:1.35; margin-top:.35rem; }
.kk-car-head{ display:flex; justify-content:space-between; align-items:baseline; margin-bottom:.35rem; }
.kk-ck-count{ color:var(--ink); font-size:.8rem; font-variant-numeric:tabular-nums; }
.kk-ms-lock{ border:1px solid #f5b64255; background:rgba(245,182,66,.08); border-radius:8px;
  padding:.7rem .8rem; color:var(--ink); font-size:.86rem; line-height:1.4; margin:.5rem 0; }
.kk-ms-goal{ color:var(--ink); font-size:.82rem; line-height:1.3; margin:.1rem 0 .45rem; }
.kk-ms-step{ color:var(--dim); font-size:.78rem; padding:.12rem 0; }
.kk-ms-done{ color:#3fd0c9; }
.kk-ms-now{ border-left:2px solid #f5b642; padding:.25rem 0 .25rem .55rem; margin:.4rem 0 .3rem; }
.kk-ms-now-t{ color:var(--ink); font-weight:600; font-size:.88rem; }
.kk-ms-why{ color:var(--dim); font-size:.76rem; line-height:1.35; margin-top:.15rem; }
.kk-ms-where{ color:var(--dim); font-size:.7rem; margin-top:.2rem; }
.kk-rp-bar{ height:5px; border-radius:3px; background:var(--line); overflow:hidden; }
.kk-rp-bar > div{ height:100%; background:linear-gradient(90deg,#f5b642,#3fd0c9); }
.kk-rp-entry{ border-left:2px solid #34507c; padding:.1rem 0 .1rem .55rem; margin:.15rem 0; }
.kk-rp-undone{ border-left-color:var(--line); opacity:.55; }
.kk-rp-undone .kk-rp-title{ text-decoration:line-through; }
.kk-rp-title{ color:var(--ink); font-size:.82rem; line-height:1.3; }
.kk-rp-more{ color:var(--dim); font-size:.72rem; }
.kk-rp-when{ color:var(--dim); font-size:.68rem; margin-bottom:.15rem; }
.kk-rp-m{ color:var(--ink); font-size:.74rem; line-height:1.35; font-variant-numeric:tabular-nums; }
.kk-rp-same{ color:var(--dim); }
.kk-rp-arrow{ color:#f5b642; font-size:.68rem; white-space:nowrap; }

/* --- Wind-tunnel module helpers --------------------------------------- */
.wt-intro{ display:flex; gap:.9rem; align-items:flex-start;
      background:linear-gradient(180deg,var(--panel2),var(--panel));
      border:1px solid var(--line); border-left:3px solid var(--cyan);
      border-radius:12px; padding:.85rem 1rem; margin:.2rem 0 .6rem; }
.wt-intro .ic{ font-family:'JetBrains Mono'; font-size:1.05rem; line-height:1.2;
      color:var(--cyan); flex:0 0 auto; margin-top:1px; }
.wt-intro p{ margin:0; font-size:.86rem; line-height:1.5; color:var(--ink); }
.wt-intro p + p{ margin-top:.45rem; color:var(--dim); }
.wt-intro b{ color:var(--ink); }

.wt-step{ display:flex; gap:.7rem; align-items:baseline;
      margin:.9rem 0 .35rem; }
.wt-step .n{ font-family:'JetBrains Mono'; font-weight:700; font-size:.72rem;
      letter-spacing:.04em; color:var(--bg); background:var(--amber);
      border-radius:6px; padding:.12rem .42rem; flex:0 0 auto; }
.wt-step .t{ font-family:'Archivo'; font-weight:700; font-size:1.0rem;
      letter-spacing:-.01em; }
.wt-step .t small{ font-family:'JetBrains Mono'; font-weight:400;
      font-size:.72rem; color:var(--dim); letter-spacing:.02em; }
.wt-sub{ color:var(--dim); font-size:.83rem; line-height:1.5;
      margin:.1rem 0 .5rem 0; padding-left:1.85rem; }
.wt-sub code{ font-size:.78rem; }

.wt-note{ border:1px solid var(--line); border-left:3px solid var(--amber);
      background:var(--panel2); border-radius:10px; padding:.6rem .8rem;
      margin:.35rem 0 .55rem; font-size:.82rem; line-height:1.5; color:var(--dim); }
.wt-note b{ color:var(--ink); }

.wt-verify{ display:inline-flex; gap:.4rem; align-items:center;
      font-family:'JetBrains Mono'; font-size:.7rem; color:var(--cyan);
      border:1px solid #1f4d49; border-radius:6px; padding:.18rem .5rem;
      background:#0e1a1955; }
hr{ border-color:var(--line);}
[data-testid="stMetricValue"]{ font-family:'JetBrains Mono'!important;}

/* --- Export empty-state ("waiting on numbers", not a dead end) --------- */
.es-card{ border:1px solid var(--line); border-left:3px solid var(--amber);
      background:linear-gradient(180deg,var(--panel2),var(--panel));
      border-radius:12px; padding:.95rem 1.05rem; margin:.3rem 0 .5rem; }
.es-head{ display:flex; flex-direction:column; gap:.35rem; margin-bottom:.7rem; }
.es-badge{ align-self:flex-start; font-family:'JetBrains Mono'; font-weight:700;
      font-size:.66rem; letter-spacing:.08em; text-transform:uppercase;
      color:var(--amber); border:1px solid #5a4317; border-radius:6px;
      padding:.15rem .5rem; }
.es-lead{ color:var(--ink); font-size:.88rem; line-height:1.5; }
.es-where{ color:var(--dim); font-size:.83rem; margin:.2rem 0 .55rem; }
.es-where b{ color:var(--ink); }
.es-step{ display:flex; gap:.6rem; align-items:baseline; margin:.3rem 0; }
.es-step .es-n{ font-family:'JetBrains Mono'; font-weight:700; font-size:.7rem;
      color:var(--bg); background:var(--amber); border-radius:6px;
      padding:.1rem .42rem; flex:0 0 auto; }
.es-step .es-t{ font-size:.86rem; line-height:1.45; color:var(--ink); }
.es-check-h{ font-family:'JetBrains Mono'; font-size:.68rem; letter-spacing:.09em;
      text-transform:uppercase; color:var(--dim); margin:.75rem 0 .35rem;
      padding-top:.6rem; border-top:1px solid var(--line); }
.es-check{ list-style:none; padding:0; margin:0; display:flex;
      flex-direction:column; gap:.28rem; }
.es-check li{ display:flex; gap:.5rem; align-items:center; font-size:.84rem;
      font-family:'JetBrains Mono'; }
.es-check .es-mark{ flex:0 0 auto; width:1rem; text-align:center; }
.es-check li.es-todo{ color:var(--dim); }
.es-check li.es-todo .es-mark{ color:var(--amber); }
.es-check li.es-done{ color:var(--ink); }
.es-check li.es-done .es-mark{ color:var(--cyan); }
.es-foot{ color:var(--dim); font-size:.78rem; line-height:1.5;
      margin-top:.75rem; padding-top:.6rem; border-top:1px solid var(--line); }

/* --- Mesh & DXF "how to use it" flow strip (input->calc->mesh->export) - */
.flow-strip{ display:flex; align-items:stretch; flex-wrap:wrap; gap:.35rem;
      border:1px solid var(--line); border-radius:12px; padding:.7rem .8rem;
      background:linear-gradient(180deg,var(--panel2),var(--panel));
      margin:.1rem 0 .85rem; }
.flow-step{ flex:1 1 130px; display:flex; flex-direction:column; gap:.28rem;
      padding:.15rem .25rem; }
.flow-badge{ display:inline-flex; align-items:center; gap:.4rem;
      font-family:'JetBrains Mono'; font-weight:700; font-size:.66rem;
      letter-spacing:.06em; text-transform:uppercase; color:var(--cyan); }
.flow-badge .flow-n{ color:var(--bg); background:var(--cyan); border-radius:6px;
      padding:.05rem .38rem; font-size:.66rem; }
.flow-here{ font-family:'Archivo'; font-weight:700; font-size:.86rem;
      color:var(--ink); }
.flow-sub{ font-size:.74rem; line-height:1.4; color:var(--dim); }
.flow-arrow{ align-self:center; color:var(--amber); font-size:1rem;
      font-family:'JetBrains Mono'; padding:0 .1rem; }
@media (max-width:640px){ .flow-arrow{ display:none; }
      .flow-step{ flex:1 1 100%; border-bottom:1px solid var(--line);
      padding-bottom:.45rem; } .flow-step:last-child{ border-bottom:none; } }

/* --- In-tab hardpoint summary (brings the sidebar's numbers into the tab) */
.hp-card{ border:1px solid var(--line); border-left:3px solid var(--cyan);
      background:linear-gradient(180deg,var(--panel2),var(--panel));
      border-radius:12px; padding:.9rem 1.05rem; margin:.1rem 0 .7rem; }
.hp-top{ display:flex; align-items:baseline; justify-content:space-between;
      gap:.8rem; flex-wrap:wrap; margin-bottom:.6rem; }
.hp-ttl{ font-family:'Archivo'; font-weight:700; font-size:.98rem;
      color:var(--ink); }
.hp-src{ font-family:'JetBrains Mono'; font-size:.68rem; letter-spacing:.06em;
      color:var(--dim); }
.hp-grid{ display:grid; grid-template-columns:repeat(auto-fit,minmax(150px,1fr));
      gap:.5rem; margin:.2rem 0 .3rem; }
.hp-pt{ border:1px solid var(--line); border-radius:9px; background:var(--panel2);
      padding:.5rem .65rem; }
.hp-pt .l{ font-size:.68rem; letter-spacing:.04em; color:var(--dim);
      text-transform:uppercase; margin-bottom:.2rem; }
.hp-pt .v{ font-family:'JetBrains Mono'; font-size:.86rem; color:var(--ink); }
.hp-pt.miss{ border-style:dashed; border-color:#5a4317; }
.hp-pt.miss .v{ color:var(--amber); }
.hp-derived{ display:flex; gap:1.4rem; flex-wrap:wrap; margin:.55rem 0 .2rem;
      padding-top:.55rem; border-top:1px solid var(--line); }
.hp-d{ display:flex; flex-direction:column; gap:.1rem; }
.hp-d .k{ font-size:.66rem; letter-spacing:.1em; text-transform:uppercase;
      color:var(--dim); }
.hp-d .n{ font-family:'JetBrains Mono'; font-weight:600; font-size:1.15rem;
      color:var(--cyan); }
.hp-d .n.warn{ color:var(--amber); }
.hp-note{ font-size:.8rem; line-height:1.5; color:var(--dim);
      margin-top:.5rem; }
.hp-note b{ color:var(--ink); }
.hp-here{ display:inline-flex; align-items:center; gap:.35rem;
      font-family:'JetBrains Mono'; font-size:.7rem; color:var(--cyan);
      border:1px solid #1f4d49; border-radius:6px; padding:.15rem .5rem;
      background:#0e1a1955; }

/* Buttons and download buttons — dark theme (Streamlit defaults render white) */
.stButton > button, .stDownloadButton > button{
  background:var(--panel2)!important;
  color:var(--ink)!important;
  border:1px solid var(--line)!important;
  border-radius:10px!important;
  font-family:'JetBrains Mono',monospace!important;
  font-size:.82rem!important;
  font-weight:600!important;
  transition:border-color .15s ease, background .15s ease;
}
.stButton > button:hover, .stDownloadButton > button:hover{
  border-color:var(--amber)!important;
  background:#1b222a!important;
  color:var(--amber)!important;
}
.stButton > button:active, .stDownloadButton > button:active{ background:#11161b!important; }
.stButton > button:focus, .stDownloadButton > button:focus{
  box-shadow:none!important; border-color:var(--amber)!important;
}
.stTextInput input, .stTextArea textarea, .stNumberInput input,
.stSelectbox div[data-baseweb="select"] > div{
  background:var(--panel2)!important; color:var(--ink)!important; border-color:var(--line)!important;
}
.stFileUploader > div{ background:var(--panel2)!important; border-color:var(--line)!important; }
</style>
""".replace("__FONT_IMPORT__", "" if _PRIVATE else _GOOGLE_FONTS), unsafe_allow_html=True)

# Shell paints here — header on screen before state init, imports, or the
# kinematics solve run. (Moved up from below the solve block; single source.)
st.markdown('<div class="brand"><span class="mark">◢ KinematiK</span>'
            '<span class="sub">the hour before ANSYS, SolidWorks &amp; MATLAB · open source</span></div>',
            unsafe_allow_html=True)
with st.expander("What it can and cannot do", expanded=False):
    st.markdown("It can correct and synthesise suspension geometry for part design and setup decisions, and give "
                "motion ratios and link and pickup forces, within the vehicle's operating range. The kinematics and "
                "pickup loads assume rigid links; the Compliance tab adds link, joint and pickup stiffness, checked "
                "against two independent solvers but not yet against a measured K&C test. It cannot model "
                "transients, or anything that needs measured data. Whole-car results use a separate rear corner "
                "once you enter one.")

from ui.shell import AMBER, CYAN, PLOT_LAYOUT  # noqa: E402  (plot colors and layout, shared with ui/)


# --------------------------------------------------------------------------- #
#  State
# --------------------------------------------------------------------------- #
def _vehicle_with_defaults(saved) -> dict:
    """A saved workspace's vehicle block over the defaults: a field the save left out, blank (None) or
    non-numeric where a number belongs takes the default, so one empty field never breaks every page."""
    import math as _m
    vp = VehicleParams().__dict__.copy()
    if not isinstance(saved, dict):
        return vp
    for k, v in saved.items():
        d = vp.get(k)
        if v is None:
            continue
        if isinstance(d, (int, float)) and not isinstance(d, bool):
            try:
                if isinstance(v, bool) or not _m.isfinite(float(v)):
                    continue
            except (TypeError, ValueError):
                continue
        vp[k] = v
    return vp


def init_state():
    if "hp" not in st.session_state:
        st.session_state.hp = Hardpoints.default().as_dict()
    if "vp" not in st.session_state:
        st.session_state.vp = VehicleParams().__dict__.copy()
    else:
        _fixed_vp = _vehicle_with_defaults(st.session_state.vp)
        if _fixed_vp != st.session_state.vp:          # a blank or non-numeric field from an old save
            st.session_state.vp = _fixed_vp
    # Tire model: start on the generic default so grip/balance run on a real Magic
    # Formula from the first load. Replaced by a TTC-fitted tire when one is loaded.
    if "tire_coeffs" not in st.session_state:
        dt = tire_mod.default_tire()
        st.session_state.tire_coeffs = dict(dt.coeffs)
        st.session_state.tire_fnomin = dt.FNOMIN
        st.session_state.tire_source = "Generic FSAE default (not your tire)"
        st.session_state.tire_is_default = True
    # Subsystem interface ledger — the cross-team integration contract.
    if "ledger" not in st.session_state:
        st.session_state.ledger = interfaces_mod.blank_ledger().as_dict()

init_state()

POINTS = [
    ("upper_front_inner", "Upper wishbone · forward chassis pickup"),
    ("upper_rear_inner",  "Upper wishbone · rearward chassis pickup"),
    ("lower_front_inner", "Lower wishbone · forward chassis pickup"),
    ("lower_rear_inner",  "Lower wishbone · rearward chassis pickup"),
    ("upper_outer",       "Upper ball joint (upright)"),
    ("lower_outer",       "Lower ball joint (upright)"),
    ("tie_rod_inner",     "Tie rod · inner (rack)"),
    ("tie_rod_outer",     "Tie rod · outer (upright)"),
    ("wheel_center",      "Wheel centre"),
    ("contact_patch",     "Contact patch"),
]

# Optional pushrod / rocker pickups. When all are present the tool reports the REAL
# motion ratio (k_wheel = k_spring·MR²) instead of the direct-acting proxy.
ROCKER_POINTS = [
    ("pushrod_outer",  "Pushrod · outer (on wishbone/upright)"),
    ("rocker_pivot",   "Rocker · pivot"),
    ("rocker_axis",    "Rocker · pivot axis (direction)"),
    ("rocker_pushrod", "Rocker · pushrod pickup"),
    ("rocker_spring",  "Rocker · spring pickup"),
    ("spring_inner",   "Spring/damper · chassis mount"),
]

# A direct-acting damper reuses two of the rocker slots: its lower mount rides on
# the body `pushrod_attach` names, and its top mount is the chassis mount.
DIRECT_DAMPER_POINTS = [
    ("pushrod_outer", "Damper · lower mount (on wishbone/upright)"),
    ("spring_inner",  "Damper · chassis mount"),
]


# Provenance / confidence badges live in suspension/provenance.py so the ui/
# tool modules can import them without a circular dependency on this file. Re-
# exported here for the app-body call sites. One honest provenance signal per
# derived output, in the shared EvidenceGrade vocabulary — see that module.


def metric(label, value, unit="", cls=""):
    # Convert the displayed number + unit into the user's chosen unit system.
    # The model stays metric; only this presentation layer converts. Compound
    # units (e.g. "°/10mm", "N/mm @35") get bespoke handling.
    if unit in ("°/10mm",) or str(unit).startswith("N/mm"):
        value, unit = units_mod.convert_compound(str(value), unit)
    else:
        value = units_mod.convert_value_str(str(value), unit)
        unit = units_mod.label(unit)
    # Feed the documentation capture layer.
    #
    # This is where every headline number in KinematiK actually comes from:
    # ~500 call sites render their cards through here, and only two use
    # Streamlit's native st.metric. The capture layer patches st.metric, so
    # until now it saw essentially nothing — which is exactly why feature and
    # subsystem reports came out as a list of chart titles with no figures in
    # them. Capturing at the ONE point every card passes through fixes all 500
    # sites at once and cannot drift when someone adds a tool.
    #
    # Post-conversion on purpose: the report must record the number the member
    # was looking at, in the unit system they had selected.
    try:
        capture_metric(label, f"{value} {unit}".strip(), quality=cls or None)
    except Exception:
        pass       # documentation must never break a render
    return f"""<div class="metric"><span class="k">{label}</span>
    <span class="v {cls}">{value}<span class="u"> {unit}</span></span></div>"""


def umetric(container, label, value_num, unit="", *, fmt="{:.0f}", **kwargs):
    """Unit-aware wrapper around Streamlit's native ``.metric``. Pass the metric
    (SI) NUMBER and its metric unit; this converts BOTH to the active unit system
    before display, so native metric widgets honour the imperial toggle instead
    of staying stuck on metric. ``container`` is the column/st object to draw on.

    Example: ``umetric(_mt[0], "Rotor mass", m_kg, "kg", fmt="{:.0f}")`` shows kg
    in metric and lb in US automatically.
    """
    try:
        disp = units_mod.from_metric(float(value_num), unit)
        u = units_mod.label(unit)
        val_str = fmt.format(disp)
        text = f"{val_str} {u}".strip()
    except Exception:
        text = f"{value_num} {unit}".strip()
    return container.metric(label, text, **kwargs)


def uconv_series(values, unit, *, delta=False):
    """Convert a whole metric data series to the active unit system, for plotting.
    Pair with ``units_mod.ulabel`` on the axis title so the curve and its axis
    always agree. ``delta=True`` for difference quantities (gradients) so the
    temperature offset is not applied."""
    fn = units_mod.from_metric_delta if delta else units_mod.from_metric
    try:
        return [fn(float(v), unit) for v in values]
    except Exception:
        return list(values)


def uval(value_num, unit, *, fmt="{:.0f}", delta=False):
    """Return a ``"<converted_value> <label>"`` string for an inline f-string.

    Converts a metric (SI) number and its unit to the active system, so dynamic
    captions/markdown that splice a value next to a hardcoded unit honour the
    imperial toggle. ``delta=True`` for differences (no temperature offset)."""
    fn = units_mod.from_metric_delta if delta else units_mod.from_metric
    try:
        disp = fn(float(value_num), unit)
        return f"{fmt.format(disp)} {units_mod.label(unit)}"
    except Exception:
        return f"{value_num} {unit}"


def _install_unit_aware_messages():
    """Route every message-channel string (metric/caption/error/warning/
    success/info) through units_mod.ulabel + usentence at render time, on every
    container (st.*, columns, sidebar, expanders).

    Why a choke point instead of 200 per-site edits: the convention (uval /
    uconv_series / unum) is applied at ~350 sites but has drifted at dozens of
    older message strings ("… 180 MPa > 120 MPa …", fade-test °C summaries) and
    would drift again. usentence converts ONLY metric-token+number pairs and
    ulabel only bare metric tokens, and both are no-ops in metric mode — so
    already-converted strings (e.g. built with uval → "507 lb") pass through
    untouched, half-converted strings get their remaining metric halves fixed,
    and deliberate metric references without numbers stay as written.

    Failure-safe: if a future Streamlit rename breaks the patch, the except
    leaves the original methods in place — displays fall back to metric,
    exactly today's behaviour.
    """
    if st.session_state.get("_unit_msgs_patched"):
        return
    try:
        from streamlit.delta_generator import DeltaGenerator as _DG

        # Resolve the two prettifier helpers ONCE, defensively. units_mod is a
        # lazy module; if its underlying import is broken on a given deploy,
        # even getattr(..., None) can RAISE (a non-AttributeError from inside
        # __getattr__ isn't swallowed by the default). So wrap the whole
        # resolution — including forcing the import — in try/except and fall
        # back to a pure pass-through. This is what makes the label patch safe
        # no matter what state the deployed units module is in.
        _usentence = _ulabel = None
        try:
            # Force the real, fully-imported module object ONCE. Everything below
            # binds concrete function objects off it, so the render-time closure
            # never touches the lazy proxy again (a re-triggered import that
            # fails mid-session must not be able to crash a caption/metric call).
            import importlib as _il
            _um = _il.import_module("suspension.units")
            _us = getattr(_um, "usentence", None)
            _ul = getattr(_um, "ulabel", None)
            # Only accept genuinely callable, non-lazy functions.
            if callable(_us) and callable(_ul):
                _usentence, _ulabel = _us, _ul
        except Exception:
            _usentence = _ulabel = None
        _prettify_ok = callable(_usentence) and callable(_ulabel)

        def _conv(x):
            # Prettify unit labels in widget strings. This wraps EVERY Streamlit
            # widget, so it must never raise. Guarded three ways: only strings,
            # only when both helpers resolved, and any failure returns the
            # original string.
            if not (_prettify_ok and isinstance(x, str)):
                return x
            try:
                return _usentence(_ulabel(x))
            except Exception:
                return x

        def _wrap(fn, nstr):
            def _f(self, *a, **kw):
                a = tuple(_conv(v) for v in a[:nstr]) + a[nstr:]
                for k in ("label", "value", "delta", "body", "help"):
                    if isinstance(kw.get(k), str):
                        kw[k] = _conv(kw[k])
                return fn(self, *a, **kw)
            return _f

        # (method, how many leading positional args are display strings)
        for name, nstr in (("metric", 3), ("caption", 1), ("error", 1),
                           ("warning", 1), ("success", 1), ("info", 1)):
            orig = getattr(_DG, name, None)
            if orig is not None and not getattr(orig, "_unit_aware", False):
                w = _wrap(orig, nstr)
                w._unit_aware = True
                setattr(_DG, name, w)
        st.session_state["_unit_msgs_patched"] = True
    except Exception:
        pass       # fall back to unpatched (metric) displays


_install_unit_aware_messages()


# Unit-aware widgets now live in suspension/units.py so every ui/*.py module
# can share the exact same metric<->US round-trip. Thin delegators here keep the
# original names (and the lazy units import) so the ~100 existing call sites in
# this file keep working unchanged.
def unum(*a, **k):
    return units_mod.unum(*a, **k)


def uslider(*a, **k):
    return units_mod.uslider(*a, **k)


def uselect_slider(*a, **k):
    return units_mod.uselect_slider(*a, **k)


# --------------------------------------------------------------------------- #
#  Generic-topology hardpoint editing
# --------------------------------------------------------------------------- #
# The double-wishbone path edits a `Hardpoints` set. EVERY other topology compiles
# to a `Mechanism` with a dict of named points (ground / free / carried). We let
# the user edit those point coordinates live too: build the base mechanism, apply
# the user's per-topology coordinate overrides, then re-compile and solve. Edits
# are stored per topology so each architecture keeps its own geometry.

# Friendly labels + role grouping. Point names come from topologies.py; this maps
# the terse internal names to something a student can read. Anything not listed
# falls back to the raw name, so new templates still edit fine.
_POINT_LABELS = {
    # double wishbone
    "ufi": "Upper wishbone · front inner", "uri": "Upper wishbone · rear inner",
    "lfi": "Lower wishbone · front inner", "lri": "Lower wishbone · rear inner",
    "tri": "Tie rod · inner (rack)", "uo": "Upper ball joint",
    "lo": "Lower ball joint", "tro": "Tie rod · outer",
    # MacPherson
    "st": "Strut top mount", "sl": "Strut lower (upright)",
    # multilink
    "in0": "Link 1 · inner", "in1": "Link 2 · inner", "in2": "Link 3 · inner",
    "in3": "Link 4 · inner", "in4": "Toe link · inner",
    "out0": "Link 1 · outer", "out1": "Link 2 · outer", "out2": "Link 3 · outer",
    "out3": "Link 4 · outer", "out4": "Toe link · outer",
    # trailing / semi-trailing
    "pi": "Pivot · inboard", "po": "Pivot · outboard", "hub": "Hub",
    # solid axle
    "lat_in": "Lateral device · chassis", "lat": "Lateral device · axle",
    "lin0": "Link 1 · inner", "lin1": "Link 2 · inner", "lin2": "Link 3 · inner",
    "lout0": "Link 1 · axle", "lout1": "Link 2 · axle", "lout2": "Link 3 · axle",
    "axL": "Axle · left end", "axR": "Axle · right end",
    # twist beam
    "piL": "Pivot · left", "beamR_ground": "Beam · right ground",
    "hubL": "Hub · left", "beamL": "Beam · left",
    # truck steer
    "kpt": "Kingpin · top", "kpb": "Kingpin · bottom", "sp": "Spindle",
    "sa": "Steering arm", "dragc": "Drag link · chassis",
    # carried wheel points (all topologies)
    "wc": "Wheel centre", "cp": "Contact patch",
}

_ROLE_HEADERS = {
    "ground":  "Chassis pickups (fixed)",
    "free":    "Free joints (solved)",
    "carried": "Wheel-carrier points",
}


def _from_links_default():
    """A raw double-wishbone expressed through the free-form `from_links` builder.
    Gives the 'Experimental / free-form' topology a sensible, solvable starting
    geometry (it ships without an example(), so selecting it used to crash)."""
    chassis = {"ufi": [-100, 240, 280.8], "uri": [130, 240, 299.2],
               "lfi": [-110, 200, 122.5], "lri": [140, 200, 117.5],
               "tri": [100, 230, 160]}
    free = {"uo": [12, 540, 300], "lo": [-5, 575, 110], "tro": [90, 560, 150]}
    carried = {"wc": ("upright", [0, 600, 228]), "cp": ("upright", [0, 605, 0])}
    links = [("ufi", "uo", "upper_fore"), ("uri", "uo", "upper_aft"),
             ("lfi", "lo", "lower_fore"), ("lri", "lo", "lower_aft"),
             ("tri", "tro", "tie_rod")]
    return topo_mod.from_links(
        chassis, free, carried, links, carrier_body="upright",
        carrier_defining=["uo", "lo", "tro"], wheel_center="wc",
        contact_patch="cp", drive_point="wc", steer_point="tro",
        static_camber=-1.3, label="experimental")


def build_base_mechanism(topo_key):
    """Fresh, unedited Mechanism for a topology key (no user overrides applied)."""
    if topo_key == "from_links":
        return _from_links_default()
    return topo_mod.example(topo_key)


def mechanism_point_coords(topo_key):
    """name -> (role, [x,y,z]) for every editable point of the base mechanism."""
    mech = build_base_mechanism(topo_key)
    out = {}
    for nm, p in mech.points.items():
        out[nm] = (p.role, [float(c) for c in np.asarray(p.pos, float).ravel()])
    return out



# --------------------------------------------------------------------------- #
#  Import bridge: importer canonical keys -> each topology's native point names.
#  The hardpoint importer (suspension.hardpoint_import) emits CANONICAL keys
#  (e.g. "strut_top", "link1_inner", "arm_hub"). The double-wishbone editor
#  stores under those same canonical keys in st.session_state['hp'], but every
#  OTHER topology's live editor stores under the builder's SHORT names (from
#  topologies.py: "st", "sl", "in1", "out1", "pi", "po", "hub", ...). This table
#  translates so an import can populate any topology's editor, not just wishbone.
#  wheel_center/contact_patch ("wc"/"cp") are shared by every topology.
# --------------------------------------------------------------------------- #
_IMPORT_KEY_TO_NATIVE = {
    "double_wishbone": None,   # None = keys already match the wishbone store
    "macpherson": {
        "strut_top": "st", "strut_lower": "sl",
        "lower_front_inner": "lfi", "lower_rear_inner": "lri",
        "lower_outer": "lo", "tie_rod_inner": "tri", "tie_rod_outer": "tro",
        "wheel_center": "wc", "contact_patch": "cp",
    },
    "multilink": {
        **{f"link{i}_inner": f"in{i}" for i in range(1, 7)},
        **{f"link{i}_outer": f"out{i}" for i in range(1, 7)},
        "wheel_center": "wc", "contact_patch": "cp",
    },
    "five_link": {
        **{f"link{i}_inner": f"in{i}" for i in range(1, 7)},
        **{f"link{i}_outer": f"out{i}" for i in range(1, 7)},
        "wheel_center": "wc", "contact_patch": "cp",
    },
    "trailing_arm": {
        "arm_pivot_inboard": "pi", "arm_pivot_outboard": "po", "arm_hub": "hub",
        "wheel_center": "wc", "contact_patch": "cp",
    },
    "semi_trailing_arm": {
        "arm_pivot_inboard": "pi", "arm_pivot_outboard": "po", "arm_hub": "hub",
        "wheel_center": "wc", "contact_patch": "cp",
    },
    "twist_beam": {
        "arm_pivot_inboard": "piL", "arm_hub": "hubL",
        "wheel_center": "wc", "contact_patch": "cp",
    },
}


def _apply_import_to_topology(topo_key, mapped):
    """Write imported {canonical_key: [x,y,z]} into the correct editor store for
    the active topology. Returns (n_applied, skipped_keys). Wishbone writes the
    canonical keys straight into session_state['hp']; other topologies translate
    to native names and write into session_state['topo_hp'][topo_key]. Keys with
    no native slot for this topology are skipped and reported, never guessed."""
    applied, skipped = 0, []
    if topo_key == "double_wishbone":
        for k, xyz in mapped.items():
            st.session_state.hp[k] = list(xyz)
            for ax in "xyz":
                st.session_state.pop(f"{k}_{ax}", None)
            applied += 1
        return applied, skipped
    bridge = _IMPORT_KEY_TO_NATIVE.get(topo_key) or {}
    store = st.session_state.setdefault("topo_hp", {}).setdefault(topo_key, {})
    for k, xyz in mapped.items():
        native = bridge.get(k)
        if native is None:
            skipped.append(k)
            continue
        store[native] = list(xyz)
        # clear the editor widget's cached display value so it re-reads
        st.session_state.pop(f"topo_{topo_key}_{native}_x", None)
        st.session_state.pop(f"topo_{topo_key}_{native}_y", None)
        st.session_state.pop(f"topo_{topo_key}_{native}_z", None)
        applied += 1
    return applied, skipped


def mechanism_with_overrides(topo_key, coords):
    """Build the base mechanism for the topology and move its points to the
    user-edited coordinates, ready to compile + solve."""
    mech = build_base_mechanism(topo_key)
    for nm, xyz in (coords or {}).items():
        if nm in mech.points:
            mech.points[nm].pos = np.asarray(xyz, float)
    mech._compiled = False
    return mech


PROJECT_PATH = os.path.join(os.getcwd(), "project.json")


def _active_workspace_ctx():
    """The WorkspaceContext set by the sign-in gate (auth_ui.require_workspace),
    or None when Supabase isn't configured (legacy local single-user mode).
    Reads from session_state so every store constructor — cached or ad-hoc —
    sees the same tenant binding for this session."""
    return st.session_state.get("_kx_workspace_ctx")


def _make_store():
    """Single construction point for the project store. Tenant-aware:

      * Workspace context present (user signed in, workspace chosen)
            -> a store whose ENTIRE persistence surface is scoped to that
               workspace: writes are stamped workspace_id, reads filter by it,
               and Supabase RLS re-enforces membership on the server. This is
               the Option-B tenant wall; the anon key alone can no longer read
               or write project rows.
      * No context (Supabase not configured)
            -> the legacy local JSON store, unchanged, for laptops and tests.

    Every call site goes through here so no path can accidentally fall back to
    the old anon-key ProjectStore(PROJECT_PATH) once tenancy is active.
    """
    ctx = _active_workspace_ctx()
    if ctx is not None:
        from suspension.workspace import workspace_store
        return workspace_store(ctx, root=os.getcwd())
    if _in_preview():
        # Preview (accounts on, visitor not signed in): an in-memory store held in this session only. It must
        # never fall through to ProjectStore's auto-detected Supabase backend, which is the shared legacy row.
        from suspension import preview as _pv
        return project_mod.ProjectStore(PROJECT_PATH, backend=_pv.backend(st.session_state))
    return project_mod.ProjectStore(PROJECT_PATH)


def _in_preview() -> bool:
    """Accounts are on, nobody is signed in, and this session has started its preview."""
    from suspension import preview as _pv
    return bool(globals().get("ENABLE_LOGIN")) and _active_workspace_ctx() is None \
        and _pv.started(st.session_state)


def get_store():
    """Return the project store, cached in session_state for the life of the
    session.

    Why cache instead of reconstructing from disk every rerun: on ephemeral hosts
    (Streamlit Cloud) the working directory can be read-only or wiped, so a
    `save()` to the local JSON file may be rejected. If we rebuilt the store from
    disk on the next rerun, the trace/wire just added would vanish and the PCB and
    harness checks would forever say "nothing to check". Holding the live store in
    session_state means edits persist for the session regardless of whether the
    backend write succeeded; `save()` still runs for cross-session persistence
    where the backend allows it.

    The cache is keyed by the active workspace id, so switching workspaces in the
    picker rebuilds the store against the new tenant rather than serving the
    previous tenant's cached data.
    """
    ctx = _active_workspace_ctx()
    ws_key = ctx.workspace_id if ctx is not None else ("__preview__" if _in_preview() else "__local__")
    cached = st.session_state.get("_project_store")
    if cached is None or st.session_state.get("_project_store_ws") != ws_key:
        _switching = ("_project_store_ws" in st.session_state
                      and st.session_state.get("_project_store_ws") != ws_key)
        cached = _make_store()
        st.session_state["_project_store"] = cached
        st.session_state["_project_store_ws"] = ws_key
        if _switching:
            # Captured feature results (the tables and numbers a feature report
            # is built from) live in the session, not the workspace. Left in
            # place, one team's link loads printed in another workspace's
            # report under that team's name. Everything else is
            # workspace-scoped, so these are too.
            st.session_state.pop(_FEATURE_RESULTS_KEY, None)
        # Integration ledger seeding — LOCAL (no-tenancy) mode only. When a
        # workspace context is active, the ledger is a CROSS-WORKSPACE shared
        # surface and is seeded by get_shared_store() instead, so switching
        # workspaces neither reseeds nor resets it.
        if ctx is None:
            _saved_led = getattr(cached, "ledger", {}) or {}
            if _saved_led:
                st.session_state.ledger = dict(_saved_led)
            elif _switching:
                st.session_state.ledger = interfaces_mod.blank_ledger().as_dict()
    return cached


# --------------------------------------------------------------------------- #
#  ECOSYSTEM-SHARED SCOPE
#  (Lead Notes · Integration ledger · Team CAD library)
#
#  Product decision: a project lead who creates workspaces and hands invite
#  links to their subsystem leads is one ECOSYSTEM (an "org"). Within that
#  ecosystem, these three surfaces are shared across ALL of its workspaces —
#  a note posted, a ledger declaration, or a CAD file uploaded in any of them
#  is visible from every other one. A different project lead's set of
#  workspaces is a completely separate ecosystem: nothing crosses between
#  ecosystems. Everything else (geometry, weights, decisions/handover, pedal
#  inputs, …) stays strictly workspace-scoped as before.
#
#  Mechanism: each ecosystem has ONE designated shared workspace (a normal
#  workspace row flagged is_shared_scope, provisioned server-side — see
#  shared_scope.sql). A SECOND store is bound to that workspace id; all
#  reads/writes of the three shared surfaces go through get_shared_store() /
#  _make_shared_store(); the per-workspace store is untouched.
#
#  Resolution order for "which workspace is my ecosystem's shared scope":
#    1. ctx attribute — auth_ui can stash shared_workspace_id on the
#       WorkspaceContext at sign-in (preferred once workspace.py is updated);
#    2. KINEMATIK_SHARED_WORKSPACE_ID env/secret — manual override for
#       single-team deployments;
#    3. the kinematik_shared_workspace(uuid) RPC (created by shared_scope.sql),
#       called through whatever Supabase client handle the store backend
#       exposes.
#  If none resolve, the shared store FAILS CLOSED to the per-workspace store:
#  no cross-workspace sharing, and — critically — no risk of leaking one
#  ecosystem's notes into another. Server-side RLS enforces the ecosystem
#  boundary regardless of anything this client does.
#
#  With tenancy OFF (ENABLE_LOGIN False) there is only one store, so the
#  shared store IS the project store and behaviour is exactly as before.
# --------------------------------------------------------------------------- #

def _resolve_shared_workspace_id():
    """The id of THIS ecosystem's shared workspace, or None if it can't be
    determined (fail closed -> workspace-scoped). Cached in session_state per
    active workspace; a failed resolution is also cached for the session so we
    don't re-hit the backend on every rerun. Never raises."""
    ctx = _active_workspace_ctx()
    if ctx is None:
        return None
    _ws = getattr(ctx, "workspace_id", None)
    _cache = st.session_state.setdefault("_kx_shared_ws_cache", {})
    if _ws in _cache:
        return _cache[_ws]

    _resolved = None
    # 1) stashed on the context at sign-in (workspace.py / auth_ui support).
    for _attr in ("shared_workspace_id", "org_shared_workspace_id",
                  "ecosystem_workspace_id"):
        _v = getattr(ctx, _attr, None)
        if _v:
            _resolved = str(_v)
            break
    # 2) manual override for single-team deployments.
    if _resolved is None:
        try:
            _resolved = (os.environ.get("KINEMATIK_SHARED_WORKSPACE_ID")
                         or st.secrets.get("KINEMATIK_SHARED_WORKSPACE_ID")
                         or None)
        except Exception:
            _resolved = os.environ.get("KINEMATIK_SHARED_WORKSPACE_ID") or None
    # 3) ask the server (RPC from shared_scope.sql) through any Supabase
    #    client handle we can reach on the active store's backend.
    if _resolved is None and _ws:
        try:
            _backend = getattr(get_store(), "backend", None)
            _client = None
            for _cattr in ("client", "supabase", "sb", "_client"):
                _client = getattr(_backend, _cattr, None)
                if _client is not None and hasattr(_client, "rpc"):
                    break
                _client = None
            if _client is not None:
                _res = _client.rpc("kinematik_shared_workspace",
                                   {"for_workspace": str(_ws)}).execute()
                _data = getattr(_res, "data", None)
                if _data:
                    _resolved = str(_data if isinstance(_data, str)
                                    else (_data[0] if isinstance(_data, list)
                                          else _data))
        except Exception:
            _resolved = None
    if _resolved is not None and str(_resolved) == str(_ws):
        # The active workspace IS the shared one (e.g. a one-workspace
        # ecosystem) — the per-workspace store already covers it.
        _resolved = None
    _cache[_ws] = _resolved
    return _resolved


def _shared_workspace_ctx():
    """A WorkspaceContext bound to THIS ecosystem's shared workspace, or None
    when there is no tenancy, the shared workspace can't be resolved, or the
    context can't be rebuilt. A None return simply falls back to the
    per-workspace store. Never raises.

    NB: WorkspaceContext.workspace_id is a read-only property derived from a
    nested frozen Workspace, so we can't just mutate the id — we build a fresh
    Workspace(id=shared) and a fresh context around it, carrying the SAME
    signed-in identity (user_id / access_token / role / email) so Supabase RLS
    still sees the human, and membership is re-checked server-side."""
    ctx = _active_workspace_ctx()
    if ctx is None:
        return None
    _shared_id = _resolve_shared_workspace_id()
    if not _shared_id:
        return None
    try:
        from suspension.workspace import WorkspaceContext as _WC, Workspace as _WS
        _orig_ws = getattr(ctx, "workspace", None)
        _shared_ws = _WS(
            id=str(_shared_id),
            name="(shared scope)",
            kind=getattr(_orig_ws, "kind", "team") or "team",
        )
        return _WC(
            workspace=_shared_ws,
            user_id=getattr(ctx, "user_id", "") or "",
            access_token=getattr(ctx, "access_token", "") or "",
            role=getattr(ctx, "role", "member") or "member",
            email=getattr(ctx, "email", "") or "",
        )
    except Exception:
        return None


def _make_shared_store():
    """Construct a store bound to this ecosystem's shared scope. Falls back to
    the ordinary per-workspace/local store when tenancy is off or the shared
    scope can't be resolved, so nothing can crash on the fallback path."""
    _ctx = _shared_workspace_ctx()
    if _ctx is not None:
        try:
            from suspension.workspace import workspace_store
            _s = workspace_store(_ctx, root=os.getcwd())
            _s._kx_shared_scope = True
            return _s
        except Exception:
            pass
    return _make_store()


def shared_scope_active():
    """True when the three shared surfaces are genuinely riding a separate
    ecosystem-shared workspace (vs. quietly falling back to the per-workspace
    store). Lets UI copy be honest about delivery scope."""
    return (_active_workspace_ctx() is not None
            and _resolve_shared_workspace_id() is not None)


def get_shared_store():
    """Session-cached shared-scope store (mirror of get_store()).

    With tenancy OFF this simply returns get_store() — one store, one cache,
    zero behaviour change. With tenancy ON it caches its own store keyed by
    the active workspace (a switch may land in a DIFFERENT ecosystem, whose
    shared scope is a different workspace) and seeds the session's Integration
    ledger from the SHARED store — the ledger is an ecosystem surface, so
    switching between workspaces of the SAME ecosystem doesn't reset it."""
    ctx = _active_workspace_ctx()
    if ctx is None:
        return get_store()
    _ctx_key = getattr(ctx, "workspace_id", None) or "__ws__"
    cached = st.session_state.get("_shared_project_store")
    if cached is None or st.session_state.get("_shared_project_store_for") != _ctx_key:
        cached = _make_shared_store()
        st.session_state["_shared_project_store"] = cached
        st.session_state["_shared_project_store_for"] = _ctx_key
        _saved_led = getattr(cached, "ledger", {}) or {}
        if _saved_led and not (st.session_state.get("ledger") or {}).get("interfaces"):
            st.session_state.ledger = dict(_saved_led)
    return cached


# --------------------------------------------------------------------------- #
#  Store-agnostic CAD-library accessors.
#
#  The Team CAD library reads the shared store via cad_files_for()/cad_subsystems().
#  Those methods live on ProjectStore — but on a deployment where project.py is an
#  older revision than this app file, the method may be ABSENT, and calling it at
#  module render time raises a redacted AttributeError that takes the whole page
#  down (this exact crash: `_cad_store.cad_files_for(None)`). These helpers make
#  the render path independent of the store's method surface: they read the raw
#  `cad_files` list defensively and do the filtering/sorting here, so the CAD
#  library degrades to "empty" rather than crashing when the store is stale or
#  half-built. Behaviour matches ProjectStore.cad_files_for / .cad_subsystems.
# --------------------------------------------------------------------------- #
def _store_cad_files(store, subsystem=None):
    """Library entries newest-first, optionally filtered by subsystem tag
    (case-insensitive). Works whether or not the store defines cad_files_for.
    Never raises."""
    # Prefer the store's own method when it exists and works (keeps a single
    # source of truth on stores that have it); fall back to reading the list.
    meth = getattr(store, "cad_files_for", None)
    if callable(meth):
        try:
            return meth(subsystem)
        except Exception:
            pass
    files = list(getattr(store, "cad_files", None) or [])
    if subsystem:
        s = str(subsystem).strip().lower()
        files = [c for c in files if (getattr(c, "subsystem", "") or "").lower() == s]
    return sorted(files, key=lambda c: getattr(c, "ts", ""), reverse=True)


def _store_cad_subsystems(store):
    """Unique, sorted subsystem tags in the library. Never raises."""
    meth = getattr(store, "cad_subsystems", None)
    if callable(meth):
        try:
            return meth()
        except Exception:
            pass
    tags = set()
    for c in (getattr(store, "cad_files", None) or []):
        t = (getattr(c, "subsystem", "") or "").strip()
        if t:
            tags.add(t)
    return sorted(tags)


def publish_ledger(led_dict):
    """THE way to update the Integration ledger: set the session copy AND
    persist it with the project, so declarations survive restarts and show up
    in Project history ("suspension: wheel_rate 28 → 31 by lead@…"). Before
    this, the ledger lived only in session_state and evaporated whenever
    Streamlit Cloud recycled the process.

    The ledger is a CROSS-WORKSPACE shared surface: it persists to the shared
    scope store, so a declaration made in one workspace is visible from every
    other workspace (with tenancy off this is the ordinary project store)."""
    st.session_state["ledger"] = led_dict
    _s = get_shared_store()
    _s.ledger = dict(led_dict)
    return save_store(_s)


_PEDAL_THROTTLE_KEYS = (
    # throttle springs (primary + backup, each: rate/arm/preload/travel/measured)
    "tr_k_primary", "tr_arm_primary", "tr_pre_primary", "tr_trav_primary",
    "tr_meas_primary",
    "tr_k_backup", "tr_arm_backup", "tr_pre_backup", "tr_trav_backup",
    "tr_meas_backup",
    # resistance + margin
    "tr_fric", "tr_cable", "tr_sensor", "tr_margin",
    # a measured rate fitted from a bench log this session
    "tr_k_measured",
    # brake pedal geometry
    "pedal_mat", "pedal_w", "pedal_t", "pedal_lever", "pedal_load",
    "pedal_load_pin2000",
    "pedal_bolt", "pedal_edge", "pedal_weld_leg", "pedal_weld_len",
    "pedal_box_nfeet",
    # transient snap inputs
    "snap_plate_m", "snap_plate_r", "snap_refl_m", "snap_refl_a",
    "snap_theta_open",
    # advanced snap physics
    "snap_lash_deg", "snap_lash_frac", "snap_cam_on", "snap_cam_closed",
    "snap_cam_mid", "snap_cam_open", "snap_intake_v", "snap_aero_coeff",
    "snap_plate_A", "snap_aero_opens",
    # manifold coupling + flutter
    "td_plenum", "td_bore", "td_draw", "td_mtc", "td_ktheta", "td_cstruct",
    "td_caero", "td_crefv", "td_fintake",
    "td_caero_cosim", "td_crefv_cosim",
)


def build_project_bundle(hp=None) -> dict:
    """The one definition of the exported kinematik_project.json bundle —
    shared by the Save tab and the migration-backup banner so the two can
    never drift. `hp` lets the Save tab pass the preset-applied hardpoints;
    the banner falls back to the session's raw hardpoints."""
    _store_for_save = get_store()
    return {
        "kinematik_version": "1.0",
        "saved": _datetime.datetime.now().isoformat(timespec="seconds"),
        "hardpoints": hp if hp is not None else st.session_state.get("hp", {}),
        "hardpoints_rear": st.session_state.get("hp_rear"),
        "topology": st.session_state.get("topology", "double_wishbone"),
        "topo_hardpoints": st.session_state.get("topo_hp", {}),
        "vehicle": st.session_state.get("vp"),
        "rulebook": st.session_state.get("rulebook"),
        "ledger": st.session_state.get("ledger"),
        "integration_document": st.session_state.get(
            "_kinematik_integration_document"),
        "handover": json.loads(_store_for_save.as_json()),
        # Pedal-box / throttle-return inputs, so measured springs and pedal
        # geometry survive save/load and never have to be re-entered. Only raw
        # widget values (derived verdicts recompute on load).
        "pedal_throttle": {
            k: st.session_state.get(k)
            for k in _PEDAL_THROTTLE_KEYS
            if st.session_state.get(k) is not None
        },
    }


def apply_project_bundle(data: dict, include_shared_ledger: bool = True) -> None:
    """Apply an exported kinematik_project.json bundle to THIS session and
    persist it to the active project store. One code path for both the
    'Load project' uploader and the migration 'restore your backup' flow, so
    the two can never drift. Raises on a malformed file — callers surface it.

    include_shared_ledger: with ecosystem sharing active, the Integration
    ledger in a backup would overwrite the TEAM-WIDE shared ledger, not just
    this workspace's view — callers in tenancy mode pass the user's explicit
    choice (checkbox, default off). In local mode it's always applied, as
    before."""
    if not isinstance(data, dict):
        raise ValueError("not a KinematiK project bundle (expected a JSON object)")
    if "hardpoints" in data:
        st.session_state.hp = data["hardpoints"]
    # An older bundle has no rear corner: the rear axle then reuses the front.
    st.session_state.hp_rear = data.get("hardpoints_rear") or None
    if "topo_hardpoints" in data and isinstance(data["topo_hardpoints"], dict):
        st.session_state.topo_hp = data["topo_hardpoints"]
    if "topology" in data:
        # `topology` is bound to the sidebar selectbox via key=, and this can
        # run AFTER that widget was created this run — stage it and apply it
        # before the widget on the forced rerun.
        st.session_state["_pending_topology"] = data["topology"]
    if "vehicle" in data:
        st.session_state.vp = _vehicle_with_defaults(data["vehicle"])
    if data.get("rulebook"):
        st.session_state.rulebook = data["rulebook"]
    if isinstance(data.get("integration_document"), dict):
        # The comprehensive committed-feature document travels with the
        # project so a loaded backup carries the same combined deliverable.
        st.session_state["_kinematik_integration_document"] = dict(
            data["integration_document"])
    if data.get("ledger"):
        if include_shared_ledger or not shared_scope_active():
            publish_ledger(data["ledger"])
        else:
            st.info("Skipped the backup's Integration ledger — the live "
                    "team-wide ledger was left untouched (tick the checkbox "
                    "before restoring if you really mean to replace it).")
    if "handover" in data:
        _s = get_store()
        _s._apply(data["handover"])
        save_store(_s)
    if isinstance(data.get("pedal_throttle"), dict):
        for _pk, _pv in data["pedal_throttle"].items():
            if _pv is not None:
                st.session_state[_pk] = _pv


def save_store(store):
    """Persist the store and surface a failure instead of swallowing it. Returns
    True on success. On an ephemeral host the in-memory store (cached in
    session_state) still holds the edit, so a False return is not data loss for
    the session — only a warning that it won't survive a restart."""
    degraded = getattr(getattr(store, "backend", None), "degraded_reason", None)
    if degraded:
        st.warning(f"⚠ {degraded}")
    # Catch-all ledger sync: any save also carries the session's current
    # ledger, so declarations persist even from flows that predate
    # publish_ledger(). Never let a blank session wipe a loaded ledger.
    # Tenancy note: the ledger is a CROSS-WORKSPACE shared surface, so this
    # sync only applies to the shared-scope store (or the single local store
    # when tenancy is off) — a per-workspace save must NOT stamp a copy of the
    # global ledger into that tenant's row.
    _sess_led = st.session_state.get("ledger") or {}
    _ledger_lives_here = (getattr(store, "_kx_shared_scope", False)
                          or _active_workspace_ctx() is None)
    if (_ledger_lives_here and (_sess_led.get("interfaces") or {})
            and _sess_led != getattr(store, "ledger", {})):
        store.ledger = dict(_sess_led)
    ok = store.save()
    if not ok and getattr(store, "save_conflict", None):
        # Optimistic-lock conflict: a teammate saved a newer project version
        # while this session was editing. NOT saved — offer the safe recovery
        # (pull their version, re-apply this edit) instead of overwriting it.
        st.error(
            "✋ Not saved — a teammate saved a newer version of the project "
            "while you were editing. Load their version first, then re-apply "
            "your change, so nobody's work is overwritten.")
        st.caption(f"Details: {store.save_conflict}")
        if st.button("🔄 Load latest project (your unsaved edit stays on screen "
                     "this run — re-enter it after the reload)",
                     key=f"reload_conflict_{id(store)}"):
            store.reload_latest()
            st.rerun()
        return ok
    if not ok and getattr(store, "save_error", None):
        # The hint is derived from the actual error code rather than being one
        # fixed sentence. An expired API key and a missing RLS policy both
        # surface as "could not write" and have nothing in common to fix.
        _hint = getattr(store, "save_hint", None)
        if not _hint:
            try:
                from suspension.project import diagnose_storage_error as _diag
                _hint = _diag(store.save_error,
                              backend=getattr(store, "backend", None))
            except Exception:
                _hint = ""
        st.warning(
            f"Saved in this session only — couldn't persist to storage: "
            f"{store.save_error}")
        if _hint:
            st.info(_hint)
        st.caption(
            "Your edits are safe for this session. Export a backup from the "
            "sidebar if you need them to outlive the tab.")
    return ok


# --------------------------------------------------------------------------- #
#  Tenant sign-in gate (Option B: workspace isolation).
#
#  If Supabase is configured, require a signed-in user and a chosen workspace
#  BEFORE any project data renders; the resulting WorkspaceContext is stashed in
#  session_state and every store built by _make_store()/get_store() is scoped to
#  it (writes stamped workspace_id, reads filtered, RLS enforced server-side).
#
#  If Supabase is NOT configured, require_workspace() returns None and the app
#  runs exactly as before in local single-user mode — no gate, no regression.
# --------------------------------------------------------------------------- #
from suspension import auth_ui as _auth_ui   # light import: stdlib + lazy supabase
from suspension._num import json_finite as _json_finite   # noqa: E402  uploaded JSON: NaN / Infinity refused

# --------------------------------------------------------------------------- #
#  LOGIN GATE — DISABLED for now.
#
#  The accounts / invite-link / workspace-isolation feature is fully built
#  (auth_ui.py, workspace.py, and the workspace_*.sql scripts), but it is NOT
#  turned on yet: while this flag is False the app runs exactly as before —
#  no sign-in screen, no workspace picker — even though Supabase is configured
#  for project sync. To GO LIVE with accounts later: (1) run run_all.sql so the
#  tenancy tables + RLS exist, (2) migrate existing data into a workspace, then
#  (3) set ENABLE_LOGIN = True (or the KINEMATIK_ENABLE_LOGIN=1 env var). That
#  one switch is the only thing standing between "no login" and "gated".
# --------------------------------------------------------------------------- #
def _read_flag(name: str) -> bool:
    """Read a boolean toggle from either a real env var OR Streamlit Cloud
    secrets (the Settings → Secrets TOML box populates st.secrets, NOT
    os.environ). Mirrors project._read_credential so the login flag behaves the
    same way credentials do on Cloud."""
    val = os.environ.get(name)
    if val is None:
        try:
            import streamlit as _st
            val = _st.secrets.get(name)
        except Exception:
            val = None
    return str(val).strip().lower() in ("1", "true", "yes", "on") if val is not None else False


ENABLE_LOGIN = _read_flag("KINEMATIK_ENABLE_LOGIN") and not _PRIVATE   # private mode: no accounts

_workspace_ctx = _auth_ui.require_workspace(st) if ENABLE_LOGIN else None

# Preview lock (suspension/preview_lock.py): set on every run, before any panel draws, so uploads and downloads are
# disabled exactly while this visitor is in the preview and never for a signed-in user.
from suspension import preview as _pv_lock
from suspension import preview_lock as _preview_lock

st.session_state[_pv_lock.LOCK_KEY] = bool(ENABLE_LOGIN and _workspace_ctx is None
                                           and _pv_lock.active(st.session_state))
_preview_lock.install(st)

if _PRIVATE:   # say so on screen, so a team can see their data is staying on this computer
    st.caption("🔒 " + _private_mode.NOTE)


# --------------------------------------------------------------------------- #
#  PREVIEW MODE — five minutes without an account (suspension/preview.py).
#  The gate above lets a visitor in for preview.PREVIEW_SECONDS; this shows the
#  time left, warns at one minute, and reruns the app when time is up so the
#  gate replaces everything with the "Like what you see?" sign-up screen.
# --------------------------------------------------------------------------- #
if ENABLE_LOGIN and _workspace_ctx is None:
    from suspension import preview as _preview

    if _preview.active(st.session_state):
        _pv_top = st.columns([0.78, 0.22], vertical_alignment="center")
        _pv_top[0].info(f"👀 Preview: {_preview.clock(_preview.remaining_s(st.session_state))} left. Explore "
                        "every tab on the example car. Running it on your own car (uploading your files, "
                        "downloading reports, saving) needs a free account.")
        if _pv_top[1].button("Create free account", key="_kx_preview_signup", type="primary"):
            _preview.end_now(st.session_state)
            st.rerun()

        @st.fragment(run_every=5)
        def _preview_clock():
            """Ticks in the sidebar every 5 s; at zero it reruns the whole app so the gate takes over."""
            _left = _preview.remaining_s(st.session_state)
            if _left <= 0:
                st.rerun()
            if _preview.should_warn(st.session_state):
                st.toast("⏱️ One minute left in your preview. Create a free account to run these checks on your "
                         "own car.")
            st.metric("Preview time left", _preview.clock(_left))

        with st.sidebar:
            _preview_clock()


def _memo(cache_key, signature, compute_fn):
    """Session-scoped memoization for expensive per-rerun computations.

    Streamlit reruns the whole script — and every tab body — on any input change,
    so a solve that only depends on a few values still fires on every unrelated
    interaction. This caches `compute_fn()`'s result in session_state under
    `cache_key` and only recomputes when `signature` changes. `signature` must be
    a cheap, hashable summary of exactly the inputs the result depends on (e.g. a
    tuple of repr()'d dicts + scalars). Never raises: on any failure it falls
    back to computing directly, so it can only speed things up, never break them.
    """
    try:
        _sk = f"_memo_sig_{cache_key}"
        _vk = f"_memo_val_{cache_key}"
        if (st.session_state.get(_sk) == signature
                and _vk in st.session_state):
            return st.session_state[_vk]
        _val = compute_fn()
        st.session_state[_sk] = signature
        st.session_state[_vk] = _val
        return _val
    except Exception:
        return compute_fn()


def log_decision_now(team, title, rationale, author="auto"):
    """Append a decision to the persistent store from any tab.

    Uses the shared session-state store (get_store()) so the decision is
    immediately visible to the rest of the app — in particular the Weight &
    Handover tab — without requiring a full page reload.

    Fail-safe: a logging convenience must NEVER take down the app. If the backend
    write fails (e.g. a remote Supabase/Postgres backend is misconfigured or
    unreachable), swallow the error, record it quietly, and return False so the
    caller can fall back. Returns True on success.
    """
    try:
        st_ = get_store()
        st_.add_decision(project_mod.Decision(
            team=team, title=title, rationale=rationale, author=author,
            tags="auto-captured"))
        return save_store(st_)
    except Exception as e:
        try:
            st.session_state.setdefault("_log_errors", [])
            st.session_state["_log_errors"].append(str(e))
        except Exception:
            pass
        return False


# --------------------------------------------------------------------------- #
#  Live cross-team note notifications
#
#  The Lead Notes tab persists a note to project.json (or Supabase), but that
#  only helps the *next* lead who happens to open that one tab and rerun the
#  page. A note another lead needs to see could sit unseen for hours. This block
#  closes that gap: every session polls the shared store on a short interval and,
#  whenever a note appears that this session hasn't seen yet (and didn't write
#  itself), it fires a toast — on whatever tab the user is currently looking at —
#  and bumps an unread badge on the LEAD NOTES tab. So one lead posting a note
#  notifies everyone else who has the platform open.
# --------------------------------------------------------------------------- #
# Poll cadence for cross-lead note delivery. Kept low (2s) because the common
# case is now a CHEAP probe: each tick first asks the backend only "what version
# are you at?" (file mtime locally, a scalar `updated` select on Supabase) and
# does the expensive full project read ONLY when that version actually moved.
NOTE_POLL_SECONDS = 2


def _peek_notes_version():
    """Cheap probe: the current version tag of the SHARED cross-workspace
    store (notes are global — every workspace polls the same scope), without
    loading the whole project. None means 'couldn't tell' -> caller should do
    a full read rather than assume nothing changed. Never raises."""
    try:
        return _make_shared_store().read_version()
    except Exception:
        return None


def _load_notes_from_disk():
    """Read notes straight from the SHARED cross-workspace backend, bypassing
    the per-session cached store, so we see what other sessions — in ANY
    workspace — have written. Never raises.

    EXPENSIVE path (full store construction); poll_note_notifications gates it
    behind the cheap version probe so it only runs when something changed."""
    try:
        fresh = _make_shared_store()
        return list(fresh.notes)
    except Exception:
        return []


def _note_line(n):
    """One-line human summary of a note for a toast."""
    frm = integ_mod.TEAMS.get(n.from_team, {}).get("label", n.from_team)
    if n.to_team == "all":
        to = "all teams"
    else:
        to = integ_mod.TEAMS.get(n.to_team, {}).get("label", n.to_team)
    who = f" ({n.author})" if getattr(n, "author", "") else ""
    flags = ""
    if getattr(n, "urgent", False):
        flags += " ⚠ URGENT"
    if getattr(n, "is_request", False):
        flags += " · action requested"
    msg = (n.message or "").strip()
    if len(msg) > 140:
        msg = msg[:137] + "…"
    return f"📝 **{frm} → {to}**{who}{flags}\n\n{msg}"


def poll_note_notifications():
    """Detect notes posted since this session last looked and notify the user.

    Tracks the set of note ids already seen by THIS session. On the very first
    run we seed the baseline silently (so a brand-new visitor isn't flooded with
    toasts for the whole history). After that, any unseen note that wasn't
    authored in this session triggers a toast and increments the unread badge.

    Cheap-poll optimisation: before the expensive full read, ask the backend only
    for its version tag. If it matches last tick's, nothing changed -> skip. We
    fall through to a full read whenever the probe is None (backend can't tell) or
    the version moved, so we can never MISS a note by trusting a stale probe.
    """
    _ver = _peek_notes_version()
    _last_ver = st.session_state.get("_notes_version")
    _baseline_done = st.session_state.get("_notes_seen_ids") is not None
    if (_ver is not None and _baseline_done and _ver == _last_ver):
        return
    st.session_state["_notes_version"] = _ver

    notes = _load_notes_from_disk()
    seen = st.session_state.get("_notes_seen_ids")
    my_session = st.session_state.get("_my_posted_note_ids", set())

    if seen is None:
        # First load this session: establish baseline, don't toast history.
        st.session_state["_notes_seen_ids"] = {n.id for n in notes}
        st.session_state.setdefault("_notes_unread", 0)
        return

    new_notes = [n for n in notes
                 if n.id not in seen and n.id not in my_session]
    if new_notes:
        # Oldest first so toasts read in chronological order.
        for n in sorted(new_notes, key=lambda x: x.ts):
            try:
                st.toast(_note_line(n), icon="📝")
            except Exception:
                pass
        st.session_state["_notes_unread"] = (
            st.session_state.get("_notes_unread", 0) + len(new_notes))

    # Update the high-water mark to everything currently on disk.
    st.session_state["_notes_seen_ids"] = {n.id for n in notes}


# A fragment lets the poll loop run on its own short timer WITHOUT re-executing
# the whole (expensive) app body. run_every makes idle sessions actually pick up
# notes other leads post, instead of only noticing on the next manual click.
try:
    _NOTE_FRAGMENT = st.fragment(run_every=NOTE_POLL_SECONDS)

    @_NOTE_FRAGMENT
    def _note_notification_fragment():
        poll_note_notifications()
        unread = st.session_state.get("_notes_unread", 0)
        if unread:
            st.markdown(
                f"<div style='position:sticky;top:0;z-index:50;'>"
                f"<span class='tag warn'>📝 {unread} new lead note"
                f"{'s' if unread != 1 else ''} — open LEAD NOTES</span></div>",
                unsafe_allow_html=True)
    _HAVE_NOTE_FRAGMENT = True
except Exception:
    # Older Streamlit without run_every: fall back to a once-per-rerun poll.
    _HAVE_NOTE_FRAGMENT = False

    def _note_notification_fragment():
        poll_note_notifications()


# --------------------------------------------------------------------------- #
#  Sidebar — geometry editor
# --------------------------------------------------------------------------- #
def _rocker_mount_table(hp_obj, fz, sp, tr):
    """Rows of the rocker mount loads table (labelled columns), for the editor and the Kinematics report."""
    from suspension import actuation as _act
    rows = _act.rocker_mount_loads(hp_obj, (-tr, 0.0, tr), Fz_N=fz, spacing_mm=sp)
    names = {"travel_mm": "travel (mm, + bump)", "pushrod_N": "pushrod (N, + tension)",
             "spring_N": "spring (N)", "pivot_radial_N": "pivot radial (N)",
             "pivot_axial_N": "pivot axial (N)",
             "mount_force_x_N": "force on mount x (N, + rearward)",
             "mount_force_y_N": "force on mount y (N, + outboard)",
             "mount_force_z_N": "force on mount z (N, + up)",
             "couple_Nm": "couple on pivot (N·m)",
             "worse_bearing_N": "worse bearing (N)",
             "pushrod_out_of_plane_deg": "pushrod out of rocker plane (°)",
             "spring_out_of_plane_deg": "spring out of rocker plane (°)",
             "rocker_rotation_deg": "rocker rotation (°)"}
    return [{names[k]: (round(v, 2) if isinstance(v, float) else v) for k, v in r.items() if k in names}
            if r.get("reachable") else {names["travel_mm"]: r["travel_mm"],
                                        names["pushrod_N"]: "linkage cannot reach this travel"}
            for r in rows]


def _render_rocker_mount_loads():
    """Rocker mount loads over travel for the current corner (pure vertical wheel load)."""
    with st.expander("Rocker mount loads over travel", expanded=False):
        st.caption("Pushrod, spring and pivot forces, the force on the rocker mount by "
                   "direction (x rearward, y outboard, z up), the bending couple on the rocker "
                   "pivot and the load on the worse of the two rocker bearings, at droop, "
                   "static and bump, for a vertical load at the contact patch. Quasi-static, "
                   "rigid links. Scale to your case: loads are linear in the wheel load.")
        c1, c2, c3 = st.columns(3)
        fz = c1.number_input("Vertical wheel load (N)", 1.0, 20000.0, 1000.0, 50.0,
                             key="rml_fz", help="1000 N gives values per kN.")
        sp = c2.number_input("Rocker bearing spacing (mm)", 1.0, 200.0, 15.0, 1.0,
                             key="rml_sp", help="Distance between the two rocker bearings "
                             "along the pivot axis; the couple is shared over it.")
        tr = c3.number_input("Travel either side (mm)", 1.0, 60.0, 25.0, 1.0, key="rml_tr")
        try:
            table = _rocker_mount_table(Hardpoints.from_dict(st.session_state.hp), fz, sp, tr)
        except Exception as e:  # incomplete rocker points, unsolvable travel
            st.info(f"Rocker mount loads need a complete rocker: {e}")
            return
        import pandas as _pd_rml
        # The Kinematics tab renders the same table with a heading for the report; keep this copy out of it.
        _was = st.session_state.get(_CAPTURE_PAUSED_KEY)
        st.session_state[_CAPTURE_PAUSED_KEY] = True
        try:
            st.dataframe(_pd_rml.DataFrame(table), hide_index=True, width="stretch")
        finally:
            st.session_state[_CAPTURE_PAUSED_KEY] = _was




def _is_import_note(t):
    return (t.startswith("Points arrived on the left side") or t.startswith("Missing for a complete ")
            or t.startswith("Datum check:") or t.startswith("Datum shift applied:")
            or (t.startswith("Imported ") and " hardpoints (" in t))


def _drop_import_notes():
    """Remove captured report notes written by an earlier hardpoint import, from every feature."""
    try:
        for _feat in st.session_state.get(_FEATURE_RESULTS_KEY, {}).values():
            _v = _feat.get("verdicts")
            if _v:
                _v[:] = [r for r in _v if not _is_import_note(str(r.get("text", "")))]
    except Exception:
        pass


def _drop_rocker_table_capture():
    """Remove a captured rocker-mount-loads table from every feature's report: the corner it described no longer
    has a rocker (switched to direct-acting, or the rocker turned off), so it would document a part the car lacks."""
    try:
        for _feat in st.session_state.get(_FEATURE_RESULTS_KEY, {}).values():
            _a = _feat.get("artifacts")
            if _a:
                _a[:] = [r for r in _a
                         if not str(r.get("heading", "")).startswith("Rocker mount loads over travel")]
    except Exception:
        pass


def _render_hp_import_wishbone():
    """Import hardpoints (OptimumK / Excel / CSV) into the double-wishbone editor."""
    st.markdown(
        '<p class="hint">Bring in the points you already have — an '
        'OptimumK export or any sheet with a name column and X/Y/Z. '
        'Every assumption (units, axes, side, origin) is shown below '
        'for you to confirm before anything is applied.</p>',
        unsafe_allow_html=True)
    _hpi_file = st.file_uploader(
        "Point table (.csv / .xlsx)", type=["csv", "xlsx", "xlsm"],
        key="_hpi_up")
    if _hpi_file is not None:
        try:
            from suspension import hardpoint_import as _hpi
            import coordinate_frames as _cf_mod
            _pts, _hint = _hpi.parse_tabular(
                _hpi_file.getvalue(), _hpi_file.name)
            if not _pts:
                st.warning("No point rows found — the file needs a "
                           "name column and three coordinate columns.")
            else:
                _groups = _hpi.group_corners(_pts)
                _tags = [t for t in ("FL", "FR", "RL", "RR")
                         if _hpi.points_for_corner(_groups, t)
                         and any(p.corner for p in
                                 _hpi.points_for_corner(_groups, t))]
                _c1, _c2, _c3 = st.columns(3)
                _corner = _c1.selectbox(
                    "Corner to import", _tags or ["(single corner)"],
                    key="_hpi_corner",
                    help="The file labels several corners — pick one; "
                         "KinematiK models a single corner.")                                 if _tags else "(single corner)"
                _frame = _c2.selectbox(
                    "File's axis convention",
                    list(_cf_mod.FRAME_ORDER),
                    index=list(_cf_mod.FRAME_ORDER).index("iso8855"),
                    format_func=lambda k: _cf_mod.BUILTIN_FRAMES[k].name,
                    key="_hpi_frame",
                    help="What +X/+Y/+Z mean in the FILE. Full "
                         "descriptions: ✅ Checks → 🧭 Frames & Datums.")
                _unit_sel = _c3.selectbox(
                    "Units", ["auto-detect", "mm", "m", "in"],
                    key="_hpi_unit")
                _c4, _c5, _c6 = st.columns(3)
                _topo_opts = ["auto", "double_wishbone",
                              "macpherson", "multilink", "five_link",
                              "trailing_arm", "semi_trailing_arm",
                              "twist_beam"]
                _topo_label = {
                    "auto": "Auto (map what's there)",
                    "double_wishbone": "Double wishbone",
                    "macpherson": "MacPherson strut",
                    "multilink": "Multi-link", "five_link": "Five-link",
                    "trailing_arm": "Trailing arm",
                    "semi_trailing_arm": "Semi-trailing arm",
                    "twist_beam": "Twist beam"}
                _topo_sel = _c4.selectbox(
                    "Suspension topology", _topo_opts,
                    format_func=lambda k: _topo_label[k],
                    key="_hpi_topo",
                    help="Which architecture these points describe. "
                         "Sets which hardpoints count as 'core' for "
                         "the completeness check. Auto maps every "
                         "recognised point and only flags a missing "
                         "wheel centre / contact patch.")
                _mirror_sel = _c5.selectbox(
                    "Mirror left→right", ["auto", "yes", "no"],
                    key="_hpi_mirror",
                    help="KinematiK's editor corner lives at +y.")
                _reorig = _c6.checkbox(
                    "Re-origin (x=0 at wheel centre, z=0 at ground)",
                    value=True, key="_hpi_reorig")

                _work = (_hpi.points_for_corner(_groups, _corner)
                         if _tags else _pts)
                _res = _hpi.build_result(
                    _work, frame_key=_frame,
                    unit=None if _unit_sel == "auto-detect" else _unit_sel,
                    header_hint=_hint, corner=_corner if _tags else "",
                    mirror={"auto": None, "yes": True,
                            "no": False}[_mirror_sel],
                    topology=_topo_sel,
                    reorigin=_reorig)

                st.caption(_res.summary())
                for _w in _res.warnings:
                    st.warning(_w)
                if _res.ambiguous:
                    st.error("Ambiguous names (left unmapped — "
                             "rename them in the file or edit "
                             "manually after import): " + "; ".join(
                                 f"'{p.name}' → {'/'.join(ks)}"
                                 for p, ks in _res.ambiguous[:6]))
                if _res.unmapped:
                    st.caption("Not recognised (ignored): " + ", ".join(
                        p.name for p in _res.unmapped[:10]) +
                        (" …" if len(_res.unmapped) > 10 else ""))
                from suspension.optimumk_export import settings_from_file as _ok_settings
                _ok_set = _ok_settings(_hpi_file.getvalue(), _hpi_file.name)
                if _ok_set.get("pushrod_attach"):
                    st.caption("From the OptimumK attachment table: the pushrod rides on the "
                               + {"upper": "upper wishbone", "lower": "lower wishbone",
                                  "upright": "upright"}[_ok_set["pushrod_attach"]]
                               + " (applied with the points).")
                if _res.ok:
                    from ui import datum_check as _datum_ui
                    _datum_ui.render(_res, _hpi)
                    st.dataframe(
                        [{"hardpoint": d.key,
                          "from": d.raw.name,
                          "x (mm)": round(d.xyz_mm[0], 1),
                          "y (mm)": round(d.xyz_mm[1], 1),
                          "z (mm)": round(d.xyz_mm[2], 1)}
                         for d in _res.details],
                        hide_index=True, width='stretch')
                    if st.button(f"✔ Apply {len(_res.mapped)} points "
                                 f"to the editor", key="_hpi_apply"):
                        for _k, _xyz in _res.mapped.items():
                            st.session_state.hp[_k] = list(_xyz)
                        for _k, _v in _ok_set.items():
                            st.session_state.hp[_k] = _v
                        # A new import replaces the geometry, so the notes an
                        # earlier import left in the reports (its mirror or
                        # frame warnings, its "Imported ..." line) no longer
                        # describe it and must not reach the next PDF.
                        _drop_import_notes()
                        st.session_state.pop("_sweep_cache", None)
                        st.session_state.pop("_sweep_sig", None)
                        st.success(
                            f"Imported {len(_res.mapped)} hardpoints "
                            f"({_res.unit}, {_res.frame_key}"
                            f"{', mirrored' if _res.mirrored else ''}"
                            f"{', re-origined' if _res.reorigined else ''}) "
                            f"— log the source in a decision so next "
                            f"year knows where these came from.")
                        st.rerun()
        except Exception as _hpi_e:
            st.error(f"Import failed: {type(_hpi_e).__name__}: {_hpi_e}")


def _render_hp_import_generic(topo_choice):
    """Import hardpoints into any other topology's editor; points are translated
    to its native slots by _apply_import_to_topology."""
    st.markdown(
        '<p class="hint">Bring in the points you already have — an '
        'OptimumK export or any sheet with a name column and X/Y/Z. '
        'Recognised names are matched to this architecture\'s '
        'points; every assumption (units, axes, side, origin) is '
        'shown for you to confirm before anything is applied.</p>',
        unsafe_allow_html=True)
    _g_file = st.file_uploader(
        "Point table (.csv / .xlsx)", type=["csv", "xlsx", "xlsm"],
        key="_hpi_up_generic")
    if _g_file is not None:
        try:
            from suspension import hardpoint_import as _hpi
            import coordinate_frames as _cf_mod
            _gpts, _ghint = _hpi.parse_tabular(
                _g_file.getvalue(), _g_file.name)
            if not _gpts:
                st.warning("No point rows found — the file needs a "
                           "name column and three coordinate columns.")
            else:
                _ggroups = _hpi.group_corners(_gpts)
                _gtags = [t for t in ("FL", "FR", "RL", "RR")
                          if _hpi.points_for_corner(_ggroups, t)
                          and any(p.corner for p in
                                  _hpi.points_for_corner(_ggroups, t))]
                _gc1, _gc2, _gc3 = st.columns(3)
                _gcorner = _gc1.selectbox(
                    "Corner to import", _gtags or ["(single corner)"],
                    key="_hpi_corner_generic",
                    help="Pick one corner; KinematiK models a single "
                         "corner.") if _gtags else "(single corner)"
                _gframe = _gc2.selectbox(
                    "File's axis convention",
                    list(_cf_mod.FRAME_ORDER),
                    index=list(_cf_mod.FRAME_ORDER).index("iso8855"),
                    format_func=lambda k: _cf_mod.BUILTIN_FRAMES[k].name,
                    key="_hpi_frame_generic",
                    help="What +X/+Y/+Z mean in the FILE.")
                _gunit = _gc3.selectbox(
                    "Units", ["auto-detect", "mm", "m", "in"],
                    key="_hpi_unit_generic")
                _gc4, _gc5 = st.columns(2)
                _gmirror = _gc4.selectbox(
                    "Mirror left→right", ["auto", "yes", "no"],
                    key="_hpi_mirror_generic",
                    help="KinematiK's editor corner lives at +y.")
                _greorig = _gc5.checkbox(
                    "Re-origin (x=0 at wheel centre, z=0 at ground)",
                    value=True, key="_hpi_reorig_generic")
                _gwork = (_hpi.points_for_corner(_ggroups, _gcorner)
                          if _gtags else _gpts)
                _gres = _hpi.build_result(
                    _gwork, frame_key=_gframe,
                    unit=None if _gunit == "auto-detect" else _gunit,
                    header_hint=_ghint,
                    corner=_gcorner if _gtags else "",
                    mirror={"auto": None, "yes": True,
                            "no": False}[_gmirror],
                    topology=topo_choice,
                    reorigin=_greorig)
                st.caption(_gres.summary())
                for _gw in _gres.warnings:
                    st.warning(_gw)
                if _gres.ambiguous:
                    st.error("Ambiguous names (left unmapped): "
                             + "; ".join(
                                 f"'{p.name}' → {'/'.join(ks)}"
                                 for p, ks in _gres.ambiguous[:6]))
                if _gres.unmapped:
                    st.caption("Not recognised (ignored): " + ", ".join(
                        p.name for p in _gres.unmapped[:10]) +
                        (" …" if len(_gres.unmapped) > 10 else ""))
                if _gres.ok:
                    from ui import datum_check as _gdatum_ui
                    _gdatum_ui.render(_gres, _hpi, key="_hpi_generic")
                    st.dataframe(
                        [{"hardpoint": d.key, "from": d.raw.name,
                          "x (mm)": round(d.xyz_mm[0], 1),
                          "y (mm)": round(d.xyz_mm[1], 1),
                          "z (mm)": round(d.xyz_mm[2], 1)}
                         for d in _gres.details],
                        hide_index=True, width='stretch')
                    if st.button(f"✔ Apply {len(_gres.mapped)} points "
                                 f"to the editor",
                                 key="_hpi_apply_generic"):
                        _n, _skip = _apply_import_to_topology(
                            topo_choice, _gres.mapped)
                        st.session_state.pop("_sweep_cache", None)
                        st.session_state.pop("_sweep_sig", None)
                        _msg = (f"Imported {_n} hardpoint"
                                f"{'s' if _n != 1 else ''} into the "
                                f"{_TOPO_LABELS.get(topo_choice, topo_choice)} "
                                f"editor ({_gres.unit}, {_gres.frame_key}"
                                f"{', mirrored' if _gres.mirrored else ''}"
                                f"{', re-origined' if _gres.reorigined else ''}).")
                        if _skip:
                            _msg += (" Not used by this topology: "
                                     + ", ".join(_skip[:8])
                                     + (" …" if len(_skip) > 8 else ""))
                        st.success(_msg)
                        st.rerun()
        except Exception as _ge:
            st.error(f"Import failed: {type(_ge).__name__}: {_ge}")


# =========================================================================== #
#  The car's inputs, in the tabs that use them
# =========================================================================== #
# Mass, CG, weight split, springs and the suspension geometry used to live only in
# the sidebar, in look-alike sections new members did not know to open. They now
# sit in the tabs that use them: geometry at the top of Kinematics; springs in
# Roll & Load Transfer and Setup Optimiser; car basics in Roll, Brakes, Track
# Testing, Setup Optimiser and Weight & Handover. The sidebar keeps the units and a read-only
# "Your car" card that says where to edit each one.
#
# There is still ONE value per input (st.session_state.vp / .hp / .topo_hp /
# .topology / .kk_preset). Every copy of an input is drawn from that value on
# each run and writes back to it in its on_change callback. Streamlit runs
# callbacks BEFORE the script, so the solve near the top of the file already
# sees an edit made in a tab far below it, and every other copy shows it on the
# same run. Unit switches need nothing special: the shown value is converted
# from the stored SI value on every run.

_TOPO_LABELS = {
    "double_wishbone": "Double wishbone (full editor)",
    "macpherson_strut": "MacPherson strut",
    "multilink": "Multi-link (5-link)",
    "trailing_arm": "Trailing arm",
    "semi_trailing_arm": "Semi-trailing arm",
    "solid_axle": "Solid axle (Panhard)",
    "twist_beam": "Twist-beam",
    "truck_steer_linkage": "Heavy-truck steer linkage",
    "from_links": "Experimental / free-form",
}
_topo_keys = list(_TOPO_LABELS.keys())

# Option values are the stored ones (apply_preset matches them); labels are shown.
_PRESET_LABELS = {"Front (default)": "Example front corner",
                  "Low roll-centre": "Example, lower roll center",
                  "High anti-dive": "Example, more anti-dive"}

# Tabs that carry each input group, in the order the sidebar card lists them.
_INPUT_HOMES = {
    "basics": ["roll", "setup", "brakes", "laptime", "weight"],
    "springs": ["roll", "setup"],
    "geometry": ["kinematics"],
}


def _kk_bind(container, kind, loc, name, label, get, put, *, to_disp=None,
             from_disp=None, **kw):
    """One copy of a shared input. `get()` reads the stored value, `put(v)`
    writes it; to_disp/from_disp convert between stored and shown units. The
    widget key is per location (`loc`), so the same input can sit in several
    tabs without clashing."""
    key = f"_in_{loc}_{name}"
    v = get()
    st.session_state[key] = to_disp(v) if to_disp else v

    def _cb():
        nv = st.session_state.get(key)
        put(from_disp(nv) if from_disp else nv)
        st.session_state.pop("_sweep_cache", None)
        st.session_state.pop("_sweep_sig", None)
    return getattr(container, kind)(label, key=key, on_change=_cb, **kw)


def _vp_put(field, conv=None):
    def _p(v):
        st.session_state.vp[field] = conv(v) if conv else v
    return _p


def _hp_put(field):
    def _p(v):
        st.session_state.hp[field] = v
    return _p


def _to_si(unit):
    return lambda d: units_mod.to_metric(float(d), unit)


def _from_si(unit):
    return lambda v: units_mod.from_metric(float(v), unit)


def _shown(v, unit, nd=0):
    """A stored SI value in the active units, as text (an input echo, not a
    computed result, so it carries no provenance badge)."""
    try:
        return format(units_mod.from_metric(float(v), unit), f".{nd}f")
    except (TypeError, ValueError):
        return "—"                      # a blank field shows as blank, never as a crash


def _car_basics_summary():
    vp = st.session_state.vp
    return (f"{_shown(vp['mass'], 'kg')} {units_mod.label('kg')} · CG "
            f"{_shown(vp['cg_height'], 'mm')} {units_mod.label('mm')} · "
            f"{_shown(vp['weight_dist_front'] * 100 if isinstance(vp.get('weight_dist_front'), (int, float)) else None, '')} % front")


def _springs_summary():
    vp = st.session_state.vp
    rate, torq = units_mod.label("N/mm"), units_mod.label("N·m")
    if vp.get("use_spring_rates", False):
        return (f"springs {_shown(vp.get('spring_rate_front', 35.0), 'N/mm', 1)} / "
                f"{_shown(vp.get('spring_rate_rear', 35.0), 'N/mm', 1)} {rate} · bars "
                f"{_shown(vp.get('arb_rate_front', 0.0), 'N·m')} / "
                f"{_shown(vp.get('arb_rate_rear', 0.0), 'N·m')} {torq}/°")
    return (f"roll stiffness {_shown(vp['roll_stiffness_front'], 'N·m')} / "
            f"{_shown(vp['roll_stiffness_rear'], 'N·m')} {torq}/° (front / rear)")


def _geometry_summary():
    topo = st.session_state.get("topology", "double_wishbone")
    s = _TOPO_LABELS.get(topo, topo).replace(" (full editor)", "")
    if topo == "double_wishbone":
        s += " · " + _PRESET_LABELS.get(
            st.session_state.get("kk_preset", "Front (default)"), "")
        if st.session_state.hp.get("pushrod_outer") is not None:
            s += " · pushrod"
    return s


def render_car_basics(loc):
    """🚗 Car basics (mass, CG height, weight split): one shared copy."""
    us = units_mod.is_us()
    with st.expander(f"🚗 Car basics · {_car_basics_summary()}", expanded=False,
                     key=f"_x_{loc}_basics"):
        st.caption("The whole car, shared by every tab: change it here and it "
                   "changes everywhere.")
        c1, c2, c3 = st.columns(3)
        m_lo = int(round(units_mod.from_metric(180, "kg")))
        m_hi = int(round(units_mod.from_metric(360, "kg")))
        _kk_bind(c1, "slider", loc, "mass", f"Mass with driver ({units_mod.label('kg')})",
                 lambda: st.session_state.vp["mass"], _vp_put("mass", _to_si("kg")),
                 to_disp=lambda v: min(max(int(round(units_mod.from_metric(float(v), "kg"))),
                                           m_lo), m_hi),
                 min_value=m_lo, max_value=m_hi,
                 help="The whole car, ready to race, with the driver in it.")
        cg_lo = float(round(units_mod.from_metric(200, "mm"), 1))
        cg_hi = float(round(units_mod.from_metric(400, "mm"), 1))
        _kk_bind(c2, "slider", loc, "cg", f"CG height ({units_mod.label('mm')})",
                 lambda: st.session_state.vp["cg_height"], _vp_put("cg_height", _to_si("mm")),
                 to_disp=lambda v: min(max(float(round(units_mod.from_metric(float(v), "mm"), 1)),
                                           cg_lo), cg_hi),
                 min_value=cg_lo, max_value=cg_hi, step=0.1 if us else 1.0,
                 format="%.1f" if us else "%.0f",
                 help="Height of the center of gravity above the ground, driver "
                      "included.")
        _kk_bind(c3, "slider", loc, "front", "Weight on the front axle (%)",
                 lambda: st.session_state.vp["weight_dist_front"],
                 _vp_put("weight_dist_front", lambda d: float(d) / 100),
                 to_disp=lambda v: min(max(int(round(float(v) * 100)), 40), 60),
                 min_value=40, max_value=60,
                 help="Share of the car's weight carried by the front wheels.")


def render_springs(loc):
    """🔩 Springs & anti-roll bars (or a typed roll stiffness): one shared copy."""
    rate, torq = units_mod.label("N/mm"), units_mod.label("N·m")
    vp = st.session_state.vp
    with st.expander(f"🔩 Springs & anti-roll bars · {_springs_summary()}",
                     expanded=False, key=f"_x_{loc}_springs"):
        st.caption("Shared by every tab: change it here and it changes everywhere.")
        use = _kk_bind(
            st, "radio", loc, "use_springs", "Set roll stiffness from",
            lambda: bool(st.session_state.vp.get("use_spring_rates", False)),
            _vp_put("use_spring_rates", bool),
            options=[True, False], horizontal=True,
            format_func=lambda b: ("My spring rates (recommended)" if b
                                   else "A roll stiffness I type in"),
            help="Spring rates: axle roll stiffness = spring rate × motion ratio² "
                 "(+ anti-roll bar), using your rocker geometry. This is the "
                 "physically correct path and what the optimizer uses. Typing a "
                 "roll stiffness directly is for when you only know the totals.")
        if use:
            c = st.columns(4)
            for col, field, lbl, dflt, unit, step, hlp in (
                    (c[0], "spring_rate_front", f"Front spring ({rate})", 35.0, "N/mm", 2.5,
                     "Rate of the coil spring itself, not the wheel rate. The "
                     "motion ratio turns it into a wheel rate."),
                    (c[1], "spring_rate_rear", f"Rear spring ({rate})", 35.0, "N/mm", 2.5,
                     "Rate of the coil spring itself, not the wheel rate."),
                    (c[2], "arb_rate_front", f"Front anti-roll bar ({torq}/°)", 0.0, "N·m", 10.0,
                     "Roll stiffness the bar adds to the axle. 0 if there is no bar."),
                    (c[3], "arb_rate_rear", f"Rear anti-roll bar ({torq}/°)", 0.0, "N·m", 10.0,
                     "Roll stiffness the bar adds to the axle. 0 if there is no bar.")):
                _kk_bind(col, "number_input", loc, field, lbl,
                         lambda field=field, dflt=dflt: st.session_state.vp.get(field, dflt),
                         _vp_put(field, _to_si(unit)), to_disp=_from_si(unit),
                         step=units_mod.from_metric(step, unit), help=hlp)
        else:
            c = st.columns(2)
            for col, field, lbl in ((c[0], "roll_stiffness_front", f"Front roll stiffness ({torq}/°)"),
                                    (c[1], "roll_stiffness_rear", f"Rear roll stiffness ({torq}/°)")):
                _kk_bind(col, "number_input", loc, field, lbl,
                         lambda field=field: st.session_state.vp[field],
                         _vp_put(field, _to_si("N·m")), to_disp=_from_si("N·m"),
                         step=units_mod.from_metric(10.0, "N·m"))
    return vp


def _generic_coords(topo_key):
    """name -> [x,y,z] (mm) for a non-wishbone topology: the stored edits in
    st.session_state['topo_hp'][topo_key], seeded from the template the first
    time and healed against it (new/removed points), with no widgets."""
    base = mechanism_point_coords(topo_key)
    store = st.session_state.setdefault("topo_hp", {})
    if topo_key not in store:
        store[topo_key] = {nm: list(xyz) for nm, (role, xyz) in base.items()}
    coords = store[topo_key]
    for nm, (role, xyz) in base.items():
        coords.setdefault(nm, list(xyz))
    for nm in list(coords.keys()):
        if nm not in base:
            del coords[nm]
    return coords


def _reset_wishbone():
    st.session_state.hp = Hardpoints.default().as_dict()
    st.session_state.pop("_sweep_cache", None)
    st.session_state.pop("_sweep_sig", None)


def _reset_generic(topo_key):
    base = mechanism_point_coords(topo_key)
    st.session_state.setdefault("topo_hp", {})[topo_key] = {
        nm: list(xyz) for nm, (role, xyz) in base.items()}
    st.session_state.pop("_sweep_cache", None)
    st.session_state.pop("_sweep_sig", None)


def _set_pushrod(on):
    hp = st.session_state.hp
    if on:
        _def = Hardpoints.default().as_dict()
        for k, _ in ROCKER_POINTS:
            if hp.get(k) is None:
                hp[k] = _def[k]
    else:
        # no rocker points -> has_rocker() is False and the direct-acting proxy is used
        for k, _ in ROCKER_POINTS:
            hp[k] = None


def _point_rows(loc, items, get_pt, set_pt):
    """A table of points: name, then x / y / z inputs on one row each."""
    u = units_mod.label("mm")
    us = units_mod.is_us()
    widths = [2.2, 1, 1, 1]
    h = st.columns(widths)
    h[0].caption("Point")
    h[1].caption(f"x ({u}), + rearward")
    h[2].caption(f"y ({u}), + right")
    h[3].caption(f"z ({u}), + up")
    for key, label in items:
        r = st.columns(widths, vertical_alignment="center")
        r[0].markdown(label)
        for i, ax in enumerate("xyz"):
            _kk_bind(r[i + 1], "number_input", loc, f"pt_{key}_{ax}",
                     f"{label} · {ax} ({u})",
                     lambda key=key, i=i: get_pt(key)[i],
                     lambda d, key=key, i=i: set_pt(key, i, d),
                     to_disp=_from_si("mm"), from_disp=_to_si("mm"),
                     step=0.1 if us else 2.0, format="%.2f" if us else "%.1f",
                     label_visibility="collapsed")


def _set_rear_corner(on):
    """Give the rear axle its own corner (starting from a copy of the front
    corner, the closest starting point), or go back to reusing the front."""
    if on:
        st.session_state.hp_rear = copy.deepcopy(dict(st.session_state.hp))
    else:
        st.session_state.hp_rear = None


def _hp_rear_set_point(key, i, v):
    hr = st.session_state.get("hp_rear")
    if not hr or hr.get(key) is None:
        return
    p = list(hr[key])
    p[i] = float(v)
    hr[key] = p


def _hp_rear_put(field):
    def _p(v):
        if st.session_state.get("hp_rear"):
            st.session_state.hp_rear[field] = v
    return _p


def _render_rear_corner(loc):
    """The rear corner's own pickup points, camber and toe, in the rear
    corner's frame. Off, the whole-car results reuse the front corner."""
    on = _kk_bind(
        st, "checkbox", loc, "rear_own", "The rear corner has its own geometry",
        lambda: bool(st.session_state.get("hp_rear")), _set_rear_corner,
        help="On, the rear axle's roll centre, camber gain, motion ratio and "
             "anti-squat come from these points in every whole-car result "
             "(load transfer, setup optimiser, lap time). It starts as a copy "
             "of the front corner.")
    if not on:
        st.caption("Off: the whole-car results use the front corner for both axles.")
        return
    st.caption("The rear-right corner, in its own frame: x from the rear axle, "
               "+ rearward; y + right; z up from the ground. The Kinematics tab "
               "and its reports still show the front corner.")
    _err = st.session_state.get("_rear_solve_error")
    if _err:
        st.warning(f"This rear corner does not solve ({_err}), so the whole-car "
                   "results are using the front corner until it does.")
    _point_rows(f"{loc}_rear", POINTS, lambda k: st.session_state.hp_rear[k],
                _hp_rear_set_point)
    a, b, _ = st.columns([1, 1, 2])
    _kk_bind(a, "number_input", f"{loc}_rear", "static_camber", "Rear static camber (°)",
             lambda: float(st.session_state.hp_rear.get("static_camber", -1.0)),
             _hp_rear_put("static_camber"), step=0.1, format="%.2f")
    _kk_bind(b, "number_input", f"{loc}_rear", "static_toe", "Rear static toe (°)",
             lambda: float(st.session_state.hp_rear.get("static_toe", 0.0)),
             _hp_rear_put("static_toe"), step=0.05, format="%.2f")
    if st.session_state.hp_rear.get("pushrod_outer") is not None:
        st.caption("Rear pushrod and rocker (copied from the front; edit to match the rear):")
        _point_rows(f"{loc}_rear", ROCKER_POINTS, lambda k: st.session_state.hp_rear[k],
                    _hp_rear_set_point)


def _hp_set_point(key, i, v):
    if st.session_state.hp.get(key) is None:
        # The point was switched off in this same rerun (a rocker point edited, then "Pushrod-actuated" unticked:
        # both callbacks fire, the checkbox's first). There is nothing left to edit; ignore the stale edit.
        return
    p = list(st.session_state.hp[key])
    p[i] = float(v)
    st.session_state.hp[key] = p


def render_geometry_editor(loc, expanded=False):
    """✏️ Edit suspension geometry: suspension type, starting geometry, every
    pickup point, static camber/toe, pushrod & rocker, and the importer."""
    topo = st.session_state.get("topology", "double_wishbone")
    with st.expander(f"✏️ Edit suspension geometry · {_geometry_summary()}",
                     expanded=expanded, key=f"_x_{loc}_geom"):
        st.caption("Shared by every tab. It starts as an example Formula SAE "
                   "corner; not on suspension? You can leave it as it is.")
        c1, c2, c3 = st.columns([1.3, 1.3, 1], vertical_alignment="bottom")
        _kk_bind(c1, "selectbox", loc, "topology", "Suspension type",
                 lambda: st.session_state.get("topology", "double_wishbone"),
                 lambda v: st.session_state.__setitem__("topology", v),
                 options=_topo_keys, format_func=lambda k: _TOPO_LABELS.get(k, k),
                 help="Double wishbone has the full editor (presets, pushrod & "
                      "rocker). Every other type is solved by the general "
                      "multibody engine and feeds the same roll-center, anti-dive "
                      "and balance results.")
        if topo == "double_wishbone":
            _kk_bind(c2, "selectbox", loc, "preset", "Starting geometry",
                     lambda: st.session_state.get("kk_preset", "Front (default)"),
                     lambda v: st.session_state.__setitem__("kk_preset", v),
                     options=list(_PRESET_LABELS),
                     format_func=lambda k: _PRESET_LABELS[k],
                     help="The example corner every new session starts from. The "
                          "two variations move the inboard wishbone pickups on top "
                          "of your points, to show how roll center and anti-dive "
                          "respond.")
            c3.button("↺ Reset every point", key=f"_in_{loc}_reset",
                      on_click=_reset_wishbone, width='stretch',
                      help="Puts every point back to the example front corner. "
                           "Your edits are lost.")
        else:
            c2.caption("Solved by the general multibody engine.")
            c3.button("↺ Reset to template", key=f"_in_{loc}_reset_{topo}",
                      on_click=_reset_generic, args=(topo,), width='stretch',
                      help="Puts every point back to this type's template.")
        st.caption(f"Positions in {units_mod.label('mm')}: x toward the rear, y to "
                   f"the right, z up.",
                   help="KinematiK's frame is ISO 4130-style (z up). It is not SAE "
                        "J670, which has z down. Convert points from any other "
                        "convention in ✅ Checks → 🧭 Frames & Datums, or let the "
                        "importer do it.")
        if topo == "double_wishbone":
            t_pts, t_rear, t_cam, t_rock, t_imp = st.tabs(
                ["Pickup points", "Rear corner", "Static camber & toe",
                 "Pushrod & rocker", "📥 Import"])
            with t_pts:
                _own_rear = bool(st.session_state.get("hp_rear"))
                st.caption("The front corner: the example is the front-right (y + right). "
                           "Forward and rearward are the two chassis pickups of each "
                           "wishbone, not the front and rear suspension. "
                           + ("The rear axle uses its own corner (Rear corner tab). "
                              if _own_rear else
                              "Until you give the rear its own geometry in the Rear "
                              "corner tab, the whole-car results use this corner for "
                              "both axles. ")
                           + "Chassis points sit on the frame; upright points move "
                           "with the wheel.")
                _point_rows(loc, POINTS, lambda k: st.session_state.hp[k],
                            _hp_set_point)
            with t_rear:
                _render_rear_corner(loc)
            with t_cam:
                a, b, _ = st.columns([1, 1, 2])
                _kk_bind(a, "number_input", loc, "static_camber", "Static camber (°)",
                         lambda: float(st.session_state.hp.get("static_camber", -1.5)),
                         _hp_put("static_camber"), step=0.1, format="%.2f",
                         help="Negative means the top of the tire leans toward "
                              "the car.")
                _kk_bind(b, "number_input", loc, "static_toe", "Static toe (°)",
                         lambda: float(st.session_state.hp.get("static_toe", 0.0)),
                         _hp_put("static_toe"), step=0.05, format="%.2f")
            with t_rock:
                st.caption("Turn on and enter your rocker, or pick a direct-acting "
                           "damper, to get the real motion ratio. Off, the spring is "
                           "treated as acting straight at the wheel, an estimate.")
                on = _kk_bind(
                    st, "checkbox", loc, "pushrod", "Pushrod-actuated (real motion ratio)",
                    lambda: st.session_state.hp.get("pushrod_outer") is not None,
                    _set_pushrod,
                    help="When on, the motion ratio and wheel rate come from the "
                         "actual bell-crank geometry. When off, a direct-acting "
                         "proxy is used and reported spring→wheel rates are only "
                         "indicative.")
                if on:
                    # A direct-acting damper has no rocker: the damper runs from its
                    # lower mount (on a wishbone or the upright) straight to the
                    # chassis, and the solver's "direct" actuation gives its real
                    # motion ratio. Without this choice such a car could only be
                    # entered as a rocker it does not have, or left on the proxy.
                    _direct = _kk_bind(
                        st, "selectbox", loc, "actuation", "Damper layout",
                        lambda: ("direct" if st.session_state.hp.get("actuation") == "direct"
                                 else "rocker"),
                        _hp_put("actuation"),
                        options=["rocker", "direct"],
                        format_func=lambda k: {"rocker": "Pushrod and rocker",
                                               "direct": "Direct-acting damper (no rocker)"}[k]
                    ) == "direct"
                    _kk_bind(st, "selectbox", loc, "pushrod_attach",
                             "Damper mounts on" if _direct else "Pushrod mounts on",
                             lambda: st.session_state.hp.get("pushrod_attach", "lower"),
                             _hp_put("pushrod_attach"),
                             options=["lower", "upper", "upright"],
                             format_func=lambda k: {"lower": "Lower wishbone",
                                                    "upper": "Upper wishbone",
                                                    "upright": "Upright"}[k])
                    if _direct:
                        _point_rows(loc, DIRECT_DAMPER_POINTS,
                                    lambda k: st.session_state.hp[k], _hp_set_point)
                    else:
                        _point_rows(loc, ROCKER_POINTS, lambda k: st.session_state.hp[k],
                                    _hp_set_point)
                        _render_rocker_mount_loads()
            with t_imp:
                _render_hp_import_wishbone()
        else:
            t_pts, t_imp = st.tabs(["Points", "📥 Import"])
            with t_pts:
                coords = _generic_coords(topo)
                base = mechanism_point_coords(topo)
                by_role = {"ground": [], "free": [], "carried": []}
                for nm, (role, _xyz) in base.items():
                    by_role.get(role, by_role["free"]).append(nm)

                def _gset(nm, i, v, topo=topo):
                    p = list(st.session_state.topo_hp[topo][nm])
                    p[i] = float(v)
                    st.session_state.topo_hp[topo][nm] = p
                for role in ("ground", "free", "carried"):
                    if by_role[role]:
                        st.markdown(f"###### {_ROLE_HEADERS[role]}")
                        _point_rows(f"{loc}_{topo}",
                                    [(nm, f"{_POINT_LABELS.get(nm, nm)} · {nm}")
                                     for nm in by_role[role]],
                                    lambda nm: st.session_state.topo_hp[topo][nm], _gset)
            with t_imp:
                _render_hp_import_generic(topo)


# =========================================================================== #
#  Sidebar: "Your car" progress + the ripple feed (what each edit did)
# =========================================================================== #
# Two questions the sidebar answers at a glance:
#   1. What should I do now?   -> your mission briefing, one step at a time:
#      the current tool, one line on why, where it is, and "Done, next".
#   2. What did my last edit do? -> every edit becomes an entry: what
#      changed (before -> after) and three headline results before -> after,
#      with an undo that puts back only that entry's inputs.
# KinematiK re-solves the whole car on every edit anyway, so the consequences
# cost nothing extra to show. The logic is in suspension/ripple.py; this part
# snapshots the state, renders, and writes undo back to the stored inputs.
import time as _rp_time  # noqa: E402
from suspension import ripple as _ripple   # noqa: E402  (stdlib only)

_RIPPLE_DONE = False      # processed and drawn once per run

# vp key -> (label, unit for units_mod or "pct" / "N·m/°" / "", decimals)
_RP_VP = {
    "mass": ("Mass", "kg", 0), "cg_height": ("CG height", "mm", 0),
    "weight_dist_front": ("Front weight", "pct", 0),
    "spring_rate_front": ("Front spring", "N/mm", 1), "spring_rate_rear": ("Rear spring", "N/mm", 1),
    "arb_rate_front": ("Front anti-roll bar", "N·m/°", 0), "arb_rate_rear": ("Rear anti-roll bar", "N·m/°", 0),
    "roll_stiffness_front": ("Front roll stiffness", "N·m/°", 0),
    "roll_stiffness_rear": ("Rear roll stiffness", "N·m/°", 0),
}
# headline results: key -> (label, unit, decimals, tolerance, note when it rises, note when it falls)
_RP_METRICS = (
    ("roll_grad", "Roll gradient", "°/g", 2, 0.005, "more roll", "less roll"),
    ("llt_front", "Front load transfer", "%", 1, 0.05, "toward understeer", "toward oversteer"),
    ("rc_front", "Front roll center", "mm", 0, 0.05, "higher", "lower"),
)


def _rp_snapshot():
    ss = st.session_state
    topo = ss.get("topology", "double_wishbone")
    pts = ss.get("topo_hp", {}).get(topo) if topo != "double_wishbone" else None
    return _ripple.snapshot(ss.vp, ss.hp, topo, ss.get("kk_preset", "Front (default)"), pts)


def _rp_metrics():
    """Headline results of the car as solved this run (°/g, %, mm); None if the solve did not happen."""
    try:
        info = veh.lateral_load_transfer(1.0)[1]
        tot = info["ltd_front"] + info["ltd_rear"]
        return {"roll_grad": float(info["roll_angle"]),
                "llt_front": 100.0 * info["ltd_front"] / tot if tot else float("nan"),
                "rc_front": float(info["rc_front"])}
    except Exception:
        return None


def _rp_process():
    ss = st.session_state
    cur, m = _rp_snapshot(), _rp_metrics()
    prev, pm = ss.get("_kk_rp_prev"), ss.get("_kk_rp_prev_m")
    feed = ss.setdefault("kk_ripple", [])
    if prev is not None and not ss.pop("_kk_rp_skip", False):
        ss["_kk_rp_next"] = _ripple.record(feed, _ripple.diff(prev, cur), pm, m, _rp_time.time(),
                                           ss.get("_kk_rp_next", 1))
    ss["_kk_rp_prev"], ss["_kk_rp_prev_m"] = cur, m
    return cur


def _rp_undo(eid):
    ss = st.session_state
    for e in ss.get("kk_ripple", []):
        if e.id != eid or e.undone:
            continue
        for (kind, key), val in _ripple.undo_targets(e):
            v = list(val) if isinstance(val, tuple) else val
            if kind == "vp":
                if val is None:
                    ss.vp.pop(key, None)
                else:
                    ss.vp[key] = v
            elif kind == "hp":
                ss.hp[key] = v
            elif kind == "ss":
                ss[key] = v
            elif kind == "topo":
                topo, _, name = key.partition("/")
                ss.setdefault("topo_hp", {}).setdefault(topo, {})[name] = v
        e.undone = True
        ss["_kk_rp_skip"] = True          # the undo itself is not a new entry
        ss.pop("_sweep_cache", None)
        ss.pop("_sweep_sig", None)


def _rp_val(v, unit, nd):
    """(number as text, unit label) in the active units."""
    if unit == "pct":
        return str(round(float(v) * 100)), "%"
    if unit == "N·m/°":
        return _shown(v, "N·m", nd), f"{units_mod.label('N·m')}/°"
    if unit in ("kg", "mm", "N/mm"):
        return _shown(v, unit, nd), units_mod.label(unit)
    return format(float(v), f".{nd}f"), unit


def _rp_pair(a, b, unit, nd):
    (na, u), (nb, _u) = _rp_val(a, unit, nd), _rp_val(b, unit, nd)
    return f"{na} → {nb} {u}".rstrip()


def _rp_describe(changes):
    """Plain-language lines for one entry's changes (text only, unitless)."""
    labels = dict(POINTS + ROCKER_POINTS)
    rocker = {k for k, _ in ROCKER_POINTS}
    lines = []
    rk = [c for c in changes if c[0][0] == "hp" and c[0][1] in rocker and (c[1] is None or c[2] is None)]
    if rk:
        lines.append("Pushrod & rocker " + ("on" if rk[0][1] is None else "off"))
    for (kind, key), a, b in changes:
        if (kind, key) in [c[0] for c in rk]:
            continue
        if kind == "vp":
            if key == "use_spring_rates":
                lines.append("Roll stiffness from: " + ("spring rates" if b else "a typed value"))
            elif key in _RP_VP and a is not None and b is not None:
                lbl, unit, nd = _RP_VP[key]
                lines.append(f"{lbl} {_rp_pair(a, b, unit, nd)}")
            else:
                lines.append(f"{key.replace('_', ' ').capitalize()} {a} → {b}")
        elif kind == "hp" and key in ("static_camber", "static_toe"):
            lines.append(f"Static {key[7:]} {_rp_pair(a or 0.0, b or 0.0, '°', 2)}")
        elif kind == "hp" and key == "pushrod_attach":
            lines.append(f"Pushrod mounts on {b}")
        elif kind in ("hp", "topo") and isinstance(a, tuple) and isinstance(b, tuple):
            name = key.partition("/")[2] if kind == "topo" else key
            lbl = labels.get(name) or _POINT_LABELS.get(name, name)
            u = units_mod.label("mm")
            pd = 2 if units_mod.is_us() else 1
            ax = ", ".join(f"{'xyz'[i]} {_shown(a[i], 'mm', pd)} → {_shown(b[i], 'mm', pd)}"
                           for i in range(3) if abs(a[i] - b[i]) > 1e-9)
            lines.append(f"{lbl}: {ax} {u}")
        elif kind == "ss" and key == "topology":
            lines.append(f"Suspension type → {_TOPO_LABELS.get(b, b).replace(' (full editor)', '')}")
        elif kind == "ss" and key == "kk_preset":
            lines.append(f"Starting geometry → {_PRESET_LABELS.get(b, b)}")
    return lines or [f"{len(changes)} inputs changed"]


def _rp_ago(t):
    d = max(0.0, _rp_time.time() - t)
    if d < 45:
        return "just now"
    if d < 3600:
        return f"{int(d // 60) or 1} min ago"
    return f"{int(d // 3600)} h ago"


def _mission_key(bf):
    return "|".join(bf.get("core_tabs", [])) + "#" + "|".join(bf.get("active_goal_keys", []))


def _mission_state():
    """(steps, done set) for the current briefing; progress resets when the briefing changes."""
    bf = st.session_state.get("kk_briefing") or {}
    steps = [tid for _n, tid in _briefing_ordered_tools(bf)] if bf else []
    k = _mission_key(bf) if bf else ""
    if st.session_state.get("_kk_mission_key") != k:
        st.session_state["_kk_mission_key"] = k
        st.session_state["kk_mission_done"] = []
    return steps, st.session_state.setdefault("kk_mission_done", [])


def _mission_done(tid):
    done = st.session_state.setdefault("kk_mission_done", [])
    if tid not in done:
        done.append(tid)


def _mission_back():
    done = st.session_state.setdefault("kk_mission_done", [])
    if done:
        done.pop()


def _mission_restart():
    st.session_state["kk_mission_done"] = []


_MS_PROF = [("beginner", "🌱 New to this"), ("intermediate", "🔧 I know my subsystem"),
            ("advanced", "🏎️ Advanced, just the plan")]


def _ms_roles():
    return [r for r in _normalize_roles(st.session_state.get("kk_roles", st.session_state.get("kk_role", "everyone")))
            if r != "everyone"]


def _mission_build():
    """Build the briefing from the sidebar's answers (same builder as the page's questionnaire)."""
    roles = _ms_roles()
    pu = st.session_state.get("kk_ms_purpose")
    pu_key = next((k for k, lab, _i, _l in _BRIEF_PURPOSES if lab == pu), _BRIEF_PURPOSES[0][0])
    labels = st.session_state.get("kk_ms_goals") or []
    go_keys = [k for k, lab, _i in _brief_goal_options(roles) if lab in labels]
    pf = st.session_state.get("kk_ms_level")
    pf_key = next((k for k, lab in _MS_PROF if lab == pf), "intermediate")
    st.session_state["kk_briefing"] = _build_briefing(
        roles, pu_key, go_keys, st.session_state.get("kk_ms_note", ""), style="visual", proficiency=pf_key)
    st.session_state.pop("kk_brief_audio_file", None)


def _mission_clear():
    st.session_state.pop("kk_briefing", None)


def _mission_pdf(bf):
    """The full briefing as PDF bytes, made once per briefing (reportlab is not free on every rerun)."""
    key = _mission_key(bf) + "#" + bf.get("purpose", "") + "#" + bf.get("proficiency", "")
    cached = st.session_state.get("_kk_ms_pdf")
    if cached and cached[0] == key:
        return cached[1]
    import os as _os
    import tempfile as _tf
    md, _speech = _briefing_to_text(bf)
    path = _os.path.join(_tf.gettempdir(), f"kinematik_mission_{_os.getpid()}.pdf")
    project_mod.render_pdf(md, path)
    with open(path, "rb") as fh:
        data = fh.read()
    st.session_state["_kk_ms_pdf"] = (key, data)
    return data


def _render_mission_questions(roles):
    """The briefing's questions, compact, in the sidebar."""
    goal_labels = [lab for _k, lab, _i in _brief_goal_options(roles)]
    if "kk_ms_goals" in st.session_state:          # subteams changed: drop goals that no longer exist
        st.session_state["kk_ms_goals"] = [g for g in st.session_state["kk_ms_goals"] if g in goal_labels]
    else:
        st.session_state["kk_ms_goals"] = goal_labels[:1]
    st.markdown('<div class="kk-car"><div class="kk-car-eyebrow">🧭 YOUR MISSION</div>'
                '<div class="kk-ms-why">Tell KinematiK what you need and it lists which tools to open, in what '
                'order, and why.</div></div>', unsafe_allow_html=True)
    st.selectbox("What are you here for?", [lab for _k, lab, _i, _l in _BRIEF_PURPOSES], key="kk_ms_purpose")
    st.multiselect("Your goal", goal_labels, key="kk_ms_goals", placeholder="Pick one or more")
    st.selectbox("Your level", [lab for _k, lab in _MS_PROF], index=1, key="kk_ms_level")
    st.text_input("Anything specific? (optional)", key="kk_ms_note",
                  placeholder="e.g. our rear bump steer is a mess")
    st.button("⚡ Build my mission", key="kk_ms_build", on_click=_mission_build, type="primary", width="stretch")


def _render_sidebar_mission(visible_ids):
    """The mission briefing as a step tracker: done steps tick off, the current one shows one line on why and where
    it is, upcoming ones are just names. The full briefing stays in the page's 🧭 panel."""
    import html as _html
    roles = _ms_roles()
    if not roles:
        # Locked until a subteam is picked: the briefing is built from it.
        st.markdown('<div class="kk-ms-lock">🔒 <b>Click your subsystem</b> to get a mission briefing, so you '
                    'know what you need.</div>', unsafe_allow_html=True)
        return
    steps, done = _mission_state()
    if not steps:
        _render_mission_questions(roles)
        return
    bf = st.session_state.get("kk_briefing") or {}
    goal = "; ".join(lab for _k, lab in bf.get("goals", []))
    todo = [t for t in steps if t not in done]
    n_done = len(steps) - len(todo)

    def _name(t):
        return f"{_TAB_META[t][0]} {_TAB_META[t][1]}" if t in _TAB_META else t

    head = (f'<div class="kk-car"><div class="kk-car-head"><span class="kk-car-eyebrow">🧭 YOUR MISSION</span>'
            f'<span class="kk-ck-count">{n_done} / {len(steps)}</span></div>'
            f'<div class="kk-ms-goal">{_html.escape(goal)}</div>'
            f'<div class="kk-rp-bar"><div style="width:{round(100 * n_done / len(steps))}%"></div></div>')
    if not todo:
        st.markdown(head + '<div class="kk-ms-why" style="margin-top:.5rem">✓ Mission complete. Now open ANSYS / '
                    'ADAMS / MATLAB once, to confirm a design you already trust.</div></div>',
                    unsafe_allow_html=True)
        st.button("Start over", key="kk_ms_restart", on_click=_mission_restart, type="tertiary")
        _render_mission_footer(bf)
        return
    cur = todo[0]
    rows = ""
    if n_done:
        rows += f'<div class="kk-ms-step kk-ms-done">✓ {n_done} done</div>'
    why = _BRIEF_SIMPLE.get(cur) or (_BRIEF_TOOLS.get(cur) or ("",))[0]
    where = _guide_where(cur, visible_ids)
    rows += (f'<div class="kk-ms-now"><div class="kk-ms-now-t">Now: {_name(cur)}</div>'
             + (f'<div class="kk-ms-why">{_html.escape(why)}</div>' if why else "")
             + (f'<div class="kk-ms-where">📍 {_html.escape(where)}</div>' if where else "") + '</div>')
    nxt = todo[1:3]
    for t in nxt:
        rows += f'<div class="kk-ms-step">○ {_name(t)}</div>'
    if len(todo) > 3:
        rows += f'<div class="kk-ms-step">+ {len(todo) - 3} more</div>'
    st.markdown(head + rows + '</div>', unsafe_allow_html=True)
    b1, b2 = st.columns([3, 1])
    b1.button("✓ Done, next", key="kk_ms_next", on_click=_mission_done, args=(cur,), width="stretch")
    if n_done:
        b2.button("↶", key="kk_ms_back", on_click=_mission_back, type="tertiary", help="Back one step")
    _render_mission_footer(bf)


def _render_mission_footer(bf):
    """⬇ the whole briefing as a PDF, and a way to change the answers."""
    try:
        st.download_button("⬇ Download full briefing (PDF)", _mission_pdf(bf),
                           file_name="kinematik_mission_briefing.pdf", mime="application/pdf",
                           key="kk_ms_pdf", width="stretch")
    except Exception as _e:
        st.caption(f"PDF unavailable: {_e}")
    st.button("Change my answers", key="kk_ms_change", on_click=_mission_clear, type="tertiary")


def render_sidebar_panel(visible_ids=None) -> None:
    """The sidebar: your mission (one step at a time) and the ripple feed. Runs once per run."""
    global _RIPPLE_DONE
    if _RIPPLE_DONE:
        return
    _RIPPLE_DONE = True
    import html as _html
    ss = st.session_state
    try:
        _rp_process()
    except Exception as _e:
        import logging
        logging.getLogger(__name__).warning("ripple: %r", _e)
    with _sb_car_card.container():
        _render_sidebar_mission(visible_ids)
        if feed := ss.get("kk_ripple", []):     # shown from the first edit on; an empty box only confused people
            st.markdown('<div class="kk-car-eyebrow" style="margin-top:.7rem">RECENT CHANGES · WHAT THEY DID'
                        '</div>', unsafe_allow_html=True)
        for e in feed[:3]:
            lines = _rp_describe(e.changes)
            title = _html.escape(lines[0]) + (f" <span class='kk-rp-more'>+{len(lines) - 1} more</span>"
                                              if len(lines) > 1 else "")
            rows = []
            for key, lbl, unit, nd, tol, up, down in _RP_METRICS:
                a = (e.m_before or {}).get(key)
                b = (e.m_after or {}).get(key)
                if b is None:
                    continue
                if unit == "mm":
                    nd = 2 if units_mod.is_us() else nd
                    fa = _shown(a, "mm", nd) if a is not None else "–"
                    fb, u = _shown(b, "mm", nd), units_mod.label("mm")
                else:
                    fa = format(a, f".{nd}f") if a is not None else "–"
                    fb, u = format(b, f".{nd}f"), unit
                if a is None or abs(b - a) <= tol:
                    continue
                else:
                    arrow, note = ("▲", up) if b > a else ("▼", down)
                    rows.append(f'<div class="kk-rp-m">{lbl} {fa} → <b>{fb}</b> {u} '
                                f'<span class="kk-rp-arrow">{arrow} {note}</span></div>')
            if not rows and e.m_after is not None:
                rows.append('<div class="kk-rp-m kk-rp-same">No change in roll or load transfer</div>')
            c1, c2 = st.columns([6, 1], vertical_alignment="top")
            c1.markdown(
                f'<div class="kk-rp-entry{" kk-rp-undone" if e.undone else ""}">'
                f'<div class="kk-rp-title">{title}</div>'
                f'<div class="kk-rp-when">{_rp_ago(e.t)}{" · undone" if e.undone else ""}</div>'
                + ("" if e.undone else "".join(rows)) + '</div>', unsafe_allow_html=True)
            if not e.undone:
                c2.button("↶", key=f"kk_rp_undo_{e.id}", on_click=_rp_undo, args=(e.id,), type="tertiary",
                          help="Undo this change: only the inputs it changed go back; later edits stay.")


# =========================================================================== #
#  💬 KinematiK Guide — the chat bubble (bottom right)
# =========================================================================== #
# A chat-style helper for "where is X / what does Y mean / what do I open
# first?". It is not an AI: suspension/helpdesk.py matches the question against
# a fixed knowledge base (its FAQ plus entries made here from the mission
# briefing's own per-tab copy and role goals) and returns the prewritten answer,
# filled with the live car values. Nothing leaves the page. Answers "type" in a
# word at a time, once, for the feel of a chat.
from suspension import helpdesk as _helpdesk   # noqa: E402  (stdlib only)

_GUIDE_DRAWN = False      # drawn once per run (the gate and the page end both call it)


@st.cache_resource(show_spinner=False)
def _guide_engine():
    return _helpdesk.build_guide(_helpdesk.app_entries(
        _TAB_META, _BRIEF_SIMPLE, _BRIEF_TOOLS, _ROLE_GOALS, _ROLE_LABELS))


def _guide_where(tid, visible_ids):
    if tid not in _TAB_META:
        return ""
    em, label = _TAB_META[tid]
    path = f"{_CAT_LABEL.get(_ID_CATEGORY.get(tid), '')} → {em} {label}"
    if visible_ids is not None and tid not in visible_ids:
        path += " (under ⋯ Other tools for your subteam)"
    return path


def _guide_start_plan():
    roles = _normalize_roles(st.session_state.get("kk_roles", st.session_state.get("kk_role", "everyone")))
    teams = [r for r in roles if _ROLE_GOALS.get(r)]
    basics = ("Check **🚗 Car basics** and **🔩 Springs** (top of 🎚️ Roll & Load Transfer) and the geometry in "
              "📐 Kinematics: they start as an example car, so change what you know.")
    if not teams:
        return ("Start with **Who are you on the team?** at the top of the page: pick your subteam(s) and "
                "KinematiK shows only the tabs you need. Then:\n1. " + basics + "\n2. Press **🧭 Get my mission "
                "briefing** for a personal plan: which tools to open, in what order, and why.")
    lines = []
    for r in teams:
        _k, glabel, ids = _ROLE_GOALS[r][0]
        route = " → ".join(f"{_TAB_META[i][0]} {_TAB_META[i][1]}" for i in ids if i in _TAB_META)
        lines.append(f"- **{_ROLE_LABELS.get(r, r)}**, {glabel[0].lower() + glabel[1:]}: {route}")
    return ("A good first route for your subteam:\n" + "\n".join(lines) + "\n\nBefore that: " + basics
            + "\n\nFor the full plan, press **🧭 Get my mission briefing** at the top of the page.")


def _guide_context():
    ctx = {"start_plan": _guide_start_plan()}
    for k, fn in (("car_basics", _car_basics_summary), ("springs", _springs_summary),
                  ("geometry", _geometry_summary)):
        try:
            ctx[k] = fn()
        except Exception:
            ctx[k] = "see the sidebar's Your car card"
    return ctx


def _guide_md(text):
    """Markdown-safe: a '$' would start Streamlit's math mode ("$45 ... $" turns into LaTeX)."""
    return (text or "").replace("$", "\\$")


def _guide_push(reply, question=None):
    log = st.session_state.setdefault("kk_guide_log", [])
    if question:
        log.append({"role": "user", "text": question})
    log.append({"role": "assistant", "text": reply.text, "tabs": list(reply.tabs),
                "sugg": list(reply.suggestions), "fresh": True})
    del log[:-40]                       # keep the conversation bounded


def _guide_ask():
    q = (st.session_state.get("kk_guide_in") or "").strip()
    if q:
        _guide_push(_guide_engine().reply(q, _guide_context()), q)


def _guide_chip(title):
    _guide_push(_guide_engine().reply_to_title(title, _guide_context()), title)


def _guide_clear():
    st.session_state["kk_guide_log"] = []


def render_guide_chat(visible_ids=None) -> None:
    """The 💬 bubble, fixed bottom right; opens the chat in a popover."""
    global _GUIDE_DRAWN
    if _GUIDE_DRAWN:
        return
    _GUIDE_DRAWN = True
    import time as _t
    eng = _guide_engine()
    log = st.session_state.setdefault("kk_guide_log", [])
    with st.container(key="kk_guide_fab"):
        with st.popover("💬 Ask KinematiK", key="kk_guide_pop",
                        help="Questions about where things are, what terms mean, or what to open first."):
            h1, h2 = st.columns([4, 1], vertical_alignment="center")
            h1.markdown("**🧭 KinematiK Guide**")
            if log:
                h2.button("Clear", key="kk_guide_clear", on_click=_guide_clear, type="tertiary")
            st.caption("Answers come from KinematiK's own docs. Not an AI: nothing you type leaves this page.")
            msgs = log or [{"role": "assistant", "text": eng.welcome().text, "tabs": [],
                            "sugg": eng.welcome().suggestions, "fresh": False}]
            box = st.container(height=380, key="kk_guide_msgs")
            for m in msgs:
                with box.chat_message(m["role"], avatar="🧭" if m["role"] == "assistant" else "🙂"):
                    if m.get("fresh"):
                        dots = st.empty()
                        dots.markdown("<span class='kk-typing'>●●●</span>", unsafe_allow_html=True)
                        _t.sleep(0.35)
                        dots.empty()
                        words = list(_helpdesk.stream_words(_guide_md(m["text"])))
                        delay = min(0.03, 1.2 / max(1, len(words)))

                        def _gen(ws=words, d=delay):
                            for w in ws:
                                _t.sleep(d)
                                yield w
                        st.write_stream(_gen())
                        m["fresh"] = False
                    else:
                        st.markdown(_guide_md(m["text"]))
                    for tid in m.get("tabs", [])[:2]:
                        where = _guide_where(tid, visible_ids)
                        if where:
                            st.caption(f"📍 {where}")
            last = msgs[-1]
            if last["role"] == "assistant" and last.get("sugg"):
                for i, s in enumerate(last["sugg"][:4]):
                    box.button(s, key=f"kk_guide_chip_{len(log)}_{i}", on_click=_guide_chip, args=(s,),
                              width="stretch")
            st.chat_input("Ask a question…", key="kk_guide_in", on_submit=_guide_ask, max_chars=300)


with st.sidebar:
    st.markdown('<div class="brand"><span class="mark">◢ KinematiK</span></div>',
                unsafe_allow_html=True)

    _UNIT_LABELS = {"metric": "Metric (SI)", "us": "US / Imperial"}
    _unit_sys = st.radio(
        "Units",
        ["metric", "us"],
        index=["metric", "us"].index(st.session_state.get("unit_system", "metric")),
        format_func=lambda k: _UNIT_LABELS[k],
        horizontal=True,
        help="Switch all displayed values and input fields between metric "
             "(mm, kg, N, m/s, °C …) and US/Imperial (in, lb, lbf, mph, °F …). "
             "The underlying model always computes in SI; only the display and "
             "input units change.")
    st.session_state.unit_system = _unit_sys
    _US = (_unit_sys == "us")
    # The rules every check follows. suspension/rulebook.py reads this choice; other events build on one of these.
    from suspension import rulebook as _rulebook
    # The callback stores the choice before the run starts, so a rerun halfway through a page can't lose it.
    st.session_state.rulebook_pick = _rulebook.get(st.session_state.get("rulebook")).key
    st.selectbox(
        "Competition", list(_rulebook.BOOKS), key="rulebook_pick",
        on_change=lambda: st.session_state.update(rulebook=st.session_state.rulebook_pick),
        format_func=lambda k: _rulebook.BOOKS[k].competition,
        help="The rules that the checks and points follow. Most other events build on one of these and add their own "
             "rules in a handbook: for the Czech Republic, Austria or the Netherlands pick Germany, for Australasia or "
             "Japan pick Formula SAE, and check the handbook yourself.")
    st.caption(_rulebook.current().label())
    # Per-quantity unit labels for input widgets (track the active system).
    _U_LEN = units_mod.label("mm")
    _U_MASS = units_mod.label("kg")
    _U_RATE = units_mod.label("N/mm")
    _U_TORQ = units_mod.label("N·m")
    # Filled once per run by render_sidebar_panel: "Your car" progress + the
    # ripple feed (what each edit did, with undo).
    _sb_car_card = st.empty()

# ---- The stored inputs the solve reads ------------------------------------- #
vp = st.session_state.vp
# A loaded project stages its topology (see the project loader); apply it here.
_pending_topo = st.session_state.pop("_pending_topology", None)
if _pending_topo in _topo_keys:
    st.session_state.topology = _pending_topo
if st.session_state.get("topology") not in _topo_keys:
    st.session_state.topology = "double_wishbone"
if st.session_state.get("kk_preset") not in _PRESET_LABELS:
    st.session_state.kk_preset = "Front (default)"
st.session_state.hp.setdefault("static_camber", -1.5)
st.session_state.hp.setdefault("static_toe", 0.0)
topo_choice = st.session_state.topology
_is_wishbone = (topo_choice == "double_wishbone")
preset = st.session_state.kk_preset if _is_wishbone else "Front (default)"
_topo_coords = None if _is_wishbone else _generic_coords(topo_choice)


# Apply presets (simple variations on the default)
def apply_preset(name, hp):
    # copy each point too: dict(hp) alone shared the point lists, so a preset
    # rewrote the stored points and switching back did not restore them
    hp = {k: (list(v) if isinstance(v, list) else v) for k, v in hp.items()}
    if name == "Low roll-centre":
        hp["lower_front_inner"][2] = 95
        hp["lower_rear_inner"][2] = 95
    elif name == "High anti-dive":
        # Steepen the forward-and-up convergence of the side-view wishbone pivot
        # axes (raise the front pickups, lower the rears) so the side-view swing
        # arm shortens and anti-dive rises from ~26% (default) to ~40%.
        hp["upper_front_inner"][2] = 305
        hp["lower_front_inner"][2] = 135
        hp["upper_rear_inner"][2] = 285
        hp["lower_rear_inner"][2] = 108
    return hp

hp_dict = apply_preset(preset, st.session_state.hp)


# --------------------------------------------------------------------------- #
#  Solve
# --------------------------------------------------------------------------- #
try:
    _topo = st.session_state.get("topology", "double_wishbone")
    if _topo == "double_wishbone":
        hp = Hardpoints.from_dict(hp_dict)
        kin = SuspensionKinematics(hp)
    else:
        # Apply the live hardpoint edits for this topology (falls back to the
        # template geometry when nothing has been edited yet).
        mech = mechanism_with_overrides(_topo, _topo_coords)
        kin = GenericKinematics(mech)
        hp = kin.hp
    # Build the live tire model from session state (default or TTC-fitted).
    _tire = tire_mod.PacejkaLateral(coeffs=dict(st.session_state.tire_coeffs),
                                    FNOMIN=st.session_state.tire_fnomin)
    # Only pass VehicleParams fields the dataclass knows about (forward/backward
    # compatible if an old saved project carries extra/missing keys).
    _vp_fields = set(VehicleParams.__dataclass_fields__.keys())
    _vp_kwargs = {k: v for k, v in st.session_state.vp.items() if k in _vp_fields}
    # The rear axle has its own corner only when the person entered one (Rear
    # corner tab); otherwise the whole-car results reuse the front corner, as
    # the editor says. A rear geometry that will not solve falls back to the
    # front corner and the Rear corner tab says why.
    rear_kin = kin
    st.session_state.pop("_rear_solve_error", None)
    _hp_rear = st.session_state.get("hp_rear") if _topo == "double_wishbone" else None
    if _hp_rear:
        try:
            _rk = SuspensionKinematics(Hardpoints.from_dict(_hp_rear))
            if not _rk.static.converged:
                raise ValueError("the rear corner does not close at ride height")
            rear_kin = _rk
        except Exception as _re:
            st.session_state["_rear_solve_error"] = str(_re)
            rear_kin = kin
    veh = VehicleDynamics(VehicleParams(**_vp_kwargs),
                          front_kin=kin, rear_kin=rear_kin, tire=_tire)
    # Steer-DOF linkages (e.g. truck steering) have a limited vertical-travel
    # envelope; sweep a narrower band so the studio stays usable.
    _span = 15 if _topo == "truck_steer_linkage" else 30

    # ---- Memoize the 41-point sweep --------------------------------------- #
    # The sweep runs 41 warm-started nonlinear solves and is by far the most
    # expensive thing that runs on EVERY rerun — and Streamlit reruns the whole
    # script on any input change, anywhere. But the sweep only depends on the
    # geometry (topology + hardpoints) and the travel span; it does NOT depend on
    # tire coeffs, vehicle mass, or any of the sliders on other tabs. So we key it
    # on a cheap signature of exactly those geometry inputs and reuse the result
    # across reruns whenever the geometry hasn't changed. The CornerState objects
    # in the sweep are pure dataclasses (no back-reference to `kin`), so a cached
    # sweep stays valid for an identically-configured `kin` rebuilt this run.
    # This makes every feature feel faster because they all wait on this solve.
    try:
        _sweep_sig = (
            _topo,
            _span,
            repr(hp_dict) if _topo == "double_wishbone" else None,
            repr(_topo_coords) if _topo != "double_wishbone" else None,
        )
    except Exception:
        _sweep_sig = None

    if (_sweep_sig is not None
            and st.session_state.get("_sweep_sig") == _sweep_sig
            and st.session_state.get("_sweep_cache") is not None):
        sweep = st.session_state["_sweep_cache"]
    else:
        sweep = kin.sweep(-_span, _span, 41)
        if _sweep_sig is not None:
            st.session_state["_sweep_sig"] = _sweep_sig
            st.session_state["_sweep_cache"] = sweep
    solve_ok = all(s.converged for s in sweep)
    if not solve_ok and not kin.static.converged:
        st.error("Solver could not converge at the static ride height for this "
                 "topology. Check the template parameters.")
        render_geometry_editor("rescue", expanded=True)
        render_sidebar_panel(None)   # its undo can take the bad edit back
        st.stop()
except Exception as e:
    st.error(f"Solver failed for this geometry: {e}")
    # The editor normally lives in the Kinematics tab, which a stopped page never
    # reaches; show it here so a bad point can be fixed (or reset).
    render_geometry_editor("rescue", expanded=True)
    render_sidebar_panel(None)   # its undo can take the bad edit back
    st.stop()

if not solve_ok:
    st.warning("Some travel positions did not converge for this topology; "
               "results outside the converged band may be incomplete.")

# --- analytics: kinematics has no explicit "run" button — it solves live on
# every hardpoint edit. Logging a completion on every recompute would fire
# dozens of times a session and inflate the numbers, so instead we log ONCE
# per session, the first time a real solve succeeds — a debounced signal of
# "this session got a working result" rather than pretending every keystroke
# is a separate workflow.
#
# NOTE: this only covers `kinematics`. roll/grip/accum read off this same
# solved state but are separate tabs a user may never actually open this
# session — Streamlit executes every tab body every run regardless of which
# tab is visually selected, so there is no cheap "did they look at this tab"
# signal to gate those three on without deeper instrumentation. Marking them
# complete here would overcount; better to undercount (tab_open only, no
# completion) than report engagement that didn't happen.
if solve_ok and not st.session_state.get("_ax_kin_solved_once"):
    st.session_state["_ax_kin_solved_once"] = True
    try:
        # Guarantee the invariant opens >= engagements: the solver auto-runs
        # (and logs engage) even in sessions where the tab_open wasn't counted
        # — kinematics is the default landing tab, and the active-tab dedup can
        # suppress its open-log. Without this, the per-feature table showed
        # engagements/unique-users EXCEEDING opens (a logical impossibility).
        # If no kinematics tab_open was recorded this session, log one now so an
        # engagement always has a corresponding open behind it.
        if not st.session_state.get("_ax_open_kinematics"):
            st.session_state["_ax_open_kinematics"] = True
            _axn.tab_open("kinematics")
        _axn.engage("kinematics", "live_solve")
        _axn.complete("kinematics", "live_solve")
    except Exception:
        pass

# (brand header renders at the top of the script, immediately after the CSS)

# =========================================================================== #
#  ◢ STATUS DASHBOARD — front-page "is the car ready?" at a glance            #
# --------------------------------------------------------------------------- #
#  Reads the Registry, validates each component's declared metadata against    #
#  its rules (status_dashboard.py — a metadata validator, NOT a CAD parser),   #
#  and shows one red/amber/green verdict per part plus a car-level rollup. The #
#  moment a lead sees this, "which Drive file is current and is it OK?" is     #
#  already answered — so the Drive folder stops being the source of truth.     #
# =========================================================================== #
def _render_status_dashboard(_slot=None):
    # Render into the reserved top-of-page slot when given one, so the board
    # appears at the top even though it's filled after _vc_collect is defined.
    _target = _slot if _slot is not None else st
    from suspension import status_dashboard as _sd
    from suspension import registry as _reg_mod

    _STATUS_COLORS = {"green": "var(--cyan)", "amber": "var(--amber)",
                      "red": "var(--red)"}
    _STATUS_DOT = {"green": "🟢", "amber": "🟡", "red": "🔴"}
    _VC_COL = {"green": "#37e0d0", "amber": "#ffb02e",
               "red": "#ff5a52", "empty": "#9b8cff"}
    _VC_DOT = {"green": "🟢", "amber": "🟡", "red": "🔴", "empty": "⚪"}

    # ---- 1. Registry rollup (registered parts + their rules) -------------- #
    rows, statuses, car = [], [], None
    try:
        reg = _reg_mod.Registry(os.path.join(os.getcwd(), "registry.json"))
        rows = reg.summary_rows()
        statuses = [_sd.status_for_component(r, r.get("rules", [])) for r in rows]
        _extra = []
        _myth = st.session_state.get("mb_last_result_dict")
        if _myth and _myth.get("verdict") == "myth":
            _extra.append({"status": "red",
                           "message": "A checked assumption came back FALSE — "
                                      "see Integration ▸ Myth-Buster"})
        car = _sd.roll_up(statuses, _extra)
    except Exception:
        car = None  # registry not available; verdicts still render below

    # ---- 2. Per-subsystem verdicts (each subsystem's declared numbers) ---- #
    # These read the live ledger/activity, independent of the Registry, so the
    # board is useful from the very first declared number even before any part
    # is formally registered. On the landing page (before the user picks a
    # subteam) the app st.stop()s before _vc_collect is defined, so we guard on
    # its presence and fall back to a Registry-only board there.
    _vc_ready = ("_vc_collect" in globals() and "_VC_SUBSYS" in globals())
    _vc_all = {}
    if _vc_ready:
        try:
            _vc_all = {k: _vc_collect(k) for k, _e, _l in _VC_SUBSYS}
        except Exception:
            _vc_all = {}
    _vc_counts = {"green": 0, "amber": 0, "red": 0, "empty": 0}
    for _d in _vc_all.values():
        _vc_counts[_d["verdict"]] = _vc_counts.get(_d["verdict"], 0) + 1

    # ---- 3. Combined car-level verdict ----------------------------------- #
    # Worst wins across BOTH sources: a red registered part or a red subsystem
    # verdict both mean "not ready". Registry greens count toward "ready to cut"
    # because those are the parts with a signed-off rule, which is the real bar.
    _reg_overall = car.overall if car else None
    _vc_worst = ("red" if _vc_counts["red"] else
                 "amber" if _vc_counts["amber"] else
                 "green" if _vc_counts["green"] else "empty")
    _rank = {"red": 0, "amber": 1, "green": 2, "empty": 3, None: 4}
    _overall = min([s for s in (_reg_overall, _vc_worst) if s is not None],
                   key=lambda s: _rank.get(s, 4), default="empty")

    _reg_total = len(statuses)
    _reg_ready = car.counts.get("green", 0) if car else 0
    _declared_subsys = sum(1 for d in _vc_all.values() if d["verdict"] != "empty")

    _c = _VC_COL.get(_overall, "var(--dim)")
    _dot = _VC_DOT.get(_overall, "○")
    _headline = {
        "green": "On track — nothing needs attention right now",
        "amber": "Usable, but some things need a closer look",
        "red": "Something needs attention before you commit",
        "empty": "Declare a subsystem's numbers or register a part to light "
                 "this up",
    }[_overall]

    _target.markdown(
        f'<div class="card" style="border-left:4px solid {_c};'
        f'display:flex;align-items:center;gap:1rem;margin:.2rem 0 .4rem;">'
        f'<div style="font-size:1.6rem;line-height:1">{_dot}</div>'
        f'<div style="flex:1">'
        f'<div style="font-family:\'JetBrains Mono\';font-size:.7rem;'
        f'letter-spacing:.14em;text-transform:uppercase;color:var(--dim)">'
        f'Design status &amp; verdict</div>'
        f'<div style="font-weight:600;font-size:1.05rem;color:{_c}">'
        f'{_headline}</div></div>'
        f'<div style="text-align:right;font-family:\'JetBrains Mono\'">'
        f'<div style="font-size:1.45rem;font-weight:600;color:{_c}">'
        f'{_reg_ready}/{_reg_total}</div>'
        f'<div style="font-size:.7rem;color:var(--dim)">parts ready to cut</div>'
        f'</div></div>', unsafe_allow_html=True)

    # ---- 4. The one drill-down: subsystem verdicts + registered parts ---- #
    _summary = (f"Design status &amp; verdict — "
                f"🔴 {_vc_counts['red']} · 🟡 {_vc_counts['amber']} · "
                f"🟢 {_vc_counts['green']} subsystems"
                f"  ·  {_reg_ready}/{_reg_total} parts signed off")
    with _target.expander(_summary, expanded=(_overall == "red")):

        # -- 4a. Per-subsystem verdict cards (worst-first) ----------------- #
        st.markdown("###### Subsystem verdicts")
        st.caption("From each subsystem's declared numbers. Full detail + a "
                   "sanity-check live in ✅ Checks & Integration ▸ Verdict "
                   "Center.")
        if not _vc_ready:
            st.markdown(
                '<p class="hint">Pick your subteam above to open the app — the '
                'per-subsystem ✅/🔎/🛑 verdicts light up here once you do.</p>',
                unsafe_allow_html=True)
        elif _vc_all:
            _vrank = {"red": 0, "amber": 1, "green": 2, "empty": 3}
            _ordered = sorted(_VC_SUBSYS,
                              key=lambda t: _vrank[_vc_all[t[0]]["verdict"]])
            _cols = st.columns(2)
            for _i, (k, _e, _l) in enumerate(_ordered):
                d = _vc_all[k]
                _cc = _VC_COL[d["verdict"]]
                _d2 = _VC_DOT[d["verdict"]]
                _line = (d["attention"][0] if d["attention"] else
                         d["closer"][0] if d["closer"] else
                         d["works"][0] if d["works"] else
                         "Nothing declared yet.")
                with _cols[_i % 2]:
                    st.markdown(
                        f'<div style="border:1px solid {_cc}44;'
                        f'border-left:4px solid {_cc};border-radius:8px;'
                        f'padding:10px 12px;margin:0 0 10px;background:{_cc}0d;'
                        f'min-height:92px;">'
                        f'<div style="font-weight:600;font-size:.92rem;">'
                        f'{_e} {_l} &nbsp;{_d2}</div>'
                        f'<div style="font-size:.75rem;color:var(--dim);'
                        f'margin-top:2px;">✅ {len(d["works"])} · '
                        f'🔎 {len(d["closer"])} · 🛑 {len(d["attention"])}</div>'
                        f'<div style="font-size:.8rem;margin-top:6px;'
                        f'line-height:1.4;">{_line}</div>'
                        f'</div>', unsafe_allow_html=True)

        # -- 4b. Registered parts (the Registry rollup) -------------------- #
        st.markdown(
            '<hr style="border:none;border-top:1px solid var(--line);'
            'margin:.4rem 0 .6rem;">', unsafe_allow_html=True)
        st.markdown("###### Registered parts")
        if not statuses:
            st.markdown(
                '<p class="hint">No parts registered yet. The subsystem '
                'verdicts above already work from your declared numbers — to '
                'also get a per-part red/green board, add the parts everyone '
                'keeps re-sharing in the <b>🗂️ Registry</b> tab, give each a '
                'few key numbers (Weight, Offset, Clash distance) and a rule.'
                '</p>', unsafe_allow_html=True)
        else:
            _order = {"red": 0, "amber": 1, "green": 2}
            for cs in sorted(statuses, key=lambda s: _order.get(s.status, 3)):
                _cc = _STATUS_COLORS.get(cs.status, "var(--dim)")
                _cd = _STATUS_DOT.get(cs.status, "○")
                _cols = st.columns([3, 4])
                with _cols[0]:
                    st.markdown(
                        f'{_cd} **{cs.name}** '
                        f'<span class="tag">{cs.subteam}</span>',
                        unsafe_allow_html=True)
                with _cols[1]:
                    st.markdown(
                        f'<span style="color:{_cc};font-size:.85rem">'
                        f'{cs.headline}</span>', unsafe_allow_html=True)
                if cs.rule_results:
                    _chips = []
                    for rr in cs.rule_results:
                        _rc = {"green": "good", "amber": "warn",
                               "red": "bad"}.get(rr.status, "tag")
                        _chips.append(
                            f'<span class="tag {_rc}">{rr.label}: '
                            f'{rr.message}</span>')
                    st.markdown(" ".join(_chips), unsafe_allow_html=True)
                if not cs.has_file:
                    st.markdown(
                        '<span class="hint">↳ register the file/link in the '
                        'Registry tab</span>', unsafe_allow_html=True)
                st.markdown(
                    '<hr style="border:none;border-top:1px solid var(--line);'
                    'margin:.3rem 0;">', unsafe_allow_html=True)
            st.caption("Red = needs attention (file missing, a rule failed, a "
                       "clash too tight, a failing myth). Green = file "
                       "registered, signed off, every declared number within "
                       "its rule. Set the numbers and rules per part in the "
                       "🗂️ Registry tab.")


# --------------------------------------------------------------------------- #
#  Account-migration surfaces (self-serve onboarding transition)
#
#  Armed WITHOUT a code deploy: set the MIGRATION_NOTICE secret/env to the
#  deadline text (e.g. "August 15") and every local-mode user sees the banner
#  with a one-click, UNGATED backup download. The normal Save button stays
#  gated behind logging a decision — that gate is the product; an evacuation
#  is not the moment to enforce it.
#
#  After the sign-in gate flips on, a signed-in user landing in an EMPTY
#  workspace gets the matching "restore your backup" prompt, wired to the
#  same apply_project_bundle() as the Save/Load tab so the round-trip can
#  never drift.
# --------------------------------------------------------------------------- #
def _migration_notice_text():
    try:
        from suspension.project import _read_credential
        return (_read_credential("MIGRATION_NOTICE") or "").strip()
    except Exception:
        return ""


def render_migration_surfaces():
    _backend = getattr(get_store(), "backend", None)
    _is_workspace = hasattr(_backend, "ctx")     # tenant-scoped cloud backend

    _notice = _migration_notice_text()
    if _notice and not _is_workspace:
        with st.container():
            st.warning(
                f"**KinematiK is moving to team accounts on {_notice}.** "
                f"Your work currently lives only in this browser session. "
                f"Download your project backup now — after the switch, sign "
                f"in, create or join your team's workspace, and restore it "
                f"in one click. Nothing about the tools changes.")
            try:
                _bk = json.dumps(build_project_bundle(), indent=2)
                st.download_button(
                    "⬇ Download my project backup (.json)", _bk,
                    file_name="kinematik_project_backup.json",
                    mime="application/json", key="_mig_backup_dl")
            except Exception as _mb_e:
                st.error(f"Couldn't build the backup file: {_mb_e} — use "
                         f"'Save project (.json)' in the Save/Load section "
                         f"instead.")

    if _is_workspace:
        _s = get_store()
        _empty = not (_s.weights or _s.decisions or _s.notes
                      or (_s.ledger or {}).get("interfaces"))
        if _empty and not st.session_state.get("_mig_restore_dismissed"):
            with st.container():
                st.info("**New workspace?** If you used KinematiK before "
                        "team accounts, restore your downloaded backup here "
                        "and pick up exactly where you left off.")
                _up = st.file_uploader("Restore backup (.json)", type=["json"],
                                       key="_mig_restore_up")
                _inc_led = True
                if shared_scope_active():
                    _inc_led = st.checkbox(
                        "Also replace the TEAM-WIDE shared Integration "
                        "ledger with this backup's copy (affects every "
                        "workspace in your team — leave off if the team is "
                        "already declaring numbers)",
                        value=False, key="_mig_restore_inc_ledger")
                if _up is not None:
                    try:
                        apply_project_bundle(_json_finite(_up),
                                             include_shared_ledger=_inc_led)
                        st.success("Backup restored — geometry, vehicle, "
                                   "ledger, handover, and pedal inputs are "
                                   "back, and now saved to your workspace.")
                        st.rerun()
                    except Exception as _mr_e:
                        st.error(f"Couldn't read that backup: {_mr_e}")
                if st.button("I'm starting fresh — dismiss",
                             key="_mig_restore_skip"):
                    st.session_state["_mig_restore_dismissed"] = True
                    st.rerun()


try:
    render_migration_surfaces()
except Exception as _mig_e:
    # surfaces failing must never take the app down — but say so (audit rule)
    st.caption(f"⚠ migration banner unavailable: {type(_mig_e).__name__}")

try:
    # The merged Design-status & verdict board renders at the TOP of the page,
    # but it needs `_vc_collect` / `_VC_SUBSYS`, which are defined further down.
    # Streamlit runs top-to-bottom, so we reserve the slot here and fill it once
    # those exist (see `_fill_status_dashboard()` after _vc_collect is defined).
    _STATUS_DASHBOARD_SLOT = st.container()
except Exception:
    _STATUS_DASHBOARD_SLOT = None


s = kin.static
mid = veh.lateral_load_transfer(1.2)[1]

# headline metrics — derive the ±10 mm gains from the already-cached sweep
# instead of firing two fresh nonlinear solves per metric on every rerun. The
# sweep is a dense 41-point solve over ±_span mm, so we just read the nearest
# points to ±10 mm (interpolating when 10 isn't an exact grid point). Falls back
# to a live solve only if the sweep doesn't bracket ±10 mm.
def _sweep_val_at(travel_mm, metric_fn):
    try:
        _pts = [(st_.travel, metric_fn(st_)) for st_ in sweep]
        _pts.sort(key=lambda p: p[0])
        _xs = [p[0] for p in _pts]
        if _xs and _xs[0] <= travel_mm <= _xs[-1]:
            import numpy as _np
            return float(_np.interp(travel_mm,
                                    _xs, [p[1] for p in _pts]))
    except Exception:
        pass
    return metric_fn(kin.solve_at_travel(travel_mm))

def gain(metric_fn):
    a = _sweep_val_at(-10.0, metric_fn)
    b = _sweep_val_at(10.0, metric_fn)
    return (b - a) / 20.0  # per mm

camber_gain = gain(lambda st_: st_.camber)
bump_steer = gain(lambda st_: st_.toe)

# NOTE: the suspension-kinematics headline cards (static camber, camber gain,
# bump steer, caster, KPI, scrub radius, motion ratio, anti-dive/squat, SVA)
# used to render HERE, in the global header above the role picker. They've been
# relocated into the Kinematics tab body (search "SUSPENSION HEADLINE CARDS"),
# so every subteam's numbers live inside that team's tab and the shared header
# stays clean. The values are still COMPUTED here because the 3D model and
# several tabs read them; only the display moved.

# Motion ratio + anti-dive/anti-squat. MR is REAL when a rocker is defined;
# otherwise a clearly-labelled direct-acting proxy. Anti-dive uses this (front)
# corner's side-view geometry against the vehicle CG/wheelbase.
_mr = kin.motion_ratio()
_mr_real = kin.motion_ratio_is_real()
_spring_demo = float(st.session_state.vp.get("spring_rate_front", 35.0))
_wr = kin.wheel_rate(_spring_demo)
_ad = kin.anti_dive_pct(st.session_state.vp.get("cg_height", 300.0),
                        st.session_state.vp.get("wheelbase", 1550.0))
# Anti-squat belongs to the rear axle: from the rear corner when there is one.
_as = rear_kin.anti_squat_pct(st.session_state.vp.get("cg_height", 300.0),
                              st.session_state.vp.get("wheelbase", 1550.0))

# (The 30-second tour expander was removed by request — the mission
#  briefing questionnaire below now carries onboarding.)

# ========================================================================== #
#  ROLE-AWARE TAB ROUTING (category-grouped)
#
#  The studio carries 25 tabs. Showing all 25 to every user — when a brakes
#  lead never touches the aero map and a cost lead never edits a hardpoint —
#  is the single biggest source of "this is overwhelming". So: each user picks
#  their subteam ONCE (remembered for the session); nothing renders until they
#  do. We then show ONLY that team's applicable tabs plus the shared spine,
#  grouped into a handful of CATEGORIES (Testing, Design, Checks, Docs, Data)
#  so navigation is Category -> Sub-tab -> Feature — never a wall of tabs.
#
#  Non-applicable tab BODIES still execute (shared page state depends on them)
#  inside a collapsed "⋯ Other tools" expander, and "All tabs (power user)"
#  restores the full 25. Same physics, same single source of truth — only how
#  many tabs a given person looks at changes.
# ========================================================================== #

# Stable id -> (emoji, short label). Order here is the canonical full order.
_TAB_META = {
    "kinematics":  ("📐", "Kinematics"),
    "roll":        ("🎚️", "Roll & Load Transfer"),
    "model3d":     ("🏎️", "3D Model"),
    "aero":        ("🌬️", "Aerodynamics"),
    "ev":          ("⚡", "Powertrain"),
    "accum":       ("🔋", "Accumulator"),
    "brakes":      ("🛑", "Brakes"),
    "cost":        ("💲", "Cost & BOM"),
    "compliance":  ("🧬", "Compliance (Flex)"),
    "teamfit":     ("🧩", "Team Fit"),
    "weight":      ("⚖️", "Weight & Handover"),
    "docs":        ("📄", "Documentation"),
    "notes":       ("📝", "Lead Notes"),
    "tire":        ("🛞", "Tire & Grip"),
    "setup":       ("🎛️", "Setup Optimiser"),
    "laptime":     ("🏁", "Track Testing"),
    "validation":  ("✔️", "Validation"),
    "integration": ("🔗", "Integration"),
    "registry":    ("🗂️", "Registry"),
    "analytics":   ("📊", "Analytics"),
    "daq":         ("📡", "Data Acquisition"),
    "pcb":         ("🔌", "Electronics (PCB)"),
    "tractive":    ("⚡", "Tractive Safety"),
    "dfmea":       ("🧯", "DFMEA"),
    "frames":      ("🧭", "Frames & Datums"),
    "proof":       ("🎯", "Proof Planner"),
    "saboteur":    ("🧨", "Saboteur"),
    "phantom":     ("👻", "Phantom Car"),
    "earshot":     ("🎙️", "Earshot"),
    "fusebox":     ("⛓️", "Fusebox"),
    "ghost":       ("👻🔩", "Ghost Topology"),
    "phantom_env": ("📦👻", "Phantom Envelope"),
    "thermic":     ("👻🔥", "ThermicPatch"),
    "stochastic":  ("🎲🛡️", "Stochastic Inversion"),
    "genesis":     ("🧬", "InverseGenesis"),
    "genesis_fc":  ("🧬🏁", "InverseGenesis-FullCar"),
    "forge":       ("⚡🔩", "SimulForge"),
    "morph":       ("🕸️🔩", "MorphMesh"),
    "omni":        ("🪐", "OmniCore"),
    "flexgen":     ("🌿🔩", "FlexGen"),
}
_FULL_ORDER = list(_TAB_META.keys())

# ========================================================================== #
#  CATEGORY GROUPING — the "don't show me 20 tabs" layer
#
#  Instead of one flat strip of ~22 subsystem tabs, the tabs are grouped by
#  the KIND OF WORK they are. A member sees a handful of category tabs; each
#  category opens into a sub-tab strip of just the tools of that kind. This is
#  the Category → Sub-tab → Feature drill-down: never more than a few choices
#  at any one level, so nobody is overwhelmed by the full toolset at once.
#
#  Every tab body below still runs unchanged — this only changes which
#  container each tab id is nested inside (a category's sub-tab strip instead
#  of the flat top strip). Nothing about the physics or the features moves.
# ========================================================================== #
_TAB_CATEGORIES = [
    ("testing",  "🧪", "Testing & Simulation",
     ["kinematics", "roll", "tire", "thermic", "forge", "aero", "ev",
      "laptime", "setup"]),
    ("design",   "🛠️", "Design & Sizing",
     ["brakes", "accum", "daq", "pcb", "compliance", "ghost", "phantom_env",
      "stochastic", "genesis", "genesis_fc", "morph", "omni", "flexgen", "teamfit",
      "model3d"]),
    ("checks",   "✅", "Checks & Integration",
     ["integration", "frames", "validation", "proof", "saboteur", "phantom",
      "earshot", "fusebox", "dfmea", "tractive"]),
    ("docs",     "📄", "Documentation",
     ["docs", "notes", "weight"]),
    ("data",     "📊", "Data & Cost",
     ["registry", "analytics", "cost"]),
]
# id -> (category_key, emoji, label) for quick lookup
_ID_CATEGORY = {}
for _ck, _cem, _clab, _ids in _TAB_CATEGORIES:
    for _cid in _ids:
        _ID_CATEGORY[_cid] = _ck
# Safety net: any tab id not explicitly placed lands in Testing so it never
# vanishes if the meta list grows.
for _cid in _FULL_ORDER:
    _ID_CATEGORY.setdefault(_cid, "testing")


# Tabs every member uses no matter their subteam — the shared spine of the
# project (see one car, declare your numbers once, read/leave notes).
_SHARED_IDS = ["model3d", "integration", "frames", "registry", "docs", "notes", "weight", "validation", "proof", "saboteur", "phantom", "earshot", "fusebox", "analytics"]

# Subteam -> the tabs that team actually works in (most-used first). The shared
# spine (_SHARED_IDS: 3D model, integration, registry, notes, weight,
# validation, analytics) is appended automatically to every role, so it's not
# repeated here. This list is now used for STRICT filtering — a member sees ONLY
# these tabs plus the shared spine, nothing else — so each role is deliberately
# widened to include every tab that subsystem genuinely needs (e.g. cooling
# needs the EV tab, where radiator sizing/CAD lives; brakes wants lap time & GGV
# to see how brake balance plays out on track).
_ROLE_TABS = {
    "suspension": ["kinematics", "roll", "compliance", "flexgen", "tire",
                   "thermic", "forge", "stochastic", "genesis", "genesis_fc", "morph",
                   "omni", "setup", "laptime"],
    "aero":       ["aero", "laptime", "setup"],
    "powertrain": ["ev", "daq", "genesis_fc", "laptime", "setup", "dfmea"],
    "electrics":  ["accum", "ev", "laptime", "pcb", "daq", "tractive", "dfmea",
                   "forge", "omni"],
    # cooling's radiator sizing / CAD import lives in the EV tab; it also owns
    # the DFMEA + tractive (precharge/PCM) surfaces, and the coolant
    # instrumentation (inlet/outlet ΔT + flow) in the DAQ tab.
    "cooling":    ["ev", "daq", "dfmea", "tractive"],
    # data-acquisition owns the channel plan; the PCB tab remains its hardware
    # surface.
    "dataacq":    ["daq", "pcb", "dfmea"],
    # brakes wants Track Testing (lap time + GGV) to see brake balance on track,
    # plus tyre grip.
    "brakes":     ["brakes", "tire", "thermic", "laptime"],
    "chassis":    ["teamfit", "compliance", "flexgen", "morph", "omni"],
    "cost":       ["cost"],
    "everyone":   [],   # just the shared spine
}
_ROLE_LABELS = {
    "suspension":  "Suspension / Dynamics",
    "aero":        "Aerodynamics",
    "powertrain":  "Powertrain / Drivetrain",
    "electrics":   "Electrics",
    "cooling":     "Cooling",
    "dataacq":     "Data Acquisition",
    "brakes":      "Brakes",
    "chassis":     "Chassis / Frame",
    "cost":        "Cost / Business",
    "everyone":    "Everyone / Just looking",
    "all":         "All tabs (power user)",
}

# Roles are a *set* — small teams routinely have one person owning two or
# three subsystems (brakes + electronics, or aero + chassis), so the picker
# lets you blend as many subteams as you like and unions their tabs. We carry
# the selection as a list in `kk_roles`; the legacy single-value `kk_role`
# key is migrated forward so older sessions/projects don't break.
_BLENDABLE = [k for k in _ROLE_LABELS if k not in ("all",)]  # everyone + 9 teams

def _normalize_roles(_raw):
    """Coerce whatever is in state into a clean, de-duped list of blendable roles."""
    if isinstance(_raw, str):
        _raw = [_raw]
    # Legacy role keys: the old "accumulator" and "electronics" subteams were
    # merged into a single "electrics" role, so map either forward (old sessions
    # and saved projects keep their selection instead of silently losing it).
    _alias = {"accumulator": "electrics", "electronics": "electrics"}
    _raw = [_alias.get(r, r) for r in (_raw or [])]
    # Filter to known roles and drop duplicates (preserving order). De-dup
    # matters now that two legacy keys can alias onto the same merged role.
    _seen = set()
    _out = []
    for r in _raw:
        if r in _BLENDABLE and r not in _seen:
            _seen.add(r)
            _out.append(r)
    # 'everyone' is implied by any real team selection; keep it only when alone.
    _teams = [r for r in _out if r != "everyone"]
    if _teams:
        return _teams
    return ["everyone"]

# Migrate / load current selection.
if "kk_roles" in st.session_state:
    _roles = _normalize_roles(st.session_state.get("kk_roles"))
else:
    _roles = _normalize_roles(st.session_state.get("kk_role", "everyone"))
_show_all = bool(st.session_state.get("kk_show_all", False))

# GATE: nothing downstream (category strip, sub-tabs, tab bodies) renders until
# the member has made a deliberate choice — picked subteam(s), chosen "just
# looking", or turned on "all tabs". `kk_entered` is the explicit "I've chosen"
# flag; it is set by the picker below the moment the user makes any real choice.
# Until then we show ONLY the picker + prompt and st.stop() before the tabs, so
# a member isn't dropped into a wall of tabs before saying who they are.
_has_picked = bool(st.session_state.get("kk_entered", False)) or _show_all \
    or ("kk_roles" in st.session_state
        and not st.session_state.get("kk_brief_pending", False)
        and _normalize_roles(st.session_state.get("kk_roles")) not in ([], ["everyone"]))

# --- Role picker: pick subteam(s) from a dropdown and watch the parts that --
#     subteam owns light up on a live, rotatable 3D car. Selecting "Aero +
#     Brakes" glows the wings and the brake discs while the rest of the car
#     ghosts back, so a new member sees *physically* what they own before they
#     ever touch a tab. The dropdown is still the input (drag the car only to
#     rotate); the 3D model is pure visual feedback. "All tabs" overrides with
#     the full 21-tab view. ------------------------------------------------- #

# Each blendable role -> the set of 3D-mesh subsystem keys it should light up.
# NB the picker's role keys are NOT the same as fullcar3d's subsystem tags
# (aero -> "aerodynamics", accumulator -> "electrics", electronics ->
# "data-acquisition"), so the mapping is explicit. Roles with no physical body
# on the car (cost) map to an empty set and simply light nothing.
_ROLE_TO_3D = {
    "suspension":  {"suspension"},
    "aero":        {"aerodynamics"},
    # Cooling isn't a standalone subteam — it's a shared concern handled jointly
    # by powertrain and electrics, so the sidepod/radiator bodies light up for
    # either of those roles.
    # Cooling isn't a standalone subteam — it's a shared concern handled jointly
    # by powertrain and electrics, so the sidepod/radiator bodies light up for
    # either of those roles. "electrics" merges the old accumulator + electronics
    # roles: it owns the HV battery box, the cooling it shares, and the data-acq
    # electronics (PCBs/loggers).
    # Cooling is both its own subteam AND a shared concern: powertrain and
    # electrics still light the sidepod/radiator (they design around it), and a
    # dedicated Cooling pick lights exactly those bodies.
    "powertrain":  {"powertrain", "cooling"},
    "electrics":   {"electrics", "cooling", "data-acquisition"},
    "cooling":     {"cooling"},
    "dataacq":     {"data-acquisition"},
    "brakes":      {"brakes"},
    "chassis":     {"chassis"},
    "cost":        set(),          # business role — nothing to glow
    "everyone":    set(),
}

# Official subteam colours — matched to the team's Discord channel heart emojis
# (💛 aero, 🧡 brakes, 💜 chassis, 🩵 cooling, 💙 electrics, ❤️ powertrain,
# 💗 suspension). One source of truth: drives BOTH the floating labels on the
# 3D car and the selection chips in the dropdown, so the picker reads the same
# colour everywhere. "electrics" merges the old accumulator + data-acquisition
# channels under the one blue tag.
_ROLE_COLOR = {
    "aero":        "#ffd93b",  # 💛 yellow  · fsae-aerodynamics
    "brakes":      "#ff9f2e",  # 🧡 orange  · fsae-brakes
    "chassis":     "#b06cf5",  # 💜 purple  · fsae-chassis
    "powertrain":  "#ff4d4d",  # ❤️ red     · fsae-powertrain
    "suspension":  "#ff6fae",  # 💗 pink    · fsae-suspension
    "electrics":   "#3b7cff",  # 💙 blue    · fsae-electrics
    "cooling":     "#7fd9f5",  # 🩵 light blue · fsae-cooling
    "dataacq":     "#4fd35e",  # 💚 green   · fsae-data-acquisition
    "cost":        "#8d99a6",  # no channel · neutral grey
}

# ========================================================================== #
#  MISSION BRIEFING — the landing questionnaire
#
#  Three questions, three taps:
#    1. What subsystem(s) are you on?   (the existing picker — question 1)
#    2. What are you using KinematiK for?
#    3. What's the goal?
#
#  The answers compile into a personal briefing: exactly which tools to open,
#  in what order, why each one, and why to do it HERE first instead of opening
#  MATLAB / ANSYS / ADAMS cold — so those tools are only ever used to VALIDATE
#  a near-final design, never to hunt for an error that was in the inputs.
#  Pure rule-based mapping, zero network calls, always skippable.
# ========================================================================== #

# The words of the briefing (what each tool is for, the goals per subteam, the note keywords) are in
# suspension/briefing_text.py. Only the logic that uses them is here.
from suspension.briefing_text import (  # noqa: E402
    _BRIEF_GOAL_FEATURES, _BRIEF_PURPOSES, _BRIEF_SIMPLE, _BRIEF_TOOL_FEATURES, _BRIEF_TOOLS, _FREETEXT_KEYWORDS,
    _ROLE_GOALS, _VERIFY_GOALS)

_BRIEF_PURPOSE_MAP = {k: (lab, ids, line) for k, lab, ids, line in _BRIEF_PURPOSES}
_CAT_LABEL = {ck: f"{cem} {clab}" for ck, cem, clab, _ in _TAB_CATEGORIES}


def _freetext_hook(freetext: str, tool_id: str) -> str:
    """Return EVERY contextual sentence whose keywords the freetext note
    matches for this tool_id (joined, de-duplicated, table order), else "".
    A note like "rear bump steer is a mess and the camber curve drifts" gets
    both the bump-steer and the camber hook — nothing applicable is dropped.
    Case-insensitive.  Pure Python, zero imports beyond builtins."""
    if not freetext:
        return ""
    ft_lower = freetext.lower()
    hits: list[str] = []
    for keywords, tid, advice in _FREETEXT_KEYWORDS:
        if tid not in (tool_id, "any"):
            continue
        if any(kw in ft_lower for kw in keywords) and advice not in hits:
            hits.append(advice)
    return " ".join(hits)


def _freetext_matched_tools(freetext: str) -> list[str]:
    """Every tool id the freetext note's keywords touch, in canonical tab
    order.  Drives the note-aware toolbox expansion: if the note mentions
    something a tool covers, that tool joins the briefing even when no
    selected goal would have included it.  Pure Python."""
    if not freetext:
        return []
    ft_lower = freetext.lower()
    matched = {tid for keywords, tid, _adv in _FREETEXT_KEYWORDS
               if tid != "any" and any(kw in ft_lower for kw in keywords)}
    return [t for t in _FULL_ORDER if t in matched]


def _freetext_tokens(freetext: str) -> list[str]:
    """Lower-cased content words (len >= 4) from the note, for marking which
    feature bullets relate to what the member actually typed.  A tiny
    stop-list keeps glue words from lighting every bullet.  Pure Python."""
    if not freetext:
        return []
    _stop = {"with", "that", "this", "have", "from", "when", "what",
             "about", "really", "please", "very", "into", "onto", "then",
             "than", "there", "their", "they", "some", "much", "mess",
             "issue", "problem", "still", "just", "like", "want", "need",
             "keeps", "keep", "gets", "goes", "during", "every", "also"}
    _word, _out = [], []
    for ch in freetext.lower():
        if ch.isalnum() or ch == "-":
            _word.append(ch)
        else:
            if _word:
                w = "".join(_word)
                if len(w) >= 4 and w not in _stop and w not in _out:
                    _out.append(w)
                _word = []
    if _word:
        w = "".join(_word)
        if len(w) >= 4 and w not in _stop and w not in _out:
            _out.append(w)
    return _out


def _brief_goal_options(roles):
    """(key, label, tab_ids) goal options for the selected subteam blend."""
    _opts, _seen = [], set()
    for _r in (roles or ["everyone"]):
        for _g in _ROLE_GOALS.get(_r, []):
            if _g[0] not in _seen:
                _seen.add(_g[0])
                _opts.append(_g)
    if not _opts:
        _opts = list(_ROLE_GOALS["everyone"])
    return _opts


def _build_briefing(roles, purpose_key, goal_keys, freetext, style="visual",
                    proficiency="intermediate"):
    """Compile the questionnaire answers into the briefing payload.

    Tailored on the subsystem/goal/proficiency trio: roles + purpose + goals
    pick WHICH tools and WHY each; proficiency sets how DEEP each tool block
    goes (see _render_briefing_panel); style sets visuals + plain-English.
    """
    _opts = {k: (lab, ids) for k, lab, ids in _brief_goal_options(roles)}
    _goal_keys = [k for k in (goal_keys or []) if k in _opts] or list(_opts)[:1]
    _tabs = []
    for _k in _goal_keys:
        for _t in _opts[_k][1]:
            if _t not in _tabs:
                _tabs.append(_t)
    for _t in _BRIEF_PURPOSE_MAP.get(purpose_key, ("", [], ""))[1]:
        if _t not in _tabs:
            _tabs.append(_t)
    # The optional note expands the toolbox: any tool whose keywords the note
    # matches joins the plan, so a member who types "pack overheats in
    # endurance" gets the accumulator, EV and lap-time tools even if none of
    # the tapped goals would have pulled them in. Tracked separately so the
    # briefing can say WHY each of these tools is in the plan.
    _ft = (freetext or "").strip()
    _note_tabs = [t for t in _freetext_matched_tools(_ft) if t not in _tabs]
    _tabs.extend(_note_tabs)
    # Handover pair always closes the plan; keep it out of the core list.
    _core = [t for t in _FULL_ORDER
             if t in _tabs and t not in ("integration", "validation")]
    return {
        "roles": list(roles or ["everyone"]),
        "purpose": purpose_key,
        "goals": [(_k, _opts[_k][0]) for _k in _goal_keys],
        "active_goal_keys": _goal_keys,          # NEW — carried for feature lookup
        "freetext": _ft,
        "note_tabs": _note_tabs,                 # NEW — tools the note added
        "style": style,
        "proficiency": proficiency,              # NEW — beginner|intermediate|advanced
        "core_tabs": _core,
    }


def _render_brief_questionnaire(roles):
    """Questions 2 & 3 of the landing questionnaire (Q1 = the picker above)."""
    st.markdown(
        '<div style="max-width:860px;margin:1.2rem auto 0;">'
        '<div style="font-size:1.05rem;font-weight:600;">'
        '🧭 Two quick taps and KinematiK builds your toolkit</div>'
        '<p class="hint" style="line-height:1.5;margin-top:.2rem;">'
        'You\'ll get exactly which tools to open, in what order, why each one — '
        'and why doing it here first means ANSYS / MATLAB / ADAMS only ever '
        '<b>validate</b> your design instead of debugging your inputs. '
        'Or skip straight in.</p></div>', unsafe_allow_html=True)

    # --- The express lane: two sentences + data instead of five taps. ------
    #  Collapsed by default so it never competes with onboarding, but one
    #  click away for the member who is out of time. Engine lives in
    #  suspension/express.py; this shell only calls render() (ui/ rules).
    try:
        from suspension.live_geometry import hardpoints_from_session
        from ui import express_lane as _express_mod
        _express_mod.render(hardpoints=hardpoints_from_session(st.session_state)[0])
    except Exception as _exp_err:                            # noqa: BLE001
        st.caption(f"(express lane unavailable: {_exp_err})")

    _pu_labels = [lab for _k, lab, _ids, _l in _BRIEF_PURPOSES]
    _go_opts = _brief_goal_options(roles)
    _go_labels = [lab for _k, lab, _ids in _go_opts]

    _pills = getattr(st, "pills", None)
    st.markdown("**2 · What are you using KinematiK for?**")
    if _pills:
        _pu_sel = st.pills("purpose", _pu_labels, selection_mode="single",
                           default=_pu_labels[0], key="kk_brief_purpose",
                           label_visibility="collapsed")
    else:
        _pu_sel = st.radio("purpose", _pu_labels, horizontal=True,
                           key="kk_brief_purpose", label_visibility="collapsed")
    st.markdown("**3 · What's the goal?** *(pick as many as apply)*")
    # If the member changes subteams mid-questionnaire the goal options change;
    # drop any previously-picked labels that no longer exist so the widget
    # never sees an out-of-options value.
    _go_kw = {"key": "kk_brief_goals", "label_visibility": "collapsed"}
    if "kk_brief_goals" in st.session_state:
        _prev = st.session_state["kk_brief_goals"]
        _prev = _prev if isinstance(_prev, list) else [_prev]
        st.session_state["kk_brief_goals"] = [v for v in _prev
                                              if v in _go_labels]
    else:
        _go_kw["default"] = _go_labels[:1]
    if _pills:
        _go_sel = st.pills("goal", _go_labels, selection_mode="multi", **_go_kw)
    else:
        _go_sel = st.multiselect("goal", _go_labels, **_go_kw)
    _ft = st.text_input("Anything specific? (optional)",
                        key="kk_brief_freetext",
                        placeholder="e.g. our rear bump steer is a mess / "
                                    "pack overheats in endurance …")

    # Q4 — are you a visual thinker? Drives whether the briefing renders a
    # live concept visual (graph / 3D) under every recommended tool, and
    # whether plain-English glosses are added for newcomers.
    _STYLE_OPTS = [
        ("visual",  "👁️ Yes — show me graphs & 3D"),
        ("numbers", "🔢 No — just give me the numbers"),
        ("new",     "🌱 I'm brand new — visuals + plain English"),
    ]
    _st_labels = [lab for _k, lab in _STYLE_OPTS]
    st.markdown("**4 · Are you a visual thinker?**")
    if _pills:
        _st_sel = st.pills("style", _st_labels, selection_mode="single",
                           default=_st_labels[0], key="kk_brief_style",
                           label_visibility="collapsed")
    else:
        _st_sel = st.radio("style", _st_labels, horizontal=True,
                           key="kk_brief_style", label_visibility="collapsed")

    # Q5 — proficiency. Separate axis from visual-thinking: it sets how DEEP
    # each tool block goes (beginner = plain-English + full feature list +
    # guardrails; advanced = terse, goal-only bullets, no hand-holding) and
    # the order emphasis. This is the subsystem/goal/proficiency trio the
    # briefing now tailors on.
    _PROF_OPTS = [
        ("beginner", "🌱 New to this — explain as you go"),
        ("intermediate", "🔧 Comfortable — I know my subsystem"),
        ("advanced", "🏎️ Advanced — just the plan, terse"),
    ]
    _pf_labels = [lab for _k, lab in _PROF_OPTS]
    st.markdown("**5 · How much FSAE experience do you have here?**")
    st.caption("Sets how much each tool is explained — not which tools you "
               "get. Everyone gets the full, correct toolkit.")
    if _pills:
        _pf_sel = st.pills("prof", _pf_labels, selection_mode="single",
                           default=_pf_labels[1], key="kk_brief_prof",
                           label_visibility="collapsed")
    else:
        _pf_sel = st.radio("prof", _pf_labels, horizontal=True,
                           index=1, key="kk_brief_prof",
                           label_visibility="collapsed")

    _b1, _b2 = st.columns([1.6, 1.0])
    if _b1.button("⚡ Build my toolkit & enter", type="primary",
                  width='stretch'):
        _pu_key = next((k for k, lab, _i, _l in _BRIEF_PURPOSES
                        if lab == _pu_sel), _BRIEF_PURPOSES[0][0])
        _sel = _go_sel if isinstance(_go_sel, list) else [_go_sel]
        _go_keys = [k for k, lab, _i in _go_opts if lab in (_sel or [])]
        _st_key = next((k for k, lab in _STYLE_OPTS if lab == _st_sel),
                       "visual")
        _pf_key = next((k for k, lab in _PROF_OPTS if lab == _pf_sel),
                       "intermediate")
        st.session_state["kk_briefing"] = _build_briefing(
            roles, _pu_key, _go_keys, _ft, style=_st_key,
            proficiency=_pf_key)
        st.session_state.pop("kk_brief_audio_file", None)  # stale audio
        st.session_state["kk_entered"] = True
        st.session_state["kk_brief_pending"] = False
        st.rerun()
    if _b2.button("Skip — take me straight in", width='stretch'):
        st.session_state["kk_entered"] = True
        st.session_state["kk_brief_pending"] = False
        st.rerun()


def _briefing_ordered_tools(_bf):
    """The (index, tool_id) plan exactly as the panel renders it: core tabs in
    canonical order, then the Integration + Validation handover pair."""
    _out = []
    _n = 0
    for _tid in _bf.get("core_tabs", []):
        if _tid in _TAB_META and _tid in _BRIEF_TOOLS:
            _n += 1
            _out.append((_n, _tid))
    for _tid in ("integration", "validation"):
        _n += 1
        _out.append((_n, _tid))
    return _out


def _briefing_tables():
    """This module's briefing tables, wrapped for suspension.brief_coverage.

    Built fresh per call (cheap — it is four dict references) so the coverage
    engine always reads the live tables rather than a snapshot taken at import.
    """
    from suspension.brief_coverage import BriefingTables
    return BriefingTables(
        tab_meta=_TAB_META, tools=_BRIEF_TOOLS, simple=_BRIEF_SIMPLE,
        tool_features=_BRIEF_TOOL_FEATURES, goal_features=_BRIEF_GOAL_FEATURES,
        role_goals=_ROLE_GOALS, verify_goals=_VERIFY_GOALS,
        purposes=_BRIEF_PURPOSES, freetext=_FREETEXT_KEYWORDS)


def _briefing_feature_plan(_bf, _tid):
    """The full FeaturePlan for one tool: goal-tailored lines, then everything
    else the tool does. See suspension.brief_coverage.resolve_feature_lines.

    Degrades to the old behaviour if the coverage module is somehow absent, so
    a missing import can never blank the briefing."""
    try:
        from suspension.brief_coverage import resolve_feature_lines
        return resolve_feature_lines(
            _tid, _bf.get("active_goal_keys", []), _briefing_tables(),
            _bf.get("proficiency", "intermediate"))
    except Exception:                                   # pragma: no cover
        class _Fallback:
            primary = []
            additional = list(_BRIEF_TOOL_FEATURES.get(_tid, []))
            proficiency = _bf.get("proficiency", "intermediate")
            tailored = False
            complete = True
            all_lines = additional

            @staticmethod
            def additional_heading():
                return ""
        return _Fallback()


def _briefing_feature_lines(_bf, _tid):
    """Feature bullets for one tool under the active goals.

    COVERAGE RULE (changed — see suspension/brief_coverage.py): goal-tailored
    bullets lead, and the tool's remaining canonical capabilities follow. The
    old rule used goal copy XOR the canonical list, so the moment a (goal, tool)
    pair got tailored copy every capability that copy did not mention became
    invisible for that goal — tailoring silently SHRANK what the member was
    told about. Advanced proficiency with no tailored copy got nothing at all.

    Now the member always sees the tool's complete capability set; proficiency
    changes how many WORDS those capabilities take, never how many of them are
    mentioned."""
    return _briefing_feature_plan(_bf, _tid).all_lines


def _briefing_to_text(_bf):
    """Compile the whole briefing into (markdown, speech_text).

    markdown  -> project_mod.render_pdf for the downloadable PDF.
    speech    -> the browser speech synthesiser for the audio player.
    Both come from ONE pass over the same plan the panel renders, and both
    honour the subteam / goal / proficiency trio: the depth (plain-English for
    beginners, terse for advanced) matches what's shown on screen, so the PDF
    and the audio always agree with the panel.
    """
    _style = _bf.get("style", "visual")
    _prof = _bf.get("proficiency", "intermediate")
    _names = " + ".join(_ROLE_LABELS.get(r, r).split(" / ")[0]
                        for r in _bf.get("roles", []))
    _pu = _BRIEF_PURPOSE_MAP.get(_bf.get("purpose"))
    _goal_labels = [lab for _k, lab in _bf.get("goals", [])]

    _md = []      # markdown lines for the PDF
    _sp = []      # spoken sentences for TTS

    _md.append("# KinematiK — Your Mission Briefing")
    _md.append(f"**Subteam:** {_names}")
    _sp.append(f"KinematiK mission briefing for {_names}.")
    if _pu:
        _md.append(f"**Using KinematiK for:** {_pu[0]}")
        _md.append("")
        _md.append(_pu[2])
        _sp.append(_pu[2])
    if _goal_labels:
        _md.append("")
        _md.append("**Goals:** " + "; ".join(_goal_labels))
        _sp.append("Your goals: " + "; ".join(_goal_labels) + ".")
    _prof_label = {"beginner": "New to this — explained as we go",
                   "intermediate": "Comfortable with the subsystem",
                   "advanced": "Advanced — terse plan"}.get(_prof)
    if _prof_label:
        _md.append("")
        _md.append(f"**Experience level:** {_prof_label}")
    if _bf.get("freetext"):
        _md.append("")
        _md.append(f"**Your note:** “{_bf['freetext']}”")
        _sp.append(f"Your note was: {_bf['freetext']}.")
    if _style == "new" or _prof == "beginner":
        _newline = ("New here? Every tool below comes with a plain-English "
                    "line. Nothing you click in KinematiK can break anything — "
                    "every value has a sensible default, so play freely.")
        _md.append("")
        _md.append("_" + _newline + "_")
        _sp.append(_newline)

    _md.append("")
    _md.append("---")
    _md.append("## Your tool plan — what to use, in what order, and why")
    _sp.append("Here is your tool plan, in order.")

    _plain = (_style == "new" or _prof == "beginner")
    _terse = (_prof == "advanced")
    for _n, _tid in _briefing_ordered_tools(_bf):
        _em, _lab = _TAB_META[_tid]
        _need, _why, _vs = _BRIEF_TOOLS[_tid]
        _cat = _CAT_LABEL.get(_ID_CATEGORY.get(_tid, ""), "")
        _note_flag = _tid in _bf.get("note_tabs", [])

        _md.append("")
        _hdr = f"### {_n}. {_lab}"
        if _cat:
            _hdr += f"  ·  under {_cat}"
        _md.append(_hdr)
        if _note_flag:
            _md.append("_In your toolbox because of your note._")
        _md.append(_need)

        _sp.append(f"Tool {_n}: {_lab}."
                   + (" This is in your toolbox because of your note."
                      if _note_flag else ""))
        _sp.append(_need)

        if _plain and _tid in _BRIEF_SIMPLE:
            _md.append("")
            _md.append(f"**In plain English:** {_BRIEF_SIMPLE[_tid]}")
            _sp.append("In plain English: " + _BRIEF_SIMPLE[_tid])

        _md.append("")
        _md.append(f"**Why you need it:** {_why}")
        if not _terse:
            _md.append(f"**Why here, not MATLAB/ANSYS/OptimumK:** {_vs}")
        _sp.append("Why you need it: " + _why)

        _lines = _briefing_feature_lines(_bf, _tid)
        if _lines:
            _feat_hdr = ("**What this tool does for your goal, feature by "
                         "feature:**")
            _md.append("")
            _md.append(_feat_hdr)
            for _f in _lines:
                _md.append(f"- {_f}")
            if not _terse:
                _sp.append("Its features for your goal:")
                for _f in _lines:
                    _sp.append(_f)

    _md.append("")
    _md.append("---")
    _closing = ("The most expensive error class isn't a bad simulation — it's "
                "a wrong input reaching a good simulator. Iterate here, let "
                "Integration keep every subteam's numbers consistent, run the "
                "Validation handover, and then open ANSYS, ADAMS or MATLAB "
                "once, to confirm a design you already trust. Always validate "
                "with the full-fidelity tools before manufacturing.")
    _md.append("**The point of all this:** " + _closing)
    _sp.append(_closing)

    # Speech: strip characters the synthesiser reads awkwardly, and any
    # markdown emphasis that slipped through; join into flowing sentences.
    def _clean_speech(_s):
        for _a, _b in (("→", " to "), ("×", " by "), ("·", ". "),
                       ("—", ", "), ("–", ", "), ("**", ""), ("*", ""),
                       ("“", ""), ("”", ""), (">", ""), ("σ", "sigma"),
                       ("β", "beta"), ("μ", "micro")):
            _s = _s.replace(_a, _b)
        return " ".join(_s.split())

    _speech_text = " ".join(_clean_speech(_x) for _x in _sp
                            if _x and _x.strip())
    return "\n".join(_md), _speech_text


def _briefing_offline_html(_speech_text: str, _title_line: str = "") -> str:
    """A single self-contained .html file the user can DOWNLOAD and open later
    with no internet: it re-speaks the briefing through their own browser's
    speech synthesiser, exactly like the in-app player.

    Why an HTML file and not a .wav/.mp3: honest, reliable offline audio bytes
    need a server-side TTS engine (eSpeak/gTTS), which is either a network call
    or a fragile system dependency this app deliberately avoids — the in-app
    audio is 'spoken locally by your browser, nothing uploaded', and this keeps
    that promise. A downloaded WAV captured from speechSynthesis is unsupported
    on Safari/Firefox; this HTML player works in every modern browser, fully
    offline, and carries the full script as text too so it's readable even if a
    device has no voices installed. The spoken text is JSON-embedded so quotes
    and newlines can't break the file."""
    import html as _html_mod
    import json as _json

    _payload = _json.dumps(_speech_text)
    _readable = _html_mod.escape(_speech_text)
    _title = _html_mod.escape(_title_line or "KinematiK Mission Briefing")
    _doc = """<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>__TITLE__ — audio</title>
<style>
 body{font-family:system-ui,-apple-system,Segoe UI,Roboto,sans-serif;
      max-width:820px;margin:24px auto;padding:0 16px;color:#183029;}
 h1{font-size:1.25rem;color:#0f6e56;}
 .bar{display:flex;gap:8px;flex-wrap:wrap;align-items:center;
      border:1px solid #d7e7e1;border-radius:10px;padding:10px 12px;
      background:#f4faf7;}
 button{cursor:pointer;border:0;border-radius:8px;padding:6px 14px;font-weight:600;}
 #play{background:#0f6e56;color:#fff;} #pause,#stop{background:#e1f5ee;color:#0f6e56;}
 select{border-radius:6px;border:1px solid #cfe3db;padding:2px 4px;}
 #status{font-size:12px;color:#4a6a61;margin-left:auto;}
 .note{font-size:12px;color:#6b8a81;margin:8px 2px;}
 .script{white-space:pre-wrap;line-height:1.7;margin-top:18px;padding-top:14px;
         border-top:1px solid #e3efeb;color:#2a4a41;font-size:.95rem;}
 .script .kkw{border-radius:4px;padding:0 1px;}
 .script .kkw.on{background:#ffe27a;color:#183029;box-shadow:0 0 0 2px #ffe27a;}
 .script .kkw.done{color:#8aa79d;}
</style></head><body>
<h1>🎧 __TITLE__</h1>
<div class="bar">
  <button id="play">▶ Play</button>
  <button id="pause">⏸ Pause</button>
  <button id="stop">⏹ Stop</button>
  <label style="font-size:13px;color:#0f6e56;">Speed
    <select id="rate">
      <option value="0.85">0.85×</option><option value="1" selected>1×</option>
      <option value="1.15">1.15×</option><option value="1.3">1.3×</option>
      <option value="1.5">1.5×</option>
    </select></label>
  <span id="status">ready</span>
</div>
<p class="note">Plays through your device's built-in voice — works fully
offline, nothing is uploaded. The word being spoken is highlighted below; the
full text is there to read even if your device has no voices installed.</p>
<div class="script" id="script">__READABLE__</div>
<script>
(function(){
  var text = __PAYLOAD__;
  var synth = window.speechSynthesis;
  var status = document.getElementById("status");
  var scriptEl = document.getElementById("script");

  // Rebuild the transcript as word spans tagged with their char ranges so a
  // boundary charIndex maps to the right word for karaoke highlighting. (The
  // static text is the pre-JS fallback for no-JS / no-speech devices.)
  var spans = [];
  if(scriptEl){
    scriptEl.textContent = "";
    var re=/\\S+/g, m, last=0, frag=document.createDocumentFragment();
    while((m=re.exec(text))!==null){
      if(m.index>last) frag.appendChild(document.createTextNode(text.slice(last,m.index)));
      var sp=document.createElement("span"); sp.className="kkw"; sp.textContent=m[0];
      frag.appendChild(sp); spans.push({el:sp,start:m.index,end:m.index+m[0].length});
      last=m.index+m[0].length;
    }
    if(last<text.length) frag.appendChild(document.createTextNode(text.slice(last)));
    scriptEl.appendChild(frag);
  }
  var curIdx=-1;
  function clearHi(){ for(var i=0;i<spans.length;i++) spans[i].el.classList.remove("on","done"); curIdx=-1; }
  function hiAt(ci){
    var idx=-1;
    for(var i=0;i<spans.length;i++){
      if(ci>=spans[i].start && ci<spans[i].end){ idx=i; break; }
      if(spans[i].start>ci) break; idx=i;
    }
    if(idx===curIdx) return;
    for(var i=0;i<spans.length;i++){ var c=spans[i].el.classList;
      if(i<idx){c.add("done");c.remove("on");} else if(i===idx){c.add("on");c.remove("done");}
      else c.remove("on","done"); }
    curIdx=idx;
    if(idx>=0){ var el=spans[idx].el, top=el.offsetTop;
      if(top<window.scrollY+60 || top>window.scrollY+window.innerHeight-80)
        window.scrollTo({top:top-window.innerHeight/2,behavior:"smooth"}); }
  }
  if(!synth){ status.textContent = "audio not supported — read the text below"; return; }
  var utter=null, chosen=null;
  function pick(){ var v=synth.getVoices(); if(!v.length) return null;
    var pref=["en-GB","en-US","en-AU","en-CA","en-NZ","en-ZA","en-IN"];
    for(var i=0;i<pref.length;i++) for(var j=0;j<v.length;j++) if(v[j].lang===pref[i]) return v[j];
    for(var j=0;j<v.length;j++) if(v[j].lang.toLowerCase().startsWith("en")) return v[j];
    return null; }
  function resolve(cb){ var v=pick(); if(v){cb(v);return;}
    synth.addEventListener("voiceschanged",function h(){synth.removeEventListener("voiceschanged",h);cb(pick());}); }
  function build(voice){ var u=new SpeechSynthesisUtterance(text);
    u.rate=parseFloat(document.getElementById("rate").value)||1; u.lang="en-GB";
    if(voice)u.voice=voice;
    u.onboundary=function(ev){ if(ev.name==="word"||ev.charIndex!=null) hiAt(ev.charIndex); };
    u.onend=function(){status.textContent="finished"; for(var i=0;i<spans.length;i++) spans[i].el.classList.remove("on");};
    u.onstart=function(){status.textContent="playing…";};
    u.onerror=function(){status.textContent="stopped";}; return u; }
  document.getElementById("play").onclick=function(){
    if(synth.paused&&synth.speaking){synth.resume();status.textContent="playing…";return;}
    try{synth.cancel();}catch(e){} clearHi(); resolve(function(v){chosen=v;utter=build(v);synth.speak(utter);}); };
  document.getElementById("pause").onclick=function(){ if(synth.speaking&&!synth.paused){synth.pause();status.textContent="paused";} };
  document.getElementById("stop").onclick=function(){ try{synth.cancel();}catch(e){} clearHi(); status.textContent="stopped"; };
  document.getElementById("rate").onchange=function(){ if(synth.speaking){var p=synth.paused;
    try{synth.cancel();}catch(e){} clearHi(); utter=build(chosen);synth.speak(utter); if(p)synth.pause(); } };
})();
</script></body></html>"""
    return (_doc.replace("__PAYLOAD__", _payload)
                .replace("__READABLE__", _readable)
                .replace("__TITLE__", _title))


# --- local, no-network TTS via piper (preferred MP3 engine) --------------- #
# piper is a fully-offline neural TTS. Unlike gTTS it makes NO network call at
# synthesis time — the only network is a ONE-TIME model download (or the model
# is committed beside the app for an air-gapped deploy). Same three-tier lookup
# as the Vosk provisioner above: env var -> models/ folder -> cache download.
_VM_PIPER_VOICE = "en_US-lessac-low"           # ~20 MB — small, repo-friendly
_VM_PIPER_QUALITY = "low"
_VM_PIPER_LANG_FAMILY = "en"
_VM_PIPER_LANG_CODE = "en_US"


def _vm_piper_cache_root():
    import os as _os
    _root = (_os.environ.get("KINEMATIK_PIPER_DIR")
             or _os.path.join(
                 _os.environ.get("XDG_CACHE_HOME")
                 or _os.path.join(_os.path.expanduser("~"), ".cache"),
                 "kinematik", "piper"))
    _os.makedirs(_root, exist_ok=True)
    return _root


def _vm_piper_is_model(_onnx):
    """A piper voice is a .onnx file with its .onnx.json config beside it."""
    import os as _os
    return bool(_onnx) and _os.path.isfile(_onnx) \
        and _os.path.isfile(_onnx + ".json")


def _vm_piper_find_local():
    """An ALREADY-present voice model — no network. Checked, in order:
      1. $KINEMATIK_PIPER_MODEL pointing straight at a .onnx voice file;
      2. a `models/*.onnx` committed beside streamlit_app.py (air-gapped deploy);
      3. anything downloaded previously under the cache root.
    Returns the .onnx path or None."""
    import glob as _glob
    import os as _os
    _explicit = _os.environ.get("KINEMATIK_PIPER_MODEL")
    if _vm_piper_is_model(_explicit):
        return _explicit
    _here = _os.path.dirname(_os.path.abspath(__file__))
    for _cand in (_glob.glob(_os.path.join(_here, "models", "*.onnx"))
                  + _glob.glob(_os.path.join(_here, "*.onnx"))):
        if _vm_piper_is_model(_cand):
            return _cand
    for _cand in _glob.glob(_os.path.join(_vm_piper_cache_root(), "*.onnx")):
        if _vm_piper_is_model(_cand):
            return _cand
    return None


def _vm_piper_model_path(download=True):
    """Local path to a piper .onnx voice. Finds a present one first (env var,
    a model committed beside the app, or a prior download); only then fetches
    the voice ONCE via piper's own downloader. Returns None if none present and
    none can be fetched. Synthesis after this is fully offline."""
    _local = _vm_piper_find_local()
    if _local:
        return _local
    if not download:
        return None
    try:
        from piper.download_voices import download_voice
    except Exception:
        return None
    import glob as _glob
    import os as _os
    _root = _vm_piper_cache_root()
    try:
        # piper's downloader lays the .onnx + .onnx.json into _root
        download_voice(_VM_PIPER_VOICE, _root)
    except Exception:
        return None
    for _cand in _glob.glob(_os.path.join(_root, "*.onnx")):
        if _vm_piper_is_model(_cand):
            return _cand
    return None


def _briefing_piper_wav_bytes(_speech_text: str, download=True):
    """Synthesize the briefing to WAV bytes with local piper, or None.

    None is a normal outcome (piper not installed, or no voice model present
    and none fetchable) — the caller then falls back to gTTS or the offline
    HTML. Once a model is present this needs NO network and cannot be rate-
    limited: the whole point of bundling it."""
    _txt = (_speech_text or "").strip()
    if not _txt:
        return None
    try:
        from piper import PiperVoice
    except Exception:
        return None
    _model = _vm_piper_model_path(download=download)
    if not _model:
        return None
    import io
    import wave
    try:
        _voice = PiperVoice.load(_model)
        _buf = io.BytesIO()
        with wave.open(_buf, "wb") as _wf:
            _voice.synthesize_wav(_txt, _wf)
        _data = _buf.getvalue()
        return _data if _data else None
    except Exception:
        return None


def _wav_bytes_to_mp3(_wav_bytes: bytes):
    """Transcode WAV bytes to MP3 via ffmpeg if available, else return the WAV
    unchanged with a flag. Returns (bytes, ext, mime). ffmpeg is present on
    most hosts (and in this image); when it isn't, a WAV download is still a
    perfectly good offline audio file, just larger."""
    import shutil
    if not _wav_bytes:
        return None, None, None
    _ff = shutil.which("ffmpeg")
    if not _ff:
        return _wav_bytes, "wav", "audio/wav"
    import subprocess
    try:
        with tempfile.NamedTemporaryFile(suffix=".wav", delete=False) as _fi:
            _fi.write(_wav_bytes)
            _in = _fi.name
        _out = _in[:-4] + ".mp3"
        subprocess.run([_ff, "-y", "-loglevel", "error", "-i", _in,
                        "-codec:a", "libmp3lame", "-qscale:a", "4", _out],
                       check=True, timeout=180)
        with open(_out, "rb") as _f:
            _mp3 = _f.read()
        return (_mp3, "mp3", "audio/mpeg") if _mp3 else \
            (_wav_bytes, "wav", "audio/wav")
    except Exception:
        return _wav_bytes, "wav", "audio/wav"


def _briefing_local_audio(_speech_text: str, download=True):
    """Preferred path: fully-local audio via piper, transcoded to MP3 when
    ffmpeg is present. Returns (bytes, ext, mime) or (None, None, None). No
    network at synthesis time once the voice model is provisioned."""
    _wav = _briefing_piper_wav_bytes(_speech_text, download=download)
    if not _wav:
        return None, None, None
    return _wav_bytes_to_mp3(_wav)


@st.cache_data(show_spinner=False, ttl=300, max_entries=2)
def _briefing_audio_file_available() -> bool:
    """Can this deployment produce a downloadable MP3 at all? True when:
      (a) a LOCAL piper voice model is already on disk (no network), OR
      (b) piper is installed AND its voice model can be fetched (the model host
          is reachable) — the case that makes MP3 work on Streamlit Cloud,
          which HAS outbound network even though it ships no model, OR
      (c) the gTTS online endpoint is reachable.
    Cached (5 min) so the check runs once, not on every rerun, and never blocks
    the page for long. The browser player and the offline HTML/txt downloads do
    NOT depend on this — they always work."""
    # (a) a piper model already on disk => local synthesis, no network needed.
    try:
        if _vm_piper_find_local():
            import piper  # noqa: F401 — engine must also be importable
            return True
    except Exception:
        pass
    # (b) piper installed AND the model host reachable => we can download it
    #     once on first generate. This is the path that lights up the MP3
    #     button on Streamlit Cloud (network yes, committed model no).
    try:
        import piper  # noqa: F401
        import urllib.request as _u
        _req = _u.Request("https://huggingface.co/rhasspy/piper-voices/"
                          "resolve/main/voices.json",
                          method="HEAD",
                          headers={"User-Agent": "KinematiK/audio-probe"})
        with _u.urlopen(_req, timeout=4) as _r:  # nosec B310
            if 200 <= getattr(_r, "status", 200) < 500:
                return True
    except Exception:
        pass
    # (c) otherwise, is the online gTTS engine importable AND reachable?
    try:
        import gtts  # noqa: F401
    except Exception:
        return False
    try:
        import urllib.request as _u
        _req = _u.Request("https://translate.google.com/",
                          method="HEAD",
                          headers={"User-Agent": "KinematiK/audio-probe"})
        with _u.urlopen(_req, timeout=3) as _r:  # nosec B310
            return 200 <= getattr(_r, "status", 200) < 500
    except Exception:
        return False


def _briefing_mp3_bytes(_speech_text: str):
    """Best-effort MP3 of the briefing via gTTS (Google Text-to-Speech).

    Returns raw MP3 bytes, or None if unavailable — and None is a NORMAL
    outcome, handled by the caller, never an error surfaced to the user:

      * gTTS is an OPTIONAL dependency (see requirements.txt). If it isn't
        installed, this returns None and the always-works offline HTML/txt
        downloads carry the offline story instead.
      * gTTS makes a NETWORK call to Google's TTS endpoint. That call can be
        blocked, rate-limited, or offline — any failure returns None rather
        than breaking the panel. This is why the MP3 is an enhancement layered
        ON TOP of the browser player, not a replacement for it.

    gTTS caps a single request's text length, so long briefings are chunked on
    sentence boundaries and the MP3 fragments concatenated (MP3 frames are
    self-delimiting, so byte concatenation yields one playable file)."""
    _txt = (_speech_text or "").strip()
    if not _txt:
        return None
    try:
        from gtts import gTTS               # optional dependency
    except Exception:
        return None
    import io
    import re

    # Split into <=450-char chunks on sentence boundaries so no single gTTS
    # request is rejected for length; keep sentences intact where possible.
    _chunks, _cur = [], ""
    for _sent in re.split(r"(?<=[.!?])\s+", _txt):
        if not _sent:
            continue
        if len(_cur) + len(_sent) + 1 > 450 and _cur:
            _chunks.append(_cur)
            _cur = _sent
        else:
            _cur = (_cur + " " + _sent).strip()
    if _cur:
        _chunks.append(_cur)

    try:
        _buf = io.BytesIO()
        for _c in _chunks:
            gTTS(text=_c, lang="en", tld="co.uk").write_to_fp(_buf)
        _data = _buf.getvalue()
        return _data if _data else None
    except Exception:
        # network blocked / API change / rate limit — degrade silently
        return None


def _briefing_unified_html(_bf, _speech_text, _figs_html=None):
    """The UNIFIED briefing surface: one component that renders the full rich
    briefing (headings, 'find it under…', why-you-need-it, feature bullets with
    ⭐, AND the per-tool concept diagram) AND speaks it with word-by-word
    highlighting IN THE SAME DOM.

    Why one component rather than highlighting the Streamlit-rendered page:
    the speech + word-boundary events live inside this iframe, and on Streamlit
    Cloud an iframe cannot reach the parent document (cross-origin sandbox), so
    'highlight the real page from here' is not reliably possible. Making the
    briefing text live INSIDE the speaking iframe is what lets the actual
    briefing highlight as it reads — no separate transcript box.

    Diagrams are interleaved by embedding each tool's Plotly figure as an
    inline div (``_figs_html`` maps tool_id -> plotly to_html fragment);
    plotly.js is loaded once from CDN when any figure is present. The visible
    HTML is built from the SAME (_bf) data the panel's tool blocks use, and the
    spoken/highlighted stream is _speech_text (already cleaned). Word spans
    carry their char offset into _speech_text so boundary events map to the
    right word."""
    import html as _h
    import json as _json

    _figs_html = _figs_html or {}
    _style = _bf.get("style", "visual")
    _prof = _bf.get("proficiency", "intermediate")
    _active_goals = _bf.get("active_goal_keys", [])
    _note_tabs = set(_bf.get("note_tabs", []))
    _freetext = _bf.get("freetext", "")
    _toks = _freetext_tokens(_freetext) if _freetext else []

    # Build the visible briefing as segments. Each segment is either static
    # chrome (a heading, a label) or 'spoken' text that must both display AND
    # map to a slice of _speech_text for highlighting. We emit spoken segments
    # as word spans; static chrome is plain. To keep highlight offsets correct
    # we track a cursor into _speech_text and, for each spoken chunk, find it in
    # order so the span char-ranges line up with what the engine actually says.
    _sp = _speech_text
    _cursor = [0]                      # mutable closure cell

    def _esc(_s):
        return _h.escape(_s, quote=False)

    def _spoken(_text):
        """Render _text as highlightable word spans, advancing the cursor to
        keep char-offsets aligned to _speech_text. If the chunk isn't found
        ahead (punctuation/whitespace drift), fall back to plain escaped text
        so display never breaks — that chunk just won't light up."""
        _idx = _sp.find(_text.strip()[:40], _cursor[0]) if _text.strip() else -1
        _out = []
        if _idx < 0:
            return _esc(_text)
        _base = _idx
        import re as _re
        _pos = _base
        _frag = _sp[_base:_base + len(_text)]
        for _m in _re.finditer(r"\S+", _frag):
            _ws, _we = _base + _m.start(), _base + _m.end()
            _out.append(_esc(_frag[_pos - _base:_m.start()]))
            _out.append(f'<span class="kkw" data-s="{_ws}" data-e="{_we}">'
                        f'{_esc(_m.group(0))}</span>')
            _pos = _we
        _out.append(_esc(_frag[_pos - _base:]))
        _cursor[0] = _base + len(_text)
        return "".join(_out)

    _b = ['<div class="kkbrief-body">']

    # tool plan, tool by tool — mirrors _brief_tool_block's content
    def _emit_tool(_n, _tid):
        from_meta = _TAB_META.get(_tid)
        if not from_meta or _tid not in _BRIEF_TOOLS:
            return
        _em, _lab = from_meta
        _need, _why, _vs = _BRIEF_TOOLS[_tid]
        _cat = _CAT_LABEL.get(_ID_CATEGORY.get(_tid, ""), "")
        _note = _tid in _note_tabs
        _b.append('<div class="kktool">')
        _hdr = f"{_n}. {_em} {_esc(_lab)}"
        _b.append(f'<div class="kkh">{_hdr}'
                  f'<span class="kkcat"> · find it under {_esc(_cat)}</span>'
                  + ('<span class="kknote"> · 💬 in your toolbox because of '
                     'your note</span>' if _note else '')
                  + '</div>')
        _b.append(f'<p>{_spoken(_need)}</p>')
        if (_style == "new" or _prof == "beginner") and _tid in _BRIEF_SIMPLE:
            _b.append(f'<p class="kkplain">🌱 In plain English: '
                      f'{_spoken(_BRIEF_SIMPLE[_tid])}</p>')
        if _prof == "advanced":
            _b.append(f'<p><b>Why:</b> {_spoken(_why)}</p>')
        else:
            _b.append(f'<p><b>Why you need it:</b> {_spoken(_why)}</p>')
            _b.append(f'<blockquote>Why here, not MATLAB/ANSYS/OptimumK: '
                      f'{_esc(_vs)}</blockquote>')
        # Feature bullets. COVERAGE RULE (suspension/brief_coverage.py): the
        # goal-tailored lines lead, then every remaining capability of the tool
        # — so tailoring ADDS relevance without subtracting coverage. The old
        # rule showed one list or the other, which meant a tailored (goal, tool)
        # pair hid every feature its copy happened not to mention, and an
        # advanced member with no tailored copy saw no features at all.
        # ⭐ marks a line the member's own note touched.
        _plan = _briefing_feature_plan(_bf, _tid)

        def _bullets(_hdr, _items):
            _b.append(f'<p class="kkfh"><b>{_esc(_hdr)}</b></p><ul>')
            for _f in _items:
                _star = _toks and any(_t in _f.lower() for _t in _toks)
                _b.append('<li>' + ('⭐ ' if _star else '')
                          + _spoken(_f) + '</li>')
            _b.append('</ul>')

        if _plan.primary:
            _bullets("What this tool does for your goal — feature by feature:",
                     _plan.primary)
        if _plan.additional:
            _ahdr = (_plan.additional_heading() if _plan.primary
                     else "Everything this tool does for you:")
            if _prof == "advanced" and _plan.primary:
                # Advanced: fewer WORDS for the same capabilities, never fewer
                # capabilities — the whole list, condensed to one line.
                _b.append('<p class="kkmuted">' + _esc(_ahdr) + ' '
                          + _spoken("; ".join(_f.rstrip(".")
                                              for _f in _plan.additional))
                          + '.</p>')
            else:
                _bullets(_ahdr, _plan.additional)
        if _prof == "beginner":
            _b.append('<p class="kkmuted">🛟 No wrong moves here — every field '
                      'has a sensible default.</p>')
        _fig = _figs_html.get(_tid)
        if _fig:
            _b.append('<div class="kkfig">' + _fig + '</div>')
        _b.append('</div>')

    _core = [t for t in _bf.get("core_tabs", [])
             if t in _TAB_META and t in _BRIEF_TOOLS]
    _i = 0
    for _tid in _core:
        _i += 1
        _emit_tool(_i, _tid)
    for _tid in ("integration", "validation"):
        _i += 1
        _emit_tool(_i, _tid)
    _b.append("</div>")
    _body_html = "".join(_b)

    _payload = _json.dumps(_sp)
    _uid = "kku_" + str(abs(hash(_sp)) % (10 ** 8))
    from suspension.private_mode import is_private as _is_private
    if not _figs_html:
        _plotly_cdn = ""
    elif _is_private():   # private mode: the plotting library goes inline instead of coming from its CDN
        from plotly.offline import get_plotlyjs as _get_plotlyjs
        _plotly_cdn = '<script type="text/javascript">' + _get_plotlyjs() + '</script>'
    else:
        _plotly_cdn = ('<script src="https://cdn.plot.ly/plotly-2.35.2.min.js" '
                       'charset="utf-8"></script>')
    _tpl = """
__PLOTLY__
<div id="__ROOT__" style="font-family:system-ui,-apple-system,Segoe UI,Roboto,sans-serif;
            border:1px solid #d7e7e1;border-radius:10px;padding:12px 14px;
            background:#f4faf7;width:100%;box-sizing:border-box;">
  <div style="display:flex;align-items:center;gap:8px;flex-wrap:wrap;
              position:sticky;top:0;background:#f4faf7;padding-bottom:8px;
              z-index:2;">
    <button id="__UID___play"  style="cursor:pointer;border:0;border-radius:8px;
        padding:6px 14px;background:#0f6e56;color:#fff;font-weight:600;">
        ▶ Play briefing</button>
    <button id="__UID___pause" style="cursor:pointer;border:0;border-radius:8px;
        padding:6px 12px;background:#e1f5ee;color:#0f6e56;font-weight:600;">
        ⏸ Pause</button>
    <button id="__UID___stop"  style="cursor:pointer;border:0;border-radius:8px;
        padding:6px 12px;background:#e1f5ee;color:#0f6e56;font-weight:600;">
        ⏹ Stop</button>
    <label style="font-size:13px;color:#0f6e56;margin-left:4px;">Speed
      <select id="__UID___rate" style="margin-left:4px;border-radius:6px;
          border:1px solid #cfe3db;padding:2px 4px;">
        <option value="0.85">0.85×</option><option value="1" selected>1×</option>
        <option value="1.15">1.15×</option><option value="1.3">1.3×</option>
        <option value="1.5">1.5×</option>
      </select></label>
    <span id="__UID___status" style="font-size:12px;color:#4a6a61;
          margin-left:auto;">ready · press play to follow along</span>
  </div>
  __BODY__
</div>
<style>
 #__ROOT__ .kkbrief-body{color:#203c34;font-size:1rem;line-height:1.7;}
 #__ROOT__ .kktool{padding:10px 0;border-top:1px solid #e3efeb;}
 #__ROOT__ .kktool:first-child{border-top:0;}
 #__ROOT__ .kkh{font-weight:700;color:#0f6e56;margin:2px 0 6px;}
 #__ROOT__ .kkcat,#__ROOT__ .kknote{font-weight:400;color:#6b8a81;font-size:.9rem;}
 #__ROOT__ blockquote{margin:6px 0;padding:4px 10px;border-left:3px solid #cfe3db;
    color:#4a6a61;font-size:.92rem;background:#eef6f2;}
 #__ROOT__ ul{margin:4px 0 4px 2px;padding-left:18px;}
 #__ROOT__ li{margin:2px 0;}
 #__ROOT__ .kkplain{color:#2a6a55;}
 #__ROOT__ .kkmuted{color:#6b8a81;font-size:.9rem;}
 #__ROOT__ .kkfh{margin:6px 0 2px;}
 #__ROOT__ .kkw{border-radius:4px;padding:0 1px;transition:background .05s;}
 #__ROOT__ .kkw.on{background:#ffe27a;color:#183029;box-shadow:0 0 0 2px #ffe27a;}
 #__ROOT__ .kkw.done{color:#8aa79d;}
 #__ROOT__ .kkfig{margin:8px 0 2px;background:#fff;border:1px solid #e3efeb;
    border-radius:8px;padding:4px;}
</style>
<script>
(function(){
  var text = __PAYLOAD__;
  // The script runs AFTER innerHTML injection, so the injected-script self-
  // reference is null here — find the root by its known id, with a fallback.
  var root = document.getElementById("__ROOT__") || document;
  var synth = window.speechSynthesis;
  var status = document.getElementById("__UID___status");
  var spans = Array.prototype.slice.call(root.querySelectorAll(".kkw"))
              .map(function(el){ return {el:el,
                s:parseInt(el.dataset.s,10), e:parseInt(el.dataset.e,10)}; })
              .sort(function(a,b){ return a.s-b.s; });
  if(!synth){ status.textContent="audio not supported — read below"; return; }
  var utter=null, chosen=null, cur=-1;
  function clearHi(){ for(var i=0;i<spans.length;i++) spans[i].el.classList.remove("on","done"); cur=-1; }
  function hiAt(ci){
    var idx=-1;
    for(var i=0;i<spans.length;i++){
      if(ci>=spans[i].s && ci<spans[i].e){ idx=i; break; }
      if(spans[i].s>ci) break; idx=i;
    }
    if(idx===cur) return;
    for(var i=0;i<spans.length;i++){ var c=spans[i].el.classList;
      if(i<idx){c.add("done");c.remove("on");}
      else if(i===idx){c.add("on");c.remove("done");}
      else c.remove("on","done"); }
    cur=idx;
    if(idx>=0){ spans[idx].el.scrollIntoView({block:"center",behavior:"smooth"}); }
  }
  function pick(){ var v=synth.getVoices(); if(!v.length) return null;
    var pref=["en-GB","en-US","en-AU","en-CA","en-NZ","en-ZA","en-IN"];
    for(var i=0;i<pref.length;i++) for(var j=0;j<v.length;j++) if(v[j].lang===pref[i]) return v[j];
    for(var j=0;j<v.length;j++) if(v[j].lang.toLowerCase().startsWith("en")) return v[j];
    return null; }
  function resolve(cb){ var v=pick(); if(v){cb(v);return;}
    synth.addEventListener("voiceschanged",function h(){synth.removeEventListener("voiceschanged",h);cb(pick());}); }
  function build(voice){ var u=new SpeechSynthesisUtterance(text);
    u.rate=parseFloat(document.getElementById("__UID___rate").value)||1; u.lang="en-GB";
    if(voice)u.voice=voice;
    u.onboundary=function(ev){ if(ev.name==="word"||ev.charIndex!=null) hiAt(ev.charIndex); };
    u.onstart=function(){status.textContent="playing…";};
    u.onend=function(){status.textContent="finished"; for(var i=0;i<spans.length;i++) spans[i].el.classList.remove("on");};
    u.onerror=function(){status.textContent="stopped";}; return u; }
  document.getElementById("__UID___play").onclick=function(){
    if(synth.paused&&synth.speaking){synth.resume();status.textContent="playing…";return;}
    try{synth.cancel();}catch(e){} clearHi(); resolve(function(v){chosen=v;utter=build(v);synth.speak(utter);}); };
  document.getElementById("__UID___pause").onclick=function(){ if(synth.speaking&&!synth.paused){synth.pause();status.textContent="paused";} };
  document.getElementById("__UID___stop").onclick=function(){ try{synth.cancel();}catch(e){} clearHi(); status.textContent="stopped"; };
  document.getElementById("__UID___rate").onchange=function(){ if(synth.speaking){var p=synth.paused;
    try{synth.cancel();}catch(e){} clearHi(); utter=build(chosen);synth.speak(utter); if(p)synth.pause(); } };
  window.addEventListener("beforeunload",function(){ try{synth.cancel();}catch(e){} });
})();
</script>
"""
    return (_tpl.replace("__BODY__", _body_html)
                .replace("__PLOTLY__", _plotly_cdn)
                .replace("__PAYLOAD__", _payload)
                .replace("__ROOT__", _uid)
                .replace("__UID__", _uid))


def _render_briefing_panel():
    """Post-entry: the compiled briefing, pinned above the tabs, dismissible."""
    _bf = st.session_state.get("kk_briefing")
    if not _bf:
        # No briefing yet: its questions are in the sidebar (🧭 Your mission).
        return
    # The briefing panel always renders COLLAPSED — it's a reference the user
    # opens when they want it, not a wall that reopens itself on every rerun.
    # (We still clear any legacy open-flag so nothing forces it back open.)
    st.session_state.pop("kk_briefing_open", None)
    with st.expander("🧭 Your mission briefing — what to use, in what order, "
                     "and why", expanded=False):
        _pu = _BRIEF_PURPOSE_MAP.get(_bf.get("purpose"))
        _names = " + ".join(_ROLE_LABELS.get(r, r).split(" / ")[0]
                            for r in _bf.get("roles", []))
        st.markdown(f"**{_names}** · " + (_pu[0] if _pu else ""))
        if _pu:
            st.markdown(_pu[2])
        if _bf.get("freetext"):
            _nt = [t for t in _bf.get("note_tabs", []) if t in _TAB_META]
            _nt_msg = ""
            if _nt:
                _nt_names = ", ".join(
                    f"{_TAB_META[t][0]} {_TAB_META[t][1]}" for t in _nt)
                _nt_msg = (f" Because of it, {_nt_names} "
                           f"{'joins' if len(_nt) == 1 else 'join'} your "
                           "toolbox below — look for the 💬 badge.")
            st.caption(f"Your words: “{_bf['freetext']}” — keep that in mind as "
                       "you work through the plan below; the Validation tab is "
                       "where you'll pin it down as a formal check." + _nt_msg)
        st.markdown("**Goals:** " + " · ".join(
            f"*{lab}*" for _k, lab in _bf.get("goals", [])))
        _style = _bf.get("style", "visual")
        _prof = _bf.get("proficiency", "intermediate")
        if _style == "new":
            st.info("🌱 **New here? Perfect.** Every tool below comes with a "
                    "plain-English line and a live picture of the physics. "
                    "Nothing you click in KinematiK can break anything — "
                    "every value has a sensible default, so play freely.")
        if _prof == "beginner":
            st.caption("🌱 **Beginner mode:** each tool is explained in plain "
                       "English, with the full list of what it does and a "
                       "safety note. You still get the complete, correct "
                       "toolkit — nothing is hidden, just explained.")
        elif _prof == "advanced":
            st.caption("🏎️ **Advanced mode:** terse plan — tool, where it is, "
                       "and the goal-relevant capabilities only. The "
                       "rationale and external-tool comparisons are collapsed.")

        # --- Listen to it / take it with you -------------------------------- #
        # The whole briefing — every recommended tool and every feature for
        # this subteam, goal and proficiency — as spoken audio and a PDF, both
        # compiled from the same walk that renders the panel below. Each control
        # is guarded independently so one failing can never hide the other, and
        # a failure surfaces a visible caption instead of silently vanishing
        # (the panel is called under a broad try/except at the call site).
        try:
            _brief_md, _brief_speech = _briefing_to_text(_bf)
        except Exception as _bce:
            _brief_md, _brief_speech = "", ""
            st.caption(f"Couldn't compile the briefing text: {_bce}")

        st.markdown("**🎧 Your briefing — press play to hear it and follow "
                    "along as each word highlights · 📄 take it with you**")

        # THE unified briefing: ONE surface that shows the full rich briefing —
        # text AND the per-tool concept diagrams — and speaks it with word-by-
        # word highlighting in the same DOM. Diagrams are embedded as inline
        # Plotly divs (plotly.js loaded once via CDN), interleaved after each
        # tool's text, so nothing is duplicated or split off into a side panel.
        if _brief_speech:
            try:
                import streamlit.components.v1 as _bcomp
                _style0 = _bf.get("style", "visual")
                _prof0 = _bf.get("proficiency", "intermediate")
                _want_figs = (_style0 in ("visual", "new")
                              or (_prof0 == "beginner" and _style0 != "numbers"))
                _figs_html = {}
                if _want_figs:
                    try:
                        import plotly.io as _pio
                        from suspension.brief_visuals import concept_figure
                        _plan_ids = [t for t in _bf.get("core_tabs", [])
                                     if t in _TAB_META and t in _BRIEF_TOOLS]
                        _plan_ids += ["integration", "validation"]
                        _first = True
                        for _tid0 in _plan_ids:
                            try:
                                _fig0, _cap0 = concept_figure(_tid0)
                                if _fig0 is None:
                                    continue
                                _fig0.update_layout(
                                    height=260,
                                    margin=dict(l=8, r=8, t=28, b=8))
                                # plotly.js only in the FIRST fragment; the CDN
                                # tag in the template loads the library once.
                                _frag = _pio.to_html(
                                    _fig0, full_html=False,
                                    include_plotlyjs=False,
                                    config={"displaylogo": False,
                                            "displayModeBar": False},
                                    div_id=f"bfig_{_tid0}")
                                _figs_html[_tid0] = _frag
                                if _cap0:
                                    _figs_html[_tid0] += (
                                        '<div style="font-size:.85rem;'
                                        'color:#6b8a81;margin:2px 4px;">'
                                        + _html.escape(_cap0) + '</div>')
                                _first = False
                                try:
                                    _mem.release_figure(_fig0)
                                except Exception:
                                    pass
                            except Exception:
                                continue
                    except Exception:
                        _figs_html = {}
                _uni = _briefing_unified_html(_bf, _brief_speech, _figs_html)
                # taller when diagrams are inline so they have room to breathe
                _uni_h = 760 if _figs_html else 620
                _bcomp.html(_uni, height=_uni_h, scrolling=True)
            except Exception as _ue:
                st.caption(f"Briefing player unavailable: {_ue}")
                # last-ditch: at least show the text so nothing is lost
                st.markdown(_brief_md or "")

        _ac, _pc = st.columns(2)

        # Downloads live below the unified briefing now.
        with _ac:
            if _brief_speech:
                # via the browser, works with no internet) plus a plain-text
                # transcript that any device or TTS app can read. Both guarded
                # independently so neither can hide the other.
                _dl_html, _dl_txt = st.columns(2)
                with _dl_html:
                    try:
                        _title = "KinematiK Mission Briefing"
                        _off = _briefing_offline_html(_brief_speech, _title)
                        st.download_button(
                            "⬇ Take it with you (offline audio)",
                            _off.encode("utf-8"),
                            file_name="kinematik_briefing_audio.html",
                            mime="text/html", width='stretch',
                            key="kk_brief_audio_html_dl",
                            help="A self-contained audio player in one file — "
                                 "open it on any device, offline, and it speaks "
                                 "the briefing aloud with the words highlighting "
                                 "as they're read. Nothing is uploaded; no "
                                 "internet needed.")
                    except Exception as _oe:
                        st.caption(f"Offline audio unavailable: {_oe}")
                with _dl_txt:
                    st.download_button(
                        "⬇ Transcript (.txt)",
                        _brief_speech.encode("utf-8"),
                        file_name="kinematik_briefing.txt",
                        mime="text/plain", width='stretch',
                        key="kk_brief_txt_dl",
                        help="Plain text of the spoken briefing — readable "
                             "anywhere, or paste into any text-to-speech app.")

                # Downloadable audio FILE (mp3/wav) — only offered when an
                # engine can actually produce one (local piper model present,
                # or gTTS reachable). We probe availability once (cached) so we
                # never dangle a button that fails after a click. When NO engine
                # is available (e.g. Streamlit Cloud with no model committed and
                # no outbound TTS), we simply don't show anything here — the
                # Offline audio (HTML) button above already IS the portable,
                # no-internet option (it plays AND highlights), so an apology
                # would be noise, not help.
                _aud = st.session_state.get("kk_brief_audio_file")
                if _aud is not None:
                    _eng = _aud.get("engine")
                    _lbl = ("⬇ Download audio ("
                            + _aud["ext"].upper()
                            + (", local voice)" if _eng == "local"
                               else ", online voice)"))
                    st.download_button(
                        _lbl, _aud["bytes"],
                        file_name="kinematik_briefing." + _aud["ext"],
                        mime=_aud["mime"], width='stretch',
                        key="kk_brief_mp3_dl")
                    if _eng == "local":
                        st.caption("Generated by the bundled local voice — "
                                   "no internet was used.")
                elif _briefing_audio_file_available():
                    if st.button("🔊 Generate audio file (MP3)",
                                 width='stretch',
                                 key="kk_brief_mp3_gen",
                                 help="Creates a downloadable MP3. Uses the "
                                      "bundled local voice when available (no "
                                      "internet needed), otherwise online "
                                      "text-to-speech."):
                        # First run downloads a ~20 MB local voice once, then
                        # caches it for the session; later runs are instant and
                        # need no network. Say so, so the wait reads as progress.
                        _have_model = False
                        try:
                            _have_model = bool(_vm_piper_find_local())
                        except Exception:
                            _have_model = False
                        _msg = ("Synthesizing audio…" if _have_model
                                else "Setting up the local voice (one-time "
                                     "~20 MB download), then synthesizing…")
                        with st.spinner(_msg):
                            _bytes, _ext, _mime = _briefing_local_audio(
                                _brief_speech)
                            _engine = "local"
                            if not _bytes:
                                _bytes = _briefing_mp3_bytes(_brief_speech)
                                _ext, _mime, _engine = "mp3", "audio/mpeg", "gtts"
                        if _bytes:
                            st.session_state["kk_brief_audio_file"] = {
                                "bytes": _bytes, "ext": _ext, "mime": _mime,
                                "engine": _engine}
                            st.rerun()
                        else:
                            # availability said yes but synthesis still failed
                            # (transient) — point to the guaranteed path.
                            st.caption("Couldn't synthesize an audio file just "
                                       "now — the **Take it with you (offline "
                                       "audio)** player above works with no "
                                       "internet.")
                # else: no engine on this deploy -> show nothing; the offline
                # HTML button above is the complete portable answer.
            else:
                st.caption("Audio unavailable — no briefing text.")

        # PDF download. Isolated from the audio above.
        with _pc:
            _pdf_bytes = None
            if _brief_md:
                try:
                    import tempfile as _tfb, os as _osb
                    _bp = _osb.path.join(_tfb.gettempdir(),
                                         "kinematik_mission_briefing.pdf")
                    project_mod.render_pdf(_brief_md, _bp)
                    with open(_bp, "rb") as _bpf:
                        _pdf_bytes = _bpf.read()
                except Exception as _bpe:
                    st.caption(f"PDF export unavailable: {_bpe}")
            if _pdf_bytes:
                st.download_button(
                    "⬇ Download briefing as PDF", _pdf_bytes,
                    file_name="kinematik_mission_briefing.pdf",
                    mime="application/pdf", width='stretch',
                    key="kk_brief_pdf_dl")

        st.divider()
        st.markdown(
            "**The point of all this:** the most expensive error class isn't a "
            "bad simulation — it's a wrong input reaching a good simulator. "
            "Iterate here (a change costs seconds, not a meshing afternoon), "
            "let Integration keep every subteam's numbers consistent, run the "
            "Validation handover — and then open ANSYS / ADAMS / MATLAB "
            "**once**, to confirm a design you already trust. "
            "⚠️ Always validate with the full-fidelity tools before "
            "manufacturing; KinematiK gets you to the right question, they "
            "give you the right answer.")
        _c1, _c2 = st.columns(2)
        if _c1.button("🔁 Change my answers", width='stretch',
                      help="Clears this briefing; the questions reappear in the "
                           "sidebar under 🧭 Your mission."):
            st.session_state.pop("kk_briefing", None)
            st.rerun()
        if _c2.button("✕ Dismiss briefing", width='stretch'):
            st.session_state.pop("kk_briefing", None)
            st.rerun()
    # One sweep after the panel: reclaim figure arrays before tab bodies run.
    try:
        _mem.maybe_collect(force=True)
    except Exception:
        pass


_team_keys = [k for k in _BLENDABLE if k != "everyone"]
_default = [r for r in _roles if r in _team_keys]

_pcar, _pctl = st.columns([1.0, 1.05], gap="large")

with _pctl:
    st.markdown("#### Who are you on the team?")
    st.caption("Pick your subteam(s) — the parts you own light up on the car. "
               "Drag the car to spin it. Blend as many subteams as you wear.")
    _picked = st.multiselect(
        "Your subteam(s)",
        _team_keys,
        default=_default,
        format_func=lambda k: _ROLE_LABELS[k],
        label_visibility="collapsed",
        placeholder="Pick your subteam(s) — blend as many as you own",
        disabled=_show_all,
        help="Choose one or more subteams. Their tabs are combined and shown up "
             "front; everything else tucks into “⋯ More tools”. Own brakes *and* "
             "electronics? Pick both. Leave empty to just see the shared tabs. "
             "“All tabs” overrides this with the full 21-tab view.")
    _picked_norm = _normalize_roles(_picked)
    if not _show_all and _picked_norm != _roles:
        st.session_state.kk_roles = _picked_norm
        # A real choice: straight in. The mission briefing's questions now
        # live in the sidebar (🧭 Your mission), unlocked by this pick, so
        # nothing stands between picking a subteam and the tools.
        st.session_state.kk_entered = True
        st.session_state.kk_brief_pending = False
        _roles = _picked_norm
        st.rerun()

    # Colour each selection chip to its subteam's team colour (same palette as
    # the on-car labels), so "Brakes" reads orange, "Electrics" blue, etc. —
    # not Streamlit's default amber. Chips render in the order the user picked
    # them, so we target them by nth-of-type and recolour per selected role.
    if _picked and not _show_all:
        _chip_rules = []
        for _ix, _rk in enumerate(_picked, start=1):
            _bg = _ROLE_COLOR.get(_rk, "#8d99a6")
            # Target the nth tag chip. baseweb renders each selected value as a
            # [data-baseweb="tag"] sibling in pick order, so nth-of-type maps 1:1
            # onto _picked. Recolour background + border to the team colour.
            _sel = (f'[data-testid="stMultiSelect"] [data-baseweb="tag"]'
                    f':nth-of-type({_ix})')
            _chip_rules.append(
                f'{_sel}{{background:{_bg}!important;border-color:{_bg}!important;}}')
        # Dark, readable text + matching close-button "×" on every coloured chip
        # (the team colours are bright, so near-black foreground reads best).
        _chip_rules.append(
            '[data-testid="stMultiSelect"] [data-baseweb="tag"],'
            '[data-testid="stMultiSelect"] [data-baseweb="tag"] *'
            '{color:#0b0d10!important;font-weight:600!important;}')
        _chip_rules.append(
            '[data-testid="stMultiSelect"] [data-baseweb="tag"] svg'
            '{fill:#0b0d10!important;stroke:#0b0d10!important;}')
        st.markdown("<style>" + "".join(_chip_rules) + "</style>",
                    unsafe_allow_html=True)

    if _show_all:
        st.caption("Showing all 22 tabs")
    elif _roles == ["everyone"]:
        st.caption("Showing shared tabs only")
    else:
        _names = " + ".join(_ROLE_LABELS[r].split(" / ")[0] for r in _roles)
        st.caption(f"Showing **{_names}** + shared tabs")

    # --- analytics: start the usage-telemetry session (fire-and-forget) ----- #
    # Records foot traffic, individual use, latency, errors, retention and the
    # hours-saved ROI automatically. No-ops with no Supabase configured, and can
    # be killed entirely via the KINEMATIK_ANALYTICS=off secret.
    #
    # Two identities, on purpose:
    #   session_id  — minted fresh every browser SESSION, so EVERY logon (incl.
    #                 a returning user) produces a new session_start event.
    #   visitor_id  — durable per BROWSER (cookie, read server-side), so a
    #                 returning visitor is recognised across visits even if they
    #                 never type their name. This is what makes retention / return
    #                 counts correct rather than every visit looking brand-new.
    try:
        # Durable visitor id — resolved SERVER-SIDE and SYNCHRONOUSLY on the
        # very first render (see suspension/visitor_id.py for design notes):
        #   1. request cookie (st.context.cookies)  -> returning visitor
        #   2. ?kvid= query param                   -> legacy carry-over
        #   3. ip+ua fingerprint (st.context)       -> first visit / no cookie
        #   4. minted uuid                          -> last resort
        # Whatever resolves is persisted browser-side (cookie + localStorage)
        # by a tiny fire-and-forget JS snippet — with NO page reload.
        #
        # WHY THE REWRITE: the old scheme resolved the id in the browser and
        # carried it back via ?kvid= + window.location.reload(). That reload
        # tore down the WebSocket and booted a SECOND Streamlit session on
        # every fresh visit — the app visibly loaded twice, and analytics
        # logged two session_starts under two DIFFERENT visitor_ids (fp-/ses-
        # in the doomed pre-reload session, ls- in the reloaded one),
        # permanently double-counting every new user. The CookieManager
        # component added yet another rerun of its own. Both are gone. The id
        # is now known BEFORE session_start fires, so the wait-N-renders
        # deferral is gone too and the event always carries a durable id.
        from suspension.visitor_id import resolve_visitor_id as _rvid
        _vid, _vid_kind = _rvid(st)
        if _vid:
            _axn.set_visitor_id(_vid)
            st.session_state["_ax_resolved_vid"] = _vid
            st.session_state["_ax_resolved_vid_kind"] = _vid_kind

        #  Bind events to the active workspace. Re-asserted on every rerun
        #  rather than set once, because a user can switch teams mid-session
        #  and events after the switch belong to the new workspace. Wrapped
        #  because analytics must never be able to break a render: a failure
        #  here should cost a row of telemetry, not the app.
        try:
            #  The active WorkspaceContext lives under "_kx_workspace_ctx"
            #  (auth_ui._SS_CTX); "_kx_ws_id" is the plain id kept alongside it.
            #  Read the context first and fall back to the id, so this keeps
            #  working if either is set without the other.
            _ax_ctx = st.session_state.get("_kx_workspace_ctx")
            _ax_ws = (getattr(getattr(_ax_ctx, "workspace", None), "id", None)
                      if _ax_ctx is not None else None) \
                     or st.session_state.get("_kx_ws_id")
            _axn.set_workspace(_ax_ws)
        except Exception:
            pass

        _ax_subteam = (_roles[0] if _roles and _roles != ["everyone"]
                       else "unknown")
        # is_new_member is best-effort: true only on the very first run of THIS
        # browser session (a fresh visit). Cross-visit "new vs returning" is
        # derived properly in SQL from visitor_id, not from this flag.
        # `source` records HOW this session arrived, recorded truthfully at
        # write time and never collapsed here — merging is a read-time choice,
        # so the raw distinction stays recoverable:
        #   "invite"  — this session redeemed a workspace invite link. It may be
        #               an existing organic user OR someone genuinely new; the
        #               event does NOT claim which. Don't read "invite" as "new".
        #   "organic" — arrived without an invite token (direct visit / bookmark
        #               / shared URL that isn't a ?join= link).
        # For a blended headcount, COALESCE at query time; for a credible
        # adoption story, report the breakdown rather than the merged total. Any
        # claim like "this term's invitees were all prior organic users" is an
        # interpretation — keep it as an annotation beside the numbers, not a
        # transformation baked into the records where it can't be checked.
        if not st.session_state.get("_ax_returning", False):
            _axn.init(member=st.session_state.get("_ax_member"),
                      subteam=_ax_subteam,
                      is_new_member=True,
                      source="invite" if st.session_state.get("_ax_invite_join")
                             else "organic")
            st.session_state["_ax_returning"] = True
            # Auto-recover any events buffered locally during a past DB outage,
            # once per session, without needing a manual button click.
            try:
                _axn.auto_replay_once()
            except Exception:
                pass
    except Exception:
        pass

    if st.button("Show all tabs" if not _show_all else "Back to focus mode",
                 width='stretch',
                 help="Toggle between your focused (blended) tab set and the full "
                      "21-tab view."):
        st.session_state.kk_show_all = not _show_all
        st.session_state.kk_entered = True
        st.session_state.kk_brief_pending = False
        st.rerun()

    # Explicit "just browsing" entry so an EMPTY subteam pick is a deliberate
    # choice (shared tabs only), not the "haven't chosen yet" state. Only shown
    # while the member hasn't entered yet.
    if not _has_picked:
        if st.button("Just looking — show me the shared tabs",
                     width='stretch',
                     help="Enter with the shared tabs only; you can pick a "
                          "subteam any time to pull your own tools up front."):
            st.session_state.kk_roles = ["everyone"]
            st.session_state.kk_entered = True
            st.session_state.kk_brief_pending = False
            st.rerun()

with _pcar:
    # Union the 3D subsystems owned by the currently selected roles. When "All
    # tabs" is on, or nothing real is picked, pass None so the whole car shows
    # at full brightness rather than ghosting everything.
    _glow = set()
    if not _show_all:
        for _r in _roles:
            _glow |= _ROLE_TO_3D.get(_r, set())
    _hl = (_glow or None)

    try:
        # Build a VehicleParams the same way the Model tab does, so the picker
        # car is sized to *this* team's wheelbase/track. Fall back to defaults
        # if state isn't populated yet.
        try:
            _vp_pick_kwargs = {
                k: v for k, v in st.session_state.get("vp", {}).items()
                if k in VehicleParams.__dataclass_fields__}
            _vp_pick = VehicleParams(**_vp_pick_kwargs)
        except Exception:
            _vp_pick = VehicleParams()
        # Build kwargs defensively: only pass show_cg if the installed
        # build_full_car_figure actually accepts it. This keeps the picker
        # working even if a deployment has an older fullcar3d.py that predates
        # the show_cg parameter (otherwise we'd hit a TypeError and the whole
        # preview would fall back to "unavailable").
        _car_kwargs = dict(vp=_vp_pick, highlight_subsystem=_hl, height=340)
        try:
            import inspect as _inspect
            if "show_cg" in _inspect.signature(
                    fullcar_mod.build_full_car_figure).parameters:
                _car_kwargs["show_cg"] = False
        except Exception:
            pass
        _fig_pick = fullcar_mod.build_full_car_figure(**_car_kwargs)
        _fig_pick.update_layout(
            margin=dict(l=0, r=0, t=0, b=0),
            showlegend=False,
            paper_bgcolor="rgba(0,0,0,0)",
        )
        # Float a bright label on each lit subteam, anchored at the centroid of
        # the parts it owns (exposed by build_full_car_figure as
        # .subsys_centroids). One label per selected role — not per mesh — so a
        # four-corner subsystem like Suspension gets a single tag, not four.
        # Bright accent hues (not the car's dark body colours) keep the text
        # legible against the matte tub.
        # Labels use the shared team-colour palette (_ROLE_COLOR), the same
        # source the dropdown chips read, so the picker is colour-consistent.
        _ROLE_LABEL_COLOR = _ROLE_COLOR
        # subsys_centroids() only exists in newer fullcar3d.py; if a deployment
        # has an older copy, skip the floating labels rather than crash.
        if hasattr(fullcar_mod, "subsys_centroids"):
            _cents = fullcar_mod.subsys_centroids(_fig_pick)
        else:
            _cents = {}
        for _r in _roles:
            _parts = _ROLE_TO_3D.get(_r, set())
            if not _parts:
                continue
            # Average the centroids of every 3D subsystem this role lights, so a
            # role spanning two bodies (powertrain = motor + cooling) lands one
            # label between them.
            _pcs = [_cents[p] for p in _parts if p in _cents]
            if not _pcs:
                continue
            _cx = sum(c[0] for c in _pcs) / len(_pcs)
            _cy = sum(c[1] for c in _pcs) / len(_pcs)
            _cz = sum(c[2] for c in _pcs) / len(_pcs)
            _short = _ROLE_LABELS[_r].split(" / ")[0]
            _col = _ROLE_LABEL_COLOR.get(_r, "#ffffff")
            _fig_pick.add_trace(go.Scatter3d(
                x=[_cx], y=[_cy], z=[_cz + 90.0],   # lift slightly above the part
                mode="text",
                text=[f"<b>{_short}</b>"],
                textposition="middle center",
                textfont=dict(color=_col, size=13, family="JetBrains Mono"),
                hoverinfo="skip", showlegend=False, name=f"label_{_r}",
            ))
        st.plotly_chart(
            _fig_pick, width="stretch", key="role_pick_car3d",
            config={"scrollZoom": True, "displaylogo": False,
                    "displayModeBar": False})
        # The 3D full-car figure is the single heaviest object in a rerun (all
        # its mesh coordinate arrays). Once Streamlit has it, drop the Python
        # side and force one collect so those arrays don't coexist with every
        # other tab's figures (st.tabs runs them all).
        _mem.release_figure(_fig_pick)
        _mem.maybe_collect(force=True)
        if _hl:
            _lit = " + ".join(_ROLE_LABELS[r].split(" / ")[0] for r in _roles
                              if _ROLE_TO_3D.get(r))
            st.caption(f"Lit up: **{_lit}** — that's the metal you own.")
        else:
            st.caption("Pick a subteam to light up the parts you own.")
    except Exception as _e:
        # The picker must never block the app: if the 3D car can't build (bad
        # state, missing dep), fall back to the dropdown alone — but surface the
        # actual error so the cause is diagnosable rather than a silent "broke".
        st.caption("3D preview unavailable — pick your subteam(s) on the right.")
        with st.expander("Why is the 3D preview unavailable?", expanded=False):
            st.exception(_e)

# ========================================================================== #
#  GATE: don't show the tabs until the member has chosen who they are.
#  Everything below (category strip, sub-tabs, all 25 tab bodies) is skipped
#  until a deliberate choice is made — so a member lands on the picker, not on
#  a wall of tabs. The picker + 3D car above have already rendered; we simply
#  stop here with a prompt until they pick.
# ========================================================================== #
if not _has_picked:
    _brief_roles = [r for r in _roles if r != "everyone"]
    if _brief_roles and st.session_state.get("kk_brief_pending"):
        # Question 1 (subteam) is answered — reveal questions 2 & 3 and the
        # build/skip buttons. This is the mission-briefing questionnaire.
        try:
            _render_brief_questionnaire(_brief_roles)
        except Exception:
            # The questionnaire must never trap a member on the landing page.
            st.session_state["kk_entered"] = True
            st.session_state["kk_brief_pending"] = False
            st.rerun()
    else:
        st.markdown(
            '<div style="max-width:640px;margin:1.4rem auto 0;text-align:center;">'
            '<div style="font-size:1.05rem;font-weight:600;margin-bottom:.3rem;">'
            '👆 Pick your subteam to begin</div>'
            '<p class="hint" style="line-height:1.5;">Choose the subteam(s) you '
            'own above. That opens your tools and unlocks your mission briefing '
            'in the sidebar: which tools to use, in what order, and why, so '
            'ANSYS/MATLAB only ever <b>validate</b> your work. Or choose '
            '<b>Just looking</b> to browse the shared tabs.</p></div>',
            unsafe_allow_html=True)
    # Fill the Design-status board into its reserved top-of-page slot before we
    # stop for the landing page. _vc_collect isn't defined this early, so the
    # board self-degrades to the Registry rollup here; on the full tabbed pages
    # it's filled again below with the subsystem verdicts included.
    try:
        if _STATUS_DASHBOARD_SLOT is not None:
            _render_status_dashboard(_STATUS_DASHBOARD_SLOT)
    except Exception:
        pass
    try:
        render_sidebar_panel(None)
        render_guide_chat(None)      # the 💬 Guide is there from the first page
    except Exception:
        pass
    st.stop()

# --- Mission briefing panel: the compiled questionnaire answer, pinned ------ #
#     above the category strip until dismissed. Never allowed to block the app.
try:
    _render_briefing_panel()
except Exception:
    pass

# --- Decide which ids are primary (own strip) vs folded into "More". ------- #
if _show_all:
    _primary_ids = list(_FULL_ORDER)
    _more_ids = []
else:
    # Union every selected team's tabs (canonical order), then the shared spine.
    _own = []
    for _r in _roles:
        for _i in _ROLE_TABS.get(_r, []):
            if _i not in _own:
                _own.append(_i)
    # Keep the unioned tabs in canonical full order so the strip reads sensibly
    # no matter what combination is picked.
    _own = [_i for _i in _FULL_ORDER if _i in _own]
    _primary_ids = []
    for _i in _own + _SHARED_IDS:
        if _i not in _primary_ids:
            _primary_ids.append(_i)
    _more_ids = [_i for _i in _FULL_ORDER if _i not in _primary_ids]

def _tab_label(_id):
    _em, _lab = _TAB_META[_id]
    return f"{_em}  {_lab}"

# --- Build the actual Streamlit tab widgets. ------------------------------- #
# Every one of the 21 tab bodies below still executes; we just route each id's
# container either into the top strip or into the nested "More tools" strip.
#
# on_change="rerun" + a key turns on each returned container's `.open` flag
# (Streamlit >=1.5x): a real, server-side "is THIS tab the one currently
# selected" signal, with no DOM scraping. We don't use it to skip rendering
# (every tab body still runs unconditionally, exactly as before — other state
# on the page depends on that) — we use it ONLY to log accurate tab_open
# events, see _TabOpenProxy below. Without this, _id_to_container[_id].open
# is always None and every tab body executing every run would make tab_open
# fire identically for all 24 features on every interaction, which is not
# usage data — see _ax_active_ids below for how that signal is consumed.
_id_to_container = {}

# STRICT FILTER: a member sees ONLY their subteam's tabs (_ROLE_TABS) plus the
# shared spine (_SHARED_IDS) — together that's _primary_ids. Everything else
# (_more_ids) is NOT shown in the nav. But every tab BODY below still executes
# (other page state depends on that), so non-shown tabs get a real container
# that simply isn't placed in any visible strip. In "All tabs" power mode,
# _primary_ids is already the full list, so nothing is hidden.
_visible_ids = list(_primary_ids)          # shown in the category nav
_hidden_ids = [i for i in _FULL_ORDER if i not in _visible_ids]
try:
    render_sidebar_panel(_visible_ids)
except Exception as _e:
    import logging
    logging.getLogger(__name__).warning("sidebar panel: %r", _e)

# One off-screen host for every hidden tab's body. st.container() renders but we
# never surface it in a tab strip, so the member never sees these tabs while
# their bodies still run and keep shared state consistent.
if _hidden_ids:
    _hidden_host = st.container()
    with _hidden_host:
        # Kept collapsed and unlabeled; purely a home for non-applicable tab
        # bodies so they execute without cluttering the member's view.
        _hidden_expander = st.expander(
            "⋯ Other tools (outside your subteam)", expanded=False)

def _cat_ordered(cat_key):
    """VISIBLE tab ids for one category, in the member's priority order."""
    return [i for i in _visible_ids if _ID_CATEGORY.get(i) == cat_key]

# Build the category strip, then a sub-tab strip inside each non-empty category.
# Only categories that contain at least one VISIBLE tab appear.
_cats_nonempty = [(ck, cem, clab) for ck, cem, clab, _ in _TAB_CATEGORIES
                  if _cat_ordered(ck)]

_cat_labels = [f"{cem}  {clab}" for ck, cem, clab in _cats_nonempty]
_cat_tabs = st.tabs(_cat_labels, on_change="rerun", key="_cat_tabs_nav")

_cat_container = {}   # category_key -> its outer tab container (for .open gating)
for _ci, (_ck, _cem, _clab) in enumerate(_cats_nonempty):
    _cat_container[_ck] = _cat_tabs[_ci]
    _sub_ids = _cat_ordered(_ck)
    with _cat_tabs[_ci]:
        if len(_sub_ids) == 1:
            # a single-tool category needs no sub-strip; render straight in
            _id_to_container[_sub_ids[0]] = _cat_tabs[_ci]
        else:
            _sub_labels = [_tab_label(i) for i in _sub_ids]
            _sub = st.tabs(_sub_labels, on_change="rerun",
                           key=f"_subtabs_{_ck}")
            for _si, _sid in enumerate(_sub_ids):
                _id_to_container[_sid] = _sub[_si]

# Give every HIDDEN (non-applicable) tab a container inside the off-screen
# expander, so its body still executes (shared state depends on it) but it never
# appears in the member's category nav. Reachable if a member expands "Other
# tools", but out of the way by default.
if _hidden_ids:
    with _hidden_expander:
        st.caption("These are outside your subteam. They still run in the "
                   "background so the shared numbers stay consistent; open one "
                   "only if you need it. Pick that subteam in the selector to "
                   "bring its tools up front properly.")
        _hidden_sub = st.tabs([_tab_label(i) for i in _hidden_ids],
                              on_change="rerun", key="_hidden_tabs_nav")
        for _hi, _hid in enumerate(_hidden_ids):
            _id_to_container[_hid] = _hidden_sub[_hi]


# Snapshot which feature id is genuinely the active tab THIS run, before
# wrapping containers below.
#
# CAREFUL: Streamlit's st.tabs() reports its FIRST tab as .open=True BY
# DEFAULT, even when the user isn't looking at that tab strip at all. With a
# nested "More tools" strip that means TWO containers report .open every run:
# the genuinely-selected top-strip tab AND the first inner More-tools tab
# (phantom). If both land in the active set, the single-active-tab dedup in
# _TabOpenProxy flip-flops between them by body-execution order, and real
# tabs (brakes, etc.) frequently never log a tab_open at all — which is why
# they went missing from per-feature use.
#
# Correct rule: an inner More-tools tab is only genuinely active when the
# outer "⋯ More tools" wrapper is ALSO the selected top tab. So we gate the
# inner-tab .open readings on the wrapper being open.
_ax_active_ids = set()
# No tab body has run yet in this script run, so no capture pause can be open: one still set was left by a run that
# ended without unwinding it, and would silently stop every tab from documenting anything.
st.session_state.pop(_CAPTURE_PAUSED_KEY, None)
# Timing harness (suspension/perf.py). Opened here because this is the last
# point before any tab body executes, and closed at the very bottom of the
# file. Off by default — toggle it in Analytics. When off, begin_run/enter/
# exit/end_run are a dict lookup each and nothing is stored.
from suspension import perf as _perf          # noqa: E402  (cheap, stdlib only)
from suspension import rationale as _rat    # noqa: E402  (stdlib only)
_perf.begin_run(st.session_state)
# A tab is genuinely active only when BOTH its category tab is the selected
# category AND it is the selected sub-tab within that category. This mirrors the
# old "More tools wrapper must be open" gate, generalised to N categories.
for _ck, _cem, _clab in _cats_nonempty:
    _cat_open = bool(getattr(_cat_container.get(_ck), "open", None))
    if not _cat_open:
        continue
    for _id in _cat_ordered(_ck):
        if getattr(_id_to_container.get(_id), "open", None):
            _ax_active_ids.add(_id)

def _tab_should_run(feature: str, seeds=()) -> bool:
    """Should this tab body execute on this script-run?

    Streamlit runs every tab body on every rerun while the member can see
    exactly one, and measurement says three of the forty account for most of
    it: tire 5.36 s, thermic 4.98 s, tractive 1.29 s out of 14.3 s of tab-body
    time in a 17.3 s run. The other thirty-seven together cost 2.7 s, so they
    are left alone — gating them would add risk across every feature in the app
    to recover a fifth of the saving.

    `_ax_active_ids` is the real "the member is looking at this tab" signal,
    already computed above from each container's `.open`.

    `seeds` is the escape hatch for state a skipped tab would otherwise never
    create. Widget keys are not the problem for these three — none of their
    keys is read outside its own tab — but the tire tab WRITES tire_coeffs,
    tire_fnomin, tire_source and tire_is_default, and the track tab and several
    helpers read them. Skipping it on a later rerun leaves those values stale,
    which is fine; skipping it before it has ever run would leave them absent,
    which is not. So the body runs whenever any seed key is still missing, and
    only then starts honouring the gate.
    """
    if feature in _ax_active_ids:
        return True
    for _k in seeds:
        if _k not in st.session_state:
            return True
    return False


# Reset the per-run doc-panel guard so each Streamlit script run starts clean.
# The guard in _TabOpenProxy.__exit__ uses this set to prevent rendering the
# "Document this feature" panel more than once per feature per run — which would
# produce StreamlitDuplicateElementKey when a tab container is entered multiple
# times (e.g. the 3D Model tab is split across three separate `with tab_car:` blocks).
st.session_state["_doc_panel_rendered_this_run"] = set()

# Map the stable ids back onto the legacy tab variable names the bodies below
# already use, so not a single tab body needs to change.




#: Tabs that do NOT get the "Document this feature" panel, each with the reason
#: it is excluded. A set with no justification drifts: this one had grown to
#: include `registry`, `model3d` and `weight` — three tabs that produce real
#: analysis — so those features simply could not be documented or committed to
#: the Integration Document, with nothing in the UI to say why.
#:
#: The bar is "does this tab produce engineering results about the car?" Not
#: "is this tab useful". Every entry below is a tab whose output is either the
#: documentation machinery itself or team coordination, never a calculation.
#: tests/test_doc_coverage.py asserts every registered feature is either
#: documentable or listed here, so a new feature cannot silently miss the panel.
_DOC_PANEL_SKIP = {
    "docs": "the documentation tab itself — nothing to document",
    "integration": "the Integration hub; it exports the combined document",
    "analytics": "usage telemetry about the tool, not results about the car",
    "notes": "cross-team messages; already carried into the handover as "
             "open items",
}


class _TabOpenProxy:
    """Wraps a Streamlit tab container so simply doing `with tab_X:` fires
    `ax.tab_open(feature)` automatically — the single point that makes EVERY
    tab instrumented, instead of relying on each of the ~24 tab bodies to
    remember to call it themselves. Proxies every other attribute/call
    straight through to the real Streamlit container, so no tab body needs
    to change.

    IMPORTANT: every tab body executes on every Streamlit script-run
    regardless of which tab is visually selected (Streamlit tabs are not
    lazy here — see the comment above _id_to_container). Without a real
    "is this tab actually selected" signal, naively logging tab_open on
    every `with tab_X:` would fire identically for all 24 features on every
    click anywhere in the app — that looks like real foot traffic but
    isn't. `_ax_active_ids` (built just above from each container's `.open`,
    enabled via `on_change="rerun"` on the underlying `st.tabs()` calls) is
    the real signal: it is True only for the tab the user is actually
    looking at this run.

    Logs at most once per genuine switch into the tab, not once per
    script-run while the user keeps interacting with widgets inside a tab
    they're already on (which would inflate "opens" into "every click while
    on this tab")."""

    # NOTE: every attribute this class sets must be listed here. __slots__ is
    # what makes the proxy cheap enough to wrap 40 tabs, and the cost of that
    # is that object.__setattr__ raises AttributeError for anything undeclared
    # — which takes down the whole app, since this runs before any tab body.
    __slots__ = ("_container", "_feature", "_prev_render", "_perf_tok")

    def __init__(self, container, feature: str):
        object.__setattr__(self, "_container", container)
        object.__setattr__(self, "_feature", feature)

    def __enter__(self):
        _key = self._feature
        _is_active = _key in _ax_active_ids
        _last_active = st.session_state.get("_ax_last_active_tab")
        if _is_active and _last_active != _key:
            # Use the per-feature session flag as the single source of truth for
            # "an open was already logged for this feature this session" — shared
            # with any solver-side backfill (e.g. kinematics). This prevents the
            # proxy and the backfill from EACH logging an open (which caused
            # tab_open to fire ~2x per session where it fired at all).
            if not st.session_state.get(f"_ax_open_{_key}"):
                try:
                    _axn.tab_open(_key)
                    st.session_state[f"_ax_open_{_key}"] = True
                except Exception:
                    pass  # telemetry must never break the tab itself
        if _is_active:
            st.session_state["_ax_last_active_tab"] = _key
        # Attribution for the generic result/verdict capture layer. EVERY tab
        # body executes on EVERY script-run, so "_ax_last_active_tab" (which
        # only updates for the visible tab) would credit all 38 tabs' metrics to
        # whichever tab the user happens to be on. This records the tab actually
        # RENDERING right now, and __exit__ restores the previous one so nested
        # or sequential tab bodies each get their own numbers.
        try:
            object.__setattr__(
                self, "_prev_render",
                st.session_state.get("_ax_rendering_tab"))
            st.session_state["_ax_rendering_tab"] = _key
        except Exception:
            pass
        # Timing harness. Off by default; one dict lookup when off. This is the
        # only place it needs wiring — every tab passes through here, so all 40
        # are instrumented without a single per-tab edit.
        #
        # The token is set FIRST and unconditionally, so the slot always exists
        # before anything that can fail runs. The original version set it only
        # inside a try, with the except branch repeating the same
        # object.__setattr__ — which raised again for the same reason and took
        # the app down at the first `with tab_...:`.
        object.__setattr__(self, "_perf_tok", None)
        try:
            object.__setattr__(self, "_perf_tok",
                               _perf.enter(st.session_state, _key,
                                           active=_is_active))
        except Exception:
            pass
        return self._container.__enter__()

    def __exit__(self, *exc):
        # When the ACTIVE feature tab finishes rendering its body, append the
        # per-feature documentation panel (download-just-this-feature vs.
        # commit-to-the-Integration-Ledger). Doing it here means every feature
        # gets the panel with no per-tab edits.
        #
        # We render BEFORE delegating the real __exit__: at this moment the
        # container is still the active Streamlit context (it pops only when
        # the underlying __exit__ we call at the end returns), so writing into
        # it here appends the panel to the bottom of THIS tab's body — no
        # re-entry, and the container's __exit__ is still called exactly once.
        #
        # Guards: only the tab the user is actually on (so the panel isn't
        # drawn ~40× per run), only when the body didn't raise, and only for
        # feature tabs that own real analysis — the shared-spine utility tabs
        # (notes, registry, docs, the integration hub itself) are skipped
        # because a "document this feature" panel there is just noise.
        try:
            _clean = not (exc and exc[0] is not None)
            _key = self._feature
            _fn = globals().get("render_feature_documentation")
            # Guard against duplicate doc panels when the same tab container is
            # used as a context manager more than once in a single script run
            # (e.g. tab_car / model3d spans three separate `with tab_car:` blocks).
            # Without this guard every __exit__ call renders the panel again,
            # producing identical Streamlit widget keys → StreamlitDuplicateElementKey.
            _rendered_set = st.session_state.setdefault(
                "_doc_panel_rendered_this_run", set())
            if (_clean and _fn is not None and _key not in _DOC_PANEL_SKIP
                    and _key in _ax_active_ids
                    and _key not in _rendered_set):
                _rendered_set.add(_key)
                _fn(_key)
        except Exception:
            pass  # documentation must never break the tab
        # Restore the previous rendering tab so capture attribution unwinds
        # correctly (see __enter__).
        try:
            st.session_state["_ax_rendering_tab"] = getattr(
                self, "_prev_render", None)
        except Exception:
            pass
        # Close the timing frame. Deliberately AFTER the documentation panel:
        # that panel is real work this tab causes, and hiding it from the
        # measurement would be measuring a version of the app that doesn't
        # exist. Passing a None token is a no-op when timing is off.
        try:
            _perf.exit(st.session_state, getattr(self, "_perf_tok", None))
        except Exception:
            pass
        return self._container.__exit__(*exc)

    def __getattr__(self, name):
        return getattr(self._container, name)


for _id in list(_id_to_container.keys()):
    _id_to_container[_id] = _TabOpenProxy(_id_to_container[_id], _id)



def _subsystem_default_placement(subsys_key):
    """Sensible default (x, y, z) in mm for an imported part, so it lands roughly
    where that subsystem actually sits on the car before the user fine-tunes.

    Coordinate system matches fullcar3d: x = +forward from mid-wheelbase,
    y = +right of centreline, z = up from ground. Positions scale with the
    declared wheelbase/track so they stay sensible if the car geometry changes.
    """
    _vp = st.session_state.get("vp", {})
    wb = float(_vp.get("wheelbase", 1550.0) or 1550.0)
    tf = float(_vp.get("track_front", 1200.0) or 1200.0)
    tr = float(_vp.get("track_rear", 1180.0) or 1180.0)
    x_front, x_rear = wb / 2.0, -wb / 2.0
    _r = 228.0  # nominal tyre radius (mm), the hub/centre height fullcar3d uses

    # Mirror the body positions fullcar3d renders (see build_full_car_figure).
    _map = {
        # front-right corner, hub height
        "suspension":       (x_front, tf / 2.0 * 0.9, _r),
        "brakes":           (x_front, tf / 2.0 * 0.9, _r),
        # front wing: ahead of the front axle, low to the floor
        "aerodynamics":     (x_front + _r * 1.62, 0.0, _r * 0.4),
        # traction motor: just ahead of the rear axle, on centreline
        "powertrain":       (x_rear + _r * 1.05, 0.0, _r * 1.1),
        # sidepod radiator: right-hand pod, mid-car
        "cooling":          (x_rear + _r * 2.4, tr / 2.0 * 0.7, _r * 1.1),
        # accumulator / HV box: behind the cockpit, low and central
        "electrics":        (x_rear + _r * 2.6, 0.0, _r * 0.8),
        # logger pod: near the cockpit, up high
        "data-acquisition": (x_front - wb * 0.1, 0.0, _r * 1.4),
    }
    return _map.get(subsys_key, (0.0, 0.0, 250.0))


# --------------------------------------------------------------------------- #
#  CAD part "slots" — the named built-in bodies a user can drop a real part
#  into.  Picking one in the "Which part is this?" dropdown sets (a) the colour
#  the imported mesh renders in, (b) the subsystem it lights up as, (c) the
#  target position + envelope to snap / fit to, and (d) which dummy placeholder
#  body can be hidden once the real CAD replaces it.  The display name MUST match
#  the ``name=`` a body is drawn with in fullcar3d.build_full_car_figure so that
#  part_overrides can hide the dummy.
# --------------------------------------------------------------------------- #
_CAD_PART_SLOTS = {
    # label shown in dropdown : (subsystem key, dummy body display-name or None)
    # Chassis is first so it's the default selection — a dummy-backed slot, so
    # the "Replace the dummy" checkbox is live immediately instead of greyed out.
    "Chassis":                  ("chassis",           "Space frame"),
    "Front wing":               ("aerodynamics",      "Front wing"),
    "Rear wing":                ("aerodynamics",      "Rear wing"),
    "Sidepod / bodywork":       ("cooling",           "Sidepod (cooling)"),
    "Radiator":                 ("cooling",           "Radiator core"),
    "Motor / inverter":         ("powertrain",        "Motor + inverter"),
    "Accumulator / battery":    ("electrics",         "Accumulator"),
    "Brake disc / caliper":     ("brakes",            "Brake disc"),
    "Data logger":              ("data-acquisition",  "Data logger"),
    "Suspension package":       ("suspension",        None),
    "Custom / unassigned":      ("(custom / unassigned)", None),
}


def _cad_slot_target(slot_label):
    """Return (centre_xyz, envelope_lwh, subsys_key, dummy_name) for a slot.

    When the slot maps to a real placeholder body (e.g. the monocoque), we
    measure that body's ACTUAL footprint on the current car and use it as the
    target, so a replacing CAD fills the same space the placeholder occupied
    (the monocoque spans ~2 m nose-to-tail — far bigger than the generic
    per-subsystem guess). For slots without a placeholder we fall back to
    fullcar_mod.suggest_part_geometry, and to a neutral mid-car box on error.
    """
    subsys, dummy = _CAD_PART_SLOTS.get(slot_label,
                                        ("(custom / unassigned)", None))
    _sub_for = subsys if subsys != "(custom / unassigned)" else "chassis"
    try:
        _vp_s = VehicleParams(**{k: v for k, v in st.session_state.vp.items()
                                 if k in set(VehicleParams.__dataclass_fields__.keys())})
    except Exception:
        _vp_s = VehicleParams()
    try:
        _led_s = interfaces_mod.IntegrationLedger.from_dict(st.session_state.ledger)
    except Exception:
        _led_s = None

    # Preferred: the placeholder body's real footprint on this car.
    if dummy is not None:
        try:
            _fp = st.session_state.get("_dummy_footprints", {}).get(dummy)
            if _fp is None:
                _fig0 = fullcar_mod.build_full_car_figure(vp=_vp_s, ledger=_led_s)
                _fp = fullcar_mod.dummy_body_footprint(_fig0, dummy)
                _cache = st.session_state.get("_dummy_footprints", {})
                _cache[dummy] = _fp
                st.session_state["_dummy_footprints"] = _cache
            if _fp:
                centre = (float(_fp["x_mm"]), float(_fp["y_mm"]),
                          float(_fp["z_mm"]))
                env = (float(_fp["l_mm"]), float(_fp["w_mm"]), float(_fp["h_mm"]))
                return centre, env, subsys, dummy
        except Exception:
            pass

    # Fallback: the per-subsystem suggested envelope.
    try:
        _g = fullcar_mod.suggest_part_geometry(_vp_s, _sub_for, ledger=_led_s)
        centre = (float(_g["x_mm"]), float(_g["y_mm"]), float(_g["z_mm"]))
        env = (float(_g["l_mm"]), float(_g["w_mm"]), float(_g["h_mm"]))
    except Exception:
        centre, env = (0.0, 0.0, 250.0), (300.0, 200.0, 200.0)
    return centre, env, subsys, dummy


def _cad_fit_scale(part_lwh, envelope_lwh):
    """Uniform scale so a part's bounding box fits INSIDE the slot envelope
    without poking out (the largest factor keeping every axis within the area)."""
    ratios = []
    for p, e in zip(part_lwh, envelope_lwh):
        if p and p > 1e-6 and e and e > 1e-6:
            ratios.append(float(e) / float(p))
    if not ratios:
        return 1.0
    return max(0.01, min(ratios))


def _cad_fill_scale(part_lwh, envelope_lwh):
    """Uniform scale so a part FILLS the slot envelope along its dominant axis.

    For "replace this body" the user wants the CAD to occupy the same space the
    placeholder did — a chassis should span nose-to-tail. A pure inside-fit is
    driven by the tightest axis and leaves a long part far too short, so here we
    match the part's LONGEST extent to the envelope's LONGEST extent, keeping
    true shape. The part may then sit slightly taller/thinner than the
    placeholder, which is expected — it's the real geometry.
    """
    p_max = max((float(v) for v in part_lwh if v and v > 1e-6), default=0.0)
    e_max = max((float(v) for v in envelope_lwh if v and v > 1e-6), default=0.0)
    if p_max <= 1e-6 or e_max <= 1e-6:
        return 1.0
    return max(0.01, e_max / p_max)


# ========================================================================== #
#  Team CAD library ⇄ 3D model bridge — "quick assembly" preview
#
#  Publishing a parseable CAD file to the shared library also places it on the
#  full-car 3D model: the file is meshed, snapped into its subsystem's slot
#  (the exact footprint its dummy placeholder occupies), scaled true-shape to
#  fill that envelope, and the dummy it replaces is hidden. Every slot whose
#  CAD hasn't been uploaded yet keeps its dummy, so the car always reads as a
#  whole — like a SolidWorks quick assembly, but as a live preview that
#  completes itself as the library fills up. A chassis upload uses the
#  renderer's `define_car` mode, so the entire car is proportioned around the
#  real tub. Pure preview: nothing here feeds any calculation.
# ========================================================================== #

_LIB_MESH_EXTS = {"step", "stp", "stl", "obj", "glb"}
_LIB_SLD_EXTS = {"sldprt", "sldasm"}   # SolidWorks native — geometry is locked

_SLD_ADVICE = ("SolidWorks native files keep their geometry locked — no "
               "browser can mesh them. In SolidWorks: **File ▸ Save As ▸ "
               "STEP (.step)** (10 seconds), publish that, and the real "
               "shape replaces the stand-in.")


def _lib_ext(cf):
    return (getattr(cf, "name", "") or "").rsplit(".", 1)[-1].lower()


def _lib_is_sld(cf):
    return (getattr(cf, "kind", "file") == "file"
            and _lib_ext(cf) in _LIB_SLD_EXTS)

# Library subsystem tag -> part slot. Tags with several plausible slots fall
# through to the filename guess below.
_LIB_TAG_SLOT = {
    "chassis": "Chassis",
    "suspension": "Suspension package",
    "ev": "Motor / inverter",
    "powertrain": "Motor / inverter",
    "accumulator": "Accumulator / battery",
    "SES": "Accumulator / battery",
    "electronics": "Data logger",
    "brakes": "Brake disc / caliper",
    "bodywork": "Sidepod / bodywork",
}

_LIB_NAME_HINTS = [           # first match wins, checked on the lower filename
    ("rear wing", "Rear wing"), ("rearwing", "Rear wing"),
    ("front wing", "Front wing"), ("frontwing", "Front wing"),
    ("wing", "Front wing"), ("radiator", "Radiator"),
    ("sidepod", "Sidepod / bodywork"), ("body", "Sidepod / bodywork"),
    ("spaceframe", "Chassis"), ("space frame", "Chassis"),
    ("monocoque", "Chassis"), ("chassis", "Chassis"), ("frame", "Chassis"),
    ("tub", "Chassis"), ("accum", "Accumulator / battery"),
    ("battery", "Accumulator / battery"), ("pack", "Accumulator / battery"),
    ("motor", "Motor / inverter"), ("inverter", "Motor / inverter"),
    ("brake", "Brake disc / caliper"), ("rotor", "Brake disc / caliper"),
    ("caliper", "Brake disc / caliper"), ("logger", "Data logger"),
    ("upright", "Suspension package"), ("wishbone", "Suspension package"),
    ("suspension", "Suspension package"),
]


def _lib_slot_for(cf):
    """Best part slot for a library file: filename hints, then subsystem tag."""
    _low = (getattr(cf, "name", "") or "").lower()
    for _ch in ("_", "-", "."):
        _low = _low.replace(_ch, " ")
    for _hint, _slot in _LIB_NAME_HINTS:
        if _hint in _low:
            return _slot
    return _LIB_TAG_SLOT.get(getattr(cf, "subsystem", "") or "",
                             "Custom / unassigned")


def _lib_injected_ids():
    """{library file id -> index} of parts already placed from the library."""
    return {p.get("lib_id"): i
            for i, p in enumerate(st.session_state.get("car3d_custom_parts", []))
            if p.get("lib_id")}


def _lib_parseable(cf):
    return (getattr(cf, "kind", "file") == "file"
            and (getattr(cf, "name", "") or "").rsplit(".", 1)[-1].lower()
            in _LIB_MESH_EXTS)


def _cad_download(slot, store, cf, key):
    """Download control for a library file. Bytes held in Storage are fetched only
    when someone asks for that file, so listing the library costs no egress."""
    if not (cf.data_b64 or st.session_state.get(f"{key}_want")
            or cf.storage_path in project_mod._CAD_BYTES_CACHE):
        if slot.button("Get file", key=f"{key}_get"):
            st.session_state[f"{key}_want"] = True
            _do_rerun()
        return
    data = store.cad_bytes(cf)
    if data is None:
        slot.caption("Couldn't read the file from storage.")
    else:
        slot.download_button("Download", data=data, file_name=cf.name, key=key)


def _lib_inject_cad(cf):
    """Mesh a library file and snap it into its slot on the 3D model.

    Returns (ok, message). Skips silently-never: every failure explains itself
    so publishing to the library can never be blocked by the preview.
    """
    # SolidWorks native file: geometry can't be extracted, but the user still
    # deserves to SEE their part on the car. Place a clearly-marked amber
    # provisional stand-in in its slot (hover names their file), except the
    # chassis — the dummy monocoque already IS the chassis stand-in, so an
    # amber box there would only make the car read worse.
    if _lib_is_sld(cf):
        if cf.id in _lib_injected_ids():
            return True, f"**{cf.name}** is already on the 3D model."
        _slot = _lib_slot_for(cf)
        for _q in st.session_state.get("car3d_custom_parts", []):
            if (_q.get("from_library") and not _q.get("provisional")
                    and _q.get("lib_slot") == _slot):
                return True, (f"Real CAD already occupies the **{_slot}** "
                              f"slot; **{cf.name}** stays library-only. "
                              + _SLD_ADVICE)
        if _slot == "Chassis":
            return True, (f"**{cf.name}** is in the library; the dummy "
                          f"spaceframe stands in for it on the 3D model. "
                          + _SLD_ADVICE)
        try:
            _centre, _env, _subsys, _dummy = _cad_slot_target(_slot)
            if "car3d_custom_parts" not in st.session_state:
                st.session_state.car3d_custom_parts = []
            st.session_state.car3d_custom_parts.append(dict(
                name=cf.name.rsplit(".", 1)[0] + " (SLDPRT)",
                subsys=_subsys, shape="box", provisional=True,
                replaces_drawnames=([_dummy] if _dummy else []),
                lib_id=cf.id, from_library=True, lib_slot=_slot,
                x_mm=float(_centre[0]), y_mm=float(_centre[1]),
                z_mm=float(_centre[2]),
                l_mm=float(_env[0]), w_mm=float(_env[1]), h_mm=float(_env[2])))
            st.session_state.pop("_dummy_footprints", None)
            return True, (f"**{cf.name}** placed as an amber PROVISIONAL "
                          f"stand-in in the **{_slot}** slot. " + _SLD_ADVICE)
        except Exception as _se:
            return False, f"Couldn't place a stand-in for **{cf.name}** ({_se})."
    if not _lib_parseable(cf):
        return False, (f"**{cf.name}** can't be meshed here — export STEP "
                       "(File ▸ Save As ▸ STEP in SolidWorks) to see it on "
                       "the car.")
    if cf.id in _lib_injected_ids():
        return True, f"**{cf.name}** is already on the 3D model."
    try:
        import tempfile as _tf, os as _os
        _sfx = "." + cf.name.rsplit(".", 1)[-1].lower()
        with _tf.NamedTemporaryFile(delete=False, suffix=_sfx) as _f:
            _raw = get_shared_store().cad_bytes(cf)
            if _raw is None:
                return False, f"**{cf.name}** couldn't be read from the library storage."
            _f.write(_raw)
            _path = _f.name
        try:
            _payload = chassis_mod.load_part_mesh(_path, max_faces=4000)
        finally:
            try:
                _os.unlink(_path)
            except Exception:
                pass
        _slot = _lib_slot_for(cf)
        # Upgrade path: a real mesh arriving in a slot evicts any provisional
        # SolidWorks stand-in holding that slot (e.g. the .sldprt published
        # earlier), so the amber box gives way to the real geometry.
        try:
            _kept, _skipset = [], st.session_state.setdefault(
                "cad_lib_sync_skip", set())
            for _q in st.session_state.get("car3d_custom_parts", []):
                if (_q.get("from_library") and _q.get("provisional")
                        and _q.get("lib_slot") == _slot):
                    _skipset.add(_q.get("lib_id"))   # don't re-seat on resync
                else:
                    _kept.append(_q)
            st.session_state.car3d_custom_parts = _kept
        except Exception:
            pass
        _centre, _env, _subsys, _dummy = _cad_slot_target(_slot)
        _sz = [float(v) for v in _payload["size_mm"]]
        _is_chassis = (_slot == "Chassis")
        # True-shape fill of the slot envelope; the renderer's define_car mode
        # handles the chassis itself (whole car proportioned around the tub).
        _scale = 1.0 if _is_chassis else _cad_fill_scale(_sz, _env)
        if "car3d_custom_parts" not in st.session_state:
            st.session_state.car3d_custom_parts = []
        st.session_state.car3d_custom_parts.append(dict(
            name=cf.name.rsplit(".", 1)[0], subsys=_subsys,
            shape="mesh", mesh=_payload, axis_map="z_up",
            yaw_deg=0.0, mesh_scale=float(_scale),
            define_car=_is_chassis,
            replaces_drawnames=([_dummy] if _dummy else []),
            lib_id=cf.id, from_library=True, lib_slot=_slot,
            x_mm=float(_centre[0]), y_mm=float(_centre[1]),
            z_mm=float(_centre[2]),
            l_mm=_sz[0] * _scale, w_mm=_sz[1] * _scale, h_mm=_sz[2] * _scale))
        st.session_state.pop("_dummy_footprints", None)
        _where = ("the whole car now assembles around it — if it reads "
                  "backwards or lies on its side, fix it with the ↻ 180° / "
                  "up-axis controls under “On the car now” on the 3D tab"
                  if _is_chassis else
                  f"snapped into the **{_slot}** slot"
                  + (f", its dummy “{_dummy}” hidden" if _dummy else ""))
        return True, (f"**{cf.name}** placed on the 3D model — {_where}. "
                      "Remaining dummies stay until their CAD is uploaded.")
    except Exception as _e:
        return False, (f"Couldn't mesh **{cf.name}** ({_e}). STEP is the most "
                       "reliable SolidWorks export.")


def _lib_eject_cad(lib_id):
    """Remove a library file's part from the 3D model (its dummy returns)."""
    # Respect the user's choice: autosync must not put it straight back.
    st.session_state.setdefault("cad_lib_sync_skip", set()).add(lib_id)
    _idx = _lib_injected_ids().get(lib_id)
    if _idx is not None:
        try:
            st.session_state.car3d_custom_parts.pop(_idx)
        except Exception:
            pass


def _lib_autosync(cad_store):
    """Make the 3D model mirror the CAD library — no button required.

    The library persists across sessions; `car3d_custom_parts` does not. So on
    every render of the 3D model (and of the library itself) we reconcile:
      * every meshable library file not yet on the car is injected into its
        slot (the assembly completes itself as the library fills up), unless
        the user explicitly took that part off the car this session;
      * any car part whose library file was deleted is ejected (its dummy
        returns) — the library is the source of truth.
    Fully guarded and idempotent; a parse failure marks the file as skipped
    for this session so it never loops.
    """
    try:
        _files = _store_cad_files(cad_store, None)
    except Exception:
        return
    _live_ids = {f.id for f in _files}
    _skip = st.session_state.setdefault("cad_lib_sync_skip", set())
    # Eject parts whose library file is gone.
    _parts = st.session_state.get("car3d_custom_parts", [])
    _keep = [p for p in _parts
             if not (p.get("from_library") and p.get("lib_id") not in _live_ids)]
    if len(_keep) != len(_parts):
        st.session_state.car3d_custom_parts = _keep
    # Inject everything meshable that isn't on the car yet.
    _on = _lib_injected_ids()
    for _f in _files:
        if (_f.id in _on) or (_f.id in _skip) \
                or not (_lib_parseable(_f) or _lib_is_sld(_f)):
            continue
        try:
            _ok, _ = _lib_inject_cad(_f)
        except Exception:
            _ok = False
        if not _ok:
            _skip.add(_f.id)   # don't retry a bad file every rerun


def _lib_snap_overrides(base_overrides):
    """Snap neighbouring dummies onto injected CAD — the assembly closes up.

    A CAD part fills its slot true-shape (longest axis matched), so on its
    other axes it can be shorter/longer than the dummy it replaced, leaving a
    gap or an overlap with the bodies that used to abut that dummy. This walks
    the recorded part boxes from the last render: any dummy whose fore/aft
    face touched the replaced dummy's face (with real y/z overlap) is
    translated along x so it now touches the CAD's actual face — one hop only,
    clamped to ±250 mm, purely visual. User edits from the part editor are
    applied ON TOP (their dx adds), so manual nudges always win.
    """
    try:
        _boxes = st.session_state.get("car3d_part_boxes") or {}
        _parts = [p for p in st.session_state.get("car3d_custom_parts", [])
                  if p.get("from_library") and not p.get("define_car")
                  and (p.get("replaces_drawnames") or [])]
        if not _boxes or not _parts:
            return base_overrides
        _replaced = set()
        for _p in _parts:
            _replaced.update(_p.get("replaces_drawnames") or [])
        _ov = {k: dict(v) for k, v in (base_overrides or {}).items()}
        _TOL, _CLAMP = 60.0, 250.0

        def _ivl(c, s, ax):
            return c[ax] - s[ax] / 2.0, c[ax] + s[ax] / 2.0

        def _olap(a, b):
            return min(a[1], b[1]) - max(a[0], b[0]) > 1.0

        for _p in _parts:
            _cx, _cl = float(_p.get("x_mm", 0)), float(_p.get("l_mm", 0))
            _cad_lo, _cad_hi = _cx - _cl / 2.0, _cx + _cl / 2.0
            for _dn in (_p.get("replaces_drawnames") or []):
                _db = _boxes.get(_dn)
                if not _db:
                    continue
                _dlo, _dhi = _ivl(_db["centre"], _db["size"], 0)
                _dy = _ivl(_db["centre"], _db["size"], 1)
                _dz = _ivl(_db["centre"], _db["size"], 2)
                for _nm, _nb in _boxes.items():
                    if _nm in _replaced or _nm == _dn:
                        continue
                    if not (_olap(_ivl(_nb["centre"], _nb["size"], 1), _dy)
                            and _olap(_ivl(_nb["centre"], _nb["size"], 2), _dz)):
                        continue
                    _nlo, _nhi = _ivl(_nb["centre"], _nb["size"], 0)
                    _dx = None
                    if abs(_nlo - _dhi) < _TOL:      # neighbour sat in front
                        _dx = _cad_hi - _nlo
                    elif abs(_nhi - _dlo) < _TOL:    # neighbour sat behind
                        _dx = _cad_lo - _nhi
                    if _dx is None or abs(_dx) < 3.0:
                        continue
                    _dx = max(-_CLAMP, min(_CLAMP, _dx))
                    _e = _ov.setdefault(_nm, {})
                    _e["dx"] = float(_e.get("dx", 0.0)) + float(_dx)
        return _ov
    except Exception:
        return base_overrides


def _fitfc_geom_fingerprint():
    """Cheap, stable fingerprint of everything the background car assembly
    depends on (vehicle params, ledger, topology + hardpoints, part overrides,
    library parts, tire width). Mesh vertex arrays are folded to their sizes —
    hashing megabytes of CAD every run would defeat the point of the cache.
    Returns None if anything refuses to serialise; None simply means rebuild."""
    import hashlib as _hl
    try:
        def _lite(parts):
            out = []
            for p in parts or []:
                q = {k: v for k, v in p.items() if k != "mesh"}
                m = p.get("mesh")
                if m is not None:
                    try:
                        q["_mesh_n"] = (len(m.get("x") or []),
                                        len(m.get("i") or []))
                    except Exception:
                        q["_mesh_n"] = "?"
                out.append(q)
            return out
        blob = json.dumps(dict(
            vp=st.session_state.get("vp"),
            ledger=st.session_state.get("ledger"),
            topology=st.session_state.get("topology", "double_wishbone"),
            hp=st.session_state.get("hp"),
            preset=globals().get("preset"),
            topo_coords=repr(globals().get("_topo_coords")),
            tire_w=st.session_state.get("car3d_tirew", 180.0),
            overrides=st.session_state.get("car3d_overrides", {}),
            parts=_lite(st.session_state.get("car3d_custom_parts")),
        ), sort_keys=True, default=str)
        return _hl.sha1(blob.encode(), usedforsecurity=False).hexdigest()
    except Exception:
        return None


def _fitfc_car_boxes():
    """Assemble the full car HEADLESSLY and return (instance_boxes, merged_boxes).

    This is what lets the Fit forecast run accurate clearance / interference
    checks without anyone ever opening the 3D Model tab: it calls the SAME
    ``build_full_car_figure`` the 3D view uses, fed from the same live session
    state (vehicle params, integration ledger, chosen topology, part
    overrides, published library parts, dummy suppressions), then throws the
    figure away and keeps only the drawn boxes. Every layer is forced ON
    regardless of the 3D view's visibility toggles — a visually hidden sidepod
    still occupies real space, so the forecast must reason about it. The
    ground plane is skipped (cosmetic, registers no box anyway) and results
    are memoised on a fingerprint of the inputs so back-to-back forecast runs
    on an unchanged car cost one dict lookup, not a rebuild.

    Side effect, deliberate: a successful build refreshes the shared
    ``car3d_part_boxes`` / ``car3d_part_instances`` caches, so the CAD snap
    tools and alignment read-outs downstream see the same fresh geometry."""
    _fp = _fitfc_geom_fingerprint()
    _cache = st.session_state.get("_fitfc_geom_cache")
    if _fp and _cache and _cache.get("fp") == _fp:
        return _cache["inst"], _cache["merged"]
    try:
        _lib_autosync(get_store())     # model mirrors the CAD library first
    except Exception:
        pass
    _vpf = set(VehicleParams.__dataclass_fields__.keys())
    _vp = VehicleParams(**{k: v for k, v in st.session_state.vp.items()
                           if k in _vpf})
    _led = interfaces_mod.IntegrationLedger.from_dict(st.session_state.ledger)
    _topo = st.session_state.get("topology", "double_wishbone")
    if _topo == "double_wishbone":
        _kw = dict(hp_front=Hardpoints.from_dict(st.session_state.hp))
    else:
        # `kin` is the live topology-aware kinematics the whole app runs on.
        _kw = dict(corner_front=globals().get("kin"))
    _sup, _sup_p = set(), set()
    for _p in st.session_state.get("car3d_custom_parts", []):
        if _p.get("replaces_subsys"):
            _sup.add(_p["replaces_subsys"])
        for _dn in (_p.get("replaces_drawnames") or []):
            _sup_p.add(_dn)
        if _p.get("replaces_drawname"):
            _sup_p.add(_p["replaces_drawname"])
        if _p.get("replaces_dummy"):
            _sup_p.add(_p["replaces_dummy"])
    _fig = fullcar_mod.build_full_car_figure(
        vp=_vp, ledger=_led,
        show_tires=True, show_brakes=True, show_aero=True, show_cooling=True,
        show_powertrain=True, show_electrics=True, show_bodywork=True,
        show_floor=False,
        tire_width_mm=float(st.session_state.get("car3d_tirew", 180.0)
                            or 180.0),
        part_overrides=_lib_snap_overrides(
            dict(st.session_state.get("car3d_overrides", {}) or {})),
        custom_parts=st.session_state.get("car3d_custom_parts", []),
        suppress_subsystems=_sup, suppress_parts=_sup_p, **_kw)
    _inst = dict(getattr(_fig, "_part_instance_boxes", {}) or {})
    _merged = dict(getattr(_fig, "_part_boxes", {}) or {})
    if _merged:
        st.session_state.car3d_part_boxes = dict(_merged)
    if _inst:
        st.session_state.car3d_part_instances = dict(_inst)
    if _fp:
        st.session_state["_fitfc_geom_cache"] = dict(fp=_fp, inst=_inst,
                                                     merged=_merged)
    return _inst, _merged


def _subsystem_cad_import(subsys_key, *, key_prefix, title=None):
    """Render a compact CAD/sketch importer scoped to ONE subsystem.

    Imported parts are appended to the SAME shared ``car3d_custom_parts`` list
    the full-car 3D Model tab reads, so a part dropped here shows up on the
    full car immediately (and vice-versa). ``subsys_key`` is the fullcar3d
    subsystem tag (e.g. "brakes", "aerodynamics") so the part lights up with the
    right team. ``key_prefix`` namespaces the Streamlit widget keys per tab.
    """
    # Hidden behind the part-tools feature flag (off by default).
    if not _part_tools_enabled():
        return
    if "car3d_custom_parts" not in st.session_state:
        st.session_state.car3d_custom_parts = []

    _label = (subsys_key or "this subsystem").replace("-", " ")
    with st.expander(title or f"📥  Import {_label} CAD / sketch — shows on the "
                     "full car instantly", expanded=False):
        st.markdown(
            '<p class="hint" style="margin:2px 0 6px;">Drop a SolidWorks part or '
            'a quick sketch (STEP / STL / OBJ / GLB). The real shape renders on '
            'the full-car 3D model, tagged to <b>' + _label + '</b> so it lights '
            'up with your subteam. STEP is the most reliable SolidWorks export '
            '(File ▸ Save As ▸ STEP).</p>', unsafe_allow_html=True)

        _up = st.file_uploader(
            f"Upload {_label} CAD / sketch",
            type=["step", "stp", "stl", "obj", "glb"],
            key=f"{key_prefix}_cad_up")
        if _up is None:
            return

        _sig_key = f"{key_prefix}_cad_sig"
        _payload_key = f"{key_prefix}_cad_payload"
        _name_key = f"{key_prefix}_cad_name_default"
        _sig = f"{_up.name}:{_up.size}"
        if st.session_state.get(_sig_key) != _sig:
            try:
                import tempfile as _tf, os as _os
                _sfx = "." + _up.name.split(".")[-1]
                with _tf.NamedTemporaryFile(delete=False, suffix=_sfx) as _f:
                    _f.write(_up.getbuffer())
                    _cad_path = _f.name
                with st.spinner("Reading geometry…"):
                    _payload = chassis_mod.load_part_mesh(_cad_path, max_faces=4000)
                _os.unlink(_cad_path)
                st.session_state[_payload_key] = _payload
                st.session_state[_sig_key] = _sig
                st.session_state[_name_key] = _up.name.rsplit(".", 1)[0]
            except Exception as _ce:
                st.session_state[_payload_key] = None
                st.error("Couldn't read that CAD (" + str(_ce) + "). STEP is the "
                         "most reliable export from SolidWorks; for STEP make sure "
                         "the cascadio package is installed in the deployment.")

        _payload = st.session_state.get(_payload_key)
        if not _payload:
            return

        _sz = _payload["size_mm"]
        _unit_note = ("" if _payload["unit_scale"] == 1.0 else
                      " · auto-scaled ×{:g} (looked like {})".format(
                          _payload["unit_scale"],
                          "metres" if _payload["unit_scale"] == 1000 else "inches"))
        _szu = [units_mod.from_metric(_v, "mm") for _v in _sz]
        st.markdown(
            f'<p class="hint">Loaded <b>{_payload["triangles"]} triangles</b>, '
            f'bounding box <b>{_szu[0]:.0f}×{_szu[1]:.0f}×{_szu[2]:.0f} {units_mod.label("mm")}</b>'
            f'{_unit_note}. Set where it sits and which way is up, then add it.</p>',
            unsafe_allow_html=True)

        _cc = st.columns([3, 2])
        _cad_name = _cc[0].text_input(
            "Part name", key=f"{key_prefix}_cad_name",
            value=st.session_state.get(_name_key, f"{_label} part"))
        _cad_axis = _cc[1].selectbox(
            "Up axis in CAD", ["z_up", "y_up", "x_up"],
            key=f"{key_prefix}_cad_axis",
            help="Which axis points UP in your CAD. SolidWorks is often Y-up; if "
                 "the part lies on its side, switch this.")

        _dx, _dy, _dz = _subsystem_default_placement(subsys_key)
        _cp = st.columns(4)
        _cad_x = unum(_cp[0], "Centre x (mm)", -1500, 1500, _dx, "mm",
                       step=10.0, key=f"{key_prefix}_cad_x")
        _cad_y = unum(_cp[1], "Centre y (mm)", -900, 900, _dy, "mm",
                       step=10.0, key=f"{key_prefix}_cad_y")
        _cad_z = unum(_cp[2], "Centre z (mm)", 0, 1500, _dz, "mm",
                       step=10.0, key=f"{key_prefix}_cad_z")
        _cad_yaw = _cp[3].number_input("Yaw °", -180.0, 180.0, value=0.0,
                                       step=15.0, key=f"{key_prefix}_cad_yaw")
        st.caption("Pre-placed where this subsystem sits on the car — nudge to "
                   "line it up exactly.")

        if st.button(f"Add to car ({_label})", key=f"{key_prefix}_cad_add",
                     type="primary"):
            _ax = st.session_state.get(f"{key_prefix}_cad_axis", "z_up")
            _sx, _sy, _sz2 = _sz
            if _ax == "y_up":
                _L, _W, _H = _sx, _sz2, _sy
            elif _ax == "x_up":
                _L, _W, _H = _sz2, _sy, _sx
            else:
                _L, _W, _H = _sx, _sy, _sz2
            st.session_state.car3d_custom_parts.append(dict(
                name=(_cad_name.strip() or f"{_label} part"), subsys=subsys_key,
                shape="mesh", mesh=_payload, axis_map=_ax,
                yaw_deg=float(_cad_yaw), mesh_scale=1.0,
                x_mm=float(_cad_x), y_mm=float(_cad_y), z_mm=float(_cad_z),
                l_mm=float(_L), w_mm=float(_W), h_mm=float(_H)))
            st.session_state.car3d_focus = subsys_key
            st.session_state.pop(_sig_key, None)
            st.success(f"Added to the full-car model under **{_label}**. "
                       "Open the 3D Model tab to see it placed.")
            st.rerun()

        # Show what this subsystem already has on the car, with quick removal.
        _mine = [(_i, _p) for _i, _p in
                 enumerate(st.session_state.car3d_custom_parts)
                 if _p.get("subsys") == subsys_key]
        if _mine:
            st.markdown('<p class="hint" style="margin:8px 0 2px;">On the car for '
                        f'<b>{_label}</b>:</p>', unsafe_allow_html=True)
            for _idx, _p in _mine:
                _r = st.columns([6, 1])
                _r[0].caption(f"• {_p.get('name', 'part')}")
                if _r[1].button("✕", key=f"{key_prefix}_rm_{_idx}",
                                help="Remove from the car"):
                    st.session_state.car3d_custom_parts.pop(_idx)
                    st.rerun()


# ========================================================================== #
#  Manufacturing Process Library  (shared Excel/CSV knowledge base)
# ========================================================================== #
#  Lives inside every subsystem tab except Cost/BOM. The team's shared workbook
#  (process_library.xlsx, next to project.json) is read once on first use and
#  cached; typing a component/process filters it down to relevant articles —
#  each with a one-line summary so you click the right one — scoped to this
#  subsystem's pool plus cross-team "general" rows. Anyone can add a row, which
#  is written straight back to disk so the next teammate sees it.

def _proclib_load(force=False):
    """Load (and cache in session) the shared process library DataFrame."""
    if force or "proclib_df" not in st.session_state:
        try:
            st.session_state.proclib_df = proclib_mod.load_library()
        except Exception as _e:
            st.session_state.proclib_df = proclib_mod.seed_dataframe()
            st.session_state.proclib_load_err = str(_e)
    # Always overwrite seed rows with current canonical URLs so stale cached
    # files or session state can never surface old / broken links.
    try:
        st.session_state.proclib_df = proclib_mod._apply_seed_links(
            st.session_state.proclib_df)
    except Exception:
        pass
    return st.session_state.proclib_df


def _proclib_chip_words(df, subsystem_key, n=6):
    """A handful of real example terms drawn from THIS pool, for one-tap chips.

    New members often don't know the vocabulary to type. We seed the chips with
    actual terms from their own subsystem's articles so the very first tap lands
    on something relevant. We prefer the most *distinctive* word in each
    component name (skipping generic leads like "Brake" / "Any") so the chips
    span the pool instead of all starting with the same word.
    """
    try:
        pool = proclib_mod.filter_library(df, "", subsystem=subsystem_key,
                                           include_general=False)
    except Exception:
        pool = df.iloc[0:0]

    _generic = {"any", "brake", "the", "a", "an"}
    words = []
    seen = set()
    for _i in range(len(pool)):
        comp = str(pool.iloc[_i]["Component"]).strip()
        head = comp.split("/")[0].strip()
        if not head:
            continue
        toks = [t for t in head.split() if t]
        # Pick the first non-generic token; fall back to the leading token.
        pick = next((t for t in toks if t.lower() not in _generic), toks[0])
        key = pick.lower()
        if key in seen:
            continue
        seen.add(key)
        words.append(pick)
        if len(words) >= n:
            break
    return words


def _render_proclib_questionnaire(df, subsystem_key, *, key_prefix):
    """A tap-only 'What are you developing?' flow for a subsystem.

    Two quick questions, both answered by tapping (no typing, no vocabulary
    needed): (1) which component are you making? — options are the real parts in
    this subsystem's pool; (2) optionally, which process/approach? — options are
    the processes the library actually has for that part. We then show the
    matching article cards. This is the gentlest possible on-ramp for a brand-new
    member who doesn't yet know what to search for.
    """
    _label = proclib_mod.SUBSYSTEM_LABELS.get(subsystem_key, subsystem_key)
    _comps = proclib_mod.components_for(df, subsystem_key, include_general=False)
    if not _comps:
        return

    with st.expander("🧭  Not sure where to start? Tell us what you're making",
                     expanded=False):
        st.markdown(
            '<p class="hint" style="margin:0 0 6px;">Answer one or two quick '
            "questions \u2014 just tap \u2014 and we'll pull up exactly the "
            f"resources for what you're building in <b>{_label}</b>. No need to "
            "know the right words to search for.</p>",
            unsafe_allow_html=True)

        _ckey = f"{key_prefix}_quiz_comp"
        _comp = st.radio(
            "**1. What are you developing or manufacturing?**",
            ["\u2014 pick one \u2014"] + _comps,
            key=_ckey, index=0)

        if _comp and _comp != "\u2014 pick one \u2014":
            _procs = proclib_mod.processes_for(df, subsystem_key, _comp,
                                               include_general=False)
            _proc_choice = None
            if len(_procs) > 1:
                _proc_choice = st.radio(
                    "**2. Which approach are you leaning toward?** "
                    "(optional \u2014 pick *Show me everything* if unsure)",
                    ["Show me everything"] + _procs,
                    key=f"{key_prefix}_quiz_proc", index=0)
                if _proc_choice == "Show me everything":
                    _proc_choice = None

            _rows = proclib_mod.rows_for(df, subsystem_key, _comp, _proc_choice,
                                         include_general=False)
            st.markdown(
                f'<p class="hint" style="margin:8px 0 4px;">Here\u2019s what the '
                f"library has for <b>{_comp}</b>"
                + (f" \u00b7 <i>{_proc_choice}</i>" if _proc_choice else "")
                + f" \u2014 {len(_rows)} resource"
                + ("s" if len(_rows) != 1 else "") + ":</p>",
                unsafe_allow_html=True)
            _proclib_render_cards(_rows, show_subsystem=False)

            st.markdown(
                '<p class="hint" style="margin:6px 0 0;">Don\u2019t see your '
                "exact part? Use the search box below, or add the resource you "
                "wish existed at the bottom of this panel.</p>",
                unsafe_allow_html=True)


def _proclib_render_cards(res, *, show_subsystem):
    """Render article rows as cards: bold component·process, 2-sentence summary,
    tagged link. Shared by the questionnaire, browse, and search paths so every
    link is presented identically (and always with its summary)."""
    if len(res) == 0:
        return
    for _i in range(len(res)):
        _row = res.iloc[_i]
        _comp = str(_row["Component"]).strip() or "\u2014"
        _proc = str(_row["Process"]).strip()
        _summ = str(_row["Summary"]).strip()
        _link = str(_row["Link"]).strip()
        _rsub = str(_row["Subsystem"]).strip().lower()
        _rsub_lbl = proclib_mod.SUBSYSTEM_LABELS.get(_rsub, _rsub)
        _head = f"**{_comp}**" + (f" \u00b7 {_proc}" if _proc else "")
        _tagline = (f'<span class="hint">[{_rsub_lbl}]</span> '
                    if (show_subsystem or _rsub == "general") else "")
        st.markdown(_tagline + _head, unsafe_allow_html=True)
        # Every link carries its 1-2 sentence summary, right above it.
        if _summ:
            st.markdown(
                f'<p class="hint" style="margin:2px 0 2px;">{_summ}</p>',
                unsafe_allow_html=True)
        else:
            st.markdown('<p class="hint" style="margin:2px 0 2px; '
                        'font-style:italic;">(No summary yet \u2014 add one so '
                        "teammates know what this covers.)</p>",
                        unsafe_allow_html=True)
        if _link:
            st.markdown(f"[Open resource \u2197]({_link})")
        st.markdown(
            '<hr style="margin:6px 0; border:none; '
            'border-top:1px solid rgba(128,128,128,.18);">',
            unsafe_allow_html=True)


def _mb_disclaimer_banner():
    """A permanent, always-on banner shown ABOVE the myth-buster / sanity-check
    input — rendered unconditionally on every run (never tied to a button
    click), so the 'validate in the real tools' reminder is always visible.

    Defined here, ABOVE the render functions that call it, because Streamlit
    executes this file top-to-bottom every run and the sanity-check surfaces are
    invoked before the interpreter would reach a later definition.

    Uses st.warning (a native Streamlit component) rather than raw HTML so it
    cannot be hidden by page CSS or stripped by the markdown sanitiser.
    """
    st.warning(
        "⚠️ **The hour before ANSYS, SolidWorks & MATLAB.** This is a fast, "
        "deterministic **screening** tool — it does **not** run FEA, CFD or a "
        "full vehicle sim. Always validate anything you'll design, cut, order "
        "or sign off in the real tools — **ANSYS/CFD** (structural, thermal, "
        "flow), **SolidWorks** (geometry, fit, mass), **MATLAB/Simulink** "
        "(lap-time, dynamics) — and confirm rule limits against the current "
        "season's official rulebook.")


def render_myth_check(subsystem_key, *, key_prefix, context=None,
                      placeholder=None):
    """Generic inline 'sanity-check a claim' box, wired to the deterministic
    myth-buster and (optionally) a live result context for this subsystem.

    Same engine and plain-language output as the brakes 'Bust it →' button, so any
    tab can let a member test an assumption against real numbers in one line —
    without leaving the tab or opening the full Myth-buster view. `context` is the
    optional live-result dict the rules can check the claim against; None falls back
    to the physics/rule answer.
    """
    _ph = placeholder or "e.g. a common assumption you want to sanity-check"
    _mb_disclaimer_banner()
    _c = st.columns([3, 1])
    _claim = _c[0].text_input(
        f"Sanity-check a {subsystem_key.replace('-', ' ')} assumption",
        key=f"{key_prefix}_myth_claim", placeholder=_ph,
        label_visibility="visible")
    _go = _c[1].button("Bust it →", key=f"{key_prefix}_myth_go",
                       help="Check this claim against the deterministic myth-buster "
                            "(and your live numbers where available). No AI.")
    _state_key = f"{key_prefix}_myth_result"
    if _go and _claim.strip():
        try:
            from suspension import mythbuster as _mb
            # Map the tab's subsystem key onto the reasoner's discipline ids so
            # the general-knowledge fallback prioritises the right channel. Only
            # attach the hint when it won't disturb a live-context dict the rules
            # need (we pass it as a separate arg via a small wrapper dict).
            _disc_hint = {"brakes": "brakes", "aero": "aerodynamics",
                          "aerodynamics": "aerodynamics", "cooling": "cooling",
                          "electrics": "electrics", "powertrain": "powertrain",
                          "chassis": "chassis", "suspension": "suspension",
                          "tyre": "suspension", "tire": "suspension"}.get(
                              subsystem_key, None)
            _ctx = context
            if _disc_hint and context is None:
                _ctx = {"_discipline": _disc_hint}
            elif _disc_hint and isinstance(context, dict) \
                    and "_discipline" not in context:
                _ctx = dict(context)
                _ctx["_discipline"] = _disc_hint
            _res = _mb.check(_claim, context=_ctx)
            _vraw = getattr(_res, "verdict", "unknown")
            _v = getattr(_vraw, "value", _vraw)
            # Capture what was sanity-checked so the Documentation report can
            # list the assumptions this member busted in this subsystem.
            _verdict_label = {"myth": "MYTH (false)", "true": "TRUE",
                              "depends": "DEPENDS", "unknown": "no match"}.get(
                                  _v, str(_v))
            record_activity(subsystem_key, "myth",
                            f"\u201c{_claim.strip()}\u201d \u2192 {_verdict_label}")
            # Persist so the verdict (and its disclaimer) survive Streamlit
            # reruns instead of vanishing the moment the page re-renders.
            st.session_state[_state_key] = {"v": _v, "expl": _res.explanation}
        except Exception as _me:
            st.session_state.pop(_state_key, None)
            st.warning(f"Couldn't run the myth-buster: {_me}")

    # Render the persisted verdict every run, with the validation disclaimer
    # attached directly beneath it so the "validate in the real tools" note is
    # always alongside the outcome.
    _saved = st.session_state.get(_state_key)
    if _saved:
        _v = _saved["v"]
        _fn = {"myth": st.error, "true": st.success,
               "depends": st.warning}.get(_v, st.info)
        _head = {"myth": "❌ Not true for your setup",
                 "true": "✅ True — checks out",
                 "depends": "⚠️ It depends — worth a closer look",
                 "unknown": "Couldn't match that to a known check"}.get(_v, _v)
        _fn(f"**{_head}**\n\n{_saved['expl']}")


def render_provisional_note(is_example, verdict, detail=""):
    """Shared 'this is example data, not your car yet' banner.

    A verdict computed on default/placeholder inputs shouldn't alarm a member who
    hasn't entered their own numbers. When `is_example` is True this shows a neutral
    provisional note instead of a hard pass/fail and returns True (caller then skips
    its own verdict banner); otherwise returns False.
    """
    if not is_example:
        return False
    st.info(f"▶ Provisional (example numbers): would be **{verdict}**"
            + (f" — {detail}" if detail else "")
            + ". Enter your own inputs to check your actual subsystem — nothing here "
              "is your car yet.")
    return True


_ACTIVITY_KEY = "_kinematik_activity_log"


def record_activity(subsystem, kind, summary, *, detail=None):
    """Record one thing the user did in a subsystem, for the Documentation report.

    ``kind`` is a short category ("myth", "material", "condition", "calculation",
    …). ``summary`` is a one-line human description; ``detail`` is optional extra
    text. Entries are de-duplicated (same subsystem+kind+summary won't pile up on
    reruns) and time-stamped, kept in session_state so the per-subsystem report
    can list exactly what was done — myths busted, materials chosen, conditions
    applied, calculations run — without each tab re-implementing capture.
    """
    import datetime as _dt
    try:
        _log = st.session_state.setdefault(_ACTIVITY_KEY, {})
        _rows = _log.setdefault(str(subsystem), [])
        _sig = (str(kind), str(summary))
        for _r in _rows:
            if (_r.get("kind"), _r.get("summary")) == _sig:
                _r["ts"] = f"{_dt.datetime.now():%Y-%m-%d %H:%M}"
                _r["count"] = _r.get("count", 1) + 1
                if detail:
                    _r["detail"] = detail
                return
        _rows.append({
            "kind": str(kind),
            "summary": str(summary),
            "detail": detail,
            "ts": f"{_dt.datetime.now():%Y-%m-%d %H:%M}",
            "count": 1,
        })
    except Exception:
        pass  # activity capture must never break a tab


def get_activity(subsystem):
    """Return the recorded activity rows for one subsystem (newest last)."""
    try:
        return list(st.session_state.get(_ACTIVITY_KEY, {}).get(
            str(subsystem), []))
    except Exception:
        return []


_ACTIVITY_KIND_HEADINGS = [
    ("myth", "Assumptions sanity-checked (myth-buster)"),
    ("material", "Materials used"),
    ("condition", "Conditions applied"),
    ("calculation", "Calculations run"),
    ("optimisation", "Optimisations run"),
    ("note", "Other actions"),
]


def _activity_sections(subsystem):
    """Turn recorded activity into report ``extra_sections`` — a list of
    (heading, [markdown lines]) grouped by kind, in a sensible fixed order.
    Returns [] if nothing was recorded, so the report simply omits it."""
    rows = get_activity(subsystem)
    if not rows:
        return []
    by_kind = {}
    for r in rows:
        by_kind.setdefault(r.get("kind", "note"), []).append(r)
    sections = []
    seen_kinds = set()
    for kind, heading in _ACTIVITY_KIND_HEADINGS:
        group = by_kind.get(kind)
        if not group:
            continue
        seen_kinds.add(kind)
        lines = []
        for r in group:
            _c = r.get("count", 1)
            _times = f" _(\u00d7{_c})_" if _c and _c > 1 else ""
            _dtl = f" — {r['detail']}" if r.get("detail") else ""
            _ts = f"  \u00b7 {r['ts']}" if r.get("ts") else ""
            lines.append(f"- {r.get('summary','')}{_dtl}{_times}{_ts}")
        sections.append((heading, lines))
    # any kinds we didn't have an explicit heading for
    for kind, group in by_kind.items():
        if kind in seen_kinds:
            continue
        lines = [f"- {r.get('summary','')}" for r in group]
        sections.append((kind.title(), lines))
    return sections


def render_subsystem_documentation(subsystem_key, *, key_prefix,
                                   extra_sections=None, title_name=None):
    """Generic per-subsystem Documentation view: PDF report + optional handover log.

    Every subsystem publishes the same shape of data to the INTEGRATION ledger
    (mass, CG, loads, thermal, rationale, owner...), so ONE helper builds a clean
    report for ANY of them — no per-tab copy-paste. A tab calls this with its
    subsystem key; it assembles the declared ledger interface (only fields actually
    filled), rationale/owner/estimate flag, any live cross-team findings touching
    this subsystem, plus any `extra_sections` the tab passes — a list of
    (heading, [lines]) for results that don't live in the ledger. It then offers a
    PDF + Markdown download and, if chosen, records the report in the Handover via
    the same log_decision_now used everywhere else.

    This is the streamline-the-team feature generalised: a member finishes their
    analysis and captures it — for their binder and for next year — without leaving
    the tab or hand-writing notes.
    """
    _name = title_name or subsystem_key.replace("-", " ").title()

    # Auto-captured activity (myths busted, materials, conditions, calculations)
    # is appended after any sections the tab explicitly passed, so the report
    # reflects everything the user actually did in this subsystem this session.
    _auto_sections = _activity_sections(subsystem_key)
    _all_extra = list(extra_sections or []) + _auto_sections

    def _build_md():
        import datetime as _dt
        L = [_report_title(f"{_name} Subsystem Report"),
             f"_Generated {_dt.datetime.now():%Y-%m-%d %H:%M} from KinematiK._", ""]
        try:
            _led = interfaces_mod.IntegrationLedger.from_dict(
                st.session_state.get("ledger", {}) or {})
            _it = _led.get(subsystem_key)
        except Exception:
            _led, _it = None, None
        if _it is not None and _it.declared_fields():
            L.append("## Declared to INTEGRATION")
            for _f in _it.declared_fields():
                _lbl = interfaces_mod.FIELD_LABELS.get(_f, (_f, ""))[0]
                L.append(f"- {_lbl}: "
                         f"**{interfaces_mod._fmt_val(_f, getattr(_it, _f))}**")
            if _it.is_estimate:
                L.append("- _Marked ESTIMATE — placeholder data, not yet confirmed._")
            if getattr(_it, "rationale", ""):
                L.append(f"- Rationale: {_it.rationale}")
            if getattr(_it, "owner", ""):
                L.append(f"- Owner: {_it.owner}")
            if getattr(_it, "updated_on", ""):
                L.append(f"- Last updated: {_it.updated_on}")
            L.append("")
        for _heading, _lines in _all_extra:
            if _lines:
                L.append(f"## {_heading}")
                L.extend(_lines)
                L.append("")
        if _led is not None:
            try:
                _finds = interfaces_mod.findings_for(
                    _led.check_all(), subsystem_key)
                if _finds:
                    L.append("## Cross-team checks (live)")
                    for _fd in _finds:
                        _sv = getattr(_fd.severity, "value", _fd.severity)
                        L.append(f"- [{str(_sv).upper()}] {_fd.message}")
                    L.append("")
            except Exception as _cx_e:
                # A handover that silently OMITS the cross-team checks reads as
                # "no findings" — worse than admitting they couldn't run.
                L.append("## Cross-team checks (live)")
                L.append(f"- [WARNING] Could not compute live cross-team checks "
                         f"for this handover ({type(_cx_e).__name__}). Re-open "
                         f"Integration and re-export before relying on this "
                         f"document.")
                L.append("")
        if len(L) <= 3:
            L.append(f"_No {_name.lower()} results recorded yet — work through this "
                     f"subsystem's views and publish to INTEGRATION first, then come "
                     f"back here to generate the report._")
        return "\n".join(L)

    _md = _build_md()
    with st.expander("Preview the report", expanded=False):
        st.markdown(_md)

    _mode = st.radio(
        "What should this do?",
        [f"Just create a PDF for the {_name.lower()} subsystem",
         "Create the PDF **and** record it in the Handover"],
        key=f"{key_prefix}_doc_mode")

    _cols = st.columns([2, 3])
    _safe = subsystem_key.replace("-", "_")
    _pdf_ok = False
    try:
        import tempfile as _tf3
        import os as _os3
        _pdf_path = _os3.path.join(_tf3.gettempdir(), f"{_report_slug()}_{_safe}_report.pdf")
        project_mod.render_pdf(_md, _pdf_path)
        with open(_pdf_path, "rb") as _pf:
            _pdf_bytes = _pf.read()
        _pdf_ok = True
    except Exception as _pe:
        _cols[0].warning(f"PDF unavailable: {_pe}")

    if _pdf_ok:
        _cols[0].download_button(
            f"⬇ {_name} report (.pdf)", _pdf_bytes,
            file_name=f"{_report_slug()}_{_safe}_report.pdf", mime="application/pdf",
            width='stretch', key=f"{key_prefix}_doc_pdf")
        _cols[1].download_button(
            f"⬇ {_name} report (.md)", _md.encode("utf-8"),
            file_name=f"{_report_slug()}_{_safe}_report.md", mime="text/markdown",
            width='stretch', key=f"{key_prefix}_doc_md")

    if _mode.startswith("Create the PDF **and**"):
        if st.button("✓ Record this report in the Handover",
                     key=f"{key_prefix}_doc_log"):
            _ok = log_decision_now(
                subsystem_key, f"{_name} subsystem report generated",
                _md, author=subsystem_key)
            if _ok:
                st.success("Recorded in the Handover — visible in the Weight & "
                           "Handover tab and carried into the season handover report.")
            else:
                st.warning("Couldn't write to the Handover log (backend offline) — "
                           "the PDF above is still yours to download.")



# ==========================================================================
#  PER-FEATURE DOCUMENTATION  →  INTEGRATION DOCUMENT LEDGER
#
#  The subsystem-level Documentation panel above answers "what did the
#  SUSPENSION team do". This block answers the finer-grained question the
#  garage actually asks while working: "I just ran a calc / a sim / used a
#  tool — capture THAT, for THIS feature."
#
#  Two things are added, both purely additive (nothing above changes):
#
#   1. record_feature_activity(feature, kind, summary, ...) — the same idea
#      as record_activity(), but keyed by FEATURE id (kinematics, roll,
#      forge, genesis_fc, …) instead of subsystem. Every feature still maps
#      to an owning subsystem (_FEATURE_SUBSYS), so a feature's captured work
#      ALSO flows into that subsystem's existing report + ledger paths — the
#      finer key is a superset, never a replacement.
#
#   2. render_feature_documentation(feature) — a compact panel that gives the
#      user exactly the fork you described:
#         • "Download the PDF for just this feature" — this feature's
#           calculations / simulations only, nothing else; or
#         • "Commit to the Integration Ledger" — folds this feature's block
#           into ONE persistent, comprehensive cross-subsystem document that
#           accumulates alongside every other committed feature and every
#           other subsystem. build_integration_document() renders that whole
#           thing as a single grouped PDF.
#
#  The integration document ledger persists through the SAME shared-store
#  path as the interface ledger (publish_ledger / save_store), so a commit
#  survives a restart and is visible team-wide.
# ==========================================================================

# --- Feature → owning subsystem -------------------------------------------- #
# Derived from _ROLE_TABS (which team works in which tab). Where a tab is used
# by several teams we assign the PRIMARY owner; shared/spine tabs map to a
# neutral "integration" bucket so their captures still land somewhere sane.
_FEATURE_SUBSYS = {
    # suspension / dynamics
    "kinematics": "suspension", "roll": "suspension", "compliance": "suspension",
    "flexgen": "suspension", "tire": "suspension", "thermic": "suspension",
    "forge": "suspension", "stochastic": "suspension", "genesis": "suspension",
    "genesis_fc": "suspension", "morph": "suspension", "omni": "suspension",
    "setup": "suspension", "laptime": "suspension", "ghost": "suspension",
    "phantom_env": "suspension",
    # aero
    "aero": "aerodynamics",
    # powertrain
    "ev": "powertrain",
    # electrics
    "accum": "electrics", "pcb": "electrics", "tractive": "electrics",
    # Data Acquisition had no mapping at all. An unmapped feature still commits,
    # but build_integration_document() falls back to the "integration" bucket —
    # so the DAQ plan appeared under Integration rather than with the electrics
    # work it belongs to, in the one document a judge reads end to end.
    "daq": "electrics",
    "fusebox": "electrics",
    # brakes
    "brakes": "brakes",
    # chassis
    "teamfit": "chassis", "frames": "chassis", "weight": "chassis",
    # cooling / dfmea live with whoever owns them; dfmea is cross-cutting
    "dfmea": "powertrain",
    # cross-cutting / shared spine → integration bucket
    "integration": "integration", "validation": "integration",
    "proof": "integration", "saboteur": "integration", "phantom": "integration",
    "earshot": "integration", "registry": "integration", "analytics": "integration",
    "model3d": "integration", "docs": "integration", "notes": "integration",
    "cost": "cost",
}


def _feature_subsys(feature):
    """Owning subsystem key for a feature id (falls back to 'integration')."""
    return _FEATURE_SUBSYS.get(str(feature), "integration")


def _feature_label(feature):
    """Human 'emoji Label' for a feature id, from _TAB_META; id itself if unknown."""
    _m = _TAB_META.get(str(feature))
    if _m:
        return f"{_m[0]} {_m[1]}"
    return str(feature).replace("_", " ").title()


# --- Per-feature activity capture ------------------------------------------ #
_FEATURE_ACTIVITY_KEY = "_kinematik_feature_activity_log"


def record_feature_activity(feature, kind, summary, *, detail=None,
                            subsystem=None):
    """Record one thing the user did IN A SPECIFIC FEATURE (a calc, a sim, a
    tool run), for that feature's own documentation.

    Mirrors record_activity() but keyed by feature id. It ALSO forwards to
    record_activity() against the feature's owning subsystem, so nothing that
    already reads subsystem activity (the subsystem report, the ledger) loses
    anything — the feature log is strictly finer-grained, never a detour.

    Never raises: telemetry must not break a feature.
    """
    import datetime as _dt
    _feat = str(feature)
    _sub = subsystem or _feature_subsys(_feat)
    # 1) fine-grained, per-feature
    try:
        _log = st.session_state.setdefault(_FEATURE_ACTIVITY_KEY, {})
        _rows = _log.setdefault(_feat, [])
        _sig = (str(kind), str(summary))
        _hit = None
        for _r in _rows:
            if (_r.get("kind"), _r.get("summary")) == _sig:
                _hit = _r
                break
        if _hit is not None:
            _hit["ts"] = f"{_dt.datetime.now():%Y-%m-%d %H:%M}"
            _hit["count"] = _hit.get("count", 1) + 1
            if detail:
                _hit["detail"] = detail
        else:
            _rows.append({
                "kind": str(kind), "summary": str(summary), "detail": detail,
                "subsystem": _sub,
                "ts": f"{_dt.datetime.now():%Y-%m-%d %H:%M}", "count": 1,
            })
    except Exception:
        pass
    # 2) roll up into the owning subsystem's existing log too
    try:
        record_activity(_sub, kind, summary, detail=detail)
    except Exception:
        pass


def get_feature_activity(feature):
    """Recorded rows for one feature (oldest→newest). Never raises."""
    try:
        return list(st.session_state.get(_FEATURE_ACTIVITY_KEY, {}).get(
            str(feature), []))
    except Exception:
        return []


def _feature_activity_sections(feature):
    """This feature's captured work as report sections — same grouping/order as
    the subsystem version, so a feature PDF reads like a subsystem one but
    scoped to the single tool. [] when nothing was captured.

    Two sources, in order: the RESULTS the generic capture layer lifted off the
    feature's own metrics and verdict banners (the numbers), then the activity
    log (what the member did). Results lead because a document that opens with
    "Ran a calculation" and no figures is what made these reports useless.

    `_captured_result_sections` is defined much later in this file; resolving it
    through globals() at call time keeps the forward reference safe, the same
    way the auto-doc bridge reaches record_feature_activity.
    """
    sections = []
    try:
        _cap = globals().get("_captured_result_sections")
        if _cap is not None:
            sections.extend(_cap(feature))
    except Exception:
        pass       # documentation must never break a feature

    rows = get_feature_activity(feature)
    if not rows:
        return sections
    by_kind = {}
    for r in rows:
        by_kind.setdefault(r.get("kind", "note"), []).append(r)
    # NB: append to `sections`, do NOT re-bind it — the captured result sections
    # gathered above must survive.
    seen = set()
    for kind, heading in _ACTIVITY_KIND_HEADINGS:
        group = by_kind.get(kind)
        if not group:
            continue
        seen.add(kind)
        lines = []
        for r in group:
            _c = r.get("count", 1)
            _times = f" _(\u00d7{_c})_" if _c and _c > 1 else ""
            _dtl = f" — {r['detail']}" if r.get("detail") else ""
            _ts = f"  \u00b7 {r['ts']}" if r.get("ts") else ""
            lines.append(f"- {r.get('summary','')}{_dtl}{_times}{_ts}")
        sections.append((heading, lines))
    for kind, group in by_kind.items():
        if kind in seen:
            continue
        sections.append((kind.title(),
                         [f"- {r.get('summary','')}" for r in group]))
    return sections


_BUILD_STAMP = None


def _source_fingerprint(root):
    """Eight hex digits over streamlit_app.py and every .py under ui/, suspension/ and powertrain/ (paths and
    contents, in sorted order).

    The stamp used to hash streamlit_app.py alone. Six updates to ui/ and suspension/ then changed what a report
    said while its header kept the same 'build b5b6f170': the one line meant to tell an old deployment from a new
    one could not.
    """
    import hashlib
    h = hashlib.sha256()
    files = [os.path.join(root, "streamlit_app.py")]
    for sub in ("ui", "suspension", "powertrain"):
        for d, _dirs, names in os.walk(os.path.join(root, sub)):
            files += [os.path.join(d, n) for n in names if n.endswith(".py")]
    for path in sorted(files):
        if os.path.isfile(path):
            h.update(os.path.relpath(path, root).replace(os.sep, "/").encode())
            with open(path, "rb") as fh:
                h.update(fh.read())
    return h.hexdigest()[:8]


def _build_stamp():
    """A short fingerprint of the running source (see _source_fingerprint), for report headers.

    Exists because a report that LOOKS out of date and a deployment that IS out
    of date are indistinguishable from the PDF alone. A DAQ export arrived
    showing the old "40 rows x 7 cols" table description after the fix had
    shipped, and there was no way to tell from the document whether the fix was
    broken or simply not deployed — those need very different responses, and
    guessing wrong wastes a day either way.

    Content hash, not a version constant: a constant is something you have to
    remember to bump, and the whole point is to survive someone forgetting.
    Falls back to the file's mtime, then to nothing at all — a missing stamp
    must never cost anyone a report.
    """
    global _BUILD_STAMP
    if _BUILD_STAMP is not None:
        return _BUILD_STAMP
    _BUILD_STAMP = ""
    try:
        _BUILD_STAMP = "build " + _source_fingerprint(
            os.path.dirname(os.path.abspath(__file__)))
    except Exception:
        try:
            _BUILD_STAMP = "build " + _dt.datetime.fromtimestamp(
                os.path.getmtime(os.path.abspath(__file__))).strftime("%m%d-%H%M")
        except Exception:
            _BUILD_STAMP = ""
    return _BUILD_STAMP


#: Fallback when no workspace name and no team name are available. Blank, on
#: purpose — an unnamed report is headed "Kinematics Feature Report", which is
#: true, rather than a placeholder someone else's team has to notice and edit.
_ORG_NAME_FALLBACK = ""

#: Legacy default that used to be baked into ProjectStore. Treated as "unset"
#: so an existing project.json created before this change does not keep
#: stamping one team's name onto another team's documents.
_LEGACY_TEAM_NAME = "Elbee Racing"


def _report_org_name():
    """The organisation name that heads every exported document.

    Resolution order:

      1. `store.team_name`, when the team has actually set one. This is the
         "Team" box under Handover, and it is the more DELIBERATE answer — a
         member typed it.
      2. The active WORKSPACE name — correct without anyone configuring
         anything, which is what makes the tool usable by a team that has just
         signed up.
      3. Nothing — the report is headed by its own title.

    The order matters more than it looks. The Team box is SEEDED from the
    workspace name, so on a fresh workspace both answers agree and (2) is what
    a new team sees. But once someone edits that box, letting the workspace win
    would silently discard their edit — the field would look broken, which is a
    worse bug than the one this whole change is fixing.

    This used to be the literal string "Elbee Racing" in four report builders.
    That is fine for one team and fatal for every other: a Michigan team's
    design-review PDF arrived headed with a California team's name, so the tool
    could not be handed to anyone without its author in the loop.

    Never raises: a report must not fail because a name could not be resolved.
    """
    try:
        _tn = " ".join(str(get_store().team_name or "").split())
        # The legacy baked-in default counts as unset, so an existing
        # project.json from before this change does not keep stamping one
        # team's name onto another team's documents.
        if _tn and _tn != _LEGACY_TEAM_NAME:
            return _tn
    except Exception:
        pass
    try:
        _ctx = _active_workspace_ctx()
        _ws = getattr(getattr(_ctx, "workspace", None), "name", "") or ""
        _ws = " ".join(str(_ws).split())
        # "Personal"/"Sandbox" workspaces are plumbing, not an organisation.
        if _ws and _ws.lower() not in ("personal", "sandbox", "default",
                                       "my workspace", "untitled"):
            return _ws
    except Exception:
        pass
    return _ORG_NAME_FALLBACK


def _report_title(suffix):
    """A document H1: "<org> — <suffix>", or just "<suffix>" when unnamed."""
    _org = _report_org_name()
    return f"# {_org} — {suffix}" if _org else f"# {suffix}"


def _report_slug():
    """Filename prefix for exported documents, e.g. "long_beach_racing".

    Downloads were named `elbee_feature_kinematics.pdf` regardless of who
    exported them, so a judge's folder collected a dozen files under one
    team's name. Falls back to "kinematik" rather than to any team's name.
    """
    try:
        _s = re.sub(r"[^a-z0-9]+", "_", _report_org_name().lower()).strip("_")
        return _s[:40] or "kinematik"
    except Exception:
        return "kinematik"


def _feature_report_md(feature):
    """Full Markdown for ONE feature's document: header + this feature's
    captured calculations/simulations. Self-contained (no ledger interface
    block — that's a subsystem-level concept), so it's exactly 'the PDF for
    just this feature'."""
    import datetime as _dt
    _lbl = _feature_label(feature)
    _sub = _feature_subsys(feature)
    _subname = _VC_LABEL.get(_sub, _sub.replace("-", " ").title())
    L = [_report_title(f"{_lbl} Feature Report"),
         f"_Generated {_dt.datetime.now():%Y-%m-%d %H:%M} from KinematiK "
         f"{_build_stamp()} · {_subname} subsystem._", ""]
    _secs = _feature_activity_sections(feature)
    if not _secs:
        L.append(f"_No calculations or simulations captured in {_lbl} yet — "
                 f"run something in this tool and it will be documented here "
                 f"automatically._")
        return "\n".join(L)
    for _heading, _lines in _secs:
        if _lines:
            L.append(f"## {_heading}")
            L.extend(_lines)
            L.append("")
    return "\n".join(L)


# --- The Integration Document Ledger (persistent, cross-subsystem) ---------- #
#  A dict on session_state, mirrored to the shared store so it is team-wide and
#  survives restarts:
#     { feature_id: {"label","subsystem","committed_on","md"} , ... }
#  Kept SEPARATE from st.session_state["ledger"] (the interface contract) so
#  the two never collide, but persisted the same way (save_store carries it).
_DOC_LEDGER_KEY = "_kinematik_integration_document"


def _doc_ledger():
    return st.session_state.setdefault(_DOC_LEDGER_KEY, {})


def _persist_doc_ledger():
    """Mirror the integration-document ledger to the shared store so a commit
    is team-wide and survives a restart. Best-effort — a persistence miss
    still leaves the commit live for this session."""
    try:
        _led = dict(_doc_ledger())
        st.session_state[_DOC_LEDGER_KEY] = _led
        _s = get_shared_store()
        # stash on the store object; save_store persists the store as usual
        _s.integration_document = _led
        return save_store(_s)
    except Exception:
        return False


def _load_doc_ledger_from_store():
    """Seed the session's integration-document ledger from the shared store on
    first use, so a teammate's commits (or a previous session's) are visible.
    Only fills when the session copy is empty, so it never clobbers a fresh
    commit made this run."""
    try:
        if _doc_ledger():
            return
        _s = get_shared_store()
        _saved = getattr(_s, "integration_document", {}) or {}
        if _saved:
            st.session_state[_DOC_LEDGER_KEY] = dict(_saved)
    except Exception:
        pass


def commit_feature_to_integration(feature):
    """Fold this feature's current document into the Integration Document
    ledger (create or update its entry) and persist. Returns True on success."""
    import datetime as _dt
    _feat = str(feature)
    _led = _doc_ledger()
    _led[_feat] = {
        "label": _feature_label(_feat),
        "subsystem": _feature_subsys(_feat),
        "committed_on": f"{_dt.datetime.now():%Y-%m-%d %H:%M}",
        "md": _feature_report_md(_feat),
    }
    st.session_state[_DOC_LEDGER_KEY] = _led
    return _persist_doc_ledger()


def _render_rationale_prompt(_feat, _lbl, _kp):
    """The "why did you run this" prompt, shown inside every feature's panel.

    Written as a sentence with blanks rather than a notes box. A blank textarea
    gets nothing from a team at 2am before a design review; finishing someone
    else's sentence is a far smaller act than composing your own.

    Two things keep the friction near zero:
      • The intent is a dropdown, so a valid entry costs one click.
      • The "I changed …" clause is PREFILLED from the widgets the member
        actually moved (see _ax_engage_cb). We never ask what the tool already
        knows — that would spend the one question they were willing to answer
        on something we could look up.

    Never raises: this is a documentation convenience attached to all 36
    feature tabs, and it must not be able to take one down.
    """
    try:
        _ss = st.session_state
        _existing = _rat.entries_for(_ss, _feat)
        _auto = _rat.describe_changes(_ss, _feat)

        _head = "✍️ Why did you run this?"
        if _existing:
            _head = f"✍️ Why did you run this? ({len(_existing)} note(s))"
        elif _auto:
            # Only nudge when they actually did something. A prompt on an
            # untouched tab is nagging, and nagging is how a feature like this
            # gets ignored everywhere including where it matters.
            _head = "✍️ Why did you run this? — you changed inputs, add a line"

        with st.expander(_head, expanded=False):
            st.caption(
                "One line now saves an hour in six months. The numbers survive "
                "in the report; the reason they were run does not, unless you "
                "write it here. Fill in as much or as little as you like — the "
                "dropdown alone is a valid note."
            )

            _c1, _c2 = st.columns([3, 2])
            _intent = _c1.selectbox(
                f"I ran {_lbl} to…", ["—"] + _rat.INTENTS,
                key=f"{_kp}_rat_intent")
            _author = _c2.text_input("Your name / initials",
                                     key=f"{_kp}_rat_author",
                                     placeholder="e.g. J. Doe")
            _detail = st.text_input(
                "…specifically (optional)", key=f"{_kp}_rat_detail",
                placeholder="e.g. front bump steer looked high after the "
                            "upright change")

            if _auto:
                st.caption(f"**You changed:** {_auto}")
            _changed = st.text_input(
                "I changed…", value=_auto, key=f"{_kp}_rat_changed",
                help="Prefilled from the inputs you actually moved. Edit it if "
                     "the interesting change was something else.")
            _why = st.text_input(
                "…because", key=f"{_kp}_rat_why",
                placeholder="e.g. we wanted camber recovery back without "
                            "raising the roll centre")
            _outcome = st.selectbox("Where that leaves us",
                                    ["—"] + _rat.OUTCOMES,
                                    key=f"{_kp}_rat_outcome")

            _b1, _b2 = st.columns([1, 3])
            if _b1.button("Save this note", key=f"{_kp}_rat_save",
                          width='stretch'):
                _e = _rat.add_entry(
                    _ss, _feat,
                    intent="" if _intent == "—" else _intent,
                    detail=_detail, changed=_changed, why_changed=_why,
                    outcome="" if _outcome == "—" else _outcome,
                    author=_author)
                if _e:
                    # Changes are consumed by the note, so the next run's
                    # prefill describes that run and not this one's leftovers.
                    _rat.clear_changes(_ss, _feat)
                    st.success("Saved — it's in this feature's report now.")
                    st.rerun()
                else:
                    # An empty row would still count as an answer wherever
                    # coverage is displayed, which turns the figure into a lie.
                    _b2.warning("Nothing to save yet — pick a reason or write "
                                "a line first.")

            if _existing:
                st.markdown("**Notes on this feature**")
                for _e in reversed(_existing[-5:]):
                    st.markdown(
                        f"- `{_e.get('when','')}` **{_e.get('author') or 'unattributed'}** — "
                        f"{_rat.sentence(_e, _lbl)}")
    except Exception:
        pass


def _hashlib_sig(payload: bytes) -> str:
    """Short content signature for cached export artefacts.

    Used to invalidate a cached feature PDF when the underlying report
    markdown changes, so a member never downloads a stale document. blake2b
    with a small digest is stdlib and costs microseconds on report-sized
    payloads; hashlib itself is already imported all over this file.
    """
    import hashlib as _hl
    return _hl.blake2b(payload, digest_size=8).hexdigest()


def render_feature_documentation(feature, *, key_prefix=None):
    """Compact per-feature documentation panel — the fork you asked for.

    Drop it at the bottom of any feature body:
        render_feature_documentation("kinematics")

    Shows the calculations/simulations captured for THIS feature, then lets
    the user either download a PDF of just this feature, or commit it into the
    one comprehensive Integration Document alongside every other subsystem.
    Never raises — a documentation convenience must not break the tool.
    """
    try:
        _feat = str(feature)
        _kp = key_prefix or f"featdoc_{_feat}"
        _lbl = _feature_label(_feat)
        _load_doc_ledger_from_store()

        _md = _feature_report_md(_feat)
        _has_content = bool(_feature_activity_sections(_feat))
        _committed = _feat in _doc_ledger()

        with st.expander(f"📄 Document this feature — {_lbl}",
                         expanded=False):
            if not _has_content:
                st.caption("Run a calculation or a simulation in this tool and "
                           "it will be captured here automatically — then you "
                           "can export it or commit it to the Integration "
                           "Ledger.")
            if _committed:
                st.caption("✓ Already in the Integration Document "
                           f"(committed {_doc_ledger()[_feat].get('committed_on','')}). "
                           "Re-commit to refresh it with your latest runs.")

            _render_rationale_prompt(_feat, _lbl, _kp)

            with st.expander("Preview this feature's report", expanded=False):
                st.markdown(_md)

            _mode = st.radio(
                "What should this do?",
                [f"Download the PDF for just {_lbl}",
                 "Commit to the Integration Ledger "
                 "(one document, all subsystems)"],
                key=f"{_kp}_mode")

            _safe = _feat.replace("-", "_")
            if _mode.startswith("Download the PDF"):
                _cols = st.columns([2, 3])
                # BUILD ON DEMAND, NOT ON EVERY RUN.
                #
                # This block used to call render_pdf(...) unconditionally, so
                # the active tab rendered a complete PDF — with matplotlib
                # figures inside it — on EVERY script run, before anyone
                # clicked download. That is what pulled reportlab (36 MB) and
                # matplotlib (36 MB) into the process on the first run past the
                # subteam gate, and re-paid the CPU on every widget interaction.
                # Measured: the PDF is thrown away unread on the overwhelming
                # majority of runs, because a member has to open the expander,
                # keep the default radio option AND click the button to want it.
                #
                # Now the bytes are built only when the member asks, and cached
                # in session_state against a hash of the report markdown, so
                # re-runs reuse them and a changed report invalidates them.
                _md_bytes = _md.encode("utf-8")
                _pdf_sig = _hashlib_sig(_md_bytes)
                _pdf_slot = f"_featpdf_{_safe}"
                _cached = st.session_state.get(_pdf_slot)
                _pdf_bytes = (_cached[1] if _cached and _cached[0] == _pdf_sig
                              else None)

                if _pdf_bytes is None:
                    if _cols[0].button(
                            f"🖨 Build {_lbl} PDF", width="stretch",
                            key=f"{_kp}_pdf_build", disabled=not _has_content,
                            help="Renders the charts into a PDF. Takes a "
                                 "moment; the download appears here when it's "
                                 "ready."):
                        try:
                            import tempfile as _tf, os as _os
                            _pp = _os.path.join(
                                _tf.gettempdir(),
                                f"{_report_slug()}_feature_{_safe}.pdf")
                            with st.spinner("Rendering charts into the PDF…"):
                                project_mod.render_pdf(
                                    _md, _pp,
                                    figures=collect_report_figures([_feat]))
                            with open(_pp, "rb") as _pf:
                                st.session_state[_pdf_slot] = (_pdf_sig,
                                                               _pf.read())
                            _pdf_bytes = st.session_state[_pdf_slot][1]
                            #  Offer it immediately, in this same pass.
                            _cols[0].download_button(
                                f"⬇ {_lbl} (.pdf)", _pdf_bytes,
                                file_name=f"{_report_slug()}_feature_"
                                          f"{_safe}.pdf",
                                mime="application/pdf", width="stretch",
                                key=f"{_kp}_pdf_now")
                            #  NO RERUN. Building the PDF used to end with st.rerun() so the download
                            #  button would appear on the next pass. That pass re-executes the WHOLE
                            #  script — every tab body, every solve — which on this app is seconds of work
                            #  and, for the aero solvers, wipes results that were gated on a button press.
                            #  Asking for a PDF should not cost a full re-render. Streamlit repaints after
                            #  the callback anyway, so the bytes are simply used in this same run.
                        except Exception as _pe:
                            _cols[0].warning(f"PDF unavailable: {_pe}")
                else:
                    _cols[0].download_button(
                        f"⬇ {_lbl} (.pdf)", _pdf_bytes,
                        file_name=f"{_report_slug()}_feature_{_safe}.pdf",
                        mime="application/pdf", width="stretch",
                        key=f"{_kp}_pdf", disabled=not _has_content)

                # The markdown export costs nothing to offer, so it is always
                # available — it never depended on the PDF being built.
                _cols[1].download_button(
                    f"⬇ {_lbl} (.md)", _md_bytes,
                    file_name=f"{_report_slug()}_feature_{_safe}.md",
                    mime="text/markdown", width="stretch",
                    key=f"{_kp}_dl_md", disabled=not _has_content)
                if not _has_content:
                    st.caption("Nothing captured yet — the buttons light up "
                               "once you've run something here.")
            else:
                st.caption("Commits this feature's calculations & simulations "
                           "into the shared Integration Document, grouped under "
                           "its subsystem. It joins every other committed "
                           "feature in one comprehensive, team-wide deliverable "
                           "that persists across sessions.")
                # Nudge, never block. This is the moment of maximum leverage —
                # the member has already decided this run is worth keeping, so
                # the marginal cost of one sentence is at its lowest. Blocking
                # the commit would just teach people to type "asdf", and a
                # fabricated reason is worse than an absent one because it
                # cannot be told from a real one.
                if not _rat.has_rationale(st.session_state, _feat):
                    st.warning(
                        "No reason recorded for this run. The numbers will "
                        "survive in the document; why you ran them will not. "
                        "One line above takes ten seconds and is the part "
                        "next year's team cannot reconstruct.", icon="✍️")
                if st.button("✓ Commit this feature to the Integration Ledger",
                             key=f"{_kp}_commit", disabled=not _has_content,
                             width="stretch"):
                    if commit_feature_to_integration(_feat):
                        st.success(
                            f"{_lbl} committed to the Integration Document. "
                            "See the full combined document in the "
                            "Integration tab.")
                    else:
                        st.warning(
                            f"{_lbl} committed for this session, but persisting "
                            "team-wide failed (backend offline) — it's still in "
                            "the combined document below until restart.")
    except Exception as _fe:
        try:
            st.caption(f"(Feature documentation unavailable: "
                       f"{type(_fe).__name__})")
        except Exception:
            pass


# === BEGIN spliced Verdict Center / Docs templates / Mesh+DXF ===
# ============================================================================
#  Feature-menu drill-down (Tab -> Sub-tab -> Feature)
#
#  Feature-collection tabs (aero, brakes, 3D model, integration, DFMEA…) used a
#  horizontal radio that landed the member straight on the first feature's full
#  content — a wall of controls before they'd chosen anything. This helper turns
#  that into the sketch the team drew: land on a short MENU of feature names with
#  NOTHING expanded; pick one; only that feature renders, with a "← All <tab>
#  tools" control to step back. Same features, same code per feature — only how
#  they're surfaced changes, so a member sees a handful of names instead of a
#  screen of everything at once.
# ============================================================================
def _shell():
    """The helpers of this file that a tab in ui/ gets as `app` (ui/shell.py; functions, unitless)."""
    from ui.shell import Shell
    return Shell(
        feature_menu=feature_menu, unum=unum, umetric=umetric, uval=uval, uconv_series=uconv_series,
        publish_ledger=publish_ledger, publish_doc_sections=publish_doc_sections,
        publish_export_geometry=publish_export_geometry, record_activity=record_activity,
        record_feature_activity=record_feature_activity, mb_disclaimer_banner=_mb_disclaimer_banner,
        kk_frame_tag=_kk_frame_tag, metric=metric, get_store=get_store, get_shared_store=get_shared_store,
        save_store=save_store, log_decision_now=log_decision_now, render_process_library=render_process_library,
        uslider=uslider, subsystem_cad_import=_subsystem_cad_import, tab_should_run=_tab_should_run,
        doc_ledger=_doc_ledger, load_doc_ledger_from_store=_load_doc_ledger_from_store,
        collect_report_figures=collect_report_figures, report_slug=_report_slug, vc_disclaimer=_vc_disclaimer,
        rocker_mount_table=_rocker_mount_table, render_geometry_editor=render_geometry_editor,
        drop_rocker_table_capture=_drop_rocker_table_capture, vc_collect=_vc_collect,
        render_myth_check=render_myth_check, do_rerun=_do_rerun, make_shared_store=_make_shared_store,
        make_store=_make_store, hashlib_sig=_hashlib_sig, report_org_name=_report_org_name,
        render_car_basics=render_car_basics, active_workspace_ctx=_active_workspace_ctx,
        shared_scope_active=shared_scope_active, activity_sections=_activity_sections,
        report_title=_report_title)


def _cad_library():
    """The team's CAD library that the Car tab gets as `lib` (ui/shell.py; functions, unitless)."""
    from ui.shell import CadLibrary
    return CadLibrary(
        part_tools_slot=_part_tools_slot, lib_autosync=_lib_autosync, lib_snap_overrides=_lib_snap_overrides,
        cad_download=_cad_download, do_rerun=_do_rerun, lib_eject_cad=_lib_eject_cad,
        lib_inject_cad=_lib_inject_cad, lib_injected_ids=_lib_injected_ids, lib_is_sld=_lib_is_sld,
        lib_parseable=_lib_parseable, lib_slot_for=_lib_slot_for, cad_slot_target=_cad_slot_target,
        fitfc_car_boxes=_fitfc_car_boxes, store_cad_files=_store_cad_files,
        store_cad_subsystems=_store_cad_subsystems)


def feature_menu(tab_key, features, *, title=None, intro=None, columns=3,
                 descriptions=None):
    """Render a feature menu and return the chosen feature name, or None while
    the member is still on the menu.

    features:      list of feature names (the same strings the tab already
                   dispatches on, so wiring is a one-line swap from a radio).
    descriptions:  optional {name: one-line hint} shown under each menu button.
    Usage:
        _pick = feature_menu("brakes", [...], title="Brakes tools")
        if _pick == "Bias & lock-up": ...
    Nothing is shown until the member picks; picking is remembered per tab in
    session_state so reruns keep the chosen feature open."""
    _state_key = f"_featmenu_{tab_key}"
    _active = st.session_state.get(_state_key)

    # If a feature is active, show a compact header + back control, then let the
    # caller render that feature.
    if _active in features:
        _hc = st.columns([1, 4])
        if _hc[0].button("← All tools", key=f"{_state_key}_back",
                         help="Back to this tab's feature menu"):
            st.session_state[_state_key] = None
            _do_rerun()
            return None
        _hc[1].markdown(
            f'<div style="font-family:\'JetBrains Mono\',monospace;'
            f'font-size:.8rem;letter-spacing:.06em;color:var(--dim);'
            f'padding-top:.45rem;">{title or tab_key} ▸ '
            f'<b style="color:var(--text,#d8d8e0)">{_active}</b></div>',
            unsafe_allow_html=True)
        st.markdown('<hr style="margin:6px 0 10px;border:none;'
                    'border-top:1px solid rgba(128,128,128,.15);">',
                    unsafe_allow_html=True)
        return _active

    # Otherwise render the menu — nothing expanded.
    if title:
        st.markdown(f"###### {title}")
    if intro:
        st.markdown(f'<p class="hint" style="margin:-2px 0 8px;">{intro}</p>',
                    unsafe_allow_html=True)
    st.caption("Pick a tool to open it — nothing loads until you choose, so you "
               "see a short list instead of everything at once.")
    descriptions = descriptions or {}
    _cols = st.columns(columns)
    for _i, _name in enumerate(features):
        with _cols[_i % columns]:
            if st.button(_name, key=f"{_state_key}_pick_{_i}",
                         width='stretch'):
                st.session_state[_state_key] = _name
                _do_rerun()
                return _name
            _d = descriptions.get(_name)
            if _d:
                st.markdown(
                    f'<p class="hint" style="margin:-6px 0 10px;font-size:.72rem;'
                    f'color:var(--dim);">{_d}</p>', unsafe_allow_html=True)
    return None


# --------------------------------------------------------------------------- #
#  0.  Small shared helpers                                                    #
# --------------------------------------------------------------------------- #
# The names and emoji of the eight subsystems live in suspension/subsystem_names.py.
from suspension.subsystem_names import _VC_LABEL, _VC_SUBSYS


def _vc_disclaimer(where="this"):
    """The 'double-check before you cut' footer.  Kept in one place so every
    surface that produces a verdict, a report or an export carries the same
    honest reminder that KinematiK is a screening tool, not the final word."""
    st.markdown(
        '<hr style="border:none;border-top:1px solid rgba(128,128,128,.18);'
        'margin:14px 0 8px;">', unsafe_allow_html=True)
    st.markdown(
        '<p class="hint" style="font-size:.72rem;line-height:1.5;'
        'color:var(--dim);margin:0;">'
        '⚠️ <b>Double-check before you commit.</b> '
        f'{where.capitalize()} is a fast screening result from declared numbers '
        'and simple rules — not a substitute for your own FEA/CFD, a bench test, '
        'or a second set of eyes. Confirm anything you\'re about to cut, order or '
        'sign off against the real analysis and your team lead.</p>',
        unsafe_allow_html=True)


# --------------------------------------------------------------------------- #
#  1.  Per-subsystem verdict:  works / closer-look / attention                 #
# --------------------------------------------------------------------------- #
def _vc_collect(subsys_key):
    """Gather everything known about ONE subsystem and bucket it into three
    honest lists — (works, closer_look, attention) — from the live ledger
    findings, the declared interface, and this session's activity log.

    Returns a dict:
        {"works": [...], "closer": [...], "attention": [...],
         "declared": int, "verdict": "green|amber|red|empty"}
    Pure data; the renderer below turns it into boxes.
    """
    works, closer, attention = [], [], []
    declared = 0
    try:
        _led = interfaces_mod.IntegrationLedger.from_dict(
            st.session_state.get("ledger", {}) or {})
    except Exception:
        _led = None

    # --- declared interface: what this subsystem has actually committed ---- #
    _it = None
    if _led is not None:
        try:
            _it = _led.get(subsys_key)
        except Exception:
            _it = None
    if _it is not None:
        try:
            _fields = _it.declared_fields()
        except Exception:
            _fields = []
        declared = len(_fields)
        if _fields and not getattr(_it, "is_estimate", False):
            works.append(
                f"{len(_fields)} interface number(s) declared and marked final.")
        elif _fields and getattr(_it, "is_estimate", False):
            closer.append(
                f"{len(_fields)} number(s) declared but still flagged "
                f"**estimate** — confirm and untick once CAD/measured.")
        else:
            closer.append("Nothing declared to Integration yet — enter this "
                          "subsystem's key numbers so the car-level checks can "
                          "see it.")
        if _fields and not getattr(_it, "rationale", ""):
            closer.append("No design rationale recorded — judges ask for the "
                          "'why', and it goes straight into the report.")
        if _fields and not getattr(_it, "owner", ""):
            closer.append("No owner set on this interface.")

    # --- live cross-team findings that touch this subsystem ---------------- #
    if _led is not None:
        try:
            _finds = interfaces_mod.findings_for(_led.check_all(), subsys_key)
        except Exception:
            _finds = []
        for _f in _finds:
            _sv = str(getattr(_f.severity, "value", _f.severity)).lower()
            if _sv in ("fail",):
                attention.append(_f.message)
            elif _sv in ("warning", "warn"):
                closer.append(_f.message)
            elif _sv in ("missing",):
                closer.append(_f.message)
            elif _sv in ("ok",):
                works.append(_f.message)
            # 'info' is intentionally dropped from the three-box view to reduce noise

    # --- a failing myth recorded this session ------------------------------ #
    _myth = st.session_state.get("mb_last_result_dict")
    if _myth and _myth.get("verdict") == "myth" \
            and (_myth.get("discipline") or "") == subsys_key:
        attention.append("A checked assumption came back FALSE for this "
                         "subsystem — see the sanity-check below.")

    # --- session activity: myths busted true / calcs run ------------------- #
    try:
        for _row in get_activity(subsys_key):
            _s = _row.get("summary", "")
            if _row.get("kind") == "myth" and "TRUE" in _s:
                works.append(f"Assumption held up: {_s}")
            elif _row.get("kind") == "myth" and "MYTH" in _s:
                attention.append(f"Assumption failed: {_s}")
    except Exception:
        pass

    # de-dup while preserving order
    def _uniq(seq):
        seen, out = set(), []
        for x in seq:
            if x not in seen:
                seen.add(x)
                out.append(x)
        return out
    works, closer, attention = _uniq(works), _uniq(closer), _uniq(attention)

    if attention:
        verdict = "red"
    elif closer:
        verdict = "amber"
    elif works:
        verdict = "green"
    else:
        verdict = "empty"
    return {"works": works, "closer": closer, "attention": attention,
            "declared": declared, "verdict": verdict}


# Now that _vc_collect / _VC_SUBSYS exist, fill the Design-status & verdict
# board into the slot reserved at the top of the page. Guarded: the board is a
# convenience header and must never break the page.
try:
    if _STATUS_DASHBOARD_SLOT is not None:
        _render_status_dashboard(_STATUS_DASHBOARD_SLOT)
except Exception:
    pass


# --------------------------------------------------------------------------- #
#  Per-subsystem PROFILE LIBRARY                                               #
#  Each builder returns a candidate dict:                                      #
#     {"label", "meta", "dxf_kwargs"}  where dxf_kwargs feeds _generic_dxf_bytes
#  built from that subsystem's OWN numbers (declared or sensible defaults), so  #
#  the export is the real section that subsystem revolves/extrudes — not a box.#
# --------------------------------------------------------------------------- #
def _naca4_points(chord_mm, thickness_frac=0.12, n=40):
    """Symmetric NACA-4 half-thickness airfoil outline (upper then lower),
    a real revolvable/extrudable wing section scaled to `chord_mm`."""
    import math as _m
    t = thickness_frac
    xs = [0.5 * (1 - _m.cos(_m.pi * i / n)) for i in range(n + 1)]  # cosine spacing

    def yt(x):
        return 5 * t * (0.2969 * _m.sqrt(x) - 0.1260 * x - 0.3516 * x**2
                        + 0.2843 * x**3 - 0.1015 * x**4)
    upper = [(x * chord_mm, yt(x) * chord_mm) for x in xs]
    lower = [(x * chord_mm, -yt(x) * chord_mm) for x in reversed(xs)]
    return upper + lower


def _bolt_circle(pcd_mm, n_bolts, hole_d_mm, layer="PROFILE"):
    """n bolt holes on a pitch-circle diameter — returned as circle dicts."""
    import math as _m
    r = pcd_mm / 2.0
    out = []
    for i in range(max(1, int(n_bolts))):
        a = 2 * _m.pi * i / max(1, int(n_bolts))
        out.append({"c": (r * _m.cos(a), r * _m.sin(a)),
                    "r": hole_d_mm / 2.0, "layer": layer})
    return out


def _rect(w, h, x0=0.0, y0=0.0):
    return [(x0, y0), (x0 + w, y0), (x0 + w, y0 + h), (x0, y0 + h)]


# --------------------------------------------------------------------------- #
#  Publish / consume convention for REAL computed geometry                     #
#                                                                              #
#  Exactly like brakes: the tab that owns a subsystem publishes what it just   #
#  computed to a dedicated session_state slot; the DXF exporter consumes ONLY  #
#  that slot. No ledger fallback, no invented defaults — if a tab hasn't run   #
#  its tool yet, the export honestly says "run it first" (the rotor exporter   #
#  behaves the same: nothing until you optimise).                              #
# --------------------------------------------------------------------------- #
def publish_export_geometry(subsystem_key, geom):
    """A tab calls this once it has computed real geometry, e.g.:
        publish_export_geometry("aerodynamics",
            {"chord_mm": 240.0, "thickness_frac": 0.14, "source": "aeromap"})
    `geom` is a small dict of real numbers; the exporter turns it into the
    subsystem's characteristic 2-D section. Stored per-subsystem in session."""
    try:
        _slot = st.session_state.setdefault("_export_geom", {})
        _slot[str(subsystem_key)] = dict(geom or {})
    except Exception:
        pass


def get_export_geometry(subsystem_key):
    """Read back what a tab published, or None if it hasn't run its tool yet."""
    try:
        return st.session_state.get("_export_geom", {}).get(str(subsystem_key))
    except Exception:
        return None


def publish_geometry_from_parts():
    """Derive real export sections for cooling / powertrain / chassis / data-acq
    from the ACTUAL part dimensions a member typed into the 3D-model "drop your
    part — type its size in mm" entry (or uploaded as CAD). Those l/w/h numbers
    are real, member-entered geometry — not a guess — so each subsystem's DXF is
    the true face/section of the part they're building. Publishes nothing for a
    subsystem with no part entered yet (honest gate). Cheap; safe to call each
    rerun before the exporter reads."""
    try:
        parts = st.session_state.get("car3d_custom_parts", []) or []
    except Exception:
        parts = []
    if not parts:
        return

    # newest part per subsystem wins (most recent thing they entered)
    latest = {}
    for p in parts:
        s = p.get("subsys")
        if s:
            latest[s] = p

    # --- cooling: radiator core FACE = width × height of the part --------- #
    p = latest.get("cooling")
    if p and p.get("w_mm") and p.get("h_mm"):
        publish_export_geometry("cooling", {
            "core_w_mm": float(p["w_mm"]), "core_h_mm": float(p["h_mm"]),
            "core_depth_mm": float(p.get("l_mm") or 0) or None,
            "source": f"3D part '{p.get('name','radiator')}'",
        })

    # --- powertrain: motor flange from the motor's real diameter ---------- #
    p = latest.get("powertrain")
    if p:
        # a cylinder's face diameter is w_mm (== h_mm for a round motor)
        _dia = None
        if p.get("shape") == "cylinder" and p.get("w_mm"):
            _dia = float(p["w_mm"])
        elif p.get("h_mm"):
            _dia = float(p["h_mm"])
        if _dia and _dia > 20:
            # flange bore ~ 0.4×motor OD; bolt PCD ~ 0.8×OD; 4 bolts typical
            _tq = None
            try:
                _evs = getattr(get_store(), "ev_excel_params", {}) or {}
                _mstore = _evs.get("motor", {}) if isinstance(_evs, dict) else {}
                _tq = _mstore.get("motor_peak_torque_nm")
            except Exception:
                _tq = None
            publish_export_geometry("powertrain", {
                "n_bolts": 4, "pcd_mm": round(_dia * 0.8, 1),
                "bore_d_mm": round(_dia * 0.4, 1), "hole_d_mm": 9.0,
                "peak_torque_nm": _tq,
                "source": f"3D part '{p.get('name','motor')}' (⌀{_dia:g} mm)",
            })

    # --- chassis: node gusset legs from the part footprint ---------------- #
    p = latest.get("chassis")
    if p and p.get("l_mm") and p.get("h_mm"):
        _a = float(p["l_mm"]); _b = float(p["h_mm"])
        publish_export_geometry("chassis", {
            "leg_a_mm": _a, "leg_b_mm": _b,
            "holes": [{"c": (_a*0.28, _b*0.18), "r": 5.0},
                      {"c": (_a*0.14, _b*0.5), "r": 5.0}],
            "source": f"3D part '{p.get('name','node')}'",
        })

    # --- data-acquisition: PCB/sensor bracket from its footprint ---------- #
    p = latest.get("data-acquisition")
    if p and p.get("l_mm") and p.get("w_mm"):
        publish_export_geometry("data-acquisition", {
            "w_mm": float(p["l_mm"]), "h_mm": float(p["w_mm"]),
            "hole_r_mm": 1.6, "margin_mm": 6.0,
            "source": f"3D part '{p.get('name','board')}'",
        })


# --------------------------------------------------------------------------- #
def _kk_frame_tag(long=False):
    """One-line coordinate-convention stamp from the team charter (🧭 Frames &
    Datums). Returns '' on any failure — an export must never break because
    the convention tool hiccuped."""
    try:
        import coordinate_frames as _cfr
        return _cfr.charter_tag_line(st.session_state.get("kk_frame_charter"),
                                     long=long)
    except Exception:
        return ""


def _generic_dxf_bytes(name, points_mm=None, *, notes=None,
                       polylines=None, circles=None):
    """Build a minimal DXF R12 from real geometry. Unit-aware (mm or in).

    Two ways to call it:
      * simple:  points_mm=[(x,y),...]                       -> one closed profile
      * rich:    polylines=[{"pts":[(x,y),...], "closed":bool,
                             "layer":"PROFILE"|"CENTRELINE"|"ANNOTATION"}, ...]
                 circles=[{"c":(x,y), "r":r, "layer":...}, ...]   (bolt holes etc.)

    So a subsystem can emit its *actual* section — an airfoil, a rotor half-
    section, a mount plate with a bolt-hole PCD, a radiator core face — not just
    a rectangle. Everything drops into CAD as a sketch ready to revolve/extrude.
    """
    try:
        _is_us = units_mod.is_us()
    except Exception:
        _is_us = False

    def _cv(mm_val):
        try:
            return units_mod.from_metric(mm_val, "mm")
        except Exception:
            return mm_val

    _insunits = "1" if _is_us else "4"
    _unit_lbl = "in" if _is_us else "mm"
    _th = _cv(4.0)
    _gap = _cv(6.0)

    # Normalise the simple form into the rich form.
    polys = []
    if polylines:
        for pl in polylines:
            polys.append({
                "pts": [(_cv(x), _cv(y)) for (x, y) in pl.get("pts", [])],
                "closed": bool(pl.get("closed", True)),
                "layer": pl.get("layer", "PROFILE"),
            })
    if points_mm:
        polys.append({"pts": [(_cv(x), _cv(y)) for (x, y) in points_mm],
                      "closed": True, "layer": "PROFILE"})
    circs = []
    if circles:
        for c in circles:
            cx, cy = c.get("c", (0, 0))
            circs.append({"c": (_cv(cx), _cv(cy)), "r": _cv(c.get("r", 0)),
                          "layer": c.get("layer", "PROFILE")})

    lines = []

    def L(*parts):
        lines.append("".join(str(p) for p in parts))

    L("  0\nSECTION"); L("  2\nHEADER")
    L("  9\n$ACADVER"); L("  1\nAC1009")
    L("  9\n$INSUNITS"); L(" 70\n", _insunits)
    L("  0\nENDSEC")
    L("  0\nSECTION"); L("  2\nTABLES")
    L("  0\nTABLE"); L("  2\nLAYER"); L(" 70\n3")
    for lyr, col in (("PROFILE", 7), ("CENTRELINE", 1), ("ANNOTATION", 3)):
        L("  0\nLAYER"); L("  2\n", lyr); L(" 70\n0")
        L(" 62\n", col); L("  6\nCONTINUOUS")
    L("  0\nENDTAB"); L("  0\nENDSEC")
    L("  0\nSECTION"); L("  2\nENTITIES")

    for pl in polys:
        if not pl["pts"]:
            continue
        L("  0\nPOLYLINE"); L("  8\n", pl["layer"]); L(" 66\n1")
        L(" 70\n", "1" if pl["closed"] else "0")
        L(" 10\n0.0"); L(" 20\n0.0"); L(" 30\n0.0")
        for px, py in pl["pts"]:
            L("  0\nVERTEX"); L("  8\n", pl["layer"])
            L(" 10\n", f"{px:.5f}"); L(" 20\n", f"{py:.5f}"); L(" 30\n0.0")
        L("  0\nSEQEND"); L("  8\n", pl["layer"])

    for c in circs:
        L("  0\nCIRCLE"); L("  8\n", c["layer"])
        L(" 10\n", f"{c['c'][0]:.5f}"); L(" 20\n", f"{c['c'][1]:.5f}")
        L(" 30\n0.0"); L(" 40\n", f"{c['r']:.5f}")

    # annotation block, stacked above the geometry
    _ann = [f"KinematiK — {name}", f"Units: {_unit_lbl}"]
    # Stamp the team's declared coordinate convention onto every DXF, so a
    # section opened in CAD months later still says which way x/y/z point.
    _ftag = _kk_frame_tag()
    if _ftag:
        _ann.append(_ftag)
    if notes:
        _ann.extend(list(notes))
    _all_y = [p[1] for pl in polys for p in pl["pts"]] + \
             [c["c"][1] + c["r"] for c in circs]
    _ymax = max(_all_y, default=0.0)
    for ti, txt in enumerate(_ann):
        L("  0\nTEXT"); L("  8\nANNOTATION")
        L(" 10\n0.0"); L(" 20\n", f"{_ymax + _gap + ti * (_th*1.4):.5f}")
        L(" 30\n0.0"); L(" 40\n", f"{_th:.5f}"); L("  1\n", txt)
    L("  0\nENDSEC"); L("  0\nEOF")
    return "\n".join(lines).encode("ascii", errors="replace")


def _subsystem_profile_candidates(subsystem_key):
    """Build the subsystem's characteristic 2-D section(s) from the REAL geometry
    its tab published via publish_export_geometry(). Returns [] (honest gate)
    when the tab hasn't computed anything yet — never invents defaults, so a
    member never extrudes a wrong-sized part that looks authoritative."""
    # Refresh sections that come from member-entered 3D part dimensions
    # (cooling / powertrain / chassis / data-acq) so they're current.
    try:
        publish_geometry_from_parts()
    except Exception:
        pass
    G = get_export_geometry(subsystem_key)
    if not G:
        return []           # honest gate — caller shows "run the tab's tool first"
    cands = []

    if subsystem_key == "aerodynamics":
        # Real chord + t/c from the aero tab (aeromap / scale-model spec).
        # One chord, read once, used for the label, the meta table, the DXF
        # points AND the notes — so the short-list row and the export dropdown
        # can never quote different chords for the same section. `:.0f` matches
        # the "Full-size chord" info box in the Scale-decision panel exactly.
        chord = G.get("chord_mm")
        if not chord:
            return []
        chord = float(chord)
        _chord_lbl = f"{chord:.0f}"
        _src = G.get("source", "aero tab")
        tfs = G.get("thickness_fracs") or [G.get("thickness_frac", 0.12)]
        for tf in tfs:
            pts = _naca4_points(chord, tf)
            _pct = int(round(tf * 100))
            cands.append({
                "label": f"Wing element — chord {_chord_lbl} mm, t/c {_pct}%",
                "meta": {"Chord (mm)": round(chord, 1),
                         "Thickness (%c)": _pct,
                         "Max thickness (mm)": round(chord * tf, 1),
                         "Source": _src},
                "dxf_kwargs": {"polylines": [{"pts": pts, "closed": True}]},
                "notes": [f"Airfoil, chord {_chord_lbl} mm, t/c {_pct}% "
                          f"(from {_src})",
                          "Extrude to span; add camber/flap in CAD"],
            })

    elif subsystem_key == "suspension":
        # Real bolt pattern from the hardpoints the suspension tab holds.
        n = int(G.get("n_bolts") or 0)
        pcd = G.get("pcd_mm")
        hole = G.get("hole_d_mm", 8.0)
        if not (n and pcd):
            return []
        plate = pcd + 3 * hole
        outline = [(-plate/2, -plate/2), (plate/2, -plate/2),
                   (plate/2, plate/2), (-plate/2, plate/2)]
        _src = G.get("source", "hardpoints")
        cands.append({
            "label": f"Upright mount plate blank — {n} bolts on {pcd:g} mm PCD",
            "meta": {"Bolt count": n, "PCD (mm)": round(pcd, 1),
                     "Hole ⌀ (mm)": hole, "Plate size (mm)": round(plate, 1),
                     "Peak load (N)": G.get("load_n"),
                     "Source": _src},
            "dxf_kwargs": {"polylines": [{"pts": outline, "closed": True}],
                           "circles": _bolt_circle(pcd, n, hole)},
            "notes": [f"{n}-bolt upright mount plate blank, {pcd:g} mm PCD "
                      f"(from {_src})",
                      f"PCD {pcd:g} mm is the measured ball-joint span — this "
                      f"is REAL. The square {plate:g} mm outline and {hole:g} mm "
                      f"holes are STARTING placeholders: resize the plate and "
                      f"set the true bolt ⌀ in CAD.",
                      "Set plate thickness from FEA on the peak load"],
        })

    elif subsystem_key == "brakes":
        # Caliper bracket from the real brake torque + mount geometry the tab has.
        n = int(G.get("n_bolts") or 0)
        pcd = G.get("pcd_mm")
        hole = G.get("hole_d_mm", 8.0)
        if not (n and pcd):
            return []
        w = pcd + 4 * hole
        h = w * 0.7
        outline = _rect(w, h, -w/2, -h/2)
        _src = G.get("source", "brakes tab")
        cands.append({
            "label": f"Caliper mount bracket blank — {n}-bolt, {pcd:g} mm PCD",
            "meta": {"Bolt count": n, "PCD (mm)": round(pcd, 1),
                     "Hole ⌀ (mm)": hole, "Blank size (mm)": round(w, 1),
                     "Brake torque/corner (N·m)": G.get("brake_torque_nm"),
                     "Source": _src},
            "dxf_kwargs": {"polylines": [{"pts": outline, "closed": True}],
                           "circles": _bolt_circle(pcd, n, hole)},
            "notes": [f"{n}-bolt caliper mount bracket blank, {pcd:g} mm PCD "
                      f"(from {_src}). The PCD and bolt holes are REAL.",
                      f"The {w:g}x{h:g} mm rectangular outline is a STARTER "
                      f"blank — reshape it to your upright/caliper clearance in "
                      f"CAD, and set thickness from the brake-torque reaction.",
                      "Rotor half-section export lives in the Brakes optimiser"],
        })

    elif subsystem_key == "electrics":
        # Accumulator segment box from the real cell grid / segment dims.
        w = G.get("seg_w_mm")
        h = G.get("seg_h_mm")
        wall = G.get("wall_mm", 8.0)
        if not (w and h):
            return []
        outer = _rect(w, h)
        inner = _rect(w - 2*wall, h - 2*wall, wall, wall)
        _src = G.get("source", "accumulator tab")
        _cfg = G.get("config", "")
        cands.append({
            "label": f"Accumulator segment box (ONE segment) — {w:g}×{h:g} mm",
            "meta": {"Outer W (mm)": round(w, 1), "Outer H (mm)": round(h, 1),
                     "Wall (mm)": wall, "Cells (whole pack)": G.get("n_cells"),
                     "Config": _cfg,
                     "Source": _src},
            "dxf_kwargs": {"polylines": [
                {"pts": outer, "closed": True},
                {"pts": inner, "closed": True}]},
            "notes": [f"ONE segment box, {w:g}x{h:g} mm outer, {wall:g} mm wall "
                      f"({_cfg} — {_src}). This is a single <120 V segment, "
                      f"NOT the whole pack.",
                      f"Two closed loops: outer wall + inner cavity. The "
                      f"{w:g}x{h:g} mm size comes from the real cell grid; the "
                      f"{wall:g} mm wall and the 20 mm cell pitch are STARTING "
                      f"assumptions — set the true wall and cell holder in CAD.",
                      "Extrude to the segment length, then repeat per segment"],
        })

    elif subsystem_key == "cooling":
        # Radiator core face from the real sizing the cooling tab computed.
        w = G.get("core_w_mm")
        h = G.get("core_h_mm")
        if not (w and h):
            return []
        _src = G.get("source", "cooling tab")
        _depth = G.get("core_depth_mm")
        _depth_txt = (f"{_depth:g} mm" if _depth else "the part length")
        cands.append({
            "label": f"Radiator core face — {w:g}×{h:g} mm",
            "meta": {"Face W (mm)": round(w, 1), "Face H (mm)": round(h, 1),
                     "Core depth (mm)": _depth,
                     "Airflow req (m³/s)": G.get("airflow_cms"),
                     "Heat reject (W)": G.get("heat_reject_w"),
                     "Source": _src},
            "dxf_kwargs": {"polylines": [{"pts": _rect(w, h), "closed": True}]},
            "notes": [f"Radiator CORE FACE {w:g}x{h:g} mm (from {_src}) — the "
                      f"front face the air passes through, not the whole rad.",
                      f"Extrude this face by the core depth ({_depth_txt}) to "
                      f"get the core solid; add tanks/fittings in CAD."],
        })

    elif subsystem_key == "chassis":
        # Node gusset from the real tube-node geometry the chassis tab holds.
        a = G.get("leg_a_mm")
        b = G.get("leg_b_mm")
        if not (a and b):
            return []
        tri = [(0, 0), (a, 0), (0, b)]
        _default_holes = [{"c": (a*0.28, b*0.18), "r": 5.0},
                          {"c": (a*0.14, b*0.5), "r": 5.0}]
        holes = G.get("holes") or _default_holes
        _src = G.get("source", "chassis tab")
        _holes_placeholder = not G.get("holes")
        _notes = [f"Node GUSSET PLATE, right triangle {a:g}x{b:g} mm legs "
                  f"(from {_src}) — the bracket where chassis tubes meet at a "
                  f"node.",
                  "Cut from plate; set thickness from the joint load"]
        if _holes_placeholder:
            _notes.insert(1, "The two bolt holes are STARTER positions — move "
                             "them to your real fastener pattern in CAD.")
        cands.append({
            "label": f"Node gusset plate — {a:g}×{b:g} mm legs",
            "meta": {"Leg A (mm)": round(a, 1), "Leg B (mm)": round(b, 1),
                     "Peak load (N)": G.get("load_n"),
                     "Source": _src},
            "dxf_kwargs": {"polylines": [{"pts": tri, "closed": True}],
                           "circles": holes},
            "notes": _notes,
        })

    elif subsystem_key == "data-acquisition":
        # Sensor / PCB bracket from the real board/sensor footprint.
        w = G.get("w_mm")
        h = G.get("h_mm")
        hole_r = G.get("hole_r_mm", 1.6)
        m = G.get("margin_mm", 6.0)
        if not (w and h):
            return []
        holes = [{"c": (m, m), "r": hole_r}, {"c": (w-m, m), "r": hole_r},
                 {"c": (m, h-m), "r": hole_r}, {"c": (w-m, h-m), "r": hole_r}]
        cands.append({
            "label": f"Sensor/PCB bracket — {w:g}×{h:g} mm",
            "meta": {"W (mm)": round(w, 1), "H (mm)": round(h, 1),
                     "Corner holes": 4, "Source": G.get("source", "data-acq tab")},
            "dxf_kwargs": {"polylines": [{"pts": _rect(w, h), "closed": True}],
                           "circles": holes},
            "notes": [f"Bracket {w:g}x{h:g} mm, 4x corner holes "
                      f"(from {G.get('source','data-acq tab')})",
                      "Extrude to bracket thickness"],
        })

    elif subsystem_key == "powertrain":
        # Motor mount flange from the real motor face + bolt pattern.
        n = int(G.get("n_bolts") or 0)
        pcd = G.get("pcd_mm")
        bore = G.get("bore_d_mm")
        hole = G.get("hole_d_mm", 9.0)
        if not (n and pcd and bore):
            return []
        plate = pcd + 3.5 * hole
        outline = [(-plate/2, -plate/2), (plate/2, -plate/2),
                   (plate/2, plate/2), (-plate/2, plate/2)]
        circles = [{"c": (0, 0), "r": bore/2.0}] + _bolt_circle(pcd, n, hole)
        cands.append({
            "label": f"Motor mount flange — {n} bolts on {pcd:g} mm PCD",
            "meta": {"Bolt count": n, "PCD (mm)": round(pcd, 1),
                     "Bore ⌀ (mm)": bore,
                     "Peak torque (N·m)": G.get("peak_torque_nm"),
                     "Source": G.get("source", "powertrain tab")},
            "dxf_kwargs": {"polylines": [{"pts": outline, "closed": True}],
                           "circles": circles},
            "notes": [f"Motor flange, {n} bolts on {pcd:g} mm PCD, "
                      f"⌀{bore:g} mm bore (from {G.get('source','powertrain tab')})",
                      "Set thickness from the peak torque reaction"],
        })

    return cands



def _seg_intersect(p1, p2, p3, p4):
    """True if segment p1p2 properly crosses p3p4 (shared endpoints don't count)."""
    def _o(a, b, c):
        return (b[0]-a[0])*(c[1]-a[1]) - (b[1]-a[1])*(c[0]-a[0])
    d1, d2 = _o(p3, p4, p1), _o(p3, p4, p2)
    d3, d4 = _o(p1, p2, p3), _o(p1, p2, p4)
    if ((d1 > 0) != (d2 > 0)) and ((d3 > 0) != (d4 > 0)):
        return True
    return False


def _profile_is_clean(pts):
    """Cheap self-intersection guard so SolidWorks imports the sketch as a
    single closed contour it can extrude without 'open/self-intersecting'
    repair. Checks non-adjacent edges of a closed loop. Returns (ok, reason)."""
    n = len(pts)
    if n < 3:
        return False, "fewer than 3 points"
    edges = [(pts[i], pts[(i+1) % n]) for i in range(n)]
    for i in range(n):
        for j in range(i+1, n):
            # skip adjacent edges (they share a vertex) and the wrap pair
            if j == i or j == (i+1) % n or (i == 0 and j == n-1):
                continue
            if abs(i-j) <= 1:
                continue
            if _seg_intersect(edges[i][0], edges[i][1],
                              edges[j][0], edges[j][1]):
                return False, f"edges {i} and {j} cross"
    return True, "clean"


def _validate_candidate_geometry(cand):
    """Run each closed profile in a candidate through the self-intersection guard.
    Returns (ok, [warnings]). Non-fatal: we still let the member download, but we
    warn loudly so they check it before extruding."""
    warns = []
    kw = cand.get("dxf_kwargs") or {}
    polys = kw.get("polylines") or []
    if cand.get("profile_mm"):
        polys = polys + [{"pts": cand["profile_mm"], "closed": True}]
    for idx, pl in enumerate(polys):
        if pl.get("closed", True):
            ok, why = _profile_is_clean(pl.get("pts", []))
            if not ok:
                warns.append(f"profile {idx+1}: {why}")
    return (len(warns) == 0), warns


# Where each subsystem's export geometry comes from. Shown in the empty state as
# concrete, do-this-now steps so a member knows exactly which numbers to enter to
# light up the export — instead of a dead-end "nothing here" message.
#
# Each entry:
#   where   — the tab/panel to go to, named the way it appears in the UI.
#   steps   — 1-3 short, imperative actions the member takes there.
#   needs   — the specific input fields whose presence flips the export on. Each
#             is (human label, key in the published/derived geom dict). We use
#             these to show a live "still missing" checklist, so the member can
#             see how close they are rather than guessing.
_EXPORT_SOURCE_HINT = {
    "aerodynamics": {
        "where": "the Aerodynamics tab",
        "steps": ["Run the scale-model / aeromap so it publishes the wing "
                  "section."],
        "needs": [("Chord (mm)", "chord_mm"),
                  ("Thickness ratio", "thickness_frac")],
    },
    "suspension": {
        "where": "📐 Kinematics &rarr; ✏️ Edit suspension geometry",
        "steps": ["<b>There&rsquo;s no button to press.</b> The mount-plate "
                  "section appears on its own the moment the ball joints exist "
                  "&mdash; if this panel is empty, the points below just "
                  "aren&rsquo;t set yet.",
                  "Open <b>✏️ Edit suspension geometry</b> (📐 Kinematics) and set "
                  "your <b>upper</b> and <b>lower outer ball joints</b>. The "
                  "app measures the span between them &mdash; that becomes the "
                  "upright mount PCD.",
                  "Add a <b>tie-rod outer</b> point too, if you have one, for a "
                  "3-bolt mount instead of 2.",
                  "The editor is fullest on a <b>double-wishbone</b> topology "
                  "&mdash; pick that as the suspension type if the ball-joint fields "
                  "aren&rsquo;t showing."],
        "needs": [("Upper &amp; lower ball joints set (\u2192 PCD)", "pcd_mm"),
                  ("Mount bolt count", "n_bolts")],
    },
    "brakes": {
        "where": "the Brakes tab &rarr; caliper-mount bolt check",
        "steps": ["This is the <b>caliper-mount bracket</b> blank. (The rotor "
                  "half-section has its own export in the Brakes optimiser.)",
                  "In the Brakes tab, open the <b>caliper-mount bolt check</b> "
                  "and set <b>bolts per caliper</b> and the <b>mount bolt "
                  "PCD</b>. The bracket appears here the moment both are set.",
                  "Brake torque is pulled from the bias view automatically and "
                  "carried onto the section for reference."],
        "needs": [("Mount bolt PCD (mm)", "pcd_mm"),
                  ("Mount bolt count", "n_bolts")],
    },
    "electrics": {
        "where": "the Accumulator tab",
        "steps": ["<b>There&rsquo;s no export button.</b> The segment-box section "
                  "appears here on its own once the pack is sized &mdash; if this "
                  "panel is empty, set the pack numbers below first.",
                  "In the <b>Accumulator tab</b>, set your <b>series</b> and "
                  "<b>parallel</b> cell counts. The app splits the pack into "
                  "isolatable <b>&lt;120 V segments</b> and lays the cells out "
                  "as a grid &mdash; that grid is the box cross-section you "
                  "export.",
                  "The box you get is <b>one segment&rsquo;s</b> cross-section, "
                  "not the whole pack. Extrude it to the segment length in CAD."],
        "needs": [("Segment width (mm)", "seg_w_mm"),
                  ("Segment height (mm)", "seg_h_mm")],
    },
    "cooling": {
        "where": "the Cooling tab (add your radiator as a 3D part)",
        "steps": ["<b>There&rsquo;s no export button.</b> The core-face section "
                  "appears here on its own once the radiator part has a size "
                  "&mdash; if this panel is empty, the part below just "
                  "isn&rsquo;t sized yet.",
                  "Add your <b>radiator as a 3D part</b> and type its real "
                  "<b>width &amp; height in mm</b>. That front face becomes the "
                  "radiator <b>core face</b> you export.",
                  "Type the part&rsquo;s <b>length</b> too &mdash; it becomes "
                  "the core depth you extrude the face by in CAD."],
        "needs": [("Core width (mm)", "core_w_mm"),
                  ("Core height (mm)", "core_h_mm")],
    },
    "chassis": {
        "where": "the Chassis / Team Fit tab (gusset leg inputs)",
        "steps": ["The section here is a <b>node gusset plate</b> &mdash; the "
                  "triangular bracket where chassis tubes meet. If this panel is "
                  "empty, its two legs just aren&rsquo;t set yet.",
                  "In the <b>Chassis tab</b>, set the two <b>gusset leg "
                  "lengths</b> &mdash; the two edges that meet at the node. The "
                  "app draws the right-triangle plate to them and adds starter "
                  "bolt holes.",
                  "No leg inputs handy? You can instead add the node as a "
                  "<b>3D part</b> and type its size &mdash; the same export "
                  "reads either path."],
        "needs": [("Gusset leg A (mm)", "leg_a_mm"),
                  ("Gusset leg B (mm)", "leg_b_mm")],
    },
    "data-acquisition": {
        "where": "the Electronics (PCB) tab",
        "steps": ["Enter the board / sensor footprint."],
        "needs": [("Board width (mm)", "w_mm"),
                  ("Board height (mm)", "h_mm")],
    },
    "powertrain": {
        "where": "the ⚡ Powertrain tab, EV side (the sub-tab you were just on)",
        "steps": ["Enter the motor face — bore diameter and bolt PCD.",
                  "Enter peak torque so the flange can be sized."],
        "needs": [("Motor bore (mm)", "bore_d_mm"),
                  ("Bolt PCD (mm)", "pcd_mm"),
                  ("Peak torque (N·m)", "peak_torque_nm")],
    },
}


def _render_export_empty_state(subsystem_key, name):
    """Structured, non-dead-end empty state for the Mesh & DXF export.

    Replaces the old flat blue paragraph (which told people to go to a tab they
    were often already inside, and buried a developer aside about the rotor
    exporter). Instead: a clear 'waiting, not broken' line, numbered steps in
    the app's own visual language, and a live checklist of exactly which inputs
    are still missing so the member can see how close the export is."""
    hint = _EXPORT_SOURCE_HINT.get(subsystem_key)
    if not hint:
        st.info("**Waiting on real geometry.** Run this subsystem's tab tool "
                "first — the DXF is built from your computed numbers, so it "
                "stays empty until those exist.")
        return

    where = hint["where"]
    steps = hint.get("steps", [])
    needs = hint.get("needs", [])

    # What's already been entered vs. what's still missing. We read whatever the
    # owning tab / 3D-part entry has published so far, so a half-filled subsystem
    # shows a partial checklist rather than an all-or-nothing wall.
    geom = get_export_geometry(subsystem_key) or {}

    def _have(dict_key):
        v = geom.get(dict_key)
        return v is not None and v != "" and v != 0

    # NOTE: the hint strings below are trusted, hard-coded app constants (never
    # user input) and intentionally contain inline HTML (e.g. <b>…</b>, &mdash;),
    # so we render them as-authored rather than HTML-escaping them.
    _step_html = "".join(
        f'<div class="es-step"><span class="es-n">{i+1}</span>'
        f'<span class="es-t">{s}</span></div>'
        for i, s in enumerate(steps))

    _check_html = ""
    if needs:
        _rows = ""
        for label, dkey in needs:
            done = _have(dkey)
            _mark = "✓" if done else "○"
            _cls = "es-done" if done else "es-todo"
            _rows += (f'<li class="{_cls}"><span class="es-mark">{_mark}</span>'
                      f'{label}</li>')
        _check_html = (
            '<div class="es-check-h">What the export needs</div>'
            f'<ul class="es-check">{_rows}</ul>')

    st.markdown(
        f'''
<div class="es-card">
  <div class="es-head">
    <span class="es-badge">Waiting on numbers</span>
    <span class="es-lead">The DXF is built from the real numbers <b>you</b> enter
      in your tab &mdash; the app draws the section from them, it never guesses.
      So an empty export isn&rsquo;t an error; it just means those inputs
      aren&rsquo;t filled in yet.</span>
  </div>
  <div class="es-where">Enter them in <b>{where}</b>:</div>
  {_step_html}
  {_check_html}
  <div class="es-foot">Fill the inputs above and they tick off here. Once
    they&rsquo;re all in, the short-list and DXF appear on their own.</div>
</div>
''',
        unsafe_allow_html=True)


def render_mesh_and_dxf(subsystem_key, *, key_prefix, candidates=None,
                        title_name=None):
    """Short-list to mesh + DXF export, specialised per subsystem.

    Each subsystem exports the ACTUAL 2-D section it takes into CAD — an airfoil
    for aero, a mount/flange plate with its real bolt PCD for suspension /
    powertrain / brakes, a segment box for the accumulator, a radiator core face
    for cooling, a node gusset for chassis, a sensor bracket for data-acq. The
    geometry comes from what the owning tab PUBLISHED via
    publish_export_geometry() — no invented defaults. If a tab hasn't run its
    tool yet the export honestly gates (exactly like the brakes rotor exporter,
    which shows nothing until you optimise). Every profile is checked for self-
    intersection so it imports into SolidWorks as one clean closed contour ready
    to extrude and validate in ANSYS. Callers may inject bespoke `candidates`
    (e.g. the brakes rotor Pareto short-list)."""
    _name = title_name or _VC_LABEL.get(subsystem_key,
                                        subsystem_key.replace("-", " ").title())

    if not candidates:
        try:
            candidates = _subsystem_profile_candidates(subsystem_key)
        except Exception:
            candidates = []

    st.markdown(f"###### 📐 Short-list to mesh &amp; export — {_name}")

    if subsystem_key == "brakes":
        st.caption("The full rotor short-list (mass-vs-temp Pareto) and its "
                   "half-section DXF live in the 🛑 Brakes tab optimiser. Below "
                   "is the caliper-mount bracket section, once the tab has it.")

    if not candidates:
        _render_export_empty_state(subsystem_key, _name)
        return

    # --- the short-list table (what's worth meshing) ----------------------- #
    _rows = []
    for c in candidates:
        _r = {"Section": c.get("label", "?")}
        _r.update({k: v for k, v in (c.get("meta") or {}).items()
                   if v is not None})
        _rows.append(_r)
    st.markdown("**Sections to take forward** — each row is a real section "
                "built from your computed numbers. Pick one below and the mesh "
                "shortlist for it appears with the export:")
    st.dataframe(_rows, width="stretch", hide_index=True)

    # --- DXF export per short-listed geometry ------------------------------ #
    st.markdown("**Export** — the DXF imports into SolidWorks as one closed "
                "sketch to extrude or revolve. The handoff zip carries the same "
                "section with its roles, mesh sizing and load cases attached, "
                "so ANSYS setup starts from numbers instead of from scratch:")
    _labels = {i: c.get("label", f"section {i+1}")
               for i, c in enumerate(candidates)}
    # Tie the widget key to the current candidate set (labels + count). When the
    # upstream geometry changes — e.g. the scale ratio moves and the chord goes
    # 1666.67 -> 1250 mm — the key changes, so Streamlit drops the stale pick and
    # the dropdown re-derives from THIS run's candidates. Without this the
    # selectbox can keep displaying a label the short-list table no longer shows.
    _sig = str(hash(tuple(_labels.values())) & 0xFFFFFF)
    _pick = st.selectbox("Section to export", options=list(_labels.keys()),
                         format_func=lambda i: _labels[i],
                         key=f"{key_prefix}_gdxf_pick_{_sig}")
    _cand = candidates[_pick]
    _notes = list(_cand.get("notes", [])) or [
        f"{k}: {v}" for k, v in (_cand.get("meta") or {}).items() if v is not None]

    # SolidWorks-import guard: warn on any self-intersecting closed profile.
    _clean, _warns = _validate_candidate_geometry(_cand)
    if not _clean:
        st.warning("⚠️ This section may not import as a clean closed contour "
                   "(" + "; ".join(_warns) + "). Check it in SolidWorks before "
                   "extruding.")
    else:
        st.caption("✓ Profile checked: single closed contour, holes as separate "
                   "loops, units embedded (always mm) — imports ready to "
                   "extrude, with each loop on a layer that says what it is.")

    _dxf_kwargs = _cand.get("dxf_kwargs")
    if _dxf_kwargs:
        _dxf = _generic_dxf_bytes(_cand.get("label", _name),
                                  notes=_notes, **_dxf_kwargs)
    else:
        _dxf = _generic_dxf_bytes(_cand.get("label", _name),
                                  _cand.get("profile_mm", [(0, 0)]),
                                  notes=_notes)
    _safe = subsystem_key.replace("-", "_")

    # ---- the simulation handoff ------------------------------------------ #
    # Same section, described so a solver doesn't have to re-derive intent:
    # roles on named layers plus XDATA, the bolt pattern recognised as a bolt
    # pattern, a mesh ladder sized off the geometry's own thinnest feature, and
    # the load cases bound to those same names. The plain DXF above stays
    # exactly as it was for anyone who just wants a sketch to trace.
    _ho = None
    try:
        _ho = _simh.handoff_for_candidate(subsystem_key, _cand,
                                          frame_tag=_kk_frame_tag(long=True))
    except Exception as _he:                      # never break the export
        st.caption(f"Handoff extras unavailable: {_he}")

    _cols = st.columns(2)
    _cols[0].download_button(
        "⬇ Download DXF", data=(_ho["dxf"] if _ho else _dxf),
        file_name=(_ho["dxf_name"] if _ho else
                   f"kinematik_{_safe}_{_pick+1}.dxf"),
        mime="application/dxf", key=f"{key_prefix}_gdxf_dl")
    if _ho:
        _cols[1].download_button(
            "⬇ Simulation handoff (.zip)", data=_ho["bundle"],
            file_name=_ho["bundle_name"], mime="application/zip",
            key=f"{key_prefix}_handoff_dl",
            help="DXF with roles on layers, the mesh shortlist, the load "
                 "cases, and a manifest tying them together.")

    if _ho:
        _sec, _mesh = _ho["section"], _ho["mesh"]
        _b = _mesh.basis

        # --- the mesh shortlist proper ------------------------------------ #
        st.markdown("**Mesh shortlist** — three levels sized from this "
                    "section's own thinnest feature, not a fixed millimetre "
                    "value:")
        st.dataframe(_simh.mesh_rows(_mesh), width="stretch", hide_index=True)
        st.caption(
            f"Sizing basis: thinnest material **{_b['min_feature_mm']:g} mm** "
            f"({_b['min_feature_from']}). Method: **{_b['method']}** — "
            f"{_b['method_rationale']} Defeature below "
            f"{_b['defeature_mm']:g} mm. {_b['estimate_note']}")
        if _b.get("shell_alternative"):
            st.caption(f"↳ {_b['shell_alternative']}")

        # --- what the handoff recognised, so it can be checked ------------ #
        if _sec.fastener_groups:
            for _g in _sec.fastener_groups:
                _bolt = _g.bolt or {}
                st.caption(
                    f"🔩 **{_g.id}** — {_simh.pattern_phrase(_g)}. Starting "
                    f"pretension {_bolt.get('pretension_n', '—')} N "
                    f"(≈{_bolt.get('install_torque_nm', '—')} N·m at K="
                    f"{_bolt.get('nut_factor', '—')}). The thread is read back "
                    f"from the clearance hole and the preload is a starting "
                    f"value — K is where the real scatter lives, so set yours.")

        _st = _ho["study"]
        _need = [lc["name"] for lc in _st.load_cases if lc.get("required")]
        if _need:
            st.warning(
                "The handoff is complete except for " +
                ", ".join(f"`{n}`" for n in _need) +
                " — those load values aren't declared anywhere yet, so they're "
                "marked *required* rather than filled in with a guess. A run "
                "should stop on them.")
        else:
            st.caption(
                f"✓ Handoff ready: {_st.analysis_type.replace('_', ' ')} on "
                f"{_st.material['name']}, {len(_st.load_cases)} load case(s) "
                f"and {len(_st.constraints)} constraint(s), all bound to the "
                f"layer names in the DXF. Extrude {_sec.extrude_mm:g} mm "
                f"({_sec.extrude_source}).")

    # Immediately free up the memory holding those DXF text blocks. The del is
    # the actual win; the collection is throttled so it doesn't stall every
    # rerun (st.tabs runs this tab's code on every interaction).
    del _dxf
    _ho = None
    _mem.maybe_collect()
    _vc_disclaimer(f"the {_name.lower()} section")
# === END spliced block ===


# --------------------------------------------------------------------------- #
#  3.  Documentation — merged report + template library + sanity check         #
# --------------------------------------------------------------------------- #
# NOTE: the template library data (_DOC_TEMPLATES / _TMPL_BY_ID) is defined much
# earlier in the file — just above render_documentation_expander — because
# Streamlit executes this script top-to-bottom and the first subsystem tabs
# (suspension, powertrain, …) call render_documentation_center before this point
# in the file is ever reached. Defining the data here would raise NameError at
# those call sites and silently drop every tab to the simple fallback report.


# --- offline audio decode + model provisioning (pure infrastructure) ------- #
#
# The two helpers below are what turn "a memo sits attached but nothing fills
# in" into "upload → editable text". Neither is AI: _vm_ffmpeg is an audio
# CODEC (format A → 16 kHz mono WAV), and Vosk is a classical offline speech
# recognizer (a fixed acoustic/language model, deterministic, no network at
# recognition time, no generative model). Together they give the feature a
# GUARANTEED floor: every phone format the uploader advertises (.m4a, .mp3,
# .ogg, .webm, …) decodes, and there is always at least one engine that can
# turn it into text — offline, on the deployment, with no API key.

_DOC_EXTRA_KEY = "_kinematik_doc_extra_sections"


def publish_doc_sections(subsystem_key, sections):
    """Let a subsystem tab hand its live, computed report sections to the central
    DOCUMENTATION tab.

    The docs panels no longer live inside each subsystem tab, but some subsystems
    (e.g. Brakes) build report sections from numbers only computed while their tab
    runs. Those tabs call this to stash the sections in session_state; the
    Documentation tab reads them back via `get_doc_sections` so the report there
    still carries that subsystem-specific content. Never raises."""
    try:
        _store = st.session_state.setdefault(_DOC_EXTRA_KEY, {})
        _store[str(subsystem_key)] = list(sections or [])
    except Exception:
        pass


def get_doc_sections(subsystem_key):
    """Report sections for a subsystem: whatever its tab explicitly published,
    PLUS whatever the generic capture layer picked up from every feature that
    subsystem owns.

    Explicit sections come first because they are hand-authored and richer; the
    captured ones fill in for the ~38 features that have no bespoke publisher, so
    every subsystem's document carries real numbers instead of a list of verbs.
    Duplicate headings are not a problem — they read as complementary sections.
    """
    try:
        _explicit = list(st.session_state.get(_DOC_EXTRA_KEY, {}).get(
            str(subsystem_key), []))
    except Exception:
        _explicit = []
    try:
        return _explicit + _captured_sections_for_subsystem(subsystem_key)
    except Exception:
        return _explicit


_SEVERITY_MARK = {"ok": "✅", "warning": "⚠️", "fail": "❌", "info": "ℹ️"}

# Glyphs app messages already use to mark their own status. When a captured
# banner starts with one, prefixing a second severity mark renders as
# "✅ ✓ System voltage < 600 V" in the document — visibly unproofed.
_STATUS_GLYPHS = ("✓", "✗", "✅", "❌", "⚠️", "⚠", "ℹ️", "•", "🛑", "🔎")


def _mark_for(text, severity):
    """Severity glyph for a captured banner, unless it already has one."""
    _t = (text or "").lstrip()
    if _t.startswith(_STATUS_GLYPHS):
        return ""
    return _SEVERITY_MARK.get(severity, "•")


# Status class on a headline card -> the mark that goes in the report's results
# table. The app already colours these numbers green/amber on screen; carrying
# the same judgement into the document means a reader sees which numbers the
# tool was unhappy about instead of a uniform wall of figures.
_QUALITY_MARK = {"good": "ok", "warn": "⚠ check", "bad": "✗ fail",
                 "": "", None: ""}

# Markdown target scheme for captured figures. Must match
# suspension.project.FIGURE_SCHEME — the constant is duplicated rather than
# imported because project is a LAZY module here (see _SUSP_MODULES) and this
# builder runs on paths that must not force it to load.
_FIG_SCHEME = "kinematik-fig:"


def _captured_result_sections(feature):
    """(heading, [lines]) built from one feature's captured metrics + verdicts.

    Returns [] when nothing was captured, so a report simply omits the feature
    rather than carrying an empty heading.
    """
    _res = get_feature_results(feature)
    _metrics = _res.get("metrics") or []
    _verdicts = _res.get("verdicts") or []
    _artifacts = _res.get("artifacts") or []
    if not (_metrics or _verdicts or _artifacts):
        return []
    _label = _feature_label(feature)
    _out = []
    # Rationale FIRST. A design-review reader wants to know why a run happened
    # before they read what it produced, and putting it at the top is also the
    # only honest place to say it is missing — buried at the bottom, an absent
    # rationale reads as an afterthought rather than as the gap it is.
    try:
        _rl = _rat.report_lines(st.session_state, feature, _label)
    except Exception:
        _rl = []
    if _rl:
        _out.append((f"{_label} — why this was run", _rl))
    elif _metrics or _verdicts or _artifacts:
        _out.append((f"{_label} — why this was run", [
            "_No rationale recorded. The numbers below are reproducible; the "
            "reason they were produced is not — add a line in "
            "**Document this feature → Why did you run this?**_"]))
    if _metrics:
        # A TABLE, not a bullet list. These are the numbers a design-review
        # reader scans and cross-checks against the rules, and render_pdf
        # already lays Markdown tables out properly — a column of values you
        # can run an eye down beats 20 bullets that all read the same.
        _lines = ["| Result | Value | Status |", "|---|---|---|"]
        for _r in _metrics:
            _d = f" ({_r['delta']})" if _r.get("delta") else ""
            _lines.append(f"| {_r['label']} | **{_r['value']}**{_d} "
                          f"| {_QUALITY_MARK.get(_r.get('quality', ''), '')} |")
        _out.append((f"{_label} — results", _lines))
    if _verdicts:
        _lines = []
        for _r in _verdicts:
            _mark = _mark_for(_r.get("text", ""), _r.get("severity", "info"))
            _lines.append(f"- {_mark} {_r['text']}".replace("-  ", "- "))
        _out.append((f"{_label} — checks & verdicts", _lines))
    if _artifacts:
        # For plenty of features the plot or the table IS the result. Charts
        # become embedded figures; tables become real Markdown tables carrying
        # their actual values. Anything we could not capture keeps the text
        # description so the document still records that it exists.
        _lines = []
        for _i, _r in enumerate(_artifacts):
            _title = _r.get("title", "")
            _dtl = f" — {_r['detail']}" if _r.get("detail") else ""
            _tbl = _r.get("table")
            if _r.get("kind") == "chart" and _r.get("spec"):
                _cap = f"{_title}{_dtl}".replace("]", ")").replace("[", "(")
                _lines.append(f"![{_cap}]({_FIG_SCHEME}"
                              f"{figure_ref(feature, _i)})")
            elif _tbl and _tbl.get("header") and _tbl.get("rows"):
                # A heading the tab gave the table goes above it: fourteen
                # unlabelled quantity/value tables in a row cannot be told
                # apart by a reader, or checked by one.
                if _r.get("heading"):
                    _lines.append(f"**{_r['heading']}**")
                    _lines.append("")
                # No shape line above the table. The captured "title" for a table
                # is its shape line ("40 rows x 7 cols · Message, ID, …"),
                # which is a fine DESCRIPTION and a terrible heading to put
                # directly above the same column names. It goes underneath as
                # a caption, where it says what the reader can no longer see
                # once the rows are truncated.
                _lines.append("| " + " | ".join(_tbl["header"]) + " |")
                _lines.append("|" + "---|" * len(_tbl["header"]))
                _w = len(_tbl["header"])
                for _row in _tbl["rows"]:
                    _cells = (list(_row) + [""] * _w)[:_w]
                    _lines.append("| " + " | ".join(_cells) + " |")
                if _tbl.get("truncated"):
                    # Say so. A table quietly showing 60 of 300 rows is worse
                    # than one that admits it, because the reader cannot tell.
                    _lines.append(f"_Showing the first {len(_tbl['rows'])} of "
                                  f"{_tbl['total_rows']} rows._")
                # When the table is complete, NO caption. The captured title is
                # the shape line ("4 rows x 7 cols · Message, ID, DLC, …"),
                # which was worth printing back when it was all the report had.
                # Under the actual table it restates the column headers the
                # reader is already looking at and counts rows they can see.
                _lines.append("")
            else:
                _mark = "📈" if _r.get("kind") == "chart" else "📋"
                _lines.append(f"- {_mark} {_title}{_dtl}")
        _out.append((f"{_label} — charts & tables", _lines))
    return _out


def _captured_sections_for_subsystem(subsystem_key):
    """Captured sections for every feature this subsystem owns, in a stable
    order so the document doesn't reshuffle between runs."""
    _key = str(subsystem_key)
    _feats = sorted(f for f, s in _FEATURE_SUBSYS.items() if s == _key)
    _out = []
    for _f in _feats:
        _out.extend(_captured_result_sections(_f))
    return _out


def _render_doc_and_verdict(subsystem_key, *, key_prefix, extra_sections=None,
                            title_name=None, enable_voice=False):
    """Render the Document (report) surface for one subsystem.

    The per-subsystem VERDICT now lives on the main page (the Design-status
    board), combined with the Registry rollup — there is one honest whole-car
    board instead of a verdict buried per subsystem here. So this renders the
    document only; a small pointer sends anyone looking for the verdict to the
    top of the app."""
    _nm = title_name or _VC_LABEL.get(
        subsystem_key, subsystem_key.replace("-", " ").title())

    try:
        from ui import documentation_center as _docs_ui
        _docs_ui.render(
            _shell(), _FEATURE_SUBSYS, subsystem_key, key_prefix=f"{key_prefix}_dc",
            title_name=_nm, extra_sections=extra_sections,
            enable_voice=enable_voice)
    except Exception as _dc_err:
        # Graceful fallback to the original simple report. We surface a
        # short note (instead of silently swallowing) so a member — or
        # whoever is deploying — can see the merged Template + Sanity-check
        # hub failed to load and why, rather than wondering where the
        # template library went.
        st.caption(f"Showing the simple report — the merged template "
                   f"library couldn’t load here ({type(_dc_err).__name__}).")
        render_subsystem_documentation(
            subsystem_key, key_prefix=key_prefix,
            extra_sections=extra_sections, title_name=title_name)
        try:
            render_myth_check(subsystem_key, key_prefix=key_prefix)
        except Exception:
            pass

    st.caption("Looking for this subsystem's ✅/🔎/🛑 verdict? It now lives on "
               "the **Design status** board at the top of the app, next to the "
               "whole-car readiness rollup.")


def _render_mesh_section(subsystem_key, *, key_prefix, mesh_candidates=None,
                         title_name=None):
    """Render the Mesh & DXF export surface for one subsystem.

    The flow strip explains input → calculate → mesh → export; render_mesh_and_dxf
    does the actual section short-list + DXF work."""
    _nm = title_name or _VC_LABEL.get(
        subsystem_key, subsystem_key.replace("-", " ").title())
    try:
        _hint = _EXPORT_SOURCE_HINT.get(subsystem_key) or {}
        _where = _hint.get("where", f"the {_nm} tab")
        _render_mesh_dxf_flow_strip(_where, subsystem_key=subsystem_key)
        render_mesh_and_dxf(
            subsystem_key, key_prefix=f"{key_prefix}_mesh",
            candidates=mesh_candidates, title_name=_nm)
    except Exception as _me:
        st.caption(f"Mesh/DXF export unavailable: {_me}")


def render_documentation_expander(subsystem_key, *, key_prefix,
                                  extra_sections=None, title_name=None,
                                  mesh_candidates=None):
    """Legacy collapsed 'Documentation & checks' panel for any subsystem.

    Documentation now lives in its own top-level DOCUMENTATION tab (a subsystem
    picker with 📄 Document and 📐 Mesh & DXF sub-tabs), so this panel
    is no longer dropped into each subsystem tab. It is kept as a thin wrapper —
    delegating to the same `_render_doc_and_verdict` / `_render_mesh_section`
    helpers the Documentation tab uses — so any remaining caller still works and
    the two surfaces can never drift. Deliberately does NOT enable the
    🎙️ voice-memo prefill (enable_voice stays False): speech-to-text is
    isolated to the Documentation tab and Lead Notes for now."""
    _nm = title_name or _VC_LABEL.get(
        subsystem_key, subsystem_key.replace("-", " ").title())
    with st.expander(f"📄  {_nm} — documentation & export",
                     expanded=False):
        _doc_verdict, _mesh = st.tabs(
            ["📄 Document", "📐 Mesh & DXF"])
        with _doc_verdict:
            _render_doc_and_verdict(
                subsystem_key, key_prefix=key_prefix,
                extra_sections=extra_sections, title_name=_nm)
        with _mesh:
            _render_mesh_section(
                subsystem_key, key_prefix=key_prefix,
                mesh_candidates=mesh_candidates, title_name=_nm)


def _render_mesh_dxf_flow_strip(where_label, subsystem_key=None):
    """A one-glance 'how to use this' strip: input -> calculate -> mesh -> export.

    Sits at the top of every Mesh & DXF expander so a member immediately sees the
    four stages and, crucially, WHERE each one happens — the inputs live in their
    own tab, the section/short-list is computed here, and the DXF drops out at the
    end. `where_label` names the tab whose numbers feed this export.

    Suspension is the exception the wording has to respect: it has no tab tool to
    'run'. Its section is published PASSIVELY from the sidebar hardpoint editor —
    the moment the upper and lower ball joints exist, the app measures their span
    and the mount-plate section appears. Telling a suspension user to 'run the
    tab's tool' sends them hunting for a button that isn't there, which is the
    single biggest source of 'the suspension export doesn't work' confusion. So
    for suspension we describe what actually happens instead."""
    if subsystem_key == "suspension":
        _steps = [
            ("Input", where_label,
             "Set your <b>upper</b> and <b>lower outer ball joints</b> in the "
             "📐 Kinematics tab. There&rsquo;s no button to press &mdash; having the "
             "points is the input."),
            ("Calculate", "automatic, no tool to run",
             "The app measures the <b>span</b> between the two ball joints and "
             "uses it as the upright mount <b>PCD</b>; a tie-rod outer adds a "
             "3rd bolt. This happens the instant the points exist."),
            ("Mesh", "here &amp; in your FEA",
             "The mount-plate section appears below on its own. Pick it, then "
             "mesh in Ansys / your FEA."),
            ("Export", "⬇ Download DXF, here",
             "One closed sketch &rarr; SolidWorks: import, size the plate around "
             "the real PCD, then extrude."),
        ]
    elif subsystem_key == "electrics":
        _steps = [
            ("Input", where_label,
             "Set your <b>series</b> and <b>parallel</b> cell counts in the "
             "Accumulator tab. There&rsquo;s no export button &mdash; sizing the "
             "pack is the input."),
            ("Calculate", "automatic, no tool to run",
             "The app splits the pack into isolatable <b>&lt;120 V segments</b>, "
             "lays one segment&rsquo;s cells out as a grid, and wraps it in a "
             "housing wall &mdash; that grid is the box cross-section, published "
             "the instant the pack is sized."),
            ("Mesh", "here &amp; in your FEA",
             "The segment-box section (outer wall + inner cavity) appears below "
             "on its own. Pick it, then mesh in Ansys / your FEA."),
            ("Export", "⬇ Download DXF, here",
             "One closed sketch of <b>one segment</b> &rarr; SolidWorks: import, "
             "extrude to the segment length, then mesh."),
        ]
    elif subsystem_key == "cooling":
        _steps = [
            ("Input", where_label,
             "Add your <b>radiator as a 3D part</b> and type its real <b>width "
             "&amp; height in mm</b>. There&rsquo;s no export button &mdash; the "
             "part&rsquo;s size is the input."),
            ("Calculate", "automatic, no tool to run",
             "The app takes the part&rsquo;s <b>front face</b> (width × height) "
             "as the radiator <b>core face</b> the moment the dimensions exist; "
             "the part&rsquo;s length becomes the core depth to extrude by."),
            ("Mesh", "here &amp; in your FEA",
             "The core-face rectangle appears below on its own. Pick it, then "
             "mesh in Ansys / your FEA."),
            ("Export", "⬇ Download DXF, here",
             "One closed sketch of the core face &rarr; SolidWorks: import, "
             "extrude by the core depth, then mesh."),
        ]
    elif subsystem_key == "chassis":
        _steps = [
            ("Input", where_label,
             "Set the two <b>gusset leg lengths</b> in the Chassis tab &mdash; "
             "or add the node as a <b>3D part</b> and type its size. Either "
             "path feeds the same export."),
            ("Calculate", "on tab input / part entry",
             "The app draws a right-triangle <b>gusset plate</b> to those two "
             "legs and drops in starter bolt holes. It publishes the moment the "
             "legs are set."),
            ("Mesh", "here &amp; in your FEA",
             "The gusset-plate section appears below on its own. Pick it, then "
             "mesh in Ansys / your FEA."),
            ("Export", "⬇ Download DXF, here",
             "One closed sketch &rarr; SolidWorks: import, set plate thickness "
             "from the joint load, then extrude."),
        ]
    else:
        _steps = [
            ("Input", where_label,
             "Enter your real numbers in the tab &mdash; the section is drawn "
             "from them, never guessed."),
            ("Calculate", "same tab, automatically",
             "Run the tab&rsquo;s tool; it computes the section and a "
             "short-list of what&rsquo;s worth meshing."),
            ("Mesh", "here &amp; in your FEA",
             "Pick a short-listed section below, then mesh the survivors in "
             "Ansys / your FEA."),
            ("Export", "⬇ Download DXF, here",
             "One closed sketch &rarr; SolidWorks: import, extrude/revolve, "
             "then mesh."),
        ]
    _cells = []
    for i, (title, here, sub) in enumerate(_steps):
        _cells.append(
            f'<div class="flow-step">'
            f'<span class="flow-badge"><span class="flow-n">{i+1}</span>{title}</span>'
            f'<span class="flow-here">{here}</span>'
            f'<span class="flow-sub">{sub}</span></div>')
        if i < len(_steps) - 1:
            _cells.append('<span class="flow-arrow">&rarr;</span>')
    st.markdown('<div class="flow-strip">' + "".join(_cells) + '</div>',
                unsafe_allow_html=True)


def render_mesh_and_dxf_expander(subsystem_key, *, key_prefix,
                                 candidates=None, title_name=None):
    """Standalone per-tab Mesh & DXF export, mirroring the Brakes tab layout.

    The Mesh & DXF export used to be buried as a third sub-tab inside every
    subsystem's documentation panel. It is now its own collapsible feature that
    each applicable subsystem tab drops into its body — the same shape the
    Brakes tab already uses for its rotor short-list + DXF export. Same physics,
    same single source of truth (`render_mesh_and_dxf` still does the work); only
    the placement changes: a dedicated '📐 … — mesh & DXF export' expander that
    reads the tab's live, member-entered numbers.

    Call this once, near the bottom of a subsystem tab body, right beside its
    `render_documentation_expander(...)` call."""
    _nm = title_name or _VC_LABEL.get(
        subsystem_key, subsystem_key.replace("-", " ").title())
    with st.expander(f"📐  {_nm} — mesh & DXF export", expanded=False):
        _hint = _EXPORT_SOURCE_HINT.get(subsystem_key) or {}
        _where = _hint.get("where", f"the {_nm} tab")
        _render_mesh_dxf_flow_strip(_where, subsystem_key=subsystem_key)
        try:
            render_mesh_and_dxf(
                subsystem_key, key_prefix=f"{key_prefix}_mesh",
                candidates=candidates, title_name=_nm)
        except Exception as _me:
            st.caption(f"Mesh/DXF export unavailable: {_me}")


def render_process_library(subsystem_key, *, key_prefix, title=None):
    """Render the 'how is this made?' search box + results inside a tab.

    Designed to be frictionless for a brand-new member who does NOT yet know
    manufacturing vocabulary: the search box is always visible (no hunting in an
    expander), the subsystem's articles are shown immediately even before you
    type anything, and one-tap example chips run a real search for you. Results
    are scoped to ``subsystem_key`` plus shared "general" rows; ``key_prefix``
    keeps widget keys unique so the feature can live in many tabs at once.
    """
    _label = proclib_mod.SUBSYSTEM_LABELS.get(subsystem_key, subsystem_key)
    df = _proclib_load()


    # Gate: only show the process library if the user opts in.
    _show_pl = st.checkbox(
        "New on this part / not sure how to approach it?",
        key=f"{key_prefix}_proclib_gate",
        value=False,
    )
    if _show_pl:
        _qkey = f"{key_prefix}_proclib_q"
        # A pending chip tap writes the query here, before the text_input is built.
        _pending = st.session_state.pop(f"{_qkey}__pending", None)
        if _pending is not None:
            st.session_state[_qkey] = _pending

        # --- Always-visible header + search box (no outer expander to click). --- #
        st.markdown(
            '<p class="hint" style="margin:6px 0 4px;">🛠️ <b>New to this part? '
            'Not sure how it\u2019s made?</b> Type what you\u2019re working on below '
            "\u2014 a component (<i>upright, wishbone, busbar, rotor</i>) or a "
            "process (<i>carbon layup, TIG, bonding</i>) \u2014 or just tap one of "
            "the examples. Real resources appear instantly, each with a one-line "
            "summary so you click the right one.</p>",
            unsafe_allow_html=True)

        # Tap-only questionnaire on-ramp (sits above the search box).
        _render_proclib_questionnaire(df, subsystem_key, key_prefix=key_prefix)

        _qcol, _btncol = st.columns([7, 1])
        _q = _qcol.text_input(
            "Search the process library",
            key=_qkey,
            placeholder="e.g. upright, carbon layup, busbar welding, brake rotor…",
            label_visibility="collapsed")
        if _btncol.button("Clear", key=f"{key_prefix}_proclib_clear",
                          help="Clear the search and browse the whole pool again."):
            st.session_state[f"{_qkey}__pending"] = ""
            st.rerun()

        # --- One-tap example chips, pulled from THIS subsystem's real articles. -- #
        _chips = _proclib_chip_words(df, subsystem_key, n=6)
        if _chips:
            st.markdown('<p class="hint" style="margin:6px 0 2px;">Try:</p>',
                        unsafe_allow_html=True)
            _ccols = st.columns(len(_chips))
            for _ci, _word in enumerate(_chips):
                if _ccols[_ci].button(_word, key=f"{key_prefix}_chip_{_ci}",
                                      width='stretch'):
                    st.session_state[f"{_qkey}__pending"] = _word
                    st.rerun()

        _all_pool = st.checkbox(
            "Search every subsystem (not just this one)",
            key=f"{key_prefix}_proclib_all", value=False)

        _sub = None if _all_pool else subsystem_key
        try:
            _res = proclib_mod.filter_library(df, _q, subsystem=_sub,
                                              include_general=True)
        except Exception:
            _res = df.iloc[0:0]

        _total_pool = len(proclib_mod.filter_library(df, "", subsystem=_sub,
                                                     include_general=True))
        if not _q.strip():
            # Empty box: browse the whole pool right away — no dead end for someone
            # who doesn't know what to type yet.
            st.caption(f"Showing all {_total_pool} articles for {_label} "
                       "(plus shared basics). Type or tap above to narrow it down.")
        else:
            st.caption(f"{len(_res)} of {_total_pool} articles match "
                       f"\u201c{_q.strip()}\u201d.")

        if len(_res) == 0 and _q.strip():
            st.info("No matches yet. Try a shorter or more general word (e.g. just "
                    "\u201cweld\u201d or \u201ccarbon\u201d), tap a *Try* chip, or "
                    "tick *Search every subsystem*. Still nothing? Add the resource "
                    "you wish existed at the bottom \u2014 the next new member will "
                    "thank you.")
        else:
            # Card per article: bold component + process, 2-sentence summary, link.
            _proclib_render_cards(_res, show_subsystem=_all_pool)

        # ---- Add to the shared library (anyone on the team) ---------------- #
        with st.expander("➕  Add an article to the shared library", expanded=False):
                st.markdown(
                    '<p class="hint" style="margin:0 0 6px;">Found a good resource, '
                    "or know how a part is really made here? Add it — it saves to the "
                    "team's shared workbook so everyone sees it on their next "
                    "load.</p>", unsafe_allow_html=True)
                _c1, _c2 = st.columns(2)
                _f_comp = _c1.text_input("Component", key=f"{key_prefix}_pl_comp",
                                         placeholder="e.g. Upright / Knuckle")
                _f_proc = _c2.text_input("Process", key=f"{key_prefix}_pl_proc",
                                         placeholder="e.g. 5-axis CNC")
                _sub_keys = list(proclib_mod.SUBSYSTEMS)
                _def_idx = _sub_keys.index(subsystem_key) if subsystem_key in _sub_keys else len(_sub_keys) - 1
                _f_sub = st.selectbox(
                    "Subsystem pool", _sub_keys, index=_def_idx,
                    format_func=lambda k: proclib_mod.SUBSYSTEM_LABELS.get(k, k),
                    key=f"{key_prefix}_pl_sub")
                _f_summ = st.text_input(
                    "Summary (1\u20132 sentences: what it covers + why it helps)",
                    key=f"{key_prefix}_pl_summ",
                    placeholder="What does the article cover, and why is it useful "
                                "to someone making this part?")
                _f_link = st.text_input("Link (URL)", key=f"{key_prefix}_pl_link",
                                        placeholder="https://…")
                _c3, _c4 = st.columns(2)
                _f_tags = _c3.text_input("Extra search tags (optional)",
                                         key=f"{key_prefix}_pl_tags",
                                         placeholder="comma, separated, keywords")
                _f_who = _c4.text_input("Your name (optional)",
                                        key=f"{key_prefix}_pl_who",
                                        placeholder="so the team knows who to ask")
                if st.button("Add to library", key=f"{key_prefix}_pl_add"):
                    if not _f_comp.strip() and not _f_proc.strip():
                        st.warning("Give at least a component or a process.")
                    elif not _f_link.strip():
                        st.warning("Add a link so the article is actually reachable.")
                    else:
                        try:
                            st.session_state.proclib_df = proclib_mod.append_row(
                                _f_comp, _f_proc, _f_sub, _f_summ, _f_link,
                                tags=_f_tags, added_by=_f_who)
                            st.success("Added to the shared library. Reloading…")
                            st.rerun()
                        except Exception as _e:
                            st.error(f"Couldn't save: {_e}")

        # Download the whole workbook for offline reference / backup.
        try:
            _full = _proclib_load()
            _csv = _full.to_csv(index=False)
            st.download_button(
                "⬇️  Download the full library (CSV)", _csv,
                file_name="process_library.csv", mime="text/csv",
                key=f"{key_prefix}_proclib_dl")
        except Exception:
            pass


tab1        = _id_to_container["kinematics"]
tab2        = _id_to_container["roll"]
# Grip Balance is no longer a standalone tab — it is rendered as a collapsible
# window inside the Tire & Grip tab (see render_grip_balance / tab9).
tab4        = _id_to_container["model3d"]
tab_aero    = _id_to_container["aero"]
tab_ev      = _id_to_container["ev"]
tab_accum   = _id_to_container["accum"]
tab_brake   = _id_to_container["brakes"]
tab_cost    = _id_to_container["cost"]
tab5c       = _id_to_container["compliance"]
tab6        = _id_to_container["teamfit"]
tab7        = _id_to_container["weight"]
tab8        = _id_to_container["notes"]
tab9        = _id_to_container["tire"]
tab10       = _id_to_container["setup"]
# "laptime" is now the merged TRACK TESTING tab (lap time + GGV + transient, each
# in its own collapsible window under one shared Powertrain & aero window). GGV
# and Transient are no longer standalone tabs.
tab_track   = _id_to_container["laptime"]
tab12       = _id_to_container["validation"]
tab13       = _id_to_container["integration"]
tab_registry = _id_to_container["registry"]
tab_docs    = _id_to_container["docs"]
tab_analytics = _id_to_container["analytics"]
tab_pcb     = _id_to_container["pcb"]
tab_tractive = _id_to_container["tractive"]
tab_dfmea    = _id_to_container["dfmea"]
tab_frames   = _id_to_container["frames"]
tab_proof    = _id_to_container["proof"]
tab_saboteur = _id_to_container["saboteur"]
tab_phantom  = _id_to_container["phantom"]
tab_earshot  = _id_to_container["earshot"]
tab_fusebox  = _id_to_container["fusebox"]
tab_ghost    = _id_to_container["ghost"]
tab_phantom_env = _id_to_container["phantom_env"]
tab_thermic  = _id_to_container["thermic"]
tab_stochastic = _id_to_container["stochastic"]
tab_genesis  = _id_to_container["genesis"]
tab_genesis_fc = _id_to_container["genesis_fc"]
tab_forge    = _id_to_container["forge"]
tab_morph    = _id_to_container["morph"]
tab_omni     = _id_to_container["omni"]
tab_flexgen  = _id_to_container["flexgen"]
tab_daq      = _id_to_container["daq"]

# --- 🎯 Proof Planner — first tab under the ui/ strangulation pattern. ------ #
# All physics lives in suspension/proof_engine.py; all drawing in
# ui/proof_planner.py. This shell only routes the container. New tabs land
# this way from now on (see ui/__init__.py and CONTRIBUTING.md).
with tab_proof:
    try:
        from ui import proof_planner as _proof_planner_mod
        _proof_planner_mod.render()
    except Exception as _pp_err:            # noqa: BLE001 — a broken tab must
        st.error(f"Proof Planner failed to render: {_pp_err}")  # not kill the app

# --- 🧨 Saboteur — adversarial pre-flight, same ui/ pattern. ---------------- #
# All physics lives in suspension/saboteur.py; all drawing in ui/saboteur.py.
with tab_saboteur:
    try:
        from ui import saboteur as _saboteur_mod
        _saboteur_mod.render()
    except Exception as _sb_err:            # noqa: BLE001 — a broken tab must
        st.error(f"Saboteur failed to render: {_sb_err}")  # not kill the app

# --- 👻 Phantom Car — the margin audit, same ui/ pattern. ------------------ #
# All physics lives in suspension/phantom_car.py; all drawing in
# ui/phantom_car.py. Shares the proof_pedigree session map with the Proof
# Planner and the Saboteur — one pedigree, three consumers, on purpose.
with tab_phantom:
    try:
        from ui import phantom_car as _phantom_mod
        _phantom_mod.render()
    except Exception as _ph_err:            # noqa: BLE001 — a broken tab must
        st.error(f"Phantom Car failed to render: {_ph_err}")  # not kill app

# --- 🎙️ Earshot — the test-day power audit, same ui/ pattern. -------------- #
# All statistics live in suspension/earshot.py; all drawing in ui/earshot.py.
# Reads the same pedigree the Proof Planner maintains — one ledger, fourth
# consumer, on purpose: the noise floor and effect sizes are ledger numbers.
with tab_earshot:
    try:
        from ui import earshot as _earshot_mod
        _earshot_mod.render()
    except Exception as _ear_err:           # noqa: BLE001 — a broken tab must
        st.error(f"Earshot failed to render: {_ear_err}")  # not kill the app

# --- ⛓️ Fusebox — the failure-order audit, same ui/ pattern. ---------------- #
# All statistics live in suspension/fusebox.py; all drawing in ui/fusebox.py.
# Capacities are new one-line declarations, but their σ pricing is the exact
# Proof Engine evidence-grade band law — one pedigree law, fifth consumer.
with tab_fusebox:
    try:
        from ui import fusebox as _fusebox_mod
        _fusebox_mod.render()
    except Exception as _fb_err:            # noqa: BLE001 — a broken tab must
        st.error(f"Fusebox failed to render: {_fb_err}")  # not kill the app

# --- 👻🔩 Ghost Topology — transient compliance audit, same ui/ pattern. ----- #
# All physics lives in suspension/ghost_topology.py (joining kinematics,
# loadpath, compliance and the transient solver); all drawing in
# ui/ghost_topology.py. Reads the live hardpoints when the Kinematics tab has
# set them — one geometry, another consumer, on purpose.
with tab_ghost:
    try:
        from ui import ghost_topology as _ghost_mod
        _ghost_mod.render()
    except Exception as _gh_err:            # noqa: BLE001 — a broken tab must
        st.error(f"Ghost Topology failed to render: {_gh_err}")  # not kill app

# --- 📦👻 Phantom Envelope — swept-load packaging, same ui/ pattern. -------- #
# All physics lives in suspension/phantom_envelope.py (which joins kinematics,
# compliance and the Ghost Topology engine); all drawing in
# ui/phantom_envelope.py. Reads the live hardpoints when the Kinematics tab has
# set them — one geometry, another consumer, on purpose. Carves the rigid motion
# sweep and the compliance-warped loaded sweep, and answers 'does my mount clear
# the arm?' as a fast clearance query against the swept capsules.
with tab_phantom_env:
    try:
        from ui import phantom_envelope as _phantom_env_mod
        _phantom_env_mod.render()
    except Exception as _pe_err:            # noqa: BLE001 — a broken tab must
        st.error(f"Phantom Envelope failed to render: {_pe_err}")  # not kill app

# --- 👻🔥 ThermicPatch — flash-heat grip window, same ui/ pattern. ---------- #
# All physics lives in suspension/thermic_patch.py (a lightweight 3-node radial
# thermal ladder that reuses suspension/tire_thermal.py's parameters, marched
# along the same transient the Ghost Topology engine solves); all drawing in
# ui/thermic_patch.py. Reads no live hardpoints — it consumes the transient
# force/slip history and scales Pacejka grip by core temperature per instant.
with tab_thermic:
    if _tab_should_run("thermic"):
        try:
            from ui import thermic_patch as _thermic_mod
            _thermic_mod.render()
        except Exception as _tp_err:            # noqa: BLE001 — a broken tab must
            st.error(f"ThermicPatch failed to render: {_tp_err}")  # not kill app

# --- 🎲🛡️ Stochastic Inversion — manufacturing yield, same ui/ pattern. ----- #
# All physics lives in suspension/kinematik_stochastic.py (a Monte Carlo /
# priced-linearisation tolerance layer over the rigid kinematics solver); all
# drawing in ui/kinematik_stochastic.py. Reads the live hardpoints when the
# Kinematics tab has set them — one geometry, another consumer, on purpose.
with tab_stochastic:
    try:
        from ui import kinematik_stochastic as _stoch_mod
        _stoch_mod.render()
    except Exception as _sx_err:            # noqa: BLE001 — a broken tab must
        st.error(f"Stochastic Inversion failed to render: {_sx_err}")  # not kill app

# --- 🧬 InverseGenesis — the stochastic inverse engine, same ui/ pattern. --- #
# All physics lives in suspension/inverse_genesis.py (deterministic reverse
# gradients through the rigid kinematics solver, a legal-volume/keep-out
# boundary filter speaking the Phantom Envelope query dialect, and a
# build-yield co-optimizer over the Stochastic Inversion tolerance fields);
# all drawing in ui/inverse_genesis.py. Reads the live hardpoints when the
# Kinematics tab has set them, and can write the generated geometry back —
# one geometry, another consumer AND the first producer, on purpose.
with tab_genesis:
    try:
        from ui import inverse_genesis as _genesis_mod
        _genesis_mod.render()
    except Exception as _ig_err:            # noqa: BLE001 — a broken tab must
        st.error(f"InverseGenesis failed to render: {_ig_err}")  # not kill app

# --- 🧬🏁 InverseGenesis-FullCar — full-vehicle inverse, same ui/ pattern. -- #
# All physics lives in suspension/inverse_genesis_fullcar.py (staged
# deterministic inverse search over the battery/architecture/gear grid, one
# consistent car per candidate through the QSS lap chain and the transient
# pack-thermal network, the corner-level InverseGenesis reused for hardpoint
# synthesis); all drawing in ui/inverse_genesis_fullcar.py. Can stage the
# winner's derived kinematic intent for the corner InverseGenesis tab.
with tab_genesis_fc:
    try:
        from ui import inverse_genesis_fullcar as _fc_mod
        _fc_mod.render()
    except Exception as _fc_err:            # noqa: BLE001 — a broken tab must
        st.error(f"InverseGenesis-FullCar failed to render: {_fc_err}")  # not kill app

# --- ⚡🔩 SimulForge — unified mechatronic co-solver, same ui/ pattern. ------ #
# All physics lives in suspension/simulforge.py (joining transient,
# ghost_topology, fusebox and earshot); all drawing in ui/simulforge.py.
# Reads the live hardpoints when the Kinematics tab has set them — one
# geometry, another consumer, on purpose.
with tab_forge:
    try:
        from ui import simulforge as _forge_mod
        _forge_mod.render()
    except Exception as _sfg_err:           # noqa: BLE001 — a broken tab must
        st.error(f"SimulForge failed to render: {_sfg_err}")  # not kill app

# --- 🕸️🔩 MorphMesh — structural auto-synthesizer, same ui/ pattern. -------- #
# All physics lives in suspension/morphmesh.py (joining ghost_topology,
# kinematics and the stochastic shop classes: transient load fan → multi-case
# SIMP growth → morphological fabrication audit that REJECTS unbuildable
# ribs); all drawing in ui/morphmesh.py. Reads the live hardpoints when the
# Kinematics tab has set them — one geometry, another consumer, on purpose.
with tab_morph:
    try:
        from ui import morphmesh as _morph_mod
        _morph_mod.render()
    except Exception as _mmx_err:           # noqa: BLE001 — a broken tab must
        st.error(f"MorphMesh failed to render: {_mmx_err}")  # not kill app

# --- 🪐 OmniCore — vehicle-synthesis referee, same ui/ pattern. ------------- #
# All physics lives in suspension/omnicore.py (mission-prompt grammar with a
# printed parse receipt → shared-hardpoint lattice run through InverseGenesis,
# SimulForge + Ghost audit and MorphMesh → refereed Pareto front with named
# vetoes and dominance receipts → self-healing digital twin: defect-signature
# match + gain de-rate + shim spec); all drawing in ui/omnicore.py. Reads the
# live hardpoints when the Kinematics tab has set them — one geometry, every
# engine, one referee, on purpose.
with tab_omni:
    try:
        from ui import omnicore as _omni_mod
        _omni_mod.render()
    except Exception as _omni_err:          # noqa: BLE001 — a broken tab must
        st.error(f"OmniCore failed to render: {_omni_err}")  # not kill app

# --- 🌿🔩 FlexGen — compliant kinematics synthesizer, same ui/ pattern. ------ #
# All physics lives in suspension/flexgen.py (a pseudo-rigid-body /
# discretized-elastica blade solver with analytic tangent Hessian: non-linear
# compliance matrix, strain-energy → equivalent-spring accounting, Goodman
# fatigue + computed-buckling lint, STEP/STL/orientation-map export); all
# drawing in ui/flexgen.py. Standalone by design — the blade is sized from
# declared corner loads, so a chassis lead can run it before any hardpoint
# set exists.
with tab_flexgen:
    try:
        from ui import flexgen as _flexgen_mod
        _flexgen_mod.render()
    except Exception as _fxg_err:           # noqa: BLE001 — a broken tab must
        st.error(f"FlexGen failed to render: {_fxg_err}")  # not kill the app

# --- 📡 Data Acquisition — the vehicle-side channel plan. ------------------- #
# All physics/arithmetic lives in suspension/daq_plan.py (CAN frame lengths and
# bus load, response-time latency, Nyquist, ADC quantisation, rail current,
# ΔT error propagation, UART link budget); all drawing in ui/daq_plan.py.
# Standalone by design — a data-acq lead can plan channels before any
# hardpoint set, ledger or CAD exists, because the sensor list is its own
# input. This is the tab the `dataacq` role previously did not have.
with tab_daq:
    try:
        from ui import daq_plan as _daq_mod
        _daq_mod.render()
    except Exception as _daq_err:           # noqa: BLE001 — a broken tab must
        st.error(f"Data Acquisition failed to render: {_daq_err}")  # not kill the app
    # --- Check your CAN definitions: DBC files against firmware IDs (ui/can_check.py). --- #
    try:
        from ui import can_check as _can_check_ui
        _can_check_ui.render()
    except Exception as _can_err:           # noqa: BLE001 — a broken panel must not kill the tab
        st.error(f"CAN definition check failed to render: {_can_err}")
tab_car = tab4

# Global live notifier: polls the shared store and toasts every session when any
# lead posts a note, on whatever tab they're currently viewing. Runs on its own
# timer (fragment) so it doesn't re-run the whole app. Rendered outside the tab
# blocks so the toast + unread banner reach all users everywhere in the UI.
_note_notification_fragment()


travels = [st_.travel for st_ in sweep]
# Unit-aware copies for plotting (mm in metric, in in US). Angles are unitless.
travels_u = [units_mod.from_metric(t, "mm") for t in travels]
_U_TRAVEL = units_mod.label("mm")

# ----------------------------- TAB 1 --------------------------------------- #
with tab1:
  from ui import kinematics as _kinematics_ui
  _kinematics_ui.render(_shell(), _CAPTURE_HEADING_KEY, _TOPO_LABELS, _U_LEN, _U_TRAVEL, _ad, _as, _mr,
      _mr_real, _spring_demo, _topo, _wr, bump_steer, camber_gain, hp, kin, rear_kin, s, solve_ok, sweep,
      travels_u)

# ----------------------------- TAB 2 --------------------------------------- #
with tab2:
  # The car inputs this tab reads, editable here (shared with every tab).
  render_car_basics("roll")
  render_springs("roll")
  try:
    render_process_library("suspension", key_prefix="roll_pl")
  except Exception:
    pass
  # NOTE: a per-state rc_heights loop used to run here (41 roll-centre solves on
  # every rerun) but its result was never used — only rc_static below is. Dropped
  # it; that's 41 fewer solves per interaction on this tab.
  rc_static = veh.roll_center_height(kin, veh.p.track_front)

  with st.expander("📊  Tire vertical load vs lateral g — roll centres · LLT",
                   expanded=False):
    c1, c2 = st.columns([1.3, 1])
    # load transfer vs lateral g
    gs = np.linspace(0, 1.8, 30)
    fl, fr, rl, rr = [], [], [], []
    for g in gs:
        ld, _ = veh.lateral_load_transfer(g)
        fl.append(ld.fl); fr.append(ld.fr); rl.append(ld.rl); rr.append(ld.rr)
    figL = go.Figure()
    _cv = lambda arr: [units_mod.from_metric(v, "N") for v in arr]
    figL.add_trace(go.Scatter(x=gs, y=_cv(fr), name="Front outer", line=dict(color=CYAN, width=3)))
    figL.add_trace(go.Scatter(x=gs, y=_cv(fl), name="Front inner", line=dict(color=CYAN, width=1.5, dash="dot")))
    figL.add_trace(go.Scatter(x=gs, y=_cv(rr), name="Rear outer", line=dict(color=AMBER, width=3)))
    figL.add_trace(go.Scatter(x=gs, y=_cv(rl), name="Rear inner", line=dict(color=AMBER, width=1.5, dash="dot")))
    figL.update_layout(**PLOT_LAYOUT, title="Tire vertical load vs lateral g",
                       xaxis_title="lateral acceleration (g)",
                       yaxis_title=units_mod.ulabel("vertical load (N)"),
                       height=380)
    c1.plotly_chart(figL, width='stretch')

    info = veh.lateral_load_transfer(1.2)[1]
    c2.markdown(metric("Roll-centre F", f"{info['rc_front']:.0f}", "mm"), unsafe_allow_html=True)
    c2.markdown(metric("Roll-centre R", f"{info['rc_rear']:.0f}", "mm"), unsafe_allow_html=True)
    c2.markdown(metric("Body roll @1.2g", f"{info['roll_angle']:.2f}", "°",
                       "good" if info['roll_angle'] < 2.5 else "warn"), unsafe_allow_html=True)
    c2.markdown(metric("Front LLT @1.2g", f"{info['ltd_front']:.0f}", "N"), unsafe_allow_html=True)
    c2.markdown(metric("Rear LLT @1.2g", f"{info['ltd_rear']:.0f}", "N"), unsafe_allow_html=True)

  # Roll-centre migration through travel — the honest picture vs a static number.
  with st.expander("📈  Roll-centre height migration vs travel", expanded=False):
    _rcm_sig = (st.session_state.get("_sweep_sig"),
                round(float(veh.p.track_front), 3))
    mt, mrc = _memo(
        "roll_center_migration", _rcm_sig,
        lambda: veh.roll_center_migration(kin, veh.p.track_front, -30, 30, 21))
    figM = go.Figure()
    figM.add_trace(go.Scatter(
        x=[units_mod.from_metric(v, "mm") for v in mt],
        y=[units_mod.from_metric(v, "mm") for v in mrc], mode="lines",
        line=dict(color="#9b8cff", width=3)))
    figM.update_layout(**PLOT_LAYOUT, title="Roll-centre height migration vs travel",
                       xaxis_title=units_mod.ulabel("travel (mm, + bump)"),
                       yaxis_title=units_mod.ulabel("RC height (mm)"),
                       height=300)
    st.plotly_chart(figM, width='stretch')
    _rc_swing = max(mrc) - min(mrc) if all(np.isfinite(mrc)) else float("nan")
    _uL = units_mod.label("mm")
    _rc_swing_d = units_mod.from_metric_delta(_rc_swing, "mm")
    _travel_d = units_mod.from_metric_delta(30, "mm")
    st.markdown(f'<p class="hint">Across ±{_travel_d:.0f} {_uL} of travel the front '
                f'roll centre moves {_rc_swing_d:.0f} {_uL}. Large RC migration means '
                f'the load-transfer balance shifts as the car heaves and rolls — a '
                f'flatter curve is generally more predictable. The load-transfer numbers '
                f'above use the static RC; this plot shows how much that assumption '
                f'drifts under travel.</p>', unsafe_allow_html=True)

    _rc_static_d = units_mod.from_metric(rc_static, "mm")
    _rc_lo = units_mod.from_metric(20, "mm")
    _rc_hi = units_mod.from_metric(60, "mm")
    st.markdown(f'<p class="hint">Roll centre sits {_rc_static_d:.0f} {_uL} above ground at '
                f'the front. A higher RC reduces body roll but adds jacking and lateral '
                f'scrub; most FSAE cars keep it {_rc_lo:.0f}–{_rc_hi:.0f} {_uL}. The '
                f'geometric/elastic split of load transfer is what you tune with bar '
                f'stiffness and RC height to set the balance.</p>', unsafe_allow_html=True)
    st.markdown('<p class="hint" style="border-left:2px solid #5a4317;padding-left:10px;">'
                '<b>Steady-state model.</b> These numbers assume sustained cornering at '
                'the given lateral g — they capture the car loaded and balanced mid-corner, '
                'but not transient load: turn-in, trail-braking, kerb strikes, or damper '
                'behaviour. Use it for balance and geometry tuning, not for transient '
                'response.</p>', unsafe_allow_html=True)

  # --- Transient response: ISO 7401-style step steer and sine sweep (ui/iso7401.py). --- #
  try:
      from ui import iso7401 as _iso7401_ui
      _iso7401_ui.render(kin.hp if _topo == "double_wishbone" and kin is not None else None)
      from ui import brake_in_turn as _bit_ui
      _bit_ui.render()
  except Exception as _iso_err:          # noqa: BLE001 — a broken panel must not kill the tab
      st.error(f"Step steer panel failed to render: {_iso_err}")

# ----------------------------- TAB 4 (merged 3D MODEL) --------------------- #
# One tab, two views. A radio switches between the live suspension linkage
# (GEOMETRY 3D) and the assembled full car (FULL CAR 3D). On the full-car view,
# clicking any part auto-zooms the camera onto that subsystem.
with tab4:
    _3d_view = st.radio(
        "View", ["Full car", "Heatmap"], horizontal=True,
        key="model3d_view", label_visibility="collapsed",
        help="Full car assembles every subsystem into the whole "
             "car — click a part there to zoom into it; Heatmap shades the whole "
             "car by heat, electrical draw, or mass so you can see at a glance "
             "where the load concentrates and what's over budget.")



# --------------------------- FULL CAR 3D ----------------------------------- #
# A LIVE Formula car assembled from every subsystem's current declaration. The
# figure is rebuilt from session state on every rerun, so the instant any tab
# edits geometry, vehicle params, or its interface in the ledger, the body that
# subsystem owns changes here — wings scale with downforce, sidepods with cooling
# airflow, the engine block with power, the battery with its envelope/mass, brake
# discs with brake torque, and the CG marker with the declared mass roll-up.
with tab_car:
  from ui import car as _car_ui
  _car_ui.render(_shell(), _cad_library(), kin, _TOPO_LABELS)


# =========================================================================== #
#  AERODYNAMICS  —  surfaces the in-house aero stack as a frictionless tool.   #
# =========================================================================== #
# FSAE aero subteams (USC's included) design front/rear wings, a diffuser and the
# floor to trade drag for downforce, and study ground effect + balance. KinematiK
# already ships a real aero stack (analytic surrogate, 3D source-panel potential
# flow, virtual wind tunnel, pressure-tap correlation); this tab puts the runnable
# parts in front of the user with no solver, no mesh, no license — three views:
#   1) Downforce & ground effect — force vs speed and vs ride height, live.
#   2) Wing & diffuser sizing — size elements to a downforce target, see drag cost.
#   3) Aero map — the attitude sweep (ride height × yaw) that feeds the lap sim.
# Coefficients come from suspension.aero.ReferenceAeroModel; forces use the same
# F = ½·ρ·(−C_L·A)·V² convention as the lap-sim aero coupling, so numbers here and
# in LAP TIME agree. Provenance is shouted: this is a trend/plumbing surrogate, not
# a Navier–Stokes result — the panel method + Fluent deck are the correlation path.
with tab_aero:
  try:
    render_process_library("aero", key_prefix="aero_pl")
  except Exception:
    pass

  try:
    _subsystem_cad_import("aerodynamics", key_prefix="aero")
    from ui import aero as _aero_ui
    _aero_ui.render(_shell(), globals().get("veh"))
  except Exception as _eaero:
    st.error(f"Could not build the aero workspace: {_eaero}")

# =========================================================================== #
#  EV POWERTRAIN  —  architecture choice + energy budget for the electric car. #
# =========================================================================== #
# USC is an ELECTRIC team; their powertrain/drivetrain subteams pick a motor
# architecture and must finish endurance on the pack. KinematiK already ships an
# EV lap simulator that runs the QSS lap for each architecture (single motor+diff,
# two-motor axle split, four-motor torque vectoring), layers architecture-aware
# traction limits and a full energy budget (regen included), and reports — HONESTLY
# — whether the pack outlasts the event and what torque vectoring is worth. This
# tab puts that decision in front of the user on the live car and track.
with tab_ev:
  try:
    render_process_library("powertrain", key_prefix="ev_pl")
  except Exception:
    pass
  try:
    from ui import powertrain as _powertrain_ui
    _powertrain_ui.render(_shell(), globals().get("veh"))
  except Exception as _eev:
    st.error(f"Could not build the EV powertrain workspace: {_eev}")

# =========================================================================== #
#  ACCUMULATOR  —  design the HV battery pack to the FSAE-EV rules.            #
# =========================================================================== #
# An electric team's accumulator subteam picks a cell, chooses a series/parallel
# topology, and must clear the hard FSAE-EV electrical rules: the tractive system
# stays under 600 V, the pack never outputs more than 80 kW, and every isolatable
# SEGMENT carries < 120 V static and < 6 MJ of energy (EV3.3.3 / EV1). This tab
# sizes the pack from the cell up — voltage, energy, capacity, mass, peak C-rate —
# checks every rule, suggests a compliant segmentation, draws the pack grid, and
# hands the layout straight to KinematiK's per-cell thermal model and the ledger.
with tab_accum:
  from ui import accumulator as _accumulator_ui
  _accumulator_ui.render(_shell())

# =========================================================================== #
#  BRAKES  —  bias, lock-up, and the hydraulic chain to size the system.       #
# =========================================================================== #
# Every FSAE car must pass a brake test: lock all four wheels and stop in a
# straight line. The brakes subteam sizes the pedal → master cylinder → caliper →
# pad → rotor chain to do that and sets the front/rear bias so the car is stable
# under braking (front locks slightly before rear). This tab does both from the
# live car: dynamic load transfer sets the ideal bias and the lock-all-four check;
# the hydraulic chain sizes the parts and reports the pedal force a driver needs.
with tab_brake:
  render_car_basics("brakes")
  try:
    render_process_library("brakes", key_prefix="brake_pl")
  except Exception:
    pass
  try:
    _subsystem_cad_import("brakes", key_prefix="brake")
    from ui import brakes as _brakes_ui
    _brakes_ui.render(_shell(), kin)
  except Exception as _eb:
    st.error(f"Could not build the brakes workspace: {_eb}")

# =========================================================================== #
#  COST & BOM  —  the scored FSAE Cost & Manufacturing event, auto-seeded.     #
# =========================================================================== #
# FSAE scores a Cost event: an electronic Bill of Materials of every part on the
# car, organised into commodity sections, with standardized catalog costs for
# material ($/kg), processes ($/hole, $/cut, $/bend, $/hr labour) and fasteners —
# the point being to make teams feel their material and manufacturing choices as
# DOLLARS. The friction in real life is building the BOM from a blank sheet. This
# tab REMOVES that: it auto-seeds a starter BOM from the masses each subsystem has
# already declared in INTEGRATION, pre-fills standardized catalog costs, and lets
# the team edit inline — then rolls it up per commodity and against a target.
with tab_cost:
  from ui import cost as _cost_ui
  _cost_ui.render()

# (_do_rerun is defined near the top of the file, right after the imports, so
#  that tab helpers which call it during render can always see it.)



#
#    * a Verdict Center with an OVERVIEW page (the whole-car picture) and one
#      sub-tab PER SUBSYSTEM, each a single tidy box that answers three things:
#          ✅ This works
#          🔎 Take a closer look
#          🛑 Pay attention to this
#    * a Documentation view that MERGES the report + a small LIBRARY of ready
#      templates a member ticks on/off, with the sanity-check (myth-buster)
#      built in, and a "double-check before you cut" disclaimer at the bottom;
#    * a generic "short-list to mesh + export DXF" affordance any subsystem
#      can offer, mirroring the brakes rotor exporter.
#
#  Everything is deterministic and reads the SAME single source of truth (the
#  Integration ledger, the registry, the activity log) the rest of the app uses.
# ============================================================================


# ----------------------------- TAB 5c (COMPLIANCE / FLEX) ------------------ #
with tab5c:
  from ui import compliance as _compliance_ui
  _compliance_ui.render(_shell(), _TOPO_LABELS, _topo, kin, rear_kin, veh)

# ----------------------------- TAB 6 --------------------------------------- #
with tab6:
  from ui import chassis as _chassis_ui
  _chassis_ui.render(_shell())

# ----------------------------- TAB 7 --------------------------------------- #
with tab7:
  from ui import weight as _weight_ui
  _weight_ui.render(_shell(), kin, mid, veh)

# ----------------------------- TAB 8 --------------------------------------- #
with tab8:
  from ui import notes as _notes_ui
  _notes_ui.render(_shell(), NOTE_POLL_SECONDS)


# --------------------------------------------------------------------------- #
#  DOCUMENTATION TAB — every subsystem's documentation in one place.
#
#  Moved here out of each subsystem tab. Pick a subsystem, then work in two
#  sub-tabs: 📄 Document (the auto-aggregated report; the verdict now lives on the main page)
#  and 📐 Mesh & DXF export. The report pulls in everything logged for that
#  subsystem automatically (declared numbers, session activity, Handover
#  decisions, Lead Notes, plus anything a subsystem tab published), so the PDF
#  is near-complete before any editing.
# --------------------------------------------------------------------------- #
with tab_docs:
  st.markdown(
      '<div class="brand"><span class="mark">Documentation</span>'
      '<span class="sub">Every subsystem&rsquo;s report, verdict &amp; DXF export '
      'in one place</span></div>', unsafe_allow_html=True)
  st.markdown(
      '<p class="hint" style="margin:0 0 10px;">Pick a subsystem, then build its '
      'document or export its section. Everything you&rsquo;ve logged anywhere — '
      'declared numbers, calculations, Handover decisions and Lead Notes — is '
      'pulled into the report automatically; you only tweak a few words before '
      'downloading the PDF.</p>', unsafe_allow_html=True)


  # ----------------------------------------------------------------- #
  #  DXF export workflow guide, moved here from the 30-second tour.   #
  # ----------------------------------------------------------------- #
  with st.expander(
      "📐 How to get a build-ready DXF from any subsystem",
      expanded=False):
      st.markdown(
          "**Where do the dimensions come from? You -- never the app guessing.**\n\n"
          "Every DXF is generated from *your* declared numbers (motor bore and bolt PCD, "
          "wing chord, hardpoints, radiator core size, ...). Nothing is invented. "
          "No numbers in = no section out. If an export panel is empty it tells you "
          "exactly which inputs are still missing -- fill those in the owning tab and "
          "they tick off.\n\n"
          "**Step-by-step:**\n\n"
          "1. Open your subsystem tab and enter its real numbers (see table below).\n"
          "2. In the same tab (or here under **Mesh & DXF export**), find the panel "
          "   labelled *\"<Subsystem> -- mesh & DXF export\"*.\n"
          "3. If it shows *Waiting on numbers*, expand it -- a live checklist names "
          "   every missing field. Fill them in the owning tab; each item ticks off.\n"
          "4. Once all inputs are present, the section preview and "
          "   **Download DXF** button appear automatically.\n"
          "5. **In SolidWorks:** File > Open > (set type to DXF) > import as a 2-D "
          "   sketch, then Extruded Boss/Base. Mesh the solid in ANSYS.\n\n"
          "Units are embedded, bolt holes are separate closed loops, and every profile "
          "is checked for a single closed contour so SolidWorks never sees an open "
          "or self-intersecting sketch.\n\n"
          "---\n\n"
          "**Where each subsystem's numbers live:**\n\n"
          "| Subsystem | Where to enter numbers | What you get |\n"
          "|---|---|---|\n"
          "| Suspension | Sidebar hardpoint editor (upper + lower outer ball joints) | Upright mount plate + bolt PCD |\n"
          "| Aerodynamics | Aerodynamics tab -- run scale-model / aeromap | Wing airfoil section |\n"
          "| EV Powertrain | EV tab -- motor bore + bolt PCD | Motor flange |\n"
          "| Accumulator | Accumulator tab -- series x parallel cell counts | Segment box cross-section |\n"
          "| Cooling | Add radiator as a 3D part with core width x height | Radiator core face |\n"
          "| Brakes | Brakes tab -- caliper-mount bolt check -- bolts + PCD | Caliper-mount bracket blank |\n\n"
          "The **Mesh & DXF export** subtab at the top of this Documentation tab covers "
          "every subsystem from one place -- pick the subsystem in the selector above, "
          "then open that subtab."
      )

  _doc_labels = [f"{_e}  {_lab}" for _k, _e, _lab in _VC_SUBSYS]
  _doc_keys = [_k for _k, _e, _lab in _VC_SUBSYS]
  _doc_pick = st.selectbox(
      "Subsystem", options=list(range(len(_doc_keys))),
      format_func=lambda i: _doc_labels[i], key="docs_subsys_pick")
  _doc_key = _doc_keys[_doc_pick]
  _doc_nm = _VC_LABEL.get(_doc_key, _doc_key.replace("-", " ").title())
  _doc_prefix = "docs_" + _doc_key.replace("-", "_")

  _dv_tab, _mesh_tab = st.tabs(
      ["📄 Document", "📐 Mesh & DXF export"])
  with _dv_tab:
      _render_doc_and_verdict(
          _doc_key, key_prefix=_doc_prefix,
          extra_sections=get_doc_sections(_doc_key), title_name=_doc_nm,
          enable_voice=True)   # speech-to-text: Documentation + Lead Notes only
  with _mesh_tab:
      _render_mesh_section(_doc_key, key_prefix=_doc_prefix, title_name=_doc_nm)


# ----------------------------- TAB 9 --------------------------------------- #
# TIRE & GRIP — the competitive core. You get one set of tires; the edge is
# extracting every bit of truth from your tire data and running the whole grip/
# balance stack on it instead of a guess.
with tab9:
  from ui import tires as _tires_ui
  live_tire = _tires_ui.render(_shell(), kin, veh)

# ----------------------------- TAB 10 -------------------------------------- #
# SETUP OPTIMISER — spend the one tire set wisely. Rank the levers by grip
# impact and search for the best setup, all on the live tire.
with tab10:
  render_car_basics("setup")
  render_springs("setup")
  try:
    render_process_library("suspension", key_prefix="setup_pl")
  except Exception:
    pass
  st.markdown('<p class="hint">Which change actually buys grip? With one set of '
              'tires you cannot afford to chase the wrong lever. This ranks every '
              'setup knob by how much limit grip and balance it moves — on your live '
              'tire — then searches for the best combination at a target balance. '
              '<b>Out-integrate, don\'t out-spend: know the answer before you build '
              'it.</b></p>', unsafe_allow_html=True)

  base_vp = VehicleParams(**{k: v for k, v in st.session_state.vp.items()
                             if k in VehicleParams.__dataclass_fields__})

  sc1, sc2 = st.columns([1, 1])
  target_bal = sc1.slider("Target balance (+ understeer / − oversteer)",
                          -0.10, 0.15, 0.04, 0.01)
  bal_tol = sc2.slider("Balance tolerance", 0.02, 0.15, 0.06, 0.01)

  if st.button("▶ Rank levers & optimise", width='stretch'):
      st.session_state._run_opt = True

  if st.session_state.get("_run_opt"):
      with st.spinner("Sweeping setup space on the live tire…"):
          sens = setup_mod.sensitivity(base_vp, front_kin=kin, rear_kin=globals().get("rear_kin", kin),
                                       tire=tire_mod.PacejkaLateral(coeffs=dict(st.session_state.tire_coeffs), FNOMIN=st.session_state.tire_fnomin))
          opt = setup_mod.optimise(base_vp, front_kin=kin, rear_kin=globals().get("rear_kin", kin),
                                   tire=tire_mod.PacejkaLateral(coeffs=dict(st.session_state.tire_coeffs), FNOMIN=st.session_state.tire_fnomin), target_balance=target_bal,
                                   balance_tol=bal_tol)

      b = sens["base"]
      with st.expander("🟢 Current setup", expanded=True):
        bc = st.columns(3)
        bc[0].markdown(metric("Max grip", f"{b['max_g']:.3f}", "g"), unsafe_allow_html=True)
        _bv = ("NEUTRAL", "good") if abs(b["balance"]) < 0.03 else \
              (("UNDERSTEER", "warn") if b["balance"] > 0 else ("OVERSTEER", "bad"))
        bc[1].markdown(metric("Balance", _bv[0], "", _bv[1]), unsafe_allow_html=True)
        bc[2].markdown(metric("Balance index", f"{b['balance']:+.3f}", ""), unsafe_allow_html=True)

      with st.expander("⚙️ Levers ranked by grip impact", expanded=False):
        st.markdown('<p class="hint">Read this as: change this knob by one step, get '
                    'this much grip and this much balance shift. Spend your build/tune '
                    'time top-down.</p>', unsafe_allow_html=True)
        rows = "".join(
            f"<tr><td style='padding:4px 10px;'>{r['label']}</td>"
            f"<td style='padding:4px 10px;text-align:right;color:{'#62d27a' if r['d_maxg_per_step']>=0 else '#ff6b6b'};'>"
            f"{r['d_maxg_per_step']:+.4f} g</td>"
            f"<td style='padding:4px 10px;text-align:right;color:var(--dim);'>per {r['step']:g} {r['unit']}</td>"
            f"<td style='padding:4px 10px;text-align:right;'>{r['d_balance_per_step']:+.3f} bal</td></tr>"
            for r in sens["rankings"])
        st.markdown(
            f"<table style='width:100%;border-collapse:collapse;font-size:.92rem;'>"
            f"<tr style='color:var(--dim);border-bottom:1px solid var(--line);'>"
            f"<td style='padding:4px 10px;'>lever</td>"
            f"<td style='padding:4px 10px;text-align:right;'>grip / step</td>"
            f"<td></td><td style='padding:4px 10px;text-align:right;'>balance / step</td></tr>"
            f"{rows}</table>", unsafe_allow_html=True)

      with st.expander("⚙️ Optimiser recommendation", expanded=False):
        oc = st.columns(3)
        oc[0].markdown(metric("Optimised grip", f"{opt['best_eval']['max_g']:.3f}", "g",
                              "good"), unsafe_allow_html=True)
        oc[1].markdown(metric("Grip gained", f"{opt['delta_maxg']:+.3f}", "g",
                              "good" if opt["delta_maxg"] > 0 else ""), unsafe_allow_html=True)
        oc[2].markdown(metric("Balance", f"{opt['best_eval']['balance']:+.3f}", ""),
                       unsafe_allow_html=True)

        if opt["best_params"]:
            _knob_lbl = {k: v["label"] for k, v in setup_mod.PARAM_KNOBS.items()}
            _knob_unit = {k: v["unit"] for k, v in setup_mod.PARAM_KNOBS.items()}
            recs = "".join(
                f"<tr><td style='padding:4px 10px;'>{_knob_lbl.get(k,k)}</td>"
                f"<td style='padding:4px 10px;text-align:right;'>{v:.2f} {_knob_unit.get(k,'')}</td></tr>"
                for k, v in opt["best_params"].items())
            st.markdown(
                f"<table style='width:100%;border-collapse:collapse;font-size:.92rem;'>"
                f"<tr style='color:var(--dim);border-bottom:1px solid var(--line);'>"
                f"<td style='padding:4px 10px;'>change</td>"
                f"<td style='padding:4px 10px;text-align:right;'>to</td></tr>"
                f"{recs}</table>", unsafe_allow_html=True)

            ac1, ac2 = st.columns([1, 2])
            if ac1.button("Apply to the car", width='stretch'):
                for k, v in opt["best_params"].items():
                    if k in ("static_camber_front", "static_camber_rear"):
                        continue  # camber is set by geometry; recommend, don't force
                    if k in st.session_state.vp:
                        st.session_state.vp[k] = v
                _cam_note = ""
                if "static_camber_front" in opt["best_params"]:
                    _cam_note = (f" Target front camber "
                                 f"{opt['best_params']['static_camber_front']:.1f}° via geometry.")
                log_decision_now("suspension", "Applied optimiser setup",
                                 f"Grip {opt['start_eval']['max_g']:.3f}→"
                                 f"{opt['best_eval']['max_g']:.3f} g at balance "
                                 f"{opt['best_eval']['balance']:+.3f}.{_cam_note}")
                st.session_state._run_opt = False
                st.rerun()
            ac2.markdown('<p class="hint">Camber targets are recommendations — set them '
                         'with static camber + camber-gain in your geometry, then check '
                         'the KINEMATICS tab. Everything else applies to 🚗 Car basics and 🔩 Springs above '
                         'directly.</p>', unsafe_allow_html=True)
        else:
            st.markdown('<p class="hint">Your current setup is already at the '
                        'optimiser\'s best within these bounds. Nice.</p>',
                        unsafe_allow_html=True)

        if st.session_state.get("tire_is_default", True):
            st.markdown('<p class="hint" style="border-left:2px solid #5a4317;'
                        'padding-left:10px;">These rankings run on the <b>generic '
                        'default tire</b>. They show the right <i>directions</i>, but '
                        'load your TTC-fitted tire in the TIRE &amp; GRIP tab before '
                        'trusting the magnitudes — your tire\'s load and camber '
                        'sensitivity is exactly what sets which lever wins.</p>',
                        unsafe_allow_html=True)

# --------------------------------------------------------------------------- #
# --------------------------------------------------------------------------- #
#  TRACK TESTING — LAP TIME section (was tab11). Now a function rendered inside
#  a collapsible window on the merged Track Testing tab. The Powertrain & aero
#  controls have been hoisted OUT to a single shared window at the top of Track
#  Testing; the built Powertrain object (_pt) and motor map are passed in.
# --------------------------------------------------------------------------- #
# ----------------------------- TAB 12 -------------------------------------- #
with tab12:
  from ui import validation as _validation_ui
  _validation_ui.render(_shell(), veh)


# ----------------------------- TAB 13 (merged INTEGRATION) ----------------- #
# INTEGRATION — suspension↔chassis CAD fit + the interface ledger across the
# eight sub-teams, combined into one tab.
with tab13:
  from ui import integration as _integration_ui
  _integration_ui.render(_shell(), hp, kin)



# --------------------------------------------------------------------------- #
#  TRACK TESTING TAB (merged) — one shared Powertrain & aero window at the top,
#  then Lap Time, GGV and Transient each in their own collapsible window.
# --------------------------------------------------------------------------- #
with tab_track:
  from ui import track as _track_ui
  _track_ui.render(_shell(), hp_dict, kin, live_tire, rear_kin, veh)


# --------------------------------------------------------------------------- #
st.markdown("---")
st.markdown("#### Save / load your work")
st.markdown('<p class="hint">One file holds your whole session — geometry, vehicle '
            'setup, and the handover log (decisions, notes, weights). Save it to keep '
            'your progress or hand it to a teammate; load it to pick up exactly where '
            'you left off.</p>', unsafe_allow_html=True)

# Build the unified project bundle via the shared builder (also used by the
# migration-backup banner). Handover comes from the live cached store so a
# decision just logged at the save gate is included even on ephemeral hosts.
project_bundle = build_project_bundle(hp_dict)

# --------------------------------------------------------------------------- #
#  Required step: log a decision before you can save.
#
#  The whole point of the tool is that the *reasoning* survives to next year's
#  team. A save that captures geometry but not "why" is exactly the gap that
#  used to get lost — so logging a decision is a gate on the save, not an
#  optional tab nobody opens. The gate clears for the session once a decision
#  is logged here, so repeat saves of the same state don't re-nag; the form
#  stays visible so you can keep logging as you go.
# --------------------------------------------------------------------------- #
_gate_ok = st.session_state.get("save_decision_logged", False)

sc1, sc2, sc3 = st.columns([1, 1, 1])

if _gate_ok:
    sc1.download_button("💾 Save project (.json)", json.dumps(project_bundle, indent=2),
                        file_name="kinematik_project.json", mime="application/json",
                        width='stretch')
else:
    sc1.button("💾 Save project (.json)", width='stretch', disabled=True,
               help="Log the decision behind this save first — see the box below.")

# The required decision form. Rendered inline at the save step so it can't be
# skipped, mirroring the handover tab's add_decision API.
with st.container():
    if not _gate_ok:
        st.markdown('<p class="hint" style="margin:.3rem 0;">⛔ <b>Before you save:</b> '
                    'log the decision behind this version. One line on <i>why</i> is what '
                    'next year\'s team actually needs — the geometry alone doesn\'t explain '
                    'itself.</p>', unsafe_allow_html=True)
    else:
        st.markdown('<p class="hint" style="margin:.3rem 0;">✅ Decision logged — save is '
                    'unlocked. Log another below if this save covers more than one change.</p>',
                    unsafe_allow_html=True)

    _SAVE_TEAMS = list(integ_mod.TEAMS.keys())
    gc = st.columns([1.2, 2])
    _g_team = gc[0].selectbox(
        "Team", _SAVE_TEAMS,
        format_func=lambda k: integ_mod.TEAMS[k]["label"], key="save_d_team")
    _g_title = gc[1].text_input(
        "What did you decide?", key="save_d_title",
        placeholder="e.g. Raised front roll-centre 8 mm")
    _g_rationale = st.text_area(
        "Why — the reasoning and trade-off (this is the part that gets lost)",
        key="save_d_rationale", height=80,
        placeholder="Chose [x] over [y] because [reason]. Costs us [trade-off].")
    _g_author = st.text_input("Author", key="save_d_author",
                              placeholder="your name")

    if st.button("✔ Log decision & unlock save", key="save_gate_log"):
        if _g_title.strip() and _g_rationale.strip():
            _gstore = get_store()
            _gstore.add_decision(project_mod.Decision(
                team=_g_team, title=_g_title.strip(),
                rationale=_g_rationale.strip(), author=_g_author.strip(),
                tags="save-gate"))
            save_store(_gstore)
            st.session_state["save_decision_logged"] = True
            for _k in ("save_d_title", "save_d_rationale"):
                st.session_state.pop(_k, None)
            st.rerun()
        else:
            st.warning("Enter what you decided and why before saving.")

# CSV of the sweep (tabular data — handy for report plots / Excel)
import io
buf = io.StringIO()
buf.write("travel_mm,camber_deg,toe_deg,caster_deg,kpi_deg,scrub_mm\n")
for st_ in sweep:
    buf.write(f"{st_.travel:.2f},{st_.camber:.4f},{st_.toe:.4f},"
              f"{st_.caster:.4f},{st_.kpi:.4f},{st_.scrub_radius:.3f}\n")
sc2.download_button("⬇ Sweep data (.csv)", buf.getvalue(),
                    file_name="kinematik_sweep.csv", mime="text/csv",
                    width='stretch')

with sc3:
    loaded = st.file_uploader("📂 Load project (.json)", type=["json"],
                              key="load_project", label_visibility="visible")
    _ld_inc_led = True
    if shared_scope_active():
        _ld_inc_led = st.checkbox(
            "Also replace the TEAM-WIDE shared Integration ledger with this "
            "file's copy (affects every workspace in your team)",
            value=False, key="_load_inc_ledger")
    if loaded is not None:
        try:
            _bundle = _json_finite(loaded)
            if isinstance(_bundle, dict) and "inputs_sha256" in _bundle and "targets" in _bundle \
                    and "volume" in _bundle:
                # an InverseGenesis manifest, not a project file: say so instead of "loading" it silently
                from suspension.genesis_repro import GenesisManifest as _GM
                from ui.inverse_genesis import recorded_verdict_line as _rvl
                _m = _GM.from_json(json.dumps(_bundle))
                st.warning(f"**{_m.name}** is an InverseGenesis manifest, not a project file. "
                           + ((_rvl(_m) + ". ") if _rvl(_m) else "")
                           + "To re-run it, open **Design & Sizing → InverseGenesis** and use "
                             "**📂 Re-run a saved manifest** at the top of that tab.")
            else:
                apply_project_bundle(_bundle,
                                     include_shared_ledger=_ld_inc_led)
                st.success("Project loaded — geometry, vehicle, handover, and "
                           "pedal-box/throttle inputs restored.")
                st.rerun()
        except Exception as e:
            st.error(f"Couldn't read that project file: {e}")

# ----------------------------- TAB PCB (ELECTRONICS) ----------------------- #
with tab_pcb:
  from ui import pcb as _pcb_ui
  _pcb_ui.render(_shell())



# --------------------------- TAB TRACTIVE SAFETY --------------------------- #
with tab_tractive:
  from ui import tractive as _tractive_ui
  _tractive_ui.render(_shell())




# =========================================================================== #
#  DFMEA WORKBENCH  —  Design Failure Mode & Effects Analysis (Powertrain)     #
#  Replaces the loose FSAE_Powertrain_DFMEA.xlsx with a living, in-app risk    #
#  log: live RPN, built-in rating scales, a dashboard, an action tracker, and  #
#  round-trip CSV/Excel that matches the team's User-Guide column layout.      #
# =========================================================================== #


# --------------------------- TAB DFMEA ------------------------------------- #
with tab_dfmea:
  from ui import dfmea as _dfmea_ui
  _dfmea_ui.render(_shell())




with tab_registry:
  from ui import registry as _registry_ui
  _registry_ui.render()




# =========================================================================== #
#  📊  ANALYTICS — usage telemetry & ROI dashboard                            #
# --------------------------------------------------------------------------- #
#  Reads the metric views defined in docs/sql/analytics_schema.sql and turns   #
#  months of real event data into the board slide: foot traffic, individual   #
#  use, latency, error rate, retention, time-to-first-result, the adoption    #
#  funnel, and the headline hours-saved -> dollars. Degrades gracefully with  #
#  no Supabase (shows the locally-buffered events so the page is never blank). #
# =========================================================================== #
def _ax_local_events():
    """Read locally-buffered events (offline / pre-Supabase) so the dashboard
    can show *something* real before the DB fills up."""
    path = os.path.join(os.getcwd(), "analytics_buffer.jsonl")
    if not os.path.exists(path):
        return []
    out = []
    try:
        with open(path) as f:
            for line in f:
                line = line.strip()
                if line:
                    out.append(json.loads(line))
    except Exception:
        pass
    return out


with tab_analytics:
  from ui import analytics as _analytics_ui
  _analytics_ui.render(_shell())





# ========================================================================== #
#  🧭 FRAMES & DATUMS — team coordinate convention charter, live datum watch,
#  frame Rosetta, migration wizard and sign-convention linter.
#
#  Why this tab exists (verbatim from a real team's Discord): "should i
#  change my model to sae coordinates?... it might be a full redo", "wait
#  what are we defining as x and y", "we won't rly know the center of
#  gravity until the master assembly is completely put together... the
#  chassis changes length sometimes, so relativity to the front axle
#  changes too". One declared frame, one watched origin, one-click
#  migration. Logic lives in coordinate_frames.py (pure, self-tested).
# ========================================================================== #
with tab_frames:
    try:
        import coordinate_frames as _cframes

        def _live_hardpoints():
            """Current hardpoint set as {name: (x,y,z)} in the KinematiK
            internal frame (mm, front-axle datum). Scalar design-intent keys
            (static_camber etc.) are filtered out; only 3-vectors pass."""
            hp = st.session_state.get("hp", {}) or {}
            labels = dict(POINTS + ROCKER_POINTS)
            out = {}
            for k, v in hp.items():
                if isinstance(v, (list, tuple)) and len(v) == 3:
                    try:
                        out[labels.get(k, k)] = (float(v[0]), float(v[1]),
                                                 float(v[2]))
                    except (TypeError, ValueError):
                        continue
            if not out:
                raise ValueError("no 3-vector hardpoints in session yet — "
                                 "open the Kinematics tab once first")
            return out, "the live suspension hardpoint editor"

        _cframes.render(get_store=get_store, points_provider=_live_hardpoints)
    except Exception as _cf_err:
        # The convention tool must never take the studio down with it.
        st.error(f"Frames & Datums failed to load: {_cf_err}")

st.markdown('<p class="hint" style="padding-top:.4rem;">Open source · AGPL-3.0. '
            '<i>Tip: on the hosted app, save your project before closing the tab — '
            'geometry tweaks aren\'t auto-saved the way the handover log is.</i></p>',
            unsafe_allow_html=True)

# --- End-of-run memory hygiene (bottom of the script) --------------------- #
# Bound the one unbounded-growth structure (the activity log) and run a
# THROTTLED collection: a full gc.collect() only every Nth rerun instead of on
# every single interaction, so we keep memory flat without adding a stall to
# every click. See suspension/mem_utils.py for the thresholds.
_mem.cap_session_log()
_mem.maybe_collect()

# Close the timing run. Last statement in the file on purpose: everything above
# — every tab body, the sidebar, the memory pass — is inside the measured
# window, so `median_run_ms` is the number the member actually waits for rather
# than a flattering subset of it.
_perf.end_run(st.session_state)

# The 💬 Guide comes after the timing run on purpose: its only cost on a normal
# run is drawing a closed bubble, and when it answers, the word-by-word typing
# is deliberate waiting, which should not count as the app being slow.
try:
    render_guide_chat(_visible_ids)
except Exception as _e:
    import logging
    logging.getLogger(__name__).warning("guide chat: %r", _e)
