# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/analytics.py — the Analytics tab: how the app is used
# ============================================================================
"""The Analytics tab: which tools people open and finish. It only counts; the storage is in suspension/analytics.py."""
from __future__ import annotations


def render(app):
    """Draw the tab. Counts, and time in s."""
    import streamlit as st
    from suspension import analytics as _axn
    from suspension import perf as _perf
    metric = app.metric

    # Operator debug panels (instrumentation + visitor-identity diagnostics) are
    # hidden from normal users. They render only when the app is opened with the
    # URL parameter ?debug=1 (also accepts debug=true/on/yes). This keeps the
    # tracking-health tools available to whoever runs the deployment without
    # cluttering the page for everyone else.
    try:
        _ax_dbg_val = st.query_params.get("debug", "")
        if isinstance(_ax_dbg_val, (list, tuple)):
            _ax_dbg_val = _ax_dbg_val[0] if _ax_dbg_val else ""
        _ax_debug_on = str(_ax_dbg_val).lower() in ("1", "true", "on", "yes")
    except Exception:
        _ax_debug_on = False

    if _ax_debug_on:
        with st.expander("⏱ Tab timing — where a rerun actually spends time",
                         expanded=False):
            st.caption(
                "Off by default. When on, every tab body is timed via "
                "`_TabOpenProxy`, and self time (excluding nested blocks) is "
                "kept for the last 40 reruns. Turn it on, use the app "
                "normally for a minute, then read the table.")
            _pf_on = st.checkbox(
                "Record tab timings", value=_perf.enabled(st.session_state),
                key="_perf_toggle",
                help="Adds one dict lookup per tab when off; a perf_counter "
                     "pair per tab when on.")
            if _pf_on != _perf.enabled(st.session_state):
                _perf.set_enabled(st.session_state, _pf_on)
                st.rerun()

            _pf = _perf.summary(st.session_state)
            if not _pf["runs"]:
                st.info("No samples yet — switch between a few tabs and move "
                        "a slider, then come back." if _pf_on else
                        "Recording is off.")
            else:
                _m = st.columns(4)
                _m[0].markdown(metric("Reruns sampled", f"{_pf['runs']}"),
                               unsafe_allow_html=True)
                _m[1].markdown(metric("Median rerun", f"{_pf['median_run_ms']:.0f}",
                                      "ms"), unsafe_allow_html=True)
                _m[2].markdown(metric("In tab bodies", f"{_pf['measured_ms']:.0f}",
                                      "ms"), unsafe_allow_html=True)
                # The number that decides whether lazy tabs are worth building.
                # A big line count with a small background cost means the
                # refactor buys nothing — better to learn that here than three
                # weeks in.
                _m[3].markdown(
                    metric("Wasted on hidden tabs",
                           f"{_pf['background_ms']:.0f}", "ms",
                           "bad" if _pf["background_pct"] > 50 else
                           "warn" if _pf["background_pct"] > 20 else "good"),
                    unsafe_allow_html=True)
                st.caption(
                    f"**{_pf['background_pct']:.0f}%** of measured time is "
                    f"spent in tabs nobody was looking at. Above ~40%, making "
                    f"the top few tab bodies lazy is worth the risk; below "
                    f"~15% the bottleneck is somewhere else and this refactor "
                    f"would be churn.")
                st.dataframe(
                    [{"feature": _r["feature"],
                      "median ms": round(_r["median_ms"], 1),
                      "p95 ms": round(_r["p95_ms"], 1),
                      "max ms": round(_r["max_ms"], 1),
                      "hidden %": round(_r["background_pct"]),
                      "blocks": _r["blocks"]} for _r in _pf["rows"]],
                    width="stretch", hide_index=True)
                _c1, _c2 = st.columns([1, 3])
                if _c1.button("Reset samples", key="_perf_reset"):
                    _perf.reset(st.session_state)
                    st.rerun()
                _c2.download_button(
                    "⬇ timing report (.txt)",
                    _perf.format_report(st.session_state),
                    file_name="kinematik_tab_timing.txt", mime="text/plain",
                    key="_perf_dl")

    st.markdown(
        '<div class="brand"><span class="mark">Analytics</span>'
        '<span class="sub">Usage · reliability · ROI</span></div>',
        unsafe_allow_html=True)

    st.markdown(
        '<div class="wt-intro"><div class="ic">◢</div><div>'
        '<p>Every interaction with KinematiK is logged automatically, so by '
        'review season there are <b>months of real data</b> behind the pitch — '
        'not vibes. The headline is <b>hours saved → dollars</b>: completed '
        'workflows × (manual time − in-tool time) × labour rate.</p>'
        '<p class="hint">Anonymous by default (a per-session id). A member name '
        'is recorded only if someone enters one below.</p>'
        '</div></div>', unsafe_allow_html=True)

    _live = False
    try:
        _live = _axn.is_live()
    except Exception:
        _live = False

    # optional: let the member attach their name to this session (opt-in)
    _ac1, _ac2 = st.columns([2, 3])
    with _ac1:
        _nm = st.text_input("Your name (optional — for per-member stats)",
                            value=st.session_state.get("_ax_member", ""),
                            key="_ax_name_field",
                            placeholder="leave blank to stay anonymous")
        if _nm.strip() and _nm.strip() != st.session_state.get("_ax_member"):
            st.session_state["_ax_member"] = _nm.strip()
            try:
                _axn.init(member=_nm.strip())
            except Exception:
                pass
    with _ac2:
        if _live:
            st.markdown('<span class="tag good">● Supabase connected — live data</span>',
                        unsafe_allow_html=True)
            # Write-health: surface whether events are actually LANDING in the
            # DB right now. Silent write failures (buffered to an ephemeral
            # local file, never replayed) are what freeze the date/identity
            # metrics — make that visible instead of guessing.
            try:
                _wh = _axn.write_health()
                if _wh.get("ok") is False:
                    st.markdown(
                        '<span class="tag warn">⚠ Writes FAILING — events are '
                        'being buffered locally, not saved. Metrics will freeze '
                        'until this clears.</span>', unsafe_allow_html=True)
                    if _wh.get("error"):
                        st.caption(f"Last write error: {_wh['error']}")
                    st.caption(f"Buffered this session: {_wh.get('buffered', 0)} "
                               f"event(s). Click replay below once the DB is "
                               f"reachable, or they auto-replay next session.")
                elif _wh.get("ok") is True:
                    st.caption(f"✅ Writes OK — {_wh.get('sent', 0)} event(s) "
                               f"saved this session.")
            except Exception:
                pass
            if st.button("Replay any locally-buffered events", key="ax_replay"):
                n = _axn.replay_local_buffer()
                st.success(f"Replayed {n} buffered events into Supabase.")
        else:
            st.markdown('<span class="tag warn">● No Supabase — showing local buffer. '
                        'Run analytics_schema.sql and set SUPABASE_URL/KEY to go live.</span>',
                        unsafe_allow_html=True)

    st.markdown("---")

    _usage_views()

    st.caption("“Value” is an estimate: completed workflows × (assumed manual "
               "time − in-tool time) × labour rate, using the per-feature time "
               "baselines in feature_baselines. It is only as accurate as those "
               "assumptions.")


def _usage_views():
    """The usage numbers from the database (counts, and time in s)."""
    import streamlit as st

    # ----- pull the views (Supabase), cached + minimal --------------------- #
    # Reads go through the 5-minute cache (suspension/analytics_cache.py) so
    # repeated Streamlit reruns don't re-query Supabase. And only the THREE views
    # the minimal tab needs are fetched (ROI, retention, error rate) instead of
    # 11 — roughly a quarter of the read egress. The "Refresh now" button busts
    # the cache for an immediate live pull.
    from suspension.analytics_cache import (
        fetch_view_cached as _fetch_view,
        clear_cache as _clear_view_cache,
    )
    if st.button("\U0001F504 Refresh now", key="ax_refresh_views",
                 help="Fetch the latest numbers from the database right now "
                      "(otherwise refreshes automatically every 5 minutes)."):
        _clear_view_cache()
        st.rerun()

    roi = _fetch_view("v_roi_summary")
    retention = _fetch_view("v_retention")
    errors = _fetch_view("v_error_rate")

    # ---- Headline tiles ---------------------------------------------------- #
    # ACCURACY CONTRACT (why this section looks the way it does):
    #   Two kinds of number, never blended into one tile:
    #     (A) LIVE — measured from analytics_events via the views, covering the
    #         current rolling retention window (the table is capped, so this is a
    #         window figure, not lifetime — see analytics_hard_cap.sql).
    #     (B) BASELINE — the real pre-purge usage recorded from the live dashboard
    #         on 2026-07-10 (user counts), kept as a dated snapshot in its own row.
    #         Its dollar figure is a rounded ESTIMATE (hours back-derived from it),
    #         so it is labelled as an estimate, not presented as measured.
    #   (A) and (B) are shown in SEPARATE rows and never added together.
    _baseline = None
    try:
        _bl = _fetch_view("analytics_baseline")
        if _bl:
            _baseline = _bl[0]
    except Exception:
        _baseline = None

    _base_total = int((_baseline or {}).get("total_users_ever", 0) or 0)
    _base_return = int((_baseline or {}).get("returning_users", 0) or 0)
    _base_dollars = float((_baseline or {}).get("dollars_saved", 0) or 0)
    _base_as_of = str((_baseline or {}).get("as_of", "") or "")

    # ---- LIVE figures (measured, current window only) --------------------- #
    _live_total = 0
    _live_return = 0
    _live_ret_pct = None
    _win_start = None
    _win_end = None
    _have_retention = bool(retention)
    if retention:
        _rt = retention[0]
        _live_total = int(_rt.get("total_users", 0) or 0)
        _live_return = int(_rt.get("returning_users", 0) or 0)
        # Trust the view's own retention_pct when present (it computes it over
        # the same deduplicated user set), else derive it.
        _rp = _rt.get("retention_pct")
        _live_ret_pct = (float(_rp) if _rp is not None
                         else (100.0 * _live_return / _live_total if _live_total else 0.0))
        # Live window bounds (earliest/latest event still retained). Present
        # only if the view exposes them (older deployments may not yet).
        _win_start = _rt.get("window_start")
        _win_end = _rt.get("window_end")

    # ROI view. Distinguish "view returned zero savings" from "view is missing /
    # was dropped by analytics_minimal_views.sql". If v_roi_summary is absent we
    # must NOT quietly fall back to the baseline and imply it is live.
    _roi_available = bool(roi) and (roi[0].get("total_hours_saved") is not None)
    _live_hours = 0.0
    _live_dollars = 0.0
    _rate = 65.0
    if _roi_available:
        _rate = float(roi[0].get("labour_rate_usd_hr") or 65.0)
        _live_hours = float(roi[0].get("total_hours_saved") or 0)
        # Prefer the DB's own dollar figure; fall back to hours × rate.
        _live_dollars = float(roi[0].get("total_dollars_saved")
                              if roi[0].get("total_dollars_saved") is not None
                              else _live_hours * _rate)

    # Reliability — measured; ✓ if error rate <= 2%. No data => nothing broken.
    _reliable = True
    _err_pct = None
    if errors:
        _tot_runs = sum((e.get("attempts", 0) or 0) for e in errors)
        _tot_errs = sum((e.get("failures", 0) or 0) for e in errors)
        _err_pct = (100.0 * _tot_errs / _tot_runs) if _tot_runs else 0.0
        _reliable = _err_pct <= 2.0

    # ===== ROW 1: LIVE (measured, current window) ========================== #
    # Header shows a FIXED cycle-start anchor (the 2026-07-10 purge, from the
    # baseline's as_of) so people know when this counting cycle began — PLUS the
    # bounds of the rolling 30-day window the tiles actually cover.
    #
    # The window is computed in SQL by analytics_window_start() (= current_date
    # - 29), so it slides forward one day every day on its own. It used to be
    # inferred from min(occurred_at) — i.e. from whatever rows had not yet been
    # deleted — which froze the start date on the cycle-start date because the
    # 30-day purge was never actually scheduled. See analytics_rolling_window.sql.
    _cycle_start = _base_as_of or "2026-07-10"   # fixed anchor: when tracking reset
    # Fall back to a locally-computed boundary if the deployed view predates
    # analytics_rolling_window.sql and exposes no bounds — better a correct
    # rolling label than a silently missing one.
    if not _win_start:
        from datetime import date as _date, timedelta as _timedelta
        _win_start = (_date.today() - _timedelta(days=29)).isoformat()
    _win_note = (f" · live tiles below count the rolling 30-day window "
                 f"({_win_start} – {_win_end or 'today'})")
    st.markdown(
        '<div class="k" style="opacity:.75;margin:.2rem 0 .4rem;">'
        f'Live · measured from event data · <b>counting cycle started '
        f'{_cycle_start}</b>{_win_note}</div>',
        unsafe_allow_html=True)
    st.caption("The cycle started on the fixed date above (when tracking was "
               "reset). The live figures cover a rolling 30-day window that "
               "advances by one day every day, so they reflect recent activity, "
               "not the whole cycle since that date.")
    _c1, _c2, _c3, _c4 = st.columns(4)

    if _have_retention:
        _ax_metric(_c1, "Active users", f"{_live_total}", "last 30 days")
        _ax_metric(_c2, "Returning", f"{_live_ret_pct:.0f}%",
                   f"{_live_return} of {_live_total} · last 30 days", "var(--cyan)")
    else:
        _ax_metric(_c1, "Active users", "—", "no live data yet")
        _ax_metric(_c2, "Returning", "—", "no live data yet", "var(--cyan)")

    if _roi_available:
        _ax_metric(_c3, "Value (est.)", f"${_live_dollars:,.0f}",
                   f"≈{_live_hours:,.0f} h × ${_rate:,.0f}/hr · estimate",
                   "var(--amber)")
    else:
        # v_roi_summary missing/empty — say so instead of showing the baseline
        # here as though it were live.
        _ax_metric(_c3, "Value (est.)", "n/a",
                   "ROI view not available — run analytics_schema.sql",
                   "var(--amber)")

    if _err_pct is not None:
        _ax_metric(_c4, "Reliability", "✓" if _reliable else "✗",
                   f"{_err_pct:.1f}% error rate",
                   "var(--cyan)" if _reliable else "var(--amber)")
    else:
        _ax_metric(_c4, "Reliability", "✓", "no errors recorded", "var(--cyan)")


def _ax_metric(col, label, value, sub='', color='var(--ink)'):
    col.markdown(
        f'<div class="metric"><div class="k">{label}</div>'
        f'<div class="v" style="color:{color}">{value}</div>'
        f'<div class="u">{sub}</div></div>', unsafe_allow_html=True)
