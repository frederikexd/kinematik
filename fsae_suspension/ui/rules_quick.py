# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/rules_quick.py — the whole car against the basic Formula SAE rules
# ============================================================================
"""Panel for suspension/rules_fsae.check_vehicle: wheelbase, track, wheel travel, steering play and the tilt test, from
the car's own numbers. A few numeric rules, not an inspection; the panel says so."""
from __future__ import annotations

from collections.abc import Mapping

from suspension import rulebook as _rulebook
from suspension import rules_fsae as _rf

MARK = {"ok": "✅", "watch": "🟡", "violation": "❌", "unknown": "⚪"}


def rows(params: Mapping[str, float]) -> list[dict[str, str]]:
    """One table row per rule, for the car in `params` (keys as in `check_vehicle`: mm, degrees)."""
    return [{"": MARK[f.severity], "Rule": f.rid, "Result": f.message} for f in _rf.check_vehicle(dict(params))]


def render(vp: Mapping[str, float] | None = None, key: str = "_rq") -> None:
    """Draw the panel. `vp` holds the car's wheelbase, track_front, track_rear and cg_height (mm) and
    weight_dist_front (share of the weight on the front axle)."""
    import streamlit as st
    vp = vp or {}
    with st.expander(f"📏 Basic rules check for the whole car ({_rulebook.current().competition})"):
        c = st.columns(4)
        front = c[0].number_input("Wheel travel, front (mm)", 0.0, 200.0, None, 1.0, key=key + "_tf",
                                  help="Usable travel up and down together, with the driver in.")
        rear = c[1].number_input("Wheel travel, rear (mm)", 0.0, 200.0, None, 1.0, key=key + "_tr")
        play = c[2].number_input("Steering free play (degrees)", 0.0, 45.0, None, 0.5, key=key + "_play",
                                 help="Total, at the steering wheel.")
        cg = c[3].number_input("CG height with driver (mm)", 100.0, 600.0,
                               min(max(float(vp.get("cg_height") or 300.0), 100.0), 600.0), 5.0, key=key + "_cg")
        share = vp.get("weight_dist_front")
        st.dataframe(rows({"front_weight_pct": None if share is None else 100.0 * share, "wheelbase_mm": vp.get("wheelbase"), "track_front_mm": vp.get("track_front"),
                           "track_rear_mm": vp.get("track_rear"), "travel_front_mm": front, "travel_rear_mm": rear,
                           "steering_play_deg": play, "cg_height_mm": cg}), width="stretch", hide_index=True)
        st.caption(f"{_rulebook.current().label()}. Wheelbase, track, front weight and the first CG height come from the car in KinematiK. The tilt angle is that of a "
                   "rigid car: springs and tires let a real one roll a little earlier. This checks five numbers, not the "
                   "whole rulebook.")
