# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/link_check.py — "Check your own link forces" in the Compliance tab
# ============================================================================
"""
Paste the six link forces from your own load calculator (spreadsheet, MATLAB, a commercial tool) with the wheel load
they came from, and see whether they pass two checks that need no solver: the force balance and the tie rod against
the moment about the kingpin. Nothing is sent anywhere. All physics lives in suspension/statics_check.py; this module
reads inputs and draws (see ui/__init__.py rules).
"""

from __future__ import annotations

LBF_TO_N = 4.4482216152605
_NAMES = {"UF": "Upper front", "UR": "Upper rear", "LF": "Lower front", "LR": "Lower rear", "TR": "Tie rod",
          "PR": "Pushrod / damper"}


def parse_force(text, unit: str = "N"):
    """A force typed by the user, in N (converted from lbf when unit is 'lbf'); None when the box is empty or not a
    number. Commas are taken as decimal points only when there is no dot."""
    s = str(text or "").strip()
    if not s:
        return None
    if "," in s and "." not in s:
        s = s.replace(",", ".")
    try:
        v = float(s)
    except ValueError:
        return None
    return v * LBF_TO_N if unit == "lbf" else v


def results_rows(res: dict, unit: str = "N") -> list:
    """Rows for the per-link table: given and KinematiK forces in the chosen unit (N or lbf), and the difference in
    % of the given force."""
    k = 1.0 / LBF_TO_N if unit == "lbf" else 1.0
    rows = []
    for m, r in res["links"].items():
        rows.append({"Link": f"{m}: {_NAMES.get(m, m)}",
                     f"Yours ({unit})": None if r["given_N"] is None else round(r["given_N"] * k, 1),
                     f"KinematiK ({unit})": round(r["kinematik_N"] * k, 1),
                     "Difference (% of yours)": None if r["difference_pct"] is None else round(r["difference_pct"], 1)})
    return rows


def render(front_kin, rear_kin):
    """Draw the panel. front_kin / rear_kin: the app's solved corners."""
    import pandas as pd
    import streamlit as st

    from suspension import link_loads as ll
    from suspension import loadpath as lp
    from suspension import statics_check as sc
    from suspension.provenance import graded
    from suspension.kinematics import SuspensionKinematics

    with st.expander("✅ Check your own link forces: force balance and the tie rod by hand", expanded=False):
        st.caption(
            "Paste the link forces from your own load calculator with the wheel load they came from. Two checks need "
            "no solver: the six forces plus the wheel load must balance, and the tie rod must react the moment the "
            "wheel loads put about the kingpin (ball joints carry no moment, so nothing else can). A force set that "
            "fails either one has an input problem, such as another wheel's loads, old points, or the braking force "
            "applied in the wrong place. Nothing you type here is stored or sent. How the tie-rod check works: "
            "docs/HAND_CHECK_LINK_LOADS.md.")
        st.markdown("**Corner and position**")
        c1, c2, c3 = st.columns(3)
        axle = c1.radio("Corner", ["front", "rear"], horizontal=True, key="lc_axle")
        travel = c2.number_input("Wheel travel (mm, + = bump)", -80.0, 80.0, 0.0, 0.5, key="lc_travel")
        steer = c3.number_input("Steer at the wheel (°, + = front of the wheel inboard)", -30.0, 30.0, 0.0, 0.1,
                                key="lc_steer", help="The upright turns about the kingpin by this angle.")
        st.caption("Axes are the right-hand corner's: x rearward, y outboard, z up. For a left corner, flip the sign "
                   "of Fy, Mx and Mz.")
        st.markdown("**Wheel load at the contact patch (force from the ground on the tyre)**")
        l1, l2, l3 = st.columns(3)
        fx = l1.number_input("Fx (N, + = rearward, braking)", -20000.0, 20000.0, 0.0, 10.0, key="lc_fx")
        fy = l2.number_input("Fy (N, + = outboard)", -20000.0, 20000.0, 0.0, 10.0, key="lc_fy")
        fz = l3.number_input("Fz (N, + = up)", -20000.0, 30000.0, 1000.0, 10.0, key="lc_fz")
        m1, m2, m3 = st.columns(3)
        mx = m1.number_input("Mx (N·m)", -2000.0, 2000.0, 0.0, 0.1, key="lc_mx")
        my = m2.number_input("My (N·m)", -2000.0, 2000.0, 0.0, 0.1, key="lc_my")
        mz = m3.number_input("Mz, aligning torque (N·m)", -2000.0, 2000.0, 0.0, 0.1, key="lc_mz")
        inboard = st.checkbox("Brakes inboard (the braking force reaches the upright at the wheel centre)", False,
                              key="lc_inboard")

        st.markdown("**Your link forces (+ = tension, − = compression; leave a box empty if you don't have it)**")
        unit = st.radio("Unit", ["N", "lbf"], horizontal=True, key="lc_unit")
        cols = st.columns(6)
        forces = {m: parse_force(cols[i].text_input(_NAMES[m], "", key="lc_f_" + m), unit)
                  for i, m in enumerate(sc.LINKS)}
        if all(v is None for v in forces.values()):
            st.info("Enter at least the tie-rod force to run the checks.")
            return
        try:
            base = front_kin if axle == "front" else rear_kin
            kin = SuspensionKinematics(ll.align_hardpoints(base.hp, 0.0, steer)) if steer else base
            state = kin.solve_at_travel(travel)
            load = lp.WheelLoad(Fx=0.0 if inboard else fx, Fx_wc=fx if inboard else 0.0, Fy=fy, Fz=fz,
                                Mz=mz * 1000.0, M_wc_extra=(mx * 1000.0, my * 1000.0, 0.0))
            res = sc.check_link_forces(kin, state, load, forces)
        except Exception as e:                # noqa: BLE001 — show the reason, keep the tab alive
            st.error(f"Could not run the checks: {e}")
            return

        st.markdown("**Results**")
        share = 100.0 * res["balance_share"]
        if res["all_links"] and not res["balance_exact"]:
            st.info("Force balance not judged on this corner: the pushrod rides on a wishbone away from its ball "
                    "joint, so that wishbone's legs also carry bending, and their axial forces alone need not add up "
                    "to the wheel load. The tie-rod check below still holds.")
        elif res["all_links"]:
            ok = share <= 5.0
            (st.success if ok else st.error)(
                "Force balance: your six forces plus the wheel load leave "
                + graded(share, "modelled", "%", digits=2, limited_by="the app's geometry for this corner")
                + " of the wheel load unbalanced"
                + (". They belong to this wheel load." if ok else ". They do not belong to this wheel load on this "
                   "geometry: check the corner, the load case and the points."))
        else:
            st.info("Force balance needs all the links; enter every force to run it.")
        tie = res["tie_rod"]
        if tie is None:
            st.info("Enter the tie-rod force to run the kingpin check.")
        else:
            k = 1.0 / LBF_TO_N if unit == "lbf" else 1.0
            geo = "the app's geometry for this corner"
            (st.success if tie["passes"] else st.error)(
                "Tie rod: the wheel loads put "
                + graded(tie["applied_moment_Nmm"] / 1000.0, "modelled", "N·m", digits=3, limited_by=geo)
                + " about the kingpin; on a lever of "
                + graded(abs(tie["lever_mm"]), "modelled", "mm", digits=3, limited_by=geo)
                + " that needs " + graded(tie["expected_N"] * k, "modelled", unit, digits=3, limited_by=geo)
                + " in the tie rod. Yours is " + str(round(tie["given_N"] * k)) + " " + unit
                + (", within 10 %." if tie["passes"] else
                                                                ", outside 10 % and 100 N. Check how your "
                                                                "calculator applies the braking force and the "
                                                                "tyre moments."))
        st.dataframe(pd.DataFrame(results_rows(res, unit)), hide_index=True, width="stretch")
        st.caption("KinematiK's forces are for this corner's geometry in the app, at the travel and steer above. "
                   "Large differences on single links with both checks passing usually mean different geometry or "
                   "position, not a wrong calculation.")
