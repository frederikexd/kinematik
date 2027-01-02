# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  ui/link_loads.py — the Link loads panel in the Compliance tab
# ============================================================================
"""
The force in every suspension link, per kN of tyre load (Table 1) and at steady cornering and braking g (Table 2),
for the front and rear corners entered in the app. Built for strain-gauge predictions: lock the tables before the
test and publish the checksum. All physics lives in suspension/link_loads.py; this module reads inputs and draws
(see ui/__init__.py rules).
"""

from __future__ import annotations

_ROLL_MODES = {
    "springs": "Spring rates at the damper + anti-roll bars",
    "air": "Air springs at their sag point (k/F from the force-travel curve)",
    "split": "Front share of roll stiffness",
}


def _head(st, title: str) -> None:
    """Name the next table for the feature report (unitless bookkeeping).

    A heading labels the table in the report, and headed tables are replaced by their latest version instead of
    piling up beside older runs whose shape differed (another set of links shown) or merging with the other corner's
    table of the same shape.
    """
    from suspension.report_capture import HEADING_KEY
    st.session_state[HEADING_KEY] = title


def _parse_g(text: str) -> tuple:
    """Lateral and braking g levels (g) from '0.5, 1.0, 1.5'; values outside 0-3 g are dropped."""
    out = []
    for part in str(text).replace(";", ",").split(","):
        try:
            g = float(part)
        except ValueError:
            continue
        if 0.0 < g <= 3.0:
            out.append(round(g, 3))
    return tuple(sorted(set(out))) or (0.5, 1.0, 1.5)


def _table1_frame(ll, tab, links):
    """Table 1 as rows of link force (N per kN at the tyre, N per kg of downforce) for the chosen links."""
    import pandas as pd

    aero = ll.aero_N_per_kg(tab)
    rows = []
    for m in links:
        if m not in tab["Fz_up"]:
            continue
        row = {"Link": f"{m}: {ll.LINK_NAMES[m]}"}
        for case, (label, _wl) in ll.UNIT_CASES.items():
            row[label] = round(tab[case][m])
        row["Aero, per kg on this axle"] = round(aero[m], 2)
        rows.append(row)
    return pd.DataFrame(rows)


def _table2_frame(rows, links, delta):
    """Table 2 as rows of tyre load and link force (N) per case and g; delta=True gives the change from static."""
    import pandas as pd

    out = []
    for r in rows:
        row = {"Case": r["case"], "g": r["g"], "Tyre Fz (N)": round(r["Fz_N"]),
               "Aligning moment (N·m)": round(r["Mz_Nm"], 1)}
        src = r["delta"] if delta else r["links"]
        for m in links:
            if m in src:
                row[m] = round(src[m])
        out.append(row)
    return pd.DataFrame(out)


def render(front_kin, rear_kin, vp, rear_is_own: bool = True):
    """Draw the panel. front_kin / rear_kin: the app's solved corners; vp: its VehicleParams (defaults only)."""
    import math

    import pandas as pd
    import streamlit as st

    from suspension import link_loads as ll
    from suspension.kinematics import SuspensionKinematics

    with st.expander("🔗 Link loads: force in every link per kN and per g (strain-gauge predictions)",
                     expanded=False):
        st.caption(
            "Axial force in each link (N, + tension, − compression) from statics at ride height. Table 1 is per 1 kN "
            "at the tyre, so you can multiply it by your own wheel loads. Table 2 is at steady cornering and braking "
            "g from the car inputs below, for the outer and the inner wheel. Link stiffness, bushings and travel are "
            "not included; use the compliance model above for those.")
        if not rear_is_own:
            st.info("The rear uses the front corner. Enter the rear geometry in the Rear corner tab for rear numbers.")

        st.markdown("**Setup**")
        c1, c2, c3 = st.columns(3)
        cam = c1.number_input("Camber to build in (°, − = top in)", -5.0, 5.0, 0.0, 0.1, key="ll_camber",
                              help="Leave 0 if your hardpoints already include it. Otherwise the wheel is turned "
                                   "about the lower ball joint so the contact patch sits where the car runs.")
        toe_f = c2.number_input("Front toe-in per wheel (°)", -3.0, 3.0, 0.0, 0.1, key="ll_toe_f",
                                help="+ = front of the wheel inboard. The upright turns about the kingpin.")
        toe_r = c3.number_input("Rear toe-in per wheel (°)", -3.0, 3.0, 0.0, 0.1, key="ll_toe_r")
        try:
            kins = {"front": SuspensionKinematics(ll.align_hardpoints(front_kin.hp, cam, toe_f)),
                    "rear": SuspensionKinematics(ll.align_hardpoints(rear_kin.hp, cam, toe_r))}
            tabs = {a: ll.unit_table(k) for a, k in kins.items()}
        except Exception as e:                # noqa: BLE001 — show the reason, keep the tab alive
            st.error(f"Could not solve the link loads: {e}")
            return
        links = st.multiselect("Links to show (for example the ones you gauge)", list(ll.LINKS),
                               default=list(ll.LINKS), key="ll_links",
                               format_func=lambda m: f"{m}: {ll.LINK_NAMES[m]}")

        st.markdown("**Table 1: N in the link per 1 kN at the tyre**")
        for axle in ("front", "rear"):
            st.caption(axle.title() + " corner")
            _head(st, "Link loads, Table 1, " + axle + " corner: N in the link per 1 kN at the tyre")
            st.dataframe(_table1_frame(ll, tabs[axle], links), hide_index=True, width='stretch')
            if tabs[axle]["_model"] == "wishbone-pushrod":
                st.caption("The pushrod sits on a wishbone, so how that wishbone's load splits between its two legs "
                           "along the pivot axis can't be found from statics alone. It's taken as the split with the "
                           "least force across the legs: treat those two legs as the least certain numbers.")

        st.markdown("**Table 2: N in the link at steady g**")
        a1, a2, a3, a4 = st.columns(4)
        mass = a1.number_input("Mass with driver (kg)", 50.0, 1000.0, float(vp.mass), 1.0, key="ll_mass")
        cg = a2.number_input("CG height with driver (mm)", 50.0, 800.0, float(vp.cg_height), 1.0, key="ll_cg")
        wb = a3.number_input("Wheelbase (mm)", 500.0, 4000.0, float(vp.wheelbase), 1.0, key="ll_wb")
        wd = a4.number_input("Weight on front (0-1)", 0.2, 0.8, float(vp.weight_dist_front), 0.01, key="ll_wd")
        b1, b2, b3, b4 = st.columns(4)
        tf = b1.number_input("Front track (mm)", 500.0, 2500.0, float(vp.track_front), 1.0, key="ll_tf")
        tr = b2.number_input("Rear track (mm)", 500.0, 2500.0, float(vp.track_rear), 1.0, key="ll_tr")
        bias = b3.number_input("Brake bias, front share (0-1)", 0.3, 0.9, 0.6, 0.01, key="ll_bias")
        g_text = b4.text_input("g levels", "0.5, 1.0, 1.5", key="ll_g",
                               help="Used for both cornering and braking.")
        d1, d2, d3 = st.columns(3)
        f_in = d1.checkbox("Front brakes inboard", False, key="ll_fin")
        r_in = d2.checkbox("Rear brakes inboard", False, key="ll_rin")
        trail = d3.number_input("Tire trail at 1,046 N (mm)", 0.0, 60.0, float(round(ll.PUBLISHED_TRAIL_MM)), 1.0,
                                key="ll_trail",
                                help="How far behind the contact patch centre the cornering force acts. It mostly "
                                     "loads the tie rod. 24 mm is from one published paper on a 16 x 7.5-10 tire, "
                                     "and it grows with wheel load. Use your own tire data if you have it; 0 leaves "
                                     "it out, as versions before this one did.")
        mode = st.radio("Roll stiffness", list(_ROLL_MODES), format_func=_ROLL_MODES.get, key="ll_roll",
                        horizontal=False)
        car = ll.CarInputs(mass_kg=mass, cg_height_mm=cg, wheelbase_mm=wb, track_front_mm=tf, track_rear_mm=tr,
                           weight_dist_front=wd, brake_bias_front=bias, front_brakes_inboard=f_in,
                           rear_brakes_inboard=r_in, roll_mode="split" if mode == "split" else "springs",
                           tire_trail_mm=trail)
        mr = {a: float(kins[a].motion_ratio()) for a in kins}
        if mode == "springs":
            e1, e2, e3, e4 = st.columns(4)
            car.spring_rate_front = e1.number_input("Front spring (N/mm)", 1.0, 500.0, float(vp.spring_rate_front),
                                                    1.0, key="ll_kf")
            car.spring_rate_rear = e2.number_input("Rear spring (N/mm)", 1.0, 500.0, float(vp.spring_rate_rear),
                                                   1.0, key="ll_kr")
            car.arb_front = e3.number_input("Front ARB (N·m/deg)", 0.0, 5000.0, float(vp.arb_rate_front), 10.0,
                                            key="ll_af")
            car.arb_rear = e4.number_input("Rear ARB (N·m/deg)", 0.0, 5000.0, float(vp.arb_rate_rear), 10.0,
                                           key="ll_ar")
        elif mode == "air":
            kf_c = st.number_input("k/F at the sag point (1/mm), slope ÷ force on the spring's curve", 0.001, 0.2,
                                   0.028, 0.001, format="%.3f", key="ll_kof",
                                   help="Same shock, spacers and sag % front and rear. Only the front/rear ratio "
                                        "sets the steady transfer, so this constant barely moves Table 2.")
            car.spring_rate_front = ll.air_spring_rate_N_mm(ll.static_wheel_load_N(car, "front"), mr["front"], kf_c)
            car.spring_rate_rear = ll.air_spring_rate_N_mm(ll.static_wheel_load_N(car, "rear"), mr["rear"], kf_c)
            st.caption("Air-spring rates at sag: front " + str(round(car.spring_rate_front, 1)) + " N/mm, rear "
                       + str(round(car.spring_rate_rear, 1)) + " N/mm (motion ratios "
                       + str(round(mr["front"], 3)) + " and " + str(round(mr["rear"], 3)) + ").")
        else:
            car.roll_split_front = st.slider("Front share of roll stiffness", 0.05, 0.95, 0.5, 0.01, key="ll_split")
        g_levels = _parse_g(g_text)
        try:
            t2 = ll.per_g_table(tabs, car, kins["front"], kins["rear"], g_levels)
            veh = ll.vehicle(car, kins["front"], kins["rear"])
        except Exception as e:                # noqa: BLE001
            st.error(f"Could not build Table 2: {e}")
            return
        delta = st.toggle("Show the change from static (gauges zeroed with the car on its wheels)", False,
                          key="ll_delta")
        for axle in ("front", "rear"):
            st.caption(axle.title() + " corner (right-hand side)")
            _head(st, "Link loads, Table 2, " + axle + " corner (right-hand side): N in the link at steady g"
                  + (", change from static" if delta else ""))
            st.dataframe(_table2_frame(t2[axle], links, delta), hide_index=True, width='stretch')
        st.caption("Lateral: outer wheel in a left turn (force inboard), inner wheel in a right turn (force outboard), "
                   "each tyre's lateral force = g × its load, acting the tire trail behind the contact patch centre. "
                   "The tie rod depends strongly on that trail, so treat it as the least certain link in a corner. "
                   "Near the grip limit a real tire's trail shrinks, which this leaves out. Braking: fore-aft transfer m·a·h/L added, brake force "
                   "split by the bias, at the contact patch (brakes on the upright) or wheel centre (inboard). "
                   "Steady state only; add the aero column of Table 1 for downforce.")

        st.markdown("**Checks**")
        imb = max(ll.equilibrium_imbalance(kins[a], wl) for a in kins for _l, wl in ll.UNIT_CASES.values())
        xfer = abs(ll.transfer_check_N_m(car, kins["front"], kins["rear"], max(g_levels)))
        lines = ["Equilibrium: reactions balance the tyre load to " + str(round(imb, 9)) + " N",
                 "Lateral transfer adds up to m·a·h within " + str(round(xfer, 6)) + " N·m (at "
                 + str(max(g_levels)) + " g; larger only if a wheel lifts)",
                 "Front share of roll stiffness: " + str(round(100 * ll.roll_share_front(veh))) + "%"]
        if mode != "split":
            for axle, k in (("front", car.spring_rate_front), ("rear", car.spring_rate_rear)):
                m_corner = ll.static_wheel_load_N(car, axle) / ll.G
                if mr[axle] > 0 and m_corner > 0:
                    f_hz = math.sqrt(k * mr[axle] ** 2 * 1000.0 / m_corner) / (2 * math.pi)
                    lines.append(axle.title() + " ride frequency about " + str(round(f_hz, 2))
                                 + " Hz (whole corner load; FS cars usually sit near 2-4 Hz)")
        for ln in lines:
            st.markdown("- " + ln)

        st.markdown("**Export and lock**")
        csv_rows = []
        for axle in ("front", "rear"):
            f1 = _table1_frame(ll, tabs[axle], links)
            f1.insert(0, "Table", "1 per kN")
            f1.insert(1, "Axle", axle)
            f2 = _table2_frame(t2[axle], links, False)
            f2.insert(0, "Table", "2 per g")
            f2.insert(1, "Axle", axle)
            csv_rows += [f1, f2]
        st.download_button("Download both tables (CSV)", pd.concat(csv_rows).to_csv(index=False).encode(),
                           file_name="link_loads.csv", mime="text/csv", key="ll_csv")
        payload = {"kind": "KinematiK link-load predictions",
                   "setup": {"camber_deg": cam, "toe_in_front_deg": toe_f, "toe_in_rear_deg": toe_r},
                   "hardpoints": {a: {k: (v.tolist() if hasattr(v, "tolist") else v)
                                      for k, v in vars(kins[a].hp).items()} for a in kins},
                   "car": vars(car), "g_levels": list(g_levels),
                   "table_1_N_per_kN": {a: {k: v for k, v in tabs[a].items() if not k.startswith("_")} for a in tabs},
                   "table_2_N": t2}
        text, sha = ll.lock_record(payload)
        st.download_button("Download the prediction record (JSON)", text.encode(), file_name="link_loads_record.json",
                           mime="application/json", key="ll_json")
        st.caption("To lock the predictions before a test, keep the JSON private and publish only this checksum "
                   "(for example in a commit). Anyone can later check the record against it. The record contains your "
                   "hardpoints, so share it only when you choose to.")
        st.code(sha, language=None)
