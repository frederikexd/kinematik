# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""App panel: radiator design check from core size at a design point (suspension/radiator_check.py)."""
from __future__ import annotations


def _table(res: dict):
    import pandas as pd
    return pd.DataFrame([{
        "assumed fin gap (mm)": r["fin_gap_mm"], "tubes": r["n_tubes"], "fins per row": r["fins_per_row"],
        **({"UA (W/K)": round(r["ua_w_per_k"]), "heat (kW)": round(r["q_kw"], 1)} if res["louvered"] else {
            "UA plain fins (W/K)": round(r["ua_w_per_k"]), "heat plain fins (kW)": round(r["q_kw"], 1)}),
        **({} if res["louvered"] else {
            f"UA × {res['model_factor']:g} (W/K)": round(r["ua_factored_w_per_k"]),
            f"heat × {res['model_factor']:g} (kW)": round(r["q_factored_kw"], 1)}),
        "factor still missing": (None if r["extra_factor_needed"] is None else round(r["extra_factor_needed"], 2)),
    } for r in res["rows"]])


# (key, label, min, max, default, step) for each number on the panel; the field name is the RadiatorDesignPoint field
_NUMBERS = {
    "core_height_mm": ("rc_h", "Core height (mm)", 10.0, 2000.0, 300.0, 1.0),
    "core_width_mm": ("rc_w", "Core width (mm)", 10.0, 2000.0, 250.0, 1.0),
    "core_depth_mm": ("rc_d", "Core thickness (mm)", 5.0, 300.0, 32.0, 1.0),
    "tube_rows": ("rc_rows", "Tube rows", 1, 6, 2, 1),
    "fin_pitch_mm": ("rc_pitch", "Fin pitch (mm)", 0.5, 10.0, 1.6, 0.01),
    "coolant_lpm": ("rc_lpm", "Coolant flow (L/min)", 0.1, 500.0, 30.0, 1.0),
    "coolant_in_c": ("rc_tc", "Coolant inlet (°C)", 0.0, 150.0, 65.0, 1.0),
    "target_kw": ("rc_q", "Target heat (kW)", 0.1, 500.0, 8.0, 0.5),
    "air_m3_h": ("rc_air", "Air flow (m³/h)", 10.0, 50000.0, 1500.0, 50.0),
    "air_in_c": ("rc_ta", "Air inlet (°C)", -20.0, 80.0, 30.0, 1.0),
    "tube_inner_height_mm": ("rc_ti", "Tube inner height (mm)", 0.1, 20.0, 1.4, 0.1),
    "tube_wall_mm": ("rc_tw", "Tube wall (mm)", 0.05, 5.0, 0.3, 0.05),
    "model_factor": ("rc_f", "Model factor on the plain-fin UA", 0.5, 5.0, 1.4, 0.1),
}
_LOUVERS = {
    "louver_pitch_mm": ("rc_lp", "Louver pitch, along the air path (mm)", 0.3, 5.0, 1.2, 0.1),
    "louver_length_mm": ("rc_ll", "Louver length, across the gap (mm)", 1.0, 20.0, 5.0, 0.1),
    "louver_angle_deg": ("rc_la", "Louver angle (degrees)", 5.0, 45.0, 27.0, 1.0),
}
_PATHS = {"open": "Yes, or not sure", "sealed": "No, it is sealed"}
_FINS_KEY, _FINS = "rc_fins", ("Plain", "Louvered")
_AIR_SPEED = ("rc_air_v", "Air speed through the core (m/s)", 0.1, 50.0, 5.0, 0.1)
_GAPS_KEY, _COOL_KEY, _AIR_MODE_KEY = "rc_gaps", "rc_cool", "rc_air_mode"
_AIR_MODES = ("Air flow (m³/h)", "Air speed through the core (m/s)")


def parse_gaps(text: str) -> list:
    """Fin gaps in mm from text such as '6, 8, 10'. Raises ValueError on anything that is not a positive number."""
    try:
        gaps = [float(g) for g in text.replace(";", ",").split(",") if g.strip()]
    except ValueError:
        raise ValueError("the fin gaps must be numbers in mm, separated by commas, such as 6, 8, 10") from None
    if not gaps or min(gaps) <= 0:
        raise ValueError("give at least one fin gap, all positive, in mm")
    return gaps


def session_values_from_json(data: dict) -> dict:
    """Panel values (widget key -> value) from a saved inputs file, the same JSON the command line reads. Raises
    ValueError on an unknown field or a value outside the panel's range (mm, L/min, m³/h, °C, kW)."""
    from suspension import cooling
    if not isinstance(data, dict):
        raise ValueError("the file must hold one JSON object of design-point fields")
    out = {}
    for name, value in data.items():
        if name in _LOUVERS and value is None:
            continue
        if name in _NUMBERS or name in _LOUVERS:
            key, label, lo, hi, _, _ = {**_NUMBERS, **_LOUVERS}[name]
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not lo <= value <= hi:
                raise ValueError(f"{label}: {value!r} is outside {lo:g} to {hi:g}")
            out[key] = int(value) if name == "tube_rows" else float(value)
        elif name == "fin_gaps_mm":
            if not isinstance(value, list):
                raise ValueError("fin_gaps_mm must be a list of gaps in mm")
            out[_GAPS_KEY] = ", ".join(f"{float(g):g}" for g in value)
            parse_gaps(out[_GAPS_KEY])
        elif name == "coolant_key":
            out[_COOL_KEY] = cooling.coolant(str(value)).key
        else:
            raise ValueError(f"unknown field {name!r}")
    out[_FINS_KEY] = _FINS[any(data.get(name) is not None for name in _LOUVERS)]
    if "air_m3_h" in data:
        out[_AIR_MODE_KEY] = _AIR_MODES[0]
    return out


def render():
    """The 'Radiator design check' panel: core size and design point in, the check out."""
    import json

    import streamlit as st

    from suspension import cooling
    from suspension import radiator_check as rc
    from suspension import radiator_decision as rd

    ss = st.session_state
    for key, _label, _lo, _hi, default, _step in list(_NUMBERS.values()) + list(_LOUVERS.values()) + [_AIR_SPEED]:
        ss.setdefault(key, default)
    ss.setdefault(_GAPS_KEY, "6, 8, 10")
    ss.setdefault(_COOL_KEY, "water")
    ss.setdefault(_FINS_KEY, _FINS[0])
    ss.setdefault(_AIR_MODE_KEY, _AIR_MODES[0])

    def num(col, field):
        key, label, lo, hi, _default, step = {**_NUMBERS, **_LOUVERS}[field]
        return col.number_input(label, min_value=lo, max_value=hi, step=step, key=key)

    with st.expander("🧊 No measurement yet? Rough radiator check from its core size", expanded=False):
        st.caption(
            "For a radiator with no datasheet rating. The UA comes from the core geometry, with plain or louvered fins, "
            "the heat from effectiveness-NTU. The tube rows are treated as one deep tube. ")
        st.warning("**Rough, don't choose a radiator from this alone.** With plain fins, a blind test on a published "
                   "radiator missed: about half the measured heat transfer on the air side. Louvered fins use a "
                   "published formula that was up to 94 % too high on some measured radiators. The answer below takes "
                   "that into account. The most heat the air can carry is an "
                   "energy balance and still holds. If you can measure one point, use the panel above.")
        up = st.file_uploader("Load saved inputs (JSON)", type=["json"], key="rc_upload",
                              help="A file from 'Download these inputs' below, or the --config file of "
                                   "python -m suspension.radiator_check.")
        if up is not None and ss.get("rc_loaded") != up.file_id:
            try:
                vals = session_values_from_json(json.loads(up.getvalue().decode("utf-8")))
            except (ValueError, UnicodeDecodeError) as e:
                st.error(f"Could not load the file: {e}")
            else:
                ss.update(vals)
                ss["rc_loaded"] = up.file_id
                st.rerun()

        st.markdown("**Radiator core**")
        c1, c2, c3 = st.columns(3)
        h, w, d = num(c1, "core_height_mm"), num(c2, "core_width_mm"), num(c3, "core_depth_mm")
        rows, pitch = num(c1, "tube_rows"), num(c2, "fin_pitch_mm")
        fins = st.radio("Fins", _FINS, key=_FINS_KEY, horizontal=True,
                        help="Louvered fins have rows of small angled slits cut into them. Most car radiators do.")
        louver = {}
        if fins == _FINS[1]:
            c1, c2, c3 = st.columns(3)
            louver = {name: num(c, name) for c, name in zip((c1, c2, c3), _LOUVERS)}

        st.markdown("**Coolant side**")
        c1, c2, c3 = st.columns(3)
        cool_key = c1.selectbox("Coolant", list(cooling.COOLANTS), key=_COOL_KEY,
                                format_func=lambda k: cooling.COOLANTS[k].name)
        lpm, t_cool, target = num(c2, "coolant_lpm"), num(c3, "coolant_in_c"), num(c1, "target_kw")

        st.markdown("**Air side**")
        spread = None
        mode = st.radio("Air flow given as", _AIR_MODES, key=_AIR_MODE_KEY, horizontal=True)
        c1, c2, c3 = st.columns(3)
        if mode == _AIR_MODES[0]:
            air = num(c1, "air_m3_h")
        else:
            key, label, lo, hi, _default, step = _AIR_SPEED
            v = c1.number_input(label, min_value=lo, max_value=hi, step=step, key=key,
                                help="The mean speed of the air through the core face, not the car's speed.")
            readings = c3.text_input("Or several readings over the core (m/s)", key="rc_readings",
                                     help="Such as 4.8, 5.5, 5.1, 4.2. Their mean is used, and their spread shows how "
                                          "sure you can be. One reading in the center is often too high.")
            if readings.strip():
                try:
                    v, spread = rd.face_speed([float(x) for x in readings.replace(";", ",").split(",") if x.strip()])
                except ValueError:
                    st.error("The readings must be positive numbers in m/s, separated by commas.")
                    return
            air = v * h * w / 1e6 * 3600.0
        t_air = num(c2, "air_in_c")
        c1, c2 = st.columns(2)
        path = c1.radio("Can air go around the radiator?", list(_PATHS), key="rc_path", horizontal=True,
                        format_func=_PATHS.get)
        air_err = c2.slider("How sure are you of the air flow? (± %)", 5, 50, 20, 5, key="rc_air_err",
                            disabled=spread is not None,
                            help="About 10 if you measured it at several places, 30 to 50 if it is a guess or a fan rating.")

        st.markdown("**Assumptions: change them if you know your radiator's**")
        c1, c2, c3 = st.columns(3)
        t_in, t_wall = num(c1, "tube_inner_height_mm"), num(c2, "tube_wall_mm")
        gaps_text = c3.text_input("Fin gaps between tubes (mm)", key=_GAPS_KEY,
                                  help="The fin height, swept when unknown. One value if you know it, such as 8.")
        factor = num(c1, "model_factor")
        c2.caption("1.0 for the geometry alone. 1.4 is what Nottingham's plain-finned radiator shed over the "
                   "geometry rating; louvred fins would add to it.")
        try:
            dp = rc.RadiatorDesignPoint(
                core_height_mm=h, core_width_mm=w, core_depth_mm=d, tube_rows=int(rows), fin_pitch_mm=pitch,
                coolant_lpm=lpm, coolant_in_c=t_cool, air_m3_h=air, air_in_c=t_air, target_kw=target,
                coolant_key=cool_key, fin_gaps_mm=parse_gaps(gaps_text), tube_inner_height_mm=t_in,
                tube_wall_mm=t_wall, model_factor=factor, **louver)
            res = rc.check(dp)
        except ValueError as e:
            st.error(f"Could not run the check: {e}")
            return
        found = rd.decide(dp, air_error=air_err / 100.0 if spread is None else spread, air_path=path)
        {"enough": st.success, "measure": st.info}.get(found["verdict"], st.error)(rd.message(found))
        st.text(rc.summary(res))
        st.dataframe(_table(res), hide_index=True)
        cfg = {f: getattr(dp, f) for f in dp.__dataclass_fields__}
        st.download_button("Download these inputs (JSON)", json.dumps(cfg, indent=2), file_name="radiator.json",
                           mime="application/json", key="rc_download",
                           help="Load it here again, or run python -m suspension.radiator_check --config "
                                "radiator.json for the same result.")
