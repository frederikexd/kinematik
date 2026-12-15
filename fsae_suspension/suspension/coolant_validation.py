# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""Score KinematiK's coolant temperature over a run against a logged one, with one command:

    python -m suspension.coolant_validation --config run.json --trace power.csv --log temps.csv \
        --report run.md --plot run.png

The run config (JSON): "loop" (cooling_transient.TransientLoop fields, "core" geometry included), "window_s"
[start, end] on the trace's clock, "start_c", "ambient_c", "trace_columns" {time_s, power_w, speed_m_s}, "power"
{"kind": "heat"} (the column is already heat into the coolant) or {"kind": "battery", "motor_eff", "inverter_eff",
"coolant_fraction"}, "log_columns" {time, coolant_c, and optionally outlet_c: the radiator outlet}, "log_sync"
[log time, trace time] (one moment on both clocks), and optionally "limits" {peak_hit_k, peak_partial_k, rms_hit_k, rms_partial_k} (default 3 and 6 K for the
peak, 3 and 5 K for the RMS) and "sync_check_s" (default 30 s). Log time may be seconds or hh:mm:ss.fff.

The prediction is cooling_transient.simulate over the window; the logged samples inside it are compared with the
prediction interpolated linearly in time. Peak and RMS are each graded hit, partial or miss, and the report shows how
far a shift of the clock sync moves them. A miss is reported as a miss.

With a radiator-outlet column too, the report adds checks that a first blind test needed by hand: whether the two
sensor labels look swapped, whether the inlet-outlet gap collapses while the car moves (a pump stopping, or a sensor
transient), and an energy balance from the two sensors, kept apart from the score: the heat the radiator actually
shed, so the heat that reached the coolant, against the model's heat and against the model's radiator at the logged
temperatures. The sensors' offset is taken where the car is still at the start of the window, after the coolant is
already inside it, so a reading from before the pump runs is never used as the offset.

Calibration (`--calibrate OUT.json`): from that energy balance, a heat scale (the heat the sensors say reached the
coolant over the heat the model put in) and a radiator scale (the UA multiplier at which the model's radiator, at the
logged temperatures, sheds what the sensors say it shed). It writes the run settings with both applied. The run it was
taken from is no test of it: a calibration is tested by a prediction for another run, registered before that run's
temperatures are seen. Config keys: "heat_scale" (default 1) and loop "ua_scale" (default 1).
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

from .thermal_validation import _col, _rows

COOLANT_LIMITS = {"peak_hit_k": 3.0, "peak_partial_k": 6.0, "rms_hit_k": 3.0, "rms_partial_k": 5.0}


def _seconds(v: str) -> float:
    """A log time in seconds, from seconds or hh:mm:ss(.fff)."""
    if ":" not in v:
        return float(v)
    h, m, sec = v.split(":")
    return 3600.0 * float(h) + 60.0 * float(m) + float(sec)


def _grade(err: float, hit: float, partial: float) -> str:
    return "hit" if abs(err) <= hit else "partial" if abs(err) <= partial else "miss"


def predict_coolant(config: dict, trace_text: str) -> dict:
    """KinematiK's coolant temperature (degC) over the configured window of a power and speed trace (W, m/s),
    from cooling_transient.simulate. Battery power becomes heat as |P| (1 - motor_eff inverter_eff)
    coolant_fraction."""
    from . import cooling_transient as ct
    rows = _rows(trace_text)
    cols = config.get("trace_columns", {"time_s": "time_s", "power_w": "heat_w", "speed_m_s": "speed_m_s"})
    t, pw, v = _col(rows, cols["time_s"]), _col(rows, cols["power_w"]), _col(rows, cols["speed_m_s"])
    a, b = (float(x) for x in config["window_s"])
    m = (t >= a) & (t <= b)
    if m.sum() < 2:
        raise ValueError("the window holds fewer than two trace samples")
    power = config.get("power", {"kind": "heat"})
    if power["kind"] == "heat":
        share = 1.0
    elif power["kind"] == "battery":
        share = (1.0 - float(power["motor_eff"]) * float(power["inverter_eff"])) * float(power["coolant_fraction"])
    else:
        raise ValueError("power kind must be 'heat' or 'battery'")
    share *= float(config.get("heat_scale", 1.0))
    loop = ct.TransientLoop(**config["loop"])
    res = ct.simulate(loop, t[m], np.abs(pw[m]) * share, v[m], float(config["ambient_c"]), float(config["start_c"]))
    return {"time_s": np.asarray(res["time_s"], float), "coolant_c": np.asarray(res["coolant_c"], float),
            "speed_m_s": v[m], "mean_heat_w": float(np.mean(np.abs(pw[m]) * share)), "heat_share": share}


STILL_M_S = 0.5      # car still, m/s
MOVING_M_S = 2.0     # car running, m/s


def radiator_balance(config: dict, pred: dict, t: np.ndarray, t_in: np.ndarray, t_out: np.ndarray) -> dict:
    """Checks and an energy balance from logged radiator inlet and outlet temperatures (degC) at trace times t (s):
    the sensors' offset (K), mean heat shed (W), heat stored (W), the heat that reached the coolant (W), the model's
    radiator at the logged temperatures (W), and warnings. Not part of the registered score."""
    from . import cooling_transient as ct
    from .cooling import coolant
    loop = ct.TransientLoop(**config["loop"])
    cl = coolant(loop.coolant_key)
    m_cool = loop.flow_lpm / 60.0 / 1000.0 * cl.rho_kg_m3
    v = np.interp(t, pred["time_s"], pred["speed_m_s"])
    gap = t_in - t_out
    warnings = []
    moving = v > MOVING_M_S
    first_move = t[moving][0] if moving.any() else t[-1]
    still = (v < STILL_M_S) & (t < first_move)
    if still.sum() < 10 or moving.sum() < 10:
        return {"warnings": ["not enough logged samples with the car still at the start and then moving: no "
                             "energy balance"]}
    offset = float(gap[still].mean())
    run_gap = float(gap[moving].mean())
    if run_gap < offset - 0.05:
        warnings.append(f"the inlet column reads {offset - run_gap:.2f} K cooler, relative to the outlet, while the "
                        "car runs than while it is still: a radiator's inlet warms relative to its outlet as it "
                        "sheds heat, so the two labels may be swapped. Check which sensor is which before scoring; "
                        "no balance is drawn from sensors that may be swapped.")
        return {"offset_k": offset, "running_gap_k": run_gap, "warnings": warnings}
    collapsed = moving & (gap < offset - 0.1)
    if collapsed.mean() > 0.01 * moving.mean():
        ts = t[collapsed]
        warnings.append(f"the inlet-outlet gap falls below its still reading while the car moves for "
                        f"{collapsed.sum()} samples, between {ts[0]:g} and {ts[-1]:g} s: a pump stopping or a sensor "
                        "transient. The balance includes them.")
    shed = (gap - offset) * m_cool * cl.cp_j_kgk
    dur = float(t[-1] - t[0])
    stored = loop.thermal_mass_j_k * float(t_in[-1] - t_in[0]) / dur if dur > 0 else 0.0
    idx = np.linspace(0, len(t) - 1, min(len(t), 2000)).astype(int)
    amb = float(config["ambient_c"])
    model_q = _model_radiator_w(config["loop"], t[idx], v[idx], t_in[idx], amb)
    return {"offset_k": offset, "running_gap_k": run_gap, "shed_w": float(shed.mean()), "stored_w": stored,
            "heat_in_w": float(shed.mean()) + stored, "model_heat_w": pred["mean_heat_w"],
            "model_radiator_w": model_q, "warnings": warnings,
            "_points": (t[idx], v[idx], t_in[idx], amb)}


def _model_radiator_w(loop_cfg: dict, t, v, t_in, amb: float) -> float:
    """Mean heat (W) the model's radiator sheds at logged coolant temperatures (degC) and speeds (m/s)."""
    from . import cooling_transient as ct
    loop = ct.TransientLoop(**loop_cfg)
    return float(np.mean([ct.simulate(loop, [t[i]], [0.0], [v[i]], amb, float(t_in[i]))["q_rad_w"][0]
                          for i in range(len(t))]))


def calibrate(config: dict, trace_text: str, log_text: str) -> dict:
    """Heat scale and radiator UA scale (dimensionless) from a logged run's two radiator sensors, with the run
    settings both applied. Raises ValueError when the log gives no clean energy balance."""
    import copy
    res = validate_coolant(config, trace_text, log_text)
    bal = res.get("balance")
    if not bal or "shed_w" not in bal:
        why = "; ".join(bal["warnings"]) if bal else "the log has no radiator-outlet column (log_columns.outlet_c)"
        raise ValueError(f"no clean energy balance to calibrate from: {why}")
    if bal["shed_w"] <= 0.0 or bal["heat_in_w"] <= 0.0:
        raise ValueError("the sensors show no heat shed: nothing to calibrate from")
    heat_scale = bal["heat_in_w"] / bal["model_heat_w"] * float(config.get("heat_scale", 1.0))
    t, v, t_in, amb = bal["_points"]
    base = float(config["loop"].get("ua_scale", 1.0))

    def _shed_at(scale: float) -> float:
        loop_cfg = {**copy.deepcopy(config["loop"]), "ua_scale": scale}
        return _model_radiator_w(loop_cfg, t, v, t_in, amb)

    lo, hi = base / 10.0, base * 10.0
    if not _shed_at(lo) <= bal["shed_w"] <= _shed_at(hi):
        raise ValueError("the radiator would need more than a tenfold change to match the sensors: check the inputs")
    for _ in range(40):
        mid = (lo * hi) ** 0.5
        lo, hi = (mid, hi) if _shed_at(mid) < bal["shed_w"] else (lo, mid)
    ua_scale = (lo * hi) ** 0.5
    out = copy.deepcopy(config)
    out["heat_scale"] = round(heat_scale, 4)
    out["loop"]["ua_scale"] = round(ua_scale, 4)
    out["calibration"] = {"from_window_s": res["window_s"], "heat_into_coolant_w": round(bal["heat_in_w"], 1),
                          "radiator_shed_w": round(bal["shed_w"], 1), "sensor_offset_k": round(bal["offset_k"], 3),
                          "note": "calibrated on this window; test it on another run, registered first"}
    return out


def validate_coolant(config: dict, trace_text: str, log_text: str) -> dict:
    """Score KinematiK's coolant temperature against a logged one over a run: peak and RMS difference in Kelvin,
    each graded hit, partial or miss against the registered limits, and how far a shift of the clock sync
    (s) moves them."""
    pred = predict_coolant(config, trace_text)
    rows = _rows(log_text)
    lc = config["log_columns"]
    try:
        t_log = np.array([_seconds(r[lc["time"]]) for r in rows])
    except (KeyError, ValueError):
        raise ValueError(f"the log's '{lc['time']}' column is missing or not a time") from None
    meas = _col(rows, lc["coolant_c"])
    sync_log, sync_trace = (float(x) for x in config["log_sync"])
    lim = {**COOLANT_LIMITS, **config.get("limits", {})}
    tp, cp = pred["time_s"], pred["coolant_c"]

    def _score(shift: float) -> dict:
        ts = sync_trace + (t_log - sync_log) + shift
        m = (ts >= tp[0]) & (ts <= tp[-1])
        if m.sum() == 0:
            raise ValueError("no logged sample falls inside the window: check log_sync")
        mm = meas[m]
        pr = np.interp(ts[m], tp, cp)
        return {"samples": int(m.sum()), "logged_peak_c": float(mm.max()), "logged_start_c": float(mm[0]),
                "peak_err_k": float(cp.max() - mm.max()), "rms_k": float(np.sqrt(np.mean((pr - mm) ** 2))),
                "t": ts[m], "logged": mm}

    s0 = _score(0.0)
    balance = None
    if lc.get("outlet_c"):
        out_c = _col(rows, lc["outlet_c"])
        ts0 = sync_trace + (t_log - sync_log)
        mb = (ts0 >= tp[0]) & (ts0 <= tp[-1])
        balance = radiator_balance(config, pred, ts0[mb], meas[mb], out_c[mb])
    d = float(config.get("sync_check_s", 30.0))
    shifted = [_score(-d), _score(d)]
    return {"kind": "coolant", "window_s": [float(tp[0]), float(tp[-1])], "samples": s0["samples"],
            "predicted_peak_c": float(cp.max()), "predicted_start_c": float(cp[0]),
            "logged_peak_c": s0["logged_peak_c"], "logged_start_c": s0["logged_start_c"],
            "peak_err_k": s0["peak_err_k"], "rms_k": s0["rms_k"],
            "peak_verdict": _grade(s0["peak_err_k"], lim["peak_hit_k"], lim["peak_partial_k"]),
            "rms_verdict": _grade(s0["rms_k"], lim["rms_hit_k"], lim["rms_partial_k"]),
            "sync_check_s": d,
            "peak_err_range_k": [min(x["peak_err_k"] for x in [s0, *shifted]), max(x["peak_err_k"] for x in [s0, *shifted])],
            "rms_range_k": [min(x["rms_k"] for x in [s0, *shifted]), max(x["rms_k"] for x in [s0, *shifted])],
            "mean_heat_w": pred["mean_heat_w"], "heat_share": pred["heat_share"], "limits": lim,
            "passed": (_grade(s0["peak_err_k"], lim["peak_hit_k"], lim["peak_partial_k"]) == "hit"
                       and _grade(s0["rms_k"], lim["rms_hit_k"], lim["rms_partial_k"]) == "hit"),
            "balance": balance,
            "in_sample": bool(config.get("calibration")) and _overlaps(config["calibration"].get("from_window_s"),
                                                                        [float(tp[0]), float(tp[-1])]),
            "_series": {"pred_t": tp, "pred_c": cp, "log_t": s0["t"], "log_c": s0["logged"]}}


def _overlaps(a, b) -> bool:
    return bool(a) and float(a[0]) <= float(b[1]) and float(b[0]) <= float(a[1])


def coolant_figure(result: dict) -> dict:
    """A plotly figure spec of the logged and predicted coolant temperature (degC) against time from the window
    start (s)."""
    s = result["_series"]
    t0 = result["window_s"][0]
    step = max(1, len(s["log_t"]) // 4000)
    pstep = max(1, len(s["pred_t"]) // 4000)
    return {"data": [
        {"type": "scatter", "mode": "lines", "name": "Logged", "line": {"color": "#d9822b", "width": 2},
         "x": (s["log_t"][::step] - t0).tolist(), "y": s["log_c"][::step].tolist()},
        {"type": "scatter", "mode": "lines", "name": "KinematiK, registered before the log", "line": {"color": "#2b6cb0", "width": 2},
         "x": (s["pred_t"][::pstep] - t0).tolist(), "y": s["pred_c"][::pstep].tolist()}],
        "layout": {"title": {"text": "Coolant temperature: " + summary(result)},
                   "xaxis": {"title": {"text": "Time from window start (s)"}},
                   "yaxis": {"title": {"text": "Coolant temperature (°C)"}}}}


def summary(result: dict) -> str:
    """One line: the peak difference and RMS (Kelvin) with their grades."""
    line = (f"Peak {result['peak_err_k']:+.1f} K ({result['peak_verdict']}), "
            f"RMS {result['rms_k']:.1f} K ({result['rms_verdict']})")
    return line + (" (in-sample: calibrated on this run, not a test)" if result.get("in_sample") else "")


def render(result: dict) -> str:
    """The scored run as a Markdown report (temperatures in degC, differences in Kelvin)."""
    verdict = "PASS: within the registered limits" if result["passed"] else "MISS: outside the registered limits"
    L = ["# KinematiK measured validation: coolant", "", f"**{verdict}**", ""]
    if result.get("in_sample"):
        L = ["# KinematiK measured validation: coolant", "",
             "**IN-SAMPLE CHECK, NOT A TEST: these settings were calibrated on this run.** A calibration is tested by "
             "a prediction for another run, registered before that run's temperatures are seen.", ""]
    lim = result["limits"]
    L += ["| Metric | KinematiK | Logged | Difference | Result |", "|---|---|---|---|---|",
          f"| Peak | {result['predicted_peak_c']:.1f} °C | {result['logged_peak_c']:.1f} °C | "
          f"{result['peak_err_k']:+.1f} K | {result['peak_verdict']} |",
          f"| RMS over the run | | | {result['rms_k']:.1f} K | {result['rms_verdict']} |", "",
          f"Window {result['window_s'][0]:g}–{result['window_s'][1]:g} s on the trace's clock, "
          f"{result['samples']} logged samples. Start: {result['predicted_start_c']:.2f} °C in the model, "
          f"{result['logged_start_c']:.2f} °C logged. Mean heat into the coolant {result['mean_heat_w']:.0f} W "
          f"({result['heat_share']:.2%} of the power column).",
          f"Shifting the clock sync by ±{result['sync_check_s']:g} s: peak difference "
          f"{result['peak_err_range_k'][0]:+.2f} to {result['peak_err_range_k'][1]:+.2f} K, RMS "
          f"{result['rms_range_k'][0]:.2f} to {result['rms_range_k'][1]:.2f} K.", "",
          f"Limits (fixed before the data): peak within {lim['peak_hit_k']:g} K a hit, {lim['peak_partial_k']:g} K "
          f"a partial; RMS within {lim['rms_hit_k']:g} K a hit, {lim['rms_partial_k']:g} K a partial.", ""]
    bal = result.get("balance")
    if bal:
        L += ["## Radiator energy balance from the two sensors (not part of the score)", ""]
        L += [f"- **Check:** {w}" for w in bal["warnings"]] + ([""] if bal["warnings"] else [])
        if "shed_w" in bal:
            L += [f"Sensor offset (car still at the start): {bal['offset_k']:.2f} K; mean gap while running "
                  f"{bal['running_gap_k']:.2f} K.", "",
                  "| | From the sensors | KinematiK |", "|---|---|---|",
                  f"| Heat shed by the radiator | {bal['shed_w']:.0f} W | {bal['model_radiator_w']:.0f} W at the logged "
                  "temperatures |",
                  f"| Heat into the coolant | {bal['heat_in_w']:.0f} W (shed + {bal['stored_w']:.0f} W stored) | "
                  f"{bal['model_heat_w']:.0f} W |", "",
                  "These rest on the two sensors agreeing once the offset is removed; treat them as a pointer to "
                  "the error, not a result.", ""]
    return "\n".join(L)


def main(argv=None) -> int:
    """Command line. Returns a unitless exit status: 0 both metrics hits, 1 otherwise, 2 bad input."""
    ap = argparse.ArgumentParser(prog="python -m suspension.coolant_validation",
                                 description="Score KinematiK's coolant temperature against a logged run.")
    ap.add_argument("--config", required=True)
    ap.add_argument("--trace", required=True)
    ap.add_argument("--log", required=True)
    ap.add_argument("--report")
    ap.add_argument("--plot", help="write the comparison chart: .png, or .html for an interactive one")
    ap.add_argument("--calibrate", help="write the run settings calibrated from this run's two sensors to this file")
    a = ap.parse_args(argv)
    try:
        res = validate_coolant(json.loads(Path(a.config).read_text(encoding="utf-8")),
                               Path(a.trace).read_text(encoding="utf-8-sig"),
                               Path(a.log).read_text(encoding="utf-8-sig"))
        if a.plot:
            spec = coolant_figure(res)
            if a.plot.lower().endswith(".html"):
                import plotly.graph_objects as go
                go.Figure(spec).write_html(a.plot)
            else:
                from .report_figures import figure_png
                png = figure_png(spec)
                if png is None:
                    raise ValueError("no renderer for a PNG here: use --plot NAME.html")
                Path(a.plot).write_bytes(png)
        if a.calibrate:
            cal = calibrate(json.loads(Path(a.config).read_text(encoding="utf-8")),
                            Path(a.trace).read_text(encoding="utf-8-sig"), Path(a.log).read_text(encoding="utf-8-sig"))
            Path(a.calibrate).write_text(json.dumps(cal, indent=1), encoding="utf-8")
    except (OSError, ValueError, KeyError, TypeError, json.JSONDecodeError) as e:
        print(f"coolant_validation: {e}", file=sys.stderr)
        return 2
    md = render(res)
    if a.report:
        Path(a.report).write_text(md, encoding="utf-8")
    else:
        print(md)
    return 0 if res["passed"] else 1


if __name__ == "__main__":  # pragma: no cover
    sys.exit(main())
