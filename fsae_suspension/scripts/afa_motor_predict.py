"""Registered prediction: a race car's motor temperature after the driver change, from the part before it.

The same public log as scripts/afa_battery_predict.py (Formula Student Korea 2023, https://github.com/luftaquila/fsk-endurance,
not copied here). suspension.cell_temp_log, unchanged, gets the motor's current for the whole run and the motor's temperature up
to the stop, and predicts it after the stop. Limits and what was seen: benchmarks/afa_motor_temperature/REGISTRATION.md.

    python scripts/afa_motor_predict.py data.msgpack            # print the prediction; reads no motor temperature after the stop
    python scripts/afa_motor_predict.py data.msgpack --write    # write predictions.json
    python scripts/afa_motor_predict.py data.msgpack --score    # read them and score
"""
from __future__ import annotations

import hashlib
import json
import sys
from datetime import datetime
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from suspension import cell_temp_log as ctl  # noqa: E402

BENCH = ROOT / "benchmarks" / "afa_motor_temperature"
SHA256 = "49118facc0e157dcb2207359f9f927865254db0afd2e9a513426315ac14a3095"
STOP_S = 100.0                              # the driver change is the only gap in the log longer than this, s
SETTLE_S = 300.0                            # after the restart, not scored: about two of the fitted cooling times, s
HIT_C, HIT_SHARE = 4.0, 0.90                # °C, and share of the readings inside the range (dimensionless)


def read(path: str, *, after_stop: bool = False) -> dict:
    """Motor current (A) against time (s) for the whole run, and the motor temperature (°C) up to the stop, or all when asked."""
    import msgpack
    raw = Path(path).read_bytes()
    if hashlib.sha256(raw).hexdigest() != SHA256:
        raise ValueError("this is not the registered version of the log")
    amps, temp = [], []
    for r in msgpack.unpackb(raw, raw=False):
        if r.get("parsed") and r.get("key") in ("CAN_INV_FLUX", "CAN_INV_TEMP_3"):
            t, v = datetime.fromisoformat(r["datetime"]).timestamp(), r["parsed"]
            if r["key"] == "CAN_INV_FLUX":
                amps.append((t, float(np.hypot(v["Id_feedback"], v["Iq_feedback"]))))
            else:
                temp.append((t, v["motor"]))
    t, i = np.array(amps, float).T
    stop = int(np.flatnonzero(np.diff(t) > STOP_S)[0])
    tt, c = np.array(temp, float).T
    keep = tt >= t[0] if after_stop else (tt >= t[0]) & (tt <= t[stop])
    return dict(time_s=t - t[0], current_a=i, temp_time_s=tt[keep] - t[0], temp_c=c[keep], stop_s=float(t[stop] - t[0]),
                go_s=float(t[stop + 1] - t[0]))


def predicted(d: dict) -> dict:
    """The temperatures and range (°C) each second, fitted on the part before the stop only."""
    a, b = d["time_s"] <= d["stop_s"], d["temp_time_s"] <= d["stop_s"]
    return ctl.predict(ctl.fit(d["time_s"][a], d["current_a"][a], d["temp_time_s"][b], d["temp_c"][b]), d["time_s"], d["current_a"])


def summary(d: dict) -> dict:
    """What is registered: the highest temperature after the stop with its range, and the temperature every 3 minutes, °C."""
    p, go = predicted(d), int(np.ceil(d["go_s"]))
    b = d["temp_time_s"] <= d["stop_s"]
    line = np.polyfit(d["temp_time_s"][b], d["temp_c"][b], 1)
    keys = ("temp_c", "low_c", "high_c")
    return dict(highest={k: round(float(p[k][go:].max()), 2) for k in keys},
                not_scored=dict(highest_before_the_stop_c=float(d["temp_c"][b].max()),
                                straight_line_highest_c=round(float(np.polyval(line, d["time_s"][-1])), 2)),
                every_3_min=[dict(minute=round(s / 60, 1), **{k: round(float(p[k][s]), 2) for k in keys})
                             for s in range(go, p["temp_c"].size - 1, 180)])


def verdict(highest_c: float, share_inside: float, reg: dict) -> str:
    """The registered rule. highest_c: highest measured, °C. share_inside: scored readings inside the range, dimensionless."""
    h = reg["highest"]
    if abs(highest_c - h["temp_c"]) <= HIT_C and share_inside >= HIT_SHARE:
        return "hit"
    return "partial" if h["low_c"] <= highest_c <= h["high_c"] else "miss"


def score(path: str) -> dict:
    """Read the temperatures (°C) after the stop and score them."""
    d = read(path, after_stop=True)
    p, after = predicted(d), d["temp_time_s"] >= d["go_s"]
    late = d["temp_time_s"] >= d["go_s"] + SETTLE_S

    def share(k):
        at = np.minimum(d["temp_time_s"][k].astype(int), p["temp_c"].size - 1)
        return float(np.mean((d["temp_c"][k] >= p["low_c"][at]) & (d["temp_c"][k] <= p["high_c"][at])))
    reg, y = json.loads((BENCH / "predictions.json").read_text(encoding="utf-8")), d["temp_c"][after]
    at = np.minimum(d["temp_time_s"].astype(int), p["temp_c"].size - 1)
    e = (p["temp_c"][at] - d["temp_c"])[late]
    return dict(verdict=verdict(float(y.max()), share(late), reg), measured_highest_c=float(y.max()),
                predicted_highest_c=reg["highest"]["temp_c"], share_inside=round(share(late), 3),
                share_inside_with_the_first_5_min_not_scored=round(share(after), 3), worst_error_c=round(float(e[np.argmax(np.abs(e))]), 2),
                average_error_c=round(float(e.mean()), 2), readings=int(late.sum()), **reg["not_scored"])


if __name__ == "__main__":
    result = score(sys.argv[1]) if "--score" in sys.argv else summary(read(sys.argv[1]))
    text = json.dumps(result, indent=1) + "\n"
    if "--write" in sys.argv:
        (BENCH / ("results.json" if "--score" in sys.argv else "predictions.json")).write_text(text, encoding="utf-8")
    print(text)
