"""Registered prediction: a race car's hottest battery cell in the second half of an endurance, from the first half.

Data: the public log of a Formula Student Korea 2023 endurance, https://github.com/luftaquila/fsk-endurance (data.msgpack). It
is not copied here. suspension.cell_temp_log gets the pack current of the whole run and the hottest cell's temperature up to the
stop for the driver change, and predicts that temperature after the stop. Limits and what was seen beforehand:
benchmarks/afa_battery_temperature/REGISTRATION.md.

    python scripts/afa_battery_predict.py data.msgpack            # print the prediction; reads no temperature after the stop
    python scripts/afa_battery_predict.py data.msgpack --write    # write predictions.json
    python scripts/afa_battery_predict.py data.msgpack --score    # read them and score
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

BENCH = ROOT / "benchmarks" / "afa_battery_temperature"
SHA256 = "49118facc0e157dcb2207359f9f927865254db0afd2e9a513426315ac14a3095"
STOP_S = 100.0                                   # the driver change is the only gap in the log longer than this, s
HIT_C, HIT_SHARE, ROUNDING_C = 2.0, 0.90, 0.5    # °C, share of the readings (dimensionless), and half of the log's 1 °C steps


def read(path: str, *, after_stop: bool = False) -> dict:
    """Current (A) against time (s) for the whole run, and the hottest cell (°C) up to the stop, or after it too when asked."""
    import msgpack
    raw = Path(path).read_bytes()
    if hashlib.sha256(raw).hexdigest() != SHA256:
        raise ValueError("this is not the registered version of the log")
    core, temp = [], []
    for r in msgpack.unpackb(raw, raw=False):
        if r.get("parsed") and r.get("key") in ("CAN_BMS_CORE", "CAN_BMS_TEMP"):
            t = datetime.fromisoformat(r["datetime"]).timestamp()
            if r["key"] == "CAN_BMS_CORE":
                core.append((t, r["parsed"]["current"]))
            else:
                temp.append((t, r["parsed"]["temperature"]["max"]["value"]))
    t, i = np.array(core, float).T
    stop = int(np.flatnonzero(np.diff(t) > STOP_S)[0])
    tt, c = np.array(temp, float).T
    keep = np.ones(tt.size, bool) if after_stop else tt <= t[stop]
    return dict(time_s=t - t[0], current_a=i, temp_time_s=tt[keep] - t[0], temp_c=c[keep], stop_s=float(t[stop] - t[0]),
                go_s=float(t[stop + 1] - t[0]))


def predicted(d: dict) -> dict:
    """The temperatures and range (°C) each second, fitted on the part before the stop only."""
    a, b = d["time_s"] <= d["stop_s"], d["temp_time_s"] <= d["stop_s"]
    f = ctl.fit(d["time_s"][a], d["current_a"][a], d["temp_time_s"][b], d["temp_c"][b])
    return ctl.predict(f, d["time_s"], d["current_a"])


def summary(d: dict) -> dict:
    """What is registered: the highest temperature after the stop with its range, and the temperature every 3 minutes, °C."""
    p, go = predicted(d), int(np.ceil(d["go_s"]))
    b = d["temp_time_s"] <= d["stop_s"]
    line = np.polyfit(d["temp_time_s"][b], d["temp_c"][b], 1)
    out = {k: round(float(p[k][go:].max()), 2) for k in ("temp_c", "low_c", "high_c")}
    rows = [dict(minute=round(s / 60, 1), **{k: round(float(p[k][s]), 2) for k in ("temp_c", "low_c", "high_c")})
            for s in (*range(go, p["temp_c"].size - 1, 180), p["temp_c"].size - 1)]
    return dict(highest=out, straight_line_highest_not_scored_c=round(float(np.polyval(line, d["time_s"][-1])), 2), every_3_min=rows)


def verdict(highest_c: float, share_inside: float, reg: dict) -> str:
    """The registered rule. highest_c: highest measured, °C. share_inside: readings inside the range, dimensionless."""
    h = reg["highest"]
    if abs(highest_c - h["temp_c"]) <= HIT_C and share_inside >= HIT_SHARE:
        return "hit"
    return "partial" if h["low_c"] - ROUNDING_C <= highest_c <= h["high_c"] + ROUNDING_C else "miss"


def score(path: str) -> dict:
    """Read the temperatures (°C) after the stop and score them."""
    d = read(path, after_stop=True)
    p, k = predicted(d), d["temp_time_s"] >= d["go_s"]
    at, y = np.minimum(d["temp_time_s"][k].astype(int), p["temp_c"].size - 1), d["temp_c"][k]
    share = float(np.mean((y >= p["low_c"][at] - ROUNDING_C) & (y <= p["high_c"][at] + ROUNDING_C)))
    reg, e = json.loads((BENCH / "predictions.json").read_text(encoding="utf-8")), p["temp_c"][at] - y
    return dict(verdict=verdict(float(y.max()), share, reg), measured_highest_c=float(y.max()), measured_first_c=float(y[0]),
                measured_last_c=float(y[-1]), predicted_highest_c=reg["highest"]["temp_c"], share_inside=round(share, 3),
                worst_error_c=round(float(e[np.argmax(np.abs(e))]), 2), readings=int(y.size),
                straight_line_highest_not_scored_c=reg["straight_line_highest_not_scored_c"])


if __name__ == "__main__":
    result = score(sys.argv[1]) if "--score" in sys.argv else summary(read(sys.argv[1]))
    text = json.dumps(result, indent=1) + "\n"
    if "--write" in sys.argv:
        (BENCH / ("results.json" if "--score" in sys.argv else "predictions.json")).write_text(text, encoding="utf-8")
    print(text)
