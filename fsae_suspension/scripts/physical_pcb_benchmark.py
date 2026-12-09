# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""Copper resistance on a real, bought board: KinematiK's pad-to-pad prediction against a 4-wire measurement.

Board: Olimex ESP32-C3-DevKit-Lipo (open hardware, CERN-OHL-S-2.0), design files from
https://github.com/OLIMEX/ESP32-C3-DevKit-Lipo. Protocol and limits: docs/MEASURED_VALIDATION_PROTOCOL.md, section C.

    python scripts/physical_pcb_benchmark.py predict --board <ESP32-C3-DevKit-Lipo_Rev_X.kicad_pcb> --rev X
    python scripts/physical_pcb_benchmark.py check            # today's code still gives the locked numbers
    python scripts/physical_pcb_benchmark.py score --measured benchmarks/electrical/physical/olimex_c3_measured.csv
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import statistics
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from suspension import pcb_doctor as pd, pcb_pour as pp  # noqa: E402
from suspension.electronics import ALPHA_CU  # noqa: E402

BENCH = ROOT / "benchmarks" / "electrical" / "physical"
PRED = BENCH / "olimex_c3_predictions.json"

# The eight signal nets that run from a UEXT1 pin (2.54 mm box header) to an EXT1/EXT2 pin (2.54 mm header): both
# ends take a clip for the current and a probe for the voltage. Set A is the odd UEXT pins, set B the even ones.
PAIRS = [  # (UEXT pin, EXT pad, set)
    ("UEXT1.3", "EXT2.4", "A"), ("UEXT1.5", "EXT1.6", "A"), ("UEXT1.7", "EXT1.5", "A"), ("UEXT1.9", "EXT1.9", "A"),
    ("UEXT1.4", "EXT2.5", "B"), ("UEXT1.6", "EXT2.9", "B"), ("UEXT1.8", "EXT1.7", "B"), ("UEXT1.10", "EXT2.6", "B"),
]
LIMITS = {
    "absolute_ratio_band": [0.60, 1.15],   # measured / predicted at nominal 1 oz (34.8 um), every net
    "held_out_pct": 5.0,                   # after one copper factor fitted on the other set, every net
    "repeat_spread_pct": 3.0,              # max-min of the three placements / mean; above this, measure again
}


def _net_of(board, pad):
    ref, num = pad.split(".")
    for fp in board.footprints:
        if fp.ref == ref:
            for p in fp.pads:
                if str(p.number) == num:
                    return p.net
    raise KeyError(pad)


def predict(board_path: Path, rev: str) -> dict:
    raw = board_path.read_bytes()
    board = pd.parse_board(raw, board_path.name)
    to20 = 1.0 / (1.0 + ALPHA_CU * (pp.POUR_TEMP_C - 20.0))   # the sheet solve runs at POUR_TEMP_C
    rows = []
    for a, b, s in PAIRS:
        nid = _net_of(board, a)
        assert _net_of(board, b) == nid, (a, b)
        r = pp.pour_resistance(board, nid, pair=(a, b))
        rows.append({"net": board.net_name(nid), "uext": a, "ext": b, "set": s,
                     "r20_mohm": round(r["r_ohm"] * to20 * 1000.0, 2),
                     "converged": bool(r["converged"]), "grid_change_pct": round(r["grid_change_pct"], 3)})
    return {"rev": rev, "board_file": board_path.name, "board_sha256": hashlib.sha256(raw).hexdigest(),
            "copper_um": board.copper_oz * pd.OZ_TO_UM, "temperature_c": 20.0, "pairs": rows}


def _r20_measured(row: dict) -> float:
    """One placement: forward and reverse polarity, offsets cancel. Current from the drop across the series resistor
    and its measured value (leads shorted reading already subtracted). Returns milliohm at 20 C."""
    i_f = abs(float(row["v_ref_fwd_mv"])) / float(row["r_ref_ohm"])
    i_r = abs(float(row["v_ref_rev_mv"])) / float(row["r_ref_ohm"])
    r_t = (float(row["v_net_fwd_mv"]) - float(row["v_net_rev_mv"])) / (i_f + i_r)   # mV / mA = ohm
    return abs(r_t) * 1000.0 / (1.0 + ALPHA_CU * (float(row["room_c"]) - 20.0))


def score(measured: Path, locked: dict) -> int:
    with measured.open(newline="") as fh:
        rows = list(csv.DictReader(fh))
    revs = {r["rev"].strip().upper() for r in rows}
    if len(revs) != 1:
        sys.exit(f"one board per file; found revisions {sorted(revs)}")
    rev = revs.pop()
    pred = {p["uext"]: p for p in locked[rev]["pairs"]}
    per = {}
    for r in rows:
        per.setdefault(r["uext"].strip(), []).append(_r20_measured(r))
    out, fails = [], 0
    for u, p in pred.items():
        vals = per.get(u, [])
        if not vals:
            out.append(f"| {p['net']} | {u}–{p['ext']} | {p['r20_mohm']:.1f} | not measured | | |")
            fails += 1
            continue
        mean = statistics.fmean(vals)
        spread = 100.0 * (max(vals) - min(vals)) / mean
        p["meas"], p["ratio"], p["spread"] = mean, mean / p["r20_mohm"], spread
    done = [p for p in pred.values() if "meas" in p]
    lines = [f"# Olimex ESP32-C3-DevKit-Lipo Rev {rev}: measured against locked predictions", "",
             "| Net | Pads | Predicted (mΩ, 20 °C) | Measured | Ratio | Spread of 3 | Absolute band |",
             "|---|---|---|---|---|---|---|"]
    lo, hi = LIMITS["absolute_ratio_band"]
    for p in done:
        ok = lo <= p["ratio"] <= hi
        fails += not ok
        rep = "" if p["spread"] <= LIMITS["repeat_spread_pct"] else " (repeat)"
        lines.append(f"| {p['net']} | {p['uext']}–{p['ext']} | {p['r20_mohm']:.1f} | {p['meas']:.1f} | "
                     f"{p['ratio']:.3f} | {p['spread']:.1f} %{rep} | {'pass' if ok else 'MISS'} |")
    lines += ["", "Held out: one copper factor (median ratio) fitted on one set, every net of the other set within "
              f"±{LIMITS['held_out_pct']:.0f} %.", "", "| Fitted on | k | Net | Error |", "|---|---|---|---|"]
    for fit, test in (("A", "B"), ("B", "A")):
        fit_r = [p["ratio"] for p in done if p["set"] == fit]
        if not fit_r:
            continue
        k = statistics.median(fit_r)
        for p in (q for q in done if q["set"] == test):
            err = 100.0 * (p["meas"] / (k * p["r20_mohm"]) - 1.0)
            ok = abs(err) <= LIMITS["held_out_pct"]
            fails += not ok
            lines.append(f"| {fit} | {k:.3f} | {p['net']} | {err:+.1f} %{'' if ok else ' MISS'} |")
    lines += ["", f"**{'PASS' if fails == 0 else f'{fails} MISS(ES)'}**"]
    print("\n".join(lines))
    return 1 if fails else 0


def main() -> int:
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    p1 = sub.add_parser("predict")
    p1.add_argument("--board", type=Path, required=True)
    p1.add_argument("--rev", required=True)
    sub.add_parser("check").add_argument("--boards", type=Path, nargs="*", default=[])
    p3 = sub.add_parser("score")
    p3.add_argument("--measured", type=Path, required=True)
    a = ap.parse_args()
    locked = json.loads(PRED.read_text()) if PRED.exists() else {}
    if a.cmd == "predict":
        res = predict(a.board, a.rev.upper())
        locked[res["rev"]] = res
        locked["limits"] = LIMITS
        PRED.parent.mkdir(parents=True, exist_ok=True)
        PRED.write_text(json.dumps(locked, indent=1, ensure_ascii=False) + "\n")
        print(json.dumps(res, indent=1, ensure_ascii=False))
        return 0
    if a.cmd == "check":
        bad = 0
        for bp in a.boards:
            raw = bp.read_bytes()
            rev = next((k for k, v in locked.items() if isinstance(v, dict) and v.get("board_sha256") ==
                        hashlib.sha256(raw).hexdigest()), None)
            if rev is None:
                print(f"{bp.name}: not the locked file"); bad += 1; continue
            now = predict(bp, rev)
            for x, y in zip(locked[rev]["pairs"], now["pairs"]):
                if abs(x["r20_mohm"] - y["r20_mohm"]) > 0.01:
                    print(f"Rev {rev} {x['net']}: locked {x['r20_mohm']} now {y['r20_mohm']}"); bad += 1
        print("check:", "ok" if not bad else f"{bad} differ")
        return 1 if bad else 0
    return score(a.measured, locked)


if __name__ == "__main__":
    sys.exit(main())
