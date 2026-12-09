# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""A stationary brake disc cooling in still air: KinematiK's standstill convection against measurements of four
discs (Topouris et al., Strojniski vestnik - J. Mech. Eng. 66(1) 2020, CC BY 4.0, Table 4). Registration and limits:
benchmarks/rotor_standstill/registration.json, written before the full paper was read.

    python scripts/rotor_standstill_benchmark.py      # writes results.json; exit 1 when any registered run misses

R1 is KinematiK as it was when registered: its result is kept in results_first_run.json. Since the standstill fix the model
uses R3 at standstill, so R4 re-scores today's h_rotating_disc and must equal R3.
"""
from __future__ import annotations

import json
import statistics
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from suspension.brake_thermal import h_rotating_disc, h_still_air_disc  # noqa: E402

BENCH = ROOT / "benchmarks" / "rotor_standstill"
REG = json.loads((BENCH / "registration.json").read_text())
LIMIT = REG["limit_pct"] / 100.0

# Table 2 (outer diameter, mm) and Table 4 (measured h_conv over the wetted area, W/m²K) of the paper.
BANDS_C = [(120, 110), (110, 100), (100, 90), (90, 80)]
DISCS = {
    "ventilated, radial vanes (VW Passat front)": (321.0, [5.3, 5.0, 4.8, 4.5]),
    "solid (VW Passat rear)": (286.0, [3.6, 3.4, 3.2, 3.0]),
    "ventilated, curved vanes (Lotus Elise S2)": (288.0, [4.2, 3.8, 3.7, 3.5]),
    "ventilated, curved vanes, cross-drilled (Lotus Elise S2)": (288.0, [4.4, 4.1, 3.7, 3.5]),
}
SOLID = "solid (VW Passat rear)"
T_AMB_C = 20.0                       # the paper gives no ambient value; registered as 20 °C

# Dry air at 1 atm (Incropera, Table A.4): T (K), k (W/m·K), kinematic viscosity (m²/s), Prandtl.
_T = np.array([300.0, 350.0, 400.0])
_K = np.array([0.0263, 0.0300, 0.0338])
_NU = np.array([15.89e-6, 20.92e-6, 26.41e-6])
_PR = np.array([0.707, 0.700, 0.690])


def churchill_chu_h(od_mm: float, t_disc_c: float, t_amb_c: float = T_AMB_C) -> float:
    """Churchill-Chu (1975) natural convection from a vertical plate, length = the disc's outer diameter, air
    properties at the film temperature. W/m²K."""
    tf = 0.5 * (t_disc_c + t_amb_c) + 273.15
    k, nu, pr = (float(np.interp(tf, _T, a)) for a in (_K, _NU, _PR))
    L = od_mm / 1000.0
    ra = 9.81 / tf * (t_disc_c - t_amb_c) * L ** 3 / (nu * nu / pr)
    nu_l = (0.825 + 0.387 * ra ** (1 / 6) / (1 + (0.492 / pr) ** (9 / 16)) ** (8 / 27)) ** 2
    return nu_l * k / L


def _score(pred: list, meas: list) -> list:
    return [p / m - 1.0 for p, m in zip(pred, meas)]


# Galindo-Lopez (PhD thesis, Cranfield 2009), Appendix B: the detachable-vane disc (OD 434 mm) cooling standing still in
# still air, the '-' rpm rows of Tables B.5-B.8, with and without the hub in the mass and area. Each row: (table,
# start temperature °C, end °C, ambient °C, measured hdt total, measured hdc convective, radiating / wetted area).
# The thesis separates radiation assuming emissivity 0.55 (KinematiK's default too). Opened after
# registration_galindo.json was written and the model frozen.
GALINDO_OD_MM = 434.0
GALINDO = [("B.5, with hub", 117.9, 60.0, 19.2, 5.8, 3.8, 0.3179 / 0.6181),
           ("B.6, without hub", 117.9, 60.0, 19.2, 5.7, 3.8, 0.2538 / 0.5324),
           ("B.7, with hub", 100.9, 60.0, 19.2, 5.7, 3.7, 0.3179 / 0.6181),
           ("B.8, without hub", 100.9, 60.0, 19.2, 5.8, 3.9, 0.2538 / 0.5324)]
SIGMA = 5.670374419e-8


def galindo() -> dict:
    """R5 (blind, registered): KinematiK's still-air convection against the measured hdc. R6 (hindcast, computed after
    the thesis was read): KinematiK's total, its convection plus radiation at emissivity 0.55 over the thesis's own
    radiating area, against the measured total hdt. R6 shows the 0.55 pairing holds; at 0.82-0.92 the total reads
    high (too much cooling)."""
    r5, r6 = [], []
    for tab, t1, t2, ta, hdt, hdc, a_ratio in GALINDO:
        tm = 0.5 * (t1 + t2)
        conv = h_still_air_disc(GALINDO_OD_MM, tm, ta)
        tk, tak = tm + 273.15, ta + 273.15
        rad = {e: e * SIGMA * (tk ** 4 - tak ** 4) / (tk - tak) * a_ratio for e in (0.55, 0.82, 0.92)}
        r5.append({"table": tab, "measured": hdc, "predicted": conv, "rel": conv / hdc - 1.0})
        r6.append({"table": tab, "measured_total": hdt,
                   "rel_total": {str(e): (conv + rad[e]) / hdt - 1.0 for e in rad}})
    return {"R5_galindo_blind": {"rows": r5, "passed": all(abs(x["rel"]) <= LIMIT for x in r5)},
            "R6_galindo_total_hindcast": {"rows": r6,
                                          "passed_at_0.55": all(abs(x["rel_total"]["0.55"]) <= LIMIT for x in r6)}}


def run() -> dict:
    mid = [0.5 * (a + b) for a, b in BANDS_C]
    out = {"limit_pct": REG["limit_pct"], "bands_c": BANDS_C, "runs": {}}
    out["runs"]["R1_as_is"] = json.loads((BENCH / "results_first_run.json").read_text())["runs"]["R1_as_is"]
    r2 = {}
    for name, (od, meas) in DISCS.items():
        pred = [churchill_chu_h(od, t) for t in mid]
        r2[name] = {"measured": meas, "predicted": pred, "rel": _score(pred, meas)}
    out["runs"]["R2_textbook"] = {"discs": r2, "passed": all(abs(e) <= LIMIT for d in r2.values() for e in d["rel"])}
    od, meas = DISCS[SOLID]
    factor = statistics.median(m / churchill_chu_h(od, t) for t, m in zip(mid, meas))
    r3 = {}
    for name, (od, meas) in DISCS.items():
        if name == SOLID:
            continue
        pred = [factor * churchill_chu_h(od, t) for t in mid]
        r3[name] = {"measured": meas, "predicted": pred, "rel": _score(pred, meas),
                    "passed": all(abs(e) <= LIMIT for e in _score(pred, meas))}
    out["runs"]["R3_calibrated"] = {"factor_from_solid": factor, "discs": r3,
                                    "passed": all(d["passed"] for d in r3.values())}
    r4 = {}
    for name, (od, meas) in DISCS.items():
        if name == SOLID:
            continue
        pred = [h_rotating_disc(od, 0.0, t_disc_c=t, t_amb_c=T_AMB_C) for t in mid]   # the model today, parked
        r4[name] = {"measured": meas, "predicted": pred, "rel": _score(pred, meas),
                    "passed": all(abs(e) <= LIMIT for e in _score(pred, meas))}
    out["runs"]["R4_model_now"] = {"discs": r4, "passed": all(d["passed"] for d in r4.values()),
                                   "note": "not a new test: the model adopted R3 in the standstill fix, so this must equal R3"}
    out["passed"] = all(r["passed"] for k, r in out["runs"].items() if k != "R4_model_now")
    out["independent"] = galindo()
    return out


def main() -> int:
    r = run()
    (BENCH / "results.json").write_text(json.dumps(r, indent=1) + "\n")
    for key, run_ in r["runs"].items():
        print(key, "PASS" if run_["passed"] else "MISS")
        for name, d in run_["discs"].items():
            rel = d.get("rel") or d["rel_on_car"]
            print(f"  {name}: " + ", ".join(f"{100 * e:+.0f} %" for e in rel))
    g = r["independent"]
    print("R5_galindo_blind", "PASS" if g["R5_galindo_blind"]["passed"] else "MISS",
          ", ".join(f"{100 * x['rel']:+.0f} %" for x in g["R5_galindo_blind"]["rows"]))
    print("R6_galindo_total_hindcast at 0.55:", ", ".join(f"{100 * x['rel_total']['0.55']:+.0f} %"
                                                       for x in g["R6_galindo_total_hindcast"]["rows"]))
    return 0 if r["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
