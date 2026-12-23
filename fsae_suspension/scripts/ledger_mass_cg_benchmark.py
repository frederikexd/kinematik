# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""The integration ledger's mass and CG roll-up (IntegrationLedger.mass_rollup) against a published Formula SAE car and
an OpenSeesPy model used as corner scales. Limits: benchmarks/ledger_mass_cg/limits.json, registered before the run.
Needs openseespy.

    python scripts/ledger_mass_cg_benchmark.py      # exit 1 on any failure
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from suspension.interfaces import SUBSYSTEMS, IntegrationLedger, SubsystemInterface  # noqa: E402

BENCH = ROOT / "benchmarks" / "ledger_mass_cg"
REG = json.loads((BENCH / "limits.json").read_text())
G = 9.81                                     # m/s^2
BASE_MM, TRACK_MM = 1550.0, 1200.0           # the scales' footprint, mm


def kinematik(parts: list) -> list:
    """[mass kg, x, y, z mm] from the ledger for up to eight parts given the same way."""
    led = IntegrationLedger()
    for name, (m, x, y, z) in zip(SUBSYSTEMS, parts):
        led.set(SubsystemInterface(name, mass_kg=m, cg_x_mm=x, cg_y_mm=y, cg_z_mm=z))
    r = led.mass_rollup()
    return [r["total_kg"], *r["cg_mm"]]


def _scales(parts: list, tilt_deg: float) -> list:
    """The four support forces, N (front left, front right, rear left, rear right), normal to the tilted platform."""
    import openseespy.opensees as ops
    ops.wipe()
    ops.model("basic", "-ndm", 3, "-ndf", 6)
    feet = [(0.0, -TRACK_MM / 2), (0.0, TRACK_MM / 2), (BASE_MM, -TRACK_MM / 2), (BASE_MM, TRACK_MM / 2)]
    ops.node(100, BASE_MM / 2, 0.0, 0.0)
    ops.geomTransf("Linear", 1, 0.123, 0.456, 0.789)       # not parallel to any member
    for i, (x, y) in enumerate(feet, 1):
        ops.node(i, x, y, 0.0)
        ops.element("elasticBeamColumn", i, 100, i, 1e6, 1e9, 1e9, 1e6, 1e6, 1e6, 1)
        ops.fix(i, int(i == 1), int(i in (1, 3)), 1, 0, 0, 0)
    ops.timeSeries("Constant", 1)
    ops.pattern("Plain", 1, 1)
    c, s = math.cos(math.radians(tilt_deg)), math.sin(math.radians(tilt_deg))
    for j, (m, x, y, z) in enumerate(parts, 200):
        ops.node(j, x, y, z)
        ops.element("elasticBeamColumn", j, 100, j, 1e6, 1e9, 1e9, 1e6, 1e6, 1e6, 1)
        ops.load(j, m * G * s, 0.0, -m * G * c, 0.0, 0.0, 0.0)      # nose up: gravity leans rearward
    ops.constraints("Plain"); ops.numberer("RCM"); ops.system("FullGeneral")
    ops.test("NormDispIncr", 1e-12, 10); ops.algorithm("Linear"); ops.integrator("LoadControl", 1.0)
    ops.analysis("Static")
    if ops.analyze(1) != 0:
        raise RuntimeError("OpenSees did not solve the scales")
    ops.reactions()
    out = [ops.nodeReaction(i, 3) for i in range(1, 5)]
    ops.wipe()
    return out


def opensees(parts: list) -> list:
    """[mass kg, x, y, z mm] as a team would measure it: level on four scales, then tilted 30 degrees."""
    fl, fr, rl, rr = _scales(parts, 0.0)
    w = fl + fr + rl + rr
    x = BASE_MM * (rl + rr) / w
    y = TRACK_MM / 2 * (fr + rr - fl - rl) / w
    tilt = 30.0
    _fl, _fr, rl_t, rr_t = _scales(parts, tilt)
    c, s = math.cos(math.radians(tilt)), math.sin(math.radians(tilt))
    z = (BASE_MM * (rl_t + rr_t) / w - x * c) / s          # moments about the front supports
    return [w / G, x, y, z]


def _random_cars() -> list:
    rng = np.random.default_rng(20261222)
    low, high = [2, -400, -400, 50], [60, 2200, 400, 900]
    return [rng.uniform(low, high, (8, 4)).tolist() for _ in range(25)]


def run() -> dict:
    out = {"published": {}, "opensees": {}}
    lim = REG["published"]["limits"]
    data = json.loads((BENCH / "tamu_2002.json").read_text())
    for name, cfg in data["configurations"].items():
        m, x, _y, z = kinematik([[p[0], p[1], 0.0, p[2]] for p in cfg["parts"].values()])
        want = cfg["printed_total"]
        out["published"][name] = {"kinematik": [m, x, z], "printed": want, "passes": bool(
            abs(m - want[0]) <= lim["mass_kg"] and max(abs(x - want[1]), abs(z - want[2])) <= lim["cg_mm"])}
    lim = REG["opensees"]["limits"]
    diffs = [np.abs(np.subtract(kinematik(c), opensees(c))) for c in _random_cars()]
    worst = np.max(diffs, axis=0)
    out["opensees"] = {"cars": len(diffs), "worst_mass_kg": float(worst[0]), "worst_cg_mm": [float(v) for v in worst[1:]],
                       "passes": bool(worst[0] <= lim["mass_kg"] and max(worst[1:]) <= lim["cg_mm"])}
    out["passed"] = bool(out["opensees"]["passes"] and all(c["passes"] for c in out["published"].values()))
    return out


if __name__ == "__main__":
    res = run()
    (BENCH / "results.json").write_text(json.dumps(res, indent=1) + "\n")
    for name, r in res["published"].items():
        print(f"{name:20s} KinematiK {np.round(r['kinematik'], 2)}  printed {r['printed']}  {'PASS' if r['passes'] else 'MISS'}")
    o = res["opensees"]
    print(f"OpenSees scales, {o['cars']} cars: worst mass {o['worst_mass_kg']:.1e} kg, worst CG {max(o['worst_cg_mm']):.1e} mm  "
          f"{'PASS' if o['passes'] else 'MISS'}")
    print("PASSED" if res["passed"] else "MISSED")
    sys.exit(0 if res["passed"] else 1)
