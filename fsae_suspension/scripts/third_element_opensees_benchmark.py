# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""The third element between the rockers (suspension/third_element.py) against an OpenSeesPy large-displacement model of
both corners: element length in heave and roll, heave motion ratio and wheel rate. Limits:
benchmarks/third_element_opensees/limits.json, registered before the run. Needs openseespy.

    python scripts/third_element_opensees_benchmark.py      # exit 1 on any failure
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from suspension.kinematics import Hardpoints, SuspensionKinematics  # noqa: E402
from suspension.third_element import ThirdElement  # noqa: E402

BENCH = ROOT / "benchmarks" / "third_element_opensees"
REG = json.loads((BENCH / "limits.json").read_text())
EA = 1e12          # N, axial stiffness of a "rigid" bar: a 2 kN link force stretches it by about 1e-6 mm
STEP = 0.5         # mm, wheel travel per load step and for the slopes at static


def _hardpoints(case: dict) -> Hardpoints:
    hp = Hardpoints.default()
    for name, xyz in case["hardpoints"].items():
        setattr(hp, name, np.array(xyz, dtype=float))
    return hp


def kinematik(case: dict) -> dict:
    te = ThirdElement(SuspensionKinematics(_hardpoints(case)), case["rocker_point_mm"])
    k = REG["element_rate_n_per_mm"]
    return {"heave_length_mm": [te.length_mm(t, t) for t in REG["travel_mm"]],
            "roll_length_mm": [te.length_mm(t, -t) for t in REG["travel_mm"]],
            "mr_heave": te.motion_ratio_heave(),
            "heave_wheel_rate_n_per_mm": te.analyse(rate_n_per_mm=k).heave_wheel_rate_n_per_mm}


class OpenSeesCar:
    """Both corners as pin-jointed bars. Coordinates only are taken from the hardpoints (mm, N)."""

    def __init__(self, hp: Hardpoints, rocker_point):
        axis = np.asarray(hp.rocker_axis, float) / np.linalg.norm(hp.rocker_axis)
        pivot = np.asarray(hp.rocker_pivot, float)
        self.fixed = {"ufi": hp.upper_front_inner, "uri": hp.upper_rear_inner, "lfi": hp.lower_front_inner,
                      "lri": hp.lower_rear_inner, "tri": hp.tie_rod_inner, "ra": pivot + 80 * axis,
                      "rb": pivot - 80 * axis}
        self.free = {"uo": hp.upper_outer, "lo": hp.lower_outer, "tro": hp.tie_rod_outer, "wc": hp.wheel_center,
                     "arm": np.asarray(hp.pushrod_outer, float) + [15.0, 0.0, 130.0],   # off the arm plane, on the arm
                     "pro": hp.pushrod_outer, "pri": hp.rocker_pushrod, "te": rocker_point}
        self.bars = [("uo", "ufi"), ("uo", "uri"), ("lo", "lfi"), ("lo", "lri"), ("uo", "lo"), ("tro", "lo"),
                     ("tro", "uo"), ("tro", "tri"), ("wc", "lo"), ("wc", "uo"), ("wc", "tro"),
                     ("arm", "lfi"), ("arm", "lri"), ("arm", "lo"),
                     ("pro", "lfi"), ("pro", "lri"), ("pro", "lo"), ("pro", "arm"), ("pro", "pri"),
                     ("pri", "ra"), ("pri", "rb"), ("te", "ra"), ("te", "rb"), ("te", "pri")]

    def run(self, right_mm: float, left_mm: float) -> tuple[float, float]:
        """Impose the wheel-centre heights: (element length mm, vertical force on the right wheel centre N)."""
        import openseespy.opensees as ops
        ops.wipe()
        ops.model("basic", "-ndm", 3, "-ndf", 3)
        tag, n = {}, 0
        for side in (1, -1):
            for name, p in {**self.fixed, **self.free}.items():
                n += 1
                tag[side, name] = n
                ops.node(n, float(p[0]), side * float(p[1]), float(p[2]))
                if name in self.fixed:
                    ops.fix(n, 1, 1, 1)
        ops.uniaxialMaterial("Elastic", 1, EA)
        e = 0
        for side in (1, -1):
            for a, b in self.bars:
                e += 1
                ops.element("corotTruss", e, tag[side, a], tag[side, b], 1.0, 1)
        ends = tag[1, "te"], tag[-1, "te"]
        length0 = float(np.linalg.norm(np.subtract(ops.nodeCoord(ends[0]), ops.nodeCoord(ends[1]))))
        ops.uniaxialMaterial("Elastic", 2, REG["element_rate_n_per_mm"] * length0)
        ops.element("corotTruss", e + 1, *ends, 1.0, 2)
        ops.timeSeries("Linear", 1)
        ops.pattern("Plain", 1, 1)
        ops.sp(tag[1, "wc"], 3, float(right_mm))
        ops.sp(tag[-1, "wc"], 3, float(left_mm))
        steps = max(1, round(max(abs(right_mm), abs(left_mm)) / STEP))
        ops.constraints("Transformation"); ops.numberer("Plain"); ops.system("FullGeneral")
        ops.test("NormDispIncr", 1e-10, 50); ops.algorithm("Newton"); ops.integrator("LoadControl", 1.0 / steps)
        ops.analysis("Static")
        if ops.analyze(steps) != 0:
            raise RuntimeError(f"OpenSees did not converge at {right_mm}, {left_mm} mm")
        ops.reactions()
        pos = [np.add(ops.nodeCoord(t), ops.nodeDisp(t)) for t in ends]
        out = float(np.linalg.norm(pos[0] - pos[1])), float(ops.nodeReaction(tag[1, "wc"], 3))
        ops.wipe()
        return out


def opensees(case: dict) -> dict:
    car = OpenSeesCar(_hardpoints(case), np.array(case["rocker_point_mm"], float))
    up, down = car.run(STEP, STEP), car.run(-STEP, -STEP)
    return {"heave_length_mm": [car.run(t, t)[0] for t in REG["travel_mm"]],
            "roll_length_mm": [car.run(t, -t)[0] for t in REG["travel_mm"]],
            "mr_heave": (up[0] - down[0]) / (2 * STEP),
            "heave_wheel_rate_n_per_mm": (up[1] - down[1]) / (2 * STEP)}


def run() -> dict:
    lim, out, ok = REG["limits"], {}, True
    for name, case in REG["cases"].items():
        k, o = kinematik(case), opensees(case)
        rows = {}
        for q in ("heave_length_mm", "roll_length_mm"):
            worst = max(abs(a - b) for a, b in zip(k[q], o[q]))
            rows[q] = {"kinematik": k[q], "opensees": o[q], "worst_mm": worst, "passes": bool(worst <= lim["length_mm"])}
        for q, tol in (("mr_heave", lim["mr_heave_rel"]), ("heave_wheel_rate_n_per_mm", lim["wheel_rate_rel"])):
            rel = k[q] / o[q] - 1
            rows[q] = {"kinematik": k[q], "opensees": o[q], "rel": rel, "passes": bool(abs(rel) <= tol)}
        ok = ok and all(r["passes"] for r in rows.values())
        out[name] = rows
    out["passed"] = bool(ok)
    return out


def report(res: dict) -> str:
    lines = []
    for name, rows in res.items():
        if name == "passed":
            continue
        for q, r in rows.items():
            size = f"worst {r['worst_mm']:.4f} mm" if "worst_mm" in r else (
                f"KinematiK {r['kinematik']:.5f}  OpenSees {r['opensees']:.5f}  {100 * r['rel']:+.3f} %")
            lines.append(f"{name:14s} {q:26s} {size}  {'PASS' if r['passes'] else 'MISS'}")
    return "\n".join([*lines, "PASSED" if res["passed"] else "MISSED"])


if __name__ == "__main__":
    result = run()
    target = BENCH / (sys.argv[1] if len(sys.argv) > 1 else "results.json")
    target.write_text(json.dumps(result, indent=1) + "\n")
    print(report(result))
    sys.exit(0 if result["passed"] else 1)
