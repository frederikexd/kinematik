# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""A cardboard upright on a pencil, loaded with a known weight: the pull in the string that holds it, from KinematiK's
link force solver (benchmarks/home_upright_rig).

    python scripts/home_upright_rig.py                    # the registered prediction
    python scripts/home_upright_rig.py --shown 1.1        # score the number on the scale, kg

The pencil is the lower ball joint, the level string is the upper wishbone, and the pack hangs outboard as the load.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from suspension.kinematics import Hardpoints, SuspensionKinematics  # noqa: E402
from suspension.loadpath import WheelLoad, solve_member_forces  # noqa: E402

G = 9.81              # m/s²; cancels between the pack and the scale, both read in kg
OUTBOARD_MM = 180.0   # pencil to the pack's string, level
HEIGHT_MM = 98.0      # pencil to the measured string, straight up
PACK_KG = 0.600
HIT_KG, PARTIAL_KG = (1.0, 1.2), (0.9, 1.3)   # on the scale's 0.1 kg display


def string_pull_kg(pack_kg: float = PACK_KG, outboard_mm: float = OUTBOARD_MM, height_mm: float = HEIGHT_MM) -> float:
    """Pull in the level string, kg as the scale shows it, for a pack (kg) hung ``outboard_mm`` from the pencil with
    the string ``height_mm`` above it. The two upper wishbone legs lie either side of the string; their inboard parts
    add up to its pull."""
    z = 200.0   # pencil height, mm; any value gives the same forces
    hp = Hardpoints(
        upper_front_inner=np.array([-150.0, 0.0, z + height_mm]), upper_rear_inner=np.array([150.0, 0.0, z + height_mm]),
        lower_front_inner=np.array([-150.0, 0.0, z]), lower_rear_inner=np.array([150.0, 0.0, z]),
        upper_outer=np.array([0.0, 300.0, z + height_mm]), lower_outer=np.array([0.0, 300.0, z]),
        tie_rod_inner=np.array([80.0, 0.0, z]), tie_rod_outer=np.array([80.0, 300.0, z]),
        wheel_center=np.array([0.0, 300.0 + outboard_mm, z]),
        contact_patch=np.array([0.0, 300.0 + outboard_mm, 0.0]))
    kin = SuspensionKinematics(hp)
    out = solve_member_forces(kin, kin.solve_at_travel(0.0), WheelLoad(Fz=-pack_kg * G))
    return float(-sum(out.forces[m] * out.axes[m][1] for m in ("UF", "UR")) / G)


def verdict(shown_kg: float) -> str:
    """Hit, partial or miss for the number the scale shows (kg), by the registered limits."""
    for name, (low, high) in (("hit", HIT_KG), ("partial", PARTIAL_KG)):
        if low - 1e-9 <= shown_kg <= high + 1e-9:
            return name
    return "miss"


def main(argv=None) -> None:
    """Command line: print the prediction, and the verdict when a scale reading (kg) is given."""
    ap = argparse.ArgumentParser(description="Pull in the string that holds the home upright rig.")
    ap.add_argument("--shown", type=float, help="the number on the scale, kg")
    args = ap.parse_args(argv)
    print(f"Predicted pull: {string_pull_kg():.3f} kg")
    if args.shown is not None:
        print(f"Scale shows {args.shown:.1f} kg: {verdict(args.shown)}")


if __name__ == "__main__":  # pragma: no cover
    main()
