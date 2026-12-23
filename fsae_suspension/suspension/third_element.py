"""Third element: a heave spring or damper linking the left and right rockers of one axle.

Many aero cars add a third element so the axle can be stiff in heave (to hold ride height under downforce) without
adding roll stiffness. This module covers the common layout: the element runs from a point on the right rocker to the
mirror-image point on the left rocker. The right corner comes from ``SuspensionKinematics`` (pushrod and rocker
defined); the left corner is its mirror (y -> -y), so the car must be symmetric about its centreline.

Travel is wheel-centre travel, mm, + bump. ``heave`` moves both wheels together, ``roll`` moves them in opposite
directions (right +, left -). Length is the element's installed length, mm.

The heave motion ratio is element travel per wheel travel (mm/mm, dimensionless) with both wheels moving, from the
exact linkage, not a lever-arm estimate; negative means the element shortens in bump. Both wheels move z and the
element moves MR·z, so its energy ½·k·(MR·z)² is shared by two wheels: the wheel rate it adds is 0.5·k·MR² per wheel,
for an element rate k in N/mm.

Roll adds no rate at static. The two ends are mirror images, so in roll the element's length changes only to second
order in travel: ``roll_length_mm`` and ``stroke_roll_mm`` show how much, which matters for its stroke and preload.

Not covered yet: a separate heave rocker or shuttle driven by its own pushrods, an asymmetric car, and the element's
preload or bump-stop gaps.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .kinematics import SuspensionKinematics



@dataclass
class ThirdElementResult:
    """The element's length over heave and roll, and its heave motion ratio and rate at static."""
    travel_mm: list                 # wheel-centre travel, mm
    heave_length_mm: list           # element length with both wheels at that travel, mm
    roll_length_mm: list            # element length with right at +travel and left at -travel, mm
    static_length_mm: float         # mm
    mr_heave: float                 # element mm per wheel mm, both wheels moving (dimensionless)
    stroke_heave_mm: float          # element travel used over the heave range, mm
    stroke_roll_mm: float           # element travel used over the roll range, mm
    rate_n_per_mm: float | None     # the element's own rate, N/mm (None when not given)
    heave_wheel_rate_n_per_mm: float | None   # added wheel rate per wheel in heave, N/mm


class ThirdElement:
    """A heave element between a point on the right rocker and its mirror on the left rocker.

    kin: the RIGHT front or rear corner, with a pushrod and rocker defined (mm, x rear, y right, z up).
    rocker_point_mm: where the element attaches to the right rocker at static ride height, mm, same axes.
    """

    def __init__(self, kin: SuspensionKinematics, rocker_point_mm):
        if not kin.hp.has_rocker():
            raise ValueError("a third element between the rockers needs a pushrod and rocker on this corner")
        p = np.asarray(rocker_point_mm, dtype=float)
        if p.shape != (3,) or not np.all(np.isfinite(p)):
            raise ValueError("the rocker point must be three finite coordinates, mm")
        if p[1] <= 0:
            raise ValueError("give the point on the RIGHT rocker (y > 0); the left one is its mirror")
        self.kin = kin
        self.point = p

    def _state_at_wheel_travel(self, travel_mm: float):
        """The corner with its WHEEL CENTRE travel_mm (mm) above static. The solver moves the lower ball joint, which
        travels a little less or more than the wheel, so the ball-joint travel is corrected until the wheel is there."""
        static_z = float(self.kin.static.wheel_center[2])
        joint = travel_mm
        for _ in range(30):  # pragma: no mutate (iteration cap: it settles in under ten)
            state = self.kin.solve_at_travel(joint)
            miss = travel_mm - (float(state.wheel_center[2]) - static_z)
            if abs(miss) < 1e-9:  # pragma: no mutate (float threshold)
                break
            joint += miss
        return state

    def rocker_angle(self, travel_mm: float) -> float:
        """The right rocker's rotation from static, rad, at a wheel-centre travel in mm."""
        _length, theta, ok = self.kin.spring_length_at(self._state_at_wheel_travel(float(travel_mm)))
        if not ok:
            raise ValueError(f"the rocker could not be solved at {travel_mm} mm of travel")
        return float(theta)

    def length_mm(self, right_travel_mm: float, left_travel_mm: float) -> float:
        """Element length, mm, with the right wheel at one travel and the left at another (mm, + bump)."""
        right = self.kin._rotate_about_axis(self.point, self.rocker_angle(right_travel_mm))
        left = self.kin._rotate_about_axis(self.point, self.rocker_angle(left_travel_mm))
        left[1] = -left[1]                       # the left rocker is the mirror image, y -> -y
        return float(np.linalg.norm(right - left))

    def motion_ratio_heave(self, step_mm: float = 0.5) -> float:
        """Heave motion ratio at static: element mm per wheel mm (dimensionless), central difference over ±step_mm."""
        h = float(step_mm)
        if h <= 0:
            raise ValueError("the step must be positive, mm")
        return float((self.length_mm(h, h) - self.length_mm(-h, -h)) / (2 * h))

    def analyse(self, travel_min_mm: float = -25.0, travel_max_mm: float = 25.0, n: int = 11,
                rate_n_per_mm: float | None = None) -> ThirdElementResult:
        """Length over heave and roll travel (mm), the heave motion ratio at static, and the wheel rate a given
        element rate (N/mm) adds per wheel in heave."""
        if not travel_min_mm < 0 < travel_max_mm or n < 3:
            raise ValueError("the travel range must span static (min < 0 < max), with at least three points")
        if rate_n_per_mm is not None and rate_n_per_mm < 0:
            raise ValueError("the element rate must not be negative, N/mm")
        travel = [float(t) for t in np.linspace(travel_min_mm, travel_max_mm, int(n))]
        heave = [self.length_mm(t, t) for t in travel]
        roll = [self.length_mm(t, -t) for t in travel]
        mr_h = self.motion_ratio_heave()
        k = None if rate_n_per_mm is None else float(rate_n_per_mm)
        return ThirdElementResult(
            travel_mm=travel, heave_length_mm=heave, roll_length_mm=roll,
            static_length_mm=self.length_mm(0.0, 0.0), mr_heave=mr_h,
            stroke_heave_mm=float(max(heave) - min(heave)), stroke_roll_mm=float(max(roll) - min(roll)),
            rate_n_per_mm=k,
            heave_wheel_rate_n_per_mm=None if k is None else 0.5 * k * mr_h ** 2)


def summary(r: ThirdElementResult) -> str:
    """One paragraph a team can paste into a design report (lengths mm, rates N/mm)."""
    text = (f"Third element: {r.static_length_mm:.1f} mm long at static, heave motion ratio {r.mr_heave:.3f} "
            f"(element mm per wheel mm). Over the travel range it strokes {r.stroke_heave_mm:.1f} mm in heave and "
            f"{r.stroke_roll_mm:.1f} mm in roll; it adds no roll rate at static.")
    if r.rate_n_per_mm is not None:
        text += (f" A {r.rate_n_per_mm:.0f} N/mm element adds {r.heave_wheel_rate_n_per_mm:.1f} N/mm per wheel "
                 "in heave.")
    return text
