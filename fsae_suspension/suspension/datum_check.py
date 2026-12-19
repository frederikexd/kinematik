# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""Datum check: do a corner's points share one height and lateral reference?

A point table often mixes datums: the chassis pickups measured from the frame floor, the wheel centre from the ground,
the contact patch left out so the lowest hardpoint becomes "ground", or y measured from the wheel instead of the
centreline. Every point then looks plausible on its own and the kinematics come out quietly wrong. This checks the
points against three numbers a team knows without CAD:

    * the wheel centre height above the ground plane vs the loaded tire radius,
    * the lowest chassis pickup vs the static ride height,
    * the contact patch (or wheel centre) lateral position vs half the track,

and, where a stated number pins it down, gives the shift that makes the set agree. Points are in KinematiK's editor
frame: mm, y to the right of the centreline, z up, ground at z = 0 (or at the contact patch, when the corner has one).
"""
from __future__ import annotations

from dataclasses import dataclass, field

#  Loaded radius of the tires Formula Student cars run: 16-18 in diameter on 10 in wheels (about 195-230 mm) up to
#  20.5 in on 13 in wheels (about 255 mm). A wheel centre outside this band is a datum error, whatever the car.
RADIUS_BAND_MM = (180.0, 290.0)
#  How far a point may sit from the number it is checked against before it counts as another datum (mm). Static camber,
#  tire squash and rounding move a real corner by a few mm; a datum mix-up moves it by tens.
TOL_MM = 10.0
#  Where the two numbers above come from, shown with the findings.
PROVENANCE = ("Tire range and tolerance are assumptions from the tire sizes Formula Student cars run, not fitted to "
              "measured cars.")
#  Chassis-side points, which can be no lower than the floor of the chassis.
INBOARD_KEYS = ("upper_front_inner", "upper_rear_inner", "lower_front_inner", "lower_rear_inner", "tie_rod_inner",
                "rocker_pivot", "spring_inner")


@dataclass
class DatumReport:
    """Findings as ``(level, point, message, fix)``, level "fail", "warn" or "pass", plus the suggested shifts (mm).

    ``z_shift_mm`` is added to every point's z and ``y_shift_mm`` to every point's y; None where no stated number pins
    the shift down.
    """
    findings: list = field(default_factory=list)
    z_shift_mm: float | None = None
    y_shift_mm: float | None = None


def _known(v) -> float | None:
    """A stated number (mm), or None when it is missing or zero (the UI's "unknown")."""
    return float(v) if v else None


def check(points: dict, loaded_radius_mm: float | None = None, ride_height_mm: float | None = None,
          track_mm: float | None = None, tol_mm: float = TOL_MM) -> DatumReport:
    """Check one corner's points (``{key: (x, y, z)}``, mm, editor frame) against the stated numbers.

    loaded_radius_mm: loaded tire radius, wheel centre to ground (mm). ride_height_mm: static ride height, ground to the
    chassis floor (mm). track_mm: track of this axle, contact patch to contact patch (mm). tol_mm: allowed mismatch
    (mm). Any of the three may be None or 0 for unknown; that check then falls back to a plausibility band or is
    skipped.
    """
    rep = DatumReport()
    radius, ride, track = _known(loaded_radius_mm), _known(ride_height_mm), _known(track_mm)
    patch = points.get("contact_patch")
    ground = float(patch[2]) if patch is not None else 0.0
    wheel = points.get("wheel_center")

    checked = []
    if wheel is not None:
        checked.append("wheel centre height vs " + ("the loaded tire radius" if radius is not None
                                                     else "the Formula Student tire range"))
        h = float(wheel[2]) - ground
        if radius is not None:
            if abs(h - radius) > tol_mm:
                rep.z_shift_mm = radius - float(wheel[2])
                rep.findings.append((
                    "fail", "wheel_center",
                    f"Wheel centre is {h:.1f} mm above the ground plane, but the loaded tire radius is "
                    f"{radius:.1f} mm: the wheel and the ground are on different height datums.",
                    f"Shift every point by {rep.z_shift_mm:+.1f} mm in z, then set the contact patch to z = 0."))
        elif h < RADIUS_BAND_MM[0]:
            rep.findings.append((
                "warn", "wheel_center",
                f"Wheel centre is only {h:.1f} mm above the ground plane; a loaded Formula Student tire is "
                f"{RADIUS_BAND_MM[0]:.0f}-{RADIUS_BAND_MM[1]:.0f} mm.",
                "If the file has no contact patch, the lowest hardpoint was taken as the ground. Enter the loaded tire "
                "radius to get the exact shift."))
        elif h > RADIUS_BAND_MM[1]:
            rep.findings.append((
                "warn", "wheel_center",
                f"Wheel centre is {h:.1f} mm above the ground plane; a loaded Formula Student tire is "
                f"{RADIUS_BAND_MM[0]:.0f}-{RADIUS_BAND_MM[1]:.0f} mm.",
                "The points were probably measured from a datum below the ground. Enter the loaded tire radius to get "
                "the exact shift."))

    inboard = [(k, float(points[k][2]) - ground) for k in INBOARD_KEYS if points.get(k) is not None]
    if inboard:
        checked.append("chassis pickups vs the ground" + (" and the ride height" if ride is not None else ""))
        low_key, low = min(inboard, key=lambda kv: kv[1])
        if low < 0.0:
            rep.findings.append((
                "fail", low_key, f"Chassis pickup is {-low:.1f} mm below the ground plane.",
                "The chassis points are on another height datum, or z is flipped. Check the file's axis convention."))
        elif ride is not None and low < ride - tol_mm:
            rep.findings.append((
                "warn", low_key,
                f"Lowest chassis pickup is {low:.1f} mm above the ground, below the {ride:.1f} mm ride height: it "
                "would sit under the chassis floor.",
                "The chassis points may be measured from another height datum than the wheel. Check where z = 0 is "
                "in the source."))

    side = patch if patch is not None else wheel
    if track is not None and side is not None:
        checked.append("track")
        y = float(side[1])
        if abs(y - track / 2.0) > tol_mm:
            rep.y_shift_mm = track / 2.0 - y
            name = "contact_patch" if patch is not None else "wheel_center"
            rep.findings.append((
                "warn", name,
                f"Sits {y:.1f} mm from the centreline, but half the {track:.1f} mm track is {track / 2.0:.1f} mm: y "
                "is probably not measured from the car's centreline.",
                f"Shift every point by {rep.y_shift_mm:+.1f} mm in y."))

    if not rep.findings:
        rep.findings.append(("pass", "—", ("No datum mismatch. Checked: " + "; ".join(checked) + ".") if checked
                             else "Nothing to check: no wheel centre, chassis pickups or stated track.", ""))
    return rep


def shift(points: dict, z_shift_mm: float | None = None, y_shift_mm: float | None = None) -> dict:
    """The same points with ``y_shift_mm`` added to every y and ``z_shift_mm`` to every z (mm); None leaves that axis.

    After a z shift the contact patch is put on the ground (z = 0), since the shift is defined by the wheel centre.
    """
    dy, dz = y_shift_mm or 0.0, z_shift_mm or 0.0
    out = {k: [float(p[0]), float(p[1]) + dy, float(p[2]) + dz] for k, p in points.items()}
    if z_shift_mm is not None and "contact_patch" in out:
        out["contact_patch"][2] = 0.0
    return out


def shift_note(z_shift_mm: float | None = None, y_shift_mm: float | None = None) -> str:
    """One line saying which datum shift (mm) was applied, for the import log and the report."""
    parts = [f"{v:+.1f} mm in {ax}" for ax, v in (("z", z_shift_mm), ("y", y_shift_mm)) if v is not None]
    return "Datum shift applied: " + (", ".join(parts) if parts else "none") + "."
