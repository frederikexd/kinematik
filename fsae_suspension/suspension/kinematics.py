# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================

"""
Double-wishbone kinematics solver for Formula SAE suspension.

This is the engineering core of the tool. Given the 3D hardpoint locations of an
unequal-length double-wishbone corner, it solves the upright position as a function
of vertical wheel travel by enforcing the rigid-link constraints:

    - upper wishbone: upper outer ball joint stays at fixed length from BOTH
      upper-front and upper-rear chassis pickups (a circle/arc constraint)
    - lower wishbone: same for the lower ball joint
    - upright: the distance between upper and lower ball joints is rigid

We parameterise travel by the lower ball joint's vertical position and solve the
resulting nonlinear constraint system with a Levenberg-Marquardt least-squares step
(scipy.optimize.least_squares, method="lm") at each position. From the solved upright
pose we extract the kinematic outputs FSAE teams actually tune around:

    camber gain, toe (bump steer), caster, kingpin inclination (KPI), scrub radius,
    and the front-view instant-centre location.

Roll-centre height is derived from the instant centre at the vehicle level (see
dynamics.py), not here. Motion ratio is now computed from the ACTUAL pushrod/rocker
linkage when those hardpoints are supplied (solving the rocker rotation that the
pushrod imposes and differentiating the spring length against wheel travel); it
falls back to a clearly-labelled direct-acting ball-joint proxy only when no rocker
is defined. Anti-dive and anti-squat are computed from the side-view geometry of the
wishbones (the side-view swing-arm / n-line construction).

All coordinates are SAE-style vehicle axes, in millimetres:
    x : rearward positive (vehicle longitudinal)
    y : right positive (lateral, toward the driver's right)
    z : upward positive (vertical)

A single "corner" is modelled. Left/right symmetry is handled by mirroring y.
"""

from __future__ import annotations

import numpy as np
from dataclasses import dataclass, asdict
from scipy.optimize import least_squares


# --------------------------------------------------------------------------- #
#  Hardpoint container
# --------------------------------------------------------------------------- #
@dataclass
class Hardpoints:
    """3D pickup-point coordinates for one corner, mm, SAE axes (x rear, y right, z up)."""

    # Upper wishbone chassis pickups
    upper_front_inner: np.ndarray
    upper_rear_inner: np.ndarray
    # Lower wishbone chassis pickups
    lower_front_inner: np.ndarray
    lower_rear_inner: np.ndarray
    # Outboard ball joints (on the upright) at static ride height
    upper_outer: np.ndarray
    lower_outer: np.ndarray
    # Steering / tie rod
    tie_rod_inner: np.ndarray
    tie_rod_outer: np.ndarray
    # Wheel
    wheel_center: np.ndarray
    contact_patch: np.ndarray
    # ----------------------------------------------------------------------- #
    #  Pushrod / rocker (bell-crank) actuation. OPTIONAL — when present these
    #  give the REAL motion ratio (wheel travel / spring travel) instead of the
    #  ball-joint-axis proxy. A pushrod runs from `pushrod_outer` (a point on a
    #  control arm or the upright) up to `rocker_pushrod` on a rigid rocker that
    #  pivots about the axis through `rocker_pivot` with direction
    #  `rocker_axis`. The spring/damper acts between `rocker_spring` (on the
    #  rocker) and `spring_inner` (on the chassis). All four rocker/spring points
    #  plus the pushrod outer are needed to define the linkage; if any is None we
    #  fall back to the direct-acting proxy and SAY SO.
    #
    #  `pushrod_attach` selects which moving body the pushrod outer rides on:
    #  "lower" (lower wishbone / lower ball joint, the common FSAE layout),
    #  "upper" (upper wishbone), or "upright". This matters because the pushrod
    #  outer must move rigidly with the body it is bolted to as the wheel travels.
    pushrod_outer: np.ndarray | None = None
    rocker_pivot: np.ndarray | None = None
    rocker_axis: np.ndarray | None = None       # rotation axis direction (need not be unit)
    rocker_pushrod: np.ndarray | None = None    # pushrod attachment on the rocker
    rocker_spring: np.ndarray | None = None     # spring/damper attachment on the rocker
    spring_inner: np.ndarray | None = None      # spring/damper chassis mount
    pushrod_attach: str = "lower"               # "lower" | "upper" | "upright"
    #  `actuation` picks the spring/damper layout. "rocker": pushrod to a bell-crank, as above. "direct": a
    #  direct-acting damper, no rocker — the damper itself runs from `pushrod_outer` (on the `pushrod_attach` body)
    #  straight to the chassis mount `spring_inner`; the rocker points are ignored.
    actuation: str = "rocker"                   # "rocker" | "direct"
    # Design intent at static ride height (deg). These set the wheel spin-axis
    # orientation, which the linkage then carries rigidly through travel & steer.
    static_camber: float = -1.5
    static_toe: float = 0.0

    def has_rocker(self) -> bool:
        """True iff a complete pushrod/rocker linkage is defined (and the corner is not direct-acting)."""
        return self.actuation != "direct" and all(getattr(self, k) is not None for k in (
            "pushrod_outer", "rocker_pivot", "rocker_axis",
            "rocker_pushrod", "rocker_spring", "spring_inner"))

    def has_direct_damper(self) -> bool:
        """True iff the corner is direct-acting with both damper ends defined."""
        return (self.actuation == "direct" and self.pushrod_outer is not None
                and self.spring_inner is not None)

    @staticmethod
    def default() -> Hardpoints:
        """A sane FSAE front-corner geometry (right side). Roughly a 1.55 m track car.

        Includes a representative pushrod-actuated rocker (static motion ratio
        ~0.52, spring/wheel) and a deliberate front-pickup stagger giving a mild
        ~26% anti-dive, so the side-view tools return sensible numbers out of the
        box rather than a degenerate (flat-pickup) zero.

        PICKUP STAGGER — corrected. The z-stagger used to run the other way: the
        upper axis rose toward the rear and the lower axis fell, putting the
        side-view instant centre ~1891 mm AHEAD of the contact patch. That is
        pro-dive geometry. It read as +26% anti-dive only because anti_dive_pct()
        took the magnitude of the horizontal offset and so could not tell the two
        apart. With the sign fixed, the stagger is flipped to match this
        docstring's stated intent: the upper axis now falls toward the rear and
        the lower axis rises, putting the SVIC ~1909 mm BEHIND the patch for a
        genuine +26% anti-dive. Same magnitude, correct side of the car.
        """
        return Hardpoints(
            upper_front_inner=np.array([-100.0, 240.0, 299.2]),
            upper_rear_inner=np.array([130.0, 240.0, 280.8]),
            lower_front_inner=np.array([-110.0, 200.0, 117.5]),
            lower_rear_inner=np.array([140.0, 200.0, 122.5]),
            upper_outer=np.array([12.0, 540.0, 300.0]),
            lower_outer=np.array([-5.0, 575.0, 110.0]),
            tie_rod_inner=np.array([100.0, 230.0, 160.0]),
            tie_rod_outer=np.array([90.0, 560.0, 150.0]),
            wheel_center=np.array([0.0, 600.0, 228.0]),
            contact_patch=np.array([0.0, 605.0, 0.0]),
            # Pushrod picks up on the lower wishbone and runs up to a bell-crank
            # pivoting on a fore-aft axis high on the chassis; the spring lies
            # across the rocker to an inboard chassis mount, set roughly
            # perpendicular to the spring arm at static for a near-linear ratio.
            # Static motion ratio ~0.52 (spring/wheel), mild falling rate into
            # bump — representative of a well-set-up FSAE pushrod corner.
            pushrod_outer=np.array([-5.0, 408.0, 120.0]),
            rocker_pivot=np.array([-5.0, 360.0, 330.0]),
            rocker_axis=np.array([1.0, 0.0, 0.0]),       # fore-aft pivot axis
            rocker_pushrod=np.array([-5.0, 402.0, 308.0]),
            rocker_spring=np.array([-5.0, 335.0, 360.0]),
            spring_inner=np.array([-5.0, 196.7, 244.8]),
        )

    def as_dict(self):
        out = {}
        for k, v in asdict(self).items():
            if isinstance(v, np.ndarray):
                out[k] = v.tolist()
            else:
                out[k] = v
        return out

    @staticmethod
    def from_dict(d) -> Hardpoints:
        # Required outboard/inboard linkage points, always 3-vectors.
        vec_keys = {"upper_front_inner", "upper_rear_inner", "lower_front_inner",
                    "lower_rear_inner", "upper_outer", "lower_outer",
                    "tie_rod_inner", "tie_rod_outer", "wheel_center", "contact_patch"}
        # Optional rocker/pushrod points: 3-vectors when present, else None.
        opt_vec_keys = {"pushrod_outer", "rocker_pivot", "rocker_axis",
                        "rocker_pushrod", "rocker_spring", "spring_inner"}
        # Only accept keys that are actually fields of Hardpoints. A saved project
        # from a different version (or a hand-edited file) may carry extra or renamed
        # keys; silently ignoring unknowns here is what stops a cryptic
        # "Hardpoints.__init__() got an unexpected keyword argument ..." crash and
        # lets an old/new project still load with whatever fields it does share.
        valid = set(Hardpoints.__dataclass_fields__.keys())
        kwargs = {}
        for k, v in (d or {}).items():
            if k not in valid:
                continue
            if k in vec_keys:
                kwargs[k] = np.array(v, float)
            elif k in opt_vec_keys:
                kwargs[k] = np.array(v, float) if v is not None else None
            else:
                kwargs[k] = v
        return Hardpoints(**kwargs)

    def copy(self) -> Hardpoints:
        return Hardpoints.from_dict(self.as_dict())


# --------------------------------------------------------------------------- #
#  Geometry helpers
# --------------------------------------------------------------------------- #
def _vec(v) -> np.ndarray:
    """A point or vector as a float array. The one place the conversion happens."""
    return np.asarray(v, float)


def _unit(v: np.ndarray) -> np.ndarray:
    n = np.linalg.norm(v)
    return v / n if n > 1e-12 else v  # pragma: no mutate (float threshold: < and <= differ only on exact equality)


def camber_inclination(camber_deg, toe_deg):
    """Camber as the inclination of the wheel plane from vertical (ISO 8855, SAE J670: the spin axis's angle to the
    ground), from KinematiK's camber, which is the front-view projection atan(s_z / |s_y|) as Lotus reports it.
    tan(inclination) = tan(camber) * cos(toe), exactly. The two agree at zero toe and differ once the wheel is steered:
    0.06 deg at 12 deg of steer on front_v11_final, against MathWorks' K&C rig, which measures the inclination."""
    return np.degrees(np.arctan(np.tan(np.radians(camber_deg)) * np.cos(np.radians(toe_deg))))


# --------------------------------------------------------------------------- #
#  Solved corner state
# --------------------------------------------------------------------------- #
@dataclass
class CornerState:
    travel: float                 # vertical wheel-centre travel from static, mm (+ = bump)
    upper_outer: np.ndarray
    lower_outer: np.ndarray
    tie_rod_outer: np.ndarray
    wheel_center: np.ndarray
    contact_patch: np.ndarray
    camber: float                 # deg, negative = top leans inboard
    toe: float                    # deg, positive = toe-out
    caster: float                 # deg
    kpi: float                    # deg
    scrub_radius: float           # mm
    instant_center: np.ndarray    # front-view IC (y,z) of the linkage, mm
    roll_center_height: float     # mm, computed at vehicle level
    pushrod_outer: np.ndarray | None = None  # solved pushrod outer position (rides with its body)
    converged: bool = True


# --------------------------------------------------------------------------- #
#  The kinematics solver
# --------------------------------------------------------------------------- #
class SuspensionKinematics:
    """Solves a double-wishbone corner over a range of wheel travel."""

    def __init__(self, hp: Hardpoints, length_deltas: dict | None = None,
                 pickup_deltas: dict | None = None):
        """
        hp : the rigid hardpoint geometry.

        length_deltas / pickup_deltas : OPTIONAL compliance inputs. They let a
        flexible-body layer (see compliance.py) inject the small deflections a real
        car develops under load WITHOUT touching the rigid solver's logic — when both
        are None (the default) the behaviour is identical to the rigid tool.

          length_deltas : dict of link-length changes (mm) added to the cached rigid
            lengths the solver enforces. Keys (all optional, default 0):
              'upper_f','upper_r','lower_f','lower_r'  wishbone legs
              'tie'                                    tie rod
              'upright'                                upper↔lower ball-joint spacing
              'tro_lo','tro_uo'                        tie-rod-outer rigidity to the
                                                       ball joints
            A positive delta means the link has stretched in tension, so its ball
            joint sits that much further from the chassis pickup — exactly the
            geometric effect of a compliant link under load.

          pickup_deltas : dict mapping an inner-pickup field name (e.g.
            'lower_front_inner') to a 3-vector shift (mm), for modelling a chassis
            tab that deflects under its mount load. Applied to a COPY of hp, so the
            caller's hardpoints are never mutated.
        """
        if pickup_deltas:
            hp_nominal = hp.copy()      # rest lengths come from the UNSHIFTED geometry
            hp = hp.copy()
            for name, shift in pickup_deltas.items():
                if hasattr(hp, name) and getattr(hp, name) is not None:
                    setattr(hp, name, _vec(getattr(hp, name))
                            + _vec(shift))
        else:
            hp_nominal = hp
        self.hp = hp
        # The geometry the *rest lengths* are measured from. With a chassis-tab
        # (pickup) deflection the pickup moves but the link keeps its unloaded
        # length, so lengths are referenced to the nominal (unshifted) pickups while
        # the residuals use the shifted pickups for position — the net effect is the
        # ball joint being pushed by the tab deflection, which is the real physics.
        self._hp_ref = hp_nominal
        self._dL = {k: 0.0 for k in ("upper_f", "upper_r", "lower_f", "lower_r",
                                     "upright", "tie", "tro_lo", "tro_uo")}
        if length_deltas:
            for k, v in length_deltas.items():
                if k in self._dL:
                    self._dL[k] = float(v)
        self._validate(hp)
        self._cache_static()

    @staticmethod
    def _validate(hp: Hardpoints):
        """Fail fast with a clear message rather than a cryptic solver error."""
        point_fields = [
            "upper_front_inner", "upper_rear_inner", "lower_front_inner",
            "lower_rear_inner", "upper_outer", "lower_outer",
            "tie_rod_inner", "tie_rod_outer", "wheel_center", "contact_patch",
        ]
        for name in point_fields:
            v = _vec(getattr(hp, name))
            if v.shape != (3,):
                raise ValueError(
                    f"Hardpoint '{name}' must be a 3D point [x, y, z]; "
                    f"got shape {v.shape}.")
            if not np.all(np.isfinite(v)):
                raise ValueError(f"Hardpoint '{name}' contains non-finite values: {v}.")
        # Degenerate geometry: ball joints must be distinct, wishbone arms non-zero.
        if np.linalg.norm(hp.upper_outer - hp.lower_outer) < 1e-6:  # pragma: no mutate (float threshold: < and <= differ only on exact equality)
            raise ValueError("Upper and lower ball joints are coincident — "
                             "the upright would have zero length.")
        for inner, outer, label in [
            (hp.upper_front_inner, hp.upper_outer, "upper front"),
            (hp.upper_rear_inner, hp.upper_outer, "upper rear"),
            (hp.lower_front_inner, hp.lower_outer, "lower front"),
            (hp.lower_rear_inner, hp.lower_outer, "lower rear"),
        ]:
            if np.linalg.norm(_vec(inner) - _vec(outer)) < 1e-6:  # pragma: no mutate (float threshold: < and <= differ only on exact equality)
                raise ValueError(f"The {label} wishbone has zero length "
                                 "(inner and outer points coincide).")

    def _cache_static(self):
        hp = self.hp
        ref = self._hp_ref                   # nominal geometry for rest lengths
        dL = self._dL                        # every key is set in __init__
        # Rigid link lengths captured at static ride height. Any compliance length
        # deltas (default 0) are added here, so the constraint the solver enforces
        # becomes the LOADED length of each link — the only change a flexible link
        # makes to the geometry is that it is a little longer (in tension) or shorter
        # (in compression) than its unloaded length.
        self.L_upper_f = np.linalg.norm(ref.upper_outer - ref.upper_front_inner) + dL["upper_f"]
        self.L_upper_r = np.linalg.norm(ref.upper_outer - ref.upper_rear_inner) + dL["upper_r"]
        self.L_lower_f = np.linalg.norm(ref.lower_outer - ref.lower_front_inner) + dL["lower_f"]
        self.L_lower_r = np.linalg.norm(ref.lower_outer - ref.lower_rear_inner) + dL["lower_r"]
        self.L_upright = np.linalg.norm(ref.upper_outer - ref.lower_outer) + dL["upright"]
        self.L_tie = np.linalg.norm(ref.tie_rod_outer - ref.tie_rod_inner) + dL["tie"]
        # Tie-rod outer is rigid to the upright: fixed distances to both ball joints.
        self.L_tro_lo = np.linalg.norm(ref.tie_rod_outer - ref.lower_outer) + dL["tro_lo"]
        self.L_tro_uo = np.linalg.norm(ref.tie_rod_outer - ref.upper_outer) + dL["tro_uo"]

        # Rigid offsets of the wheel-carrier points relative to the upright frame.
        # The upright frame is defined by the lower ball joint (origin) and the
        # kingpin axis (lower->upper). We store body points in that local frame so
        # they ride rigidly with the upright as it moves.
        # Define a rigid upright frame from TWO physical points (lower & upper ball
        # joints) plus the tie-rod outer, which fixes rotation about the kingpin.
        self._R0, self._o0 = self._upright_pose(hp.lower_outer, hp.upper_outer, hp.tie_rod_outer)
        # All carrier points expressed in this static frame -> ride rigidly.
        self._wc_local = self._R0.T @ (hp.wheel_center - self._o0)
        self._cp_local = self._R0.T @ (hp.contact_patch - self._o0)
        # Static wheel spin axis (outboard +y) tilted by design camber & toe, then
        # frozen into the upright-local frame so it rides rigidly through travel.
        cam = np.radians(hp.static_camber)
        toe = np.radians(hp.static_toe)
        spin0 = _unit(np.array([np.sin(toe), np.cos(toe) * np.cos(cam), -np.sin(cam)]))
        self._spin_local = self._R0.T @ spin0

        # ------------------------------------------------------------------ #
        #  Pushrod / rocker static caching (only when the linkage is defined).
        #  The pushrod outer is rigid to a MOVING body (lower or upper wishbone,
        #  or the upright). We store it in that body's local frame so it rides
        #  rigidly as the wheel travels, then recover its position each solve.
        # ------------------------------------------------------------------ #
        self._has_rocker = hp.has_rocker()
        self._has_direct = hp.has_direct_damper()
        if self._has_rocker or self._has_direct:
            attach = hp.pushrod_attach
            if attach == "upright":
                self._pushrod_body = "upright"
                self._pushrod_local = self._R0.T @ (hp.pushrod_outer - self._o0)
            else:
                self._pushrod_body = attach  # "lower" | "upper"
                Rw0, ow0 = self._wishbone_pose_static(attach)
                self._pushrod_local = Rw0.T @ (hp.pushrod_outer - ow0)
        if self._has_rocker:
            # The pushrod is the one rocker link the solver enforces; the rocker
            # arms are rigid by construction (points rotated about the pivot).
            self.L_pushrod = np.linalg.norm(hp.rocker_pushrod - hp.pushrod_outer)
            self._rocker_axis = _unit(_vec(hp.rocker_axis))

        self.static = self.solve_at_travel(0.0)

    def _wishbone_pose_static(self, which: str):
        """Static rigid frame for the lower or upper wishbone.

        Origin = front inner pivot. Local z runs along the (fixed) inner pivot
        axis; local x is the component of (outer - front_inner) perpendicular to
        that axis. This frame is reconstructed at each travel from the same two
        fixed inner pivots plus the solved outer ball joint, so any point bolted
        to the wishbone (e.g. the pushrod outer) rides with it rigidly.
        """
        hp = self.hp
        if which == "lower":
            fi, ri, outer = hp.lower_front_inner, hp.lower_rear_inner, hp.lower_outer
        else:
            fi, ri, outer = hp.upper_front_inner, hp.upper_rear_inner, hp.upper_outer
        return self._wishbone_pose(fi, ri, outer)

    @staticmethod
    def _wishbone_pose(front_inner, ri, outer):
        origin = _vec(front_inner).copy()
        z = _unit(_vec(ri) - origin)
        ref = _vec(outer) - origin
        x = _unit(ref - np.dot(ref, z) * z)
        y = np.cross(z, x)
        R = np.column_stack([x, y, z])
        return R, origin

    def _pushrod_outer_at(self, lo, uo, tro):
        """Position of the pushrod outer (direct-acting: the damper outer) in the solved configuration."""
        if not (self._has_rocker or self._has_direct):
            return None
        if self._pushrod_body == "upright":
            R, o = self._upright_pose(lo, uo, tro)
            return o + R @ self._pushrod_local
        # wishbone-mounted: rebuild that wishbone's frame from its fixed inner
        # pivots and the solved outer ball joint.
        hp = self.hp
        if self._pushrod_body == "lower":
            R, o = self._wishbone_pose(hp.lower_front_inner, hp.lower_rear_inner, lo)
        else:
            R, o = self._wishbone_pose(hp.upper_front_inner, hp.upper_rear_inner, uo)
        return o + R @ self._pushrod_local

    def _upright_pose(self, lo, uo, tro):
        """
        Build a rigid orthonormal frame + origin for the upright from three of its
        physical points: lower ball joint (origin), kingpin axis (lo->uo) as local z,
        and the tie-rod outer to fix rotation about the kingpin (local x in-plane).
        Returns (R, origin) such that any local point p maps to origin + R @ p.
        """
        origin = lo.copy()
        z = _unit(uo - lo)
        ref = tro - lo
        x = _unit(ref - np.dot(ref, z) * z)
        y = np.cross(z, x)
        R = np.column_stack([x, y, z])
        return R, origin

    # --------------------------------------------------------------------- #
    def _residuals(self, q, target_lower_z):
        """
        Unknowns q = [lo(3), uo(3), tro(3)]
        Constraints (10 eqns, 9 unknowns -> least squares):
          lower outer on both lower-arm spheres                (2)
          upper outer on both upper-arm spheres                (2)
          upright rigid |uo-lo|                                (1)
          tie-rod outer rigid to upright (dist to lo and uo)   (2)
          tie-rod length to inner pickup                       (1)
          lower-outer z drives travel                          (1)
        """
        hp = self.hp
        lo, uo, tro = q[0:3], q[3:6], q[6:9]  # pragma: no mutate (q has 9 entries: a longer slice is the same)
        r = [
            np.linalg.norm(lo - hp.lower_front_inner) - self.L_lower_f,
            np.linalg.norm(lo - hp.lower_rear_inner) - self.L_lower_r,
            np.linalg.norm(uo - hp.upper_front_inner) - self.L_upper_f,
            np.linalg.norm(uo - hp.upper_rear_inner) - self.L_upper_r,
            np.linalg.norm(uo - lo) - self.L_upright,
            np.linalg.norm(tro - lo) - self.L_tro_lo,
            np.linalg.norm(tro - uo) - self.L_tro_uo,
            np.linalg.norm(tro - hp.tie_rod_inner) - self.L_tie,
            lo[2] - target_lower_z,
        ]
        return np.array(r)

    def solve_at_travel(self, travel_mm: float, seed=None) -> CornerState:
        """
        Solve the linkage with the LOWER BALL JOINT `travel_mm` (mm) above static; for
        the same travel at the wheel centre use `solve_at_wheel_travel`. `seed` optionally provides a
        warm-start vector [lo, uo, tro] from a nearby solved position — passing the
        previous step's solution keeps the solver on the correct configuration branch
        and prevents it from jumping to the mirror (flipped-linkage) solution at large
        travel. When seed is None it starts from the static pose.
        """
        hp = self.hp
        target_lower_z = hp.lower_outer[2] + travel_mm
        q0 = seed if seed is not None else np.concatenate(
            [hp.lower_outer, hp.upper_outer, hp.tie_rod_outer])
        # pragma: no mutate start (solver settings: the solve converges well inside them)
        sol = least_squares(
            self._residuals, q0, args=(target_lower_z,),
            method="lm", max_nfev=400, xtol=1e-12, ftol=1e-12,
        )
        # pragma: no mutate end
        lo, uo, tro = sol.x[0:3], sol.x[3:6], sol.x[6:9]  # pragma: no mutate (9 entries: a longer slice is the same)
        max_resid = float(np.max(np.abs(sol.fun)))
        converged = max_resid < 0.1  # pragma: no mutate (float threshold: < and <= differ only on exact equality)

        # Rigid pose of the upright in the solved configuration.
        R, o = self._upright_pose(lo, uo, tro)
        wc = o + R @ self._wc_local
        cp = o + R @ self._cp_local
        spin = R @ self._spin_local       # current wheel spin axis (outboard)

        camber = self._camber(spin)
        toe = self._toe(spin)
        caster, kpi = self._caster_kpi(uo, lo)
        scrub = self._scrub_radius(uo, lo, cp)
        ic = self._instant_center(uo, lo)
        pro = self._pushrod_outer_at(lo, uo, tro)          # None when there is no rocker

        return CornerState(
            travel=travel_mm, upper_outer=uo, lower_outer=lo, tie_rod_outer=tro,
            wheel_center=wc, contact_patch=cp, camber=camber, toe=toe,
            caster=caster, kpi=kpi, scrub_radius=scrub,
            instant_center=ic, roll_center_height=np.nan,
            pushrod_outer=pro, converged=converged,
        )

    # ------------------------ kinematic outputs -------------------------- #
    def _camber(self, spin):
        # The front-view projection, as Lotus reports camber (tests/test_lotus_benchmark.py, in steer). The ISO 8855
        # inclination, which MathWorks' K&C rig measures, is camber_inclination(camber, toe).
        # Camber = lean of the wheel plane. Wheel plane normal = spin axis. The wheel
        # plane's tilt from vertical equals the spin axis tilt from horizontal in the
        # front (y-z) view. Top-inboard => negative camber (racing convention).
        s = _unit(spin)
        ang = np.degrees(np.arctan2(s[2], abs(s[1])))
        return -ang

    def _toe(self, spin):
        # Toe = steer of the wheel plane in the top (x-y) view. Spin axis points
        # outboard (+y); its fore/aft component gives toe. Positive = toe-out.
        s = _unit(spin)
        return np.degrees(np.arctan2(s[0], abs(s[1])))

    def _caster_kpi(self, uo, lo):
        kp = uo - lo
        # Caster: side-view kingpin lean. Positive when the top of the kingpin is
        # rearward of the bottom (x rear-positive in SAE), giving self-centering.
        caster = np.degrees(np.arctan2(kp[0], kp[2]))
        # KPI: front-view kingpin lean. Positive when top leans inboard (toward
        # centreline). On a right corner inboard is -y, so top has smaller y.
        kpi = np.degrees(np.arctan2(-kp[1], kp[2]))
        return caster, kpi

    def _scrub_radius(self, uo, lo, cp):
        # Lateral distance, on the road, between the contact patch and the point where
        # the kingpin axis meets the road. The road is the plane through the contact
        # patch at this travel, not the static ground plane: in this body-fixed frame
        # the road moves with the wheel, so at +20 mm of bump it sits 20 mm above z = 0.
        # Intersecting with z = 0 instead mixed in tan(KPI) x travel (2.3 mm at 20 mm on
        # the front to build). At static the two planes coincide and nothing changes.
        kp = _unit(uo - lo)
        if abs(kp[2]) < 1e-9:  # pragma: no mutate (float threshold: < and <= differ only on exact equality)
            return np.nan
        t = (cp[2] - lo[2]) / kp[2]
        ground = lo + t * kp
        return float(cp[1] - ground[1])

    def _instant_center(self, uo, lo):
        """
        Front-view instant centre (y, z) of the upright, from the EXACT motion of
        the two ball joints.

        Each ball joint rotates about its wishbone's chassis pivot axis, so its
        velocity is  v = axis x (joint - point_on_axis)  (up to a scalar rate we
        don't need — only the direction matters). Projected into the y-z plane,
        the front-view IC is where the perpendiculars to the two projected
        velocities meet. That is the definition of an instant centre, and it is
        exact for any pivot-axis orientation.

        This replaces the older construction, which drew each arm as the line
        from the ball joint to the MIDPOINT of its two inner pickups. That
        midpoint is only the correct front-view pivot when the axis is parallel
        to x. The moment the axis is staggered in x-z — which is exactly what
        anti-dive geometry does, and what Hardpoints.default() deliberately
        builds in — the ball joint's path tilts out of the y-z plane and the
        midpoint line is no longer perpendicular to its front-view velocity. On
        the default geometry that error moved the IC by ~96 mm and the roll
        centre by ~1.3 mm; it grows with pickup stagger, and it fed straight into
        roll-centre height, RC migration and the lateral load-transfer split.

        The two constructions agree exactly when both axes are parallel to x, so
        flat-pickup geometries are unaffected.
        """
        hp = self.hp

        def fv_perp(joint, front_inner, rear_inner):
            """Front-view line (point, direction) through `joint` on which the
            IC must lie: perpendicular to the joint's projected velocity."""
            axis = _vec(rear_inner) - _vec(front_inner)
            r = _vec(joint) - _vec(front_inner)
            v = np.cross(axis, r)                 # velocity direction, 3D
            vy, vz = v[1], v[2]                   # project into the front view
            if abs(vy) < 1e-12 and abs(vz) < 1e-12:  # pragma: no mutate (float threshold: < and <= differ only on exact equality)
                return None                       # degenerate: joint on the axis
            # perpendicular to (vy, vz) in the y-z plane
            return np.array([joint[1], joint[2]]), np.array([-vz, vy])

        up = fv_perp(uo, hp.upper_front_inner, hp.upper_rear_inner)
        lw = fv_perp(lo, hp.lower_front_inner, hp.lower_rear_inner)
        if up is None or lw is None:
            return np.array([np.nan, np.nan])
        p1, d1 = up
        p2, d2 = lw
        # solve p1 + t d1 = p2 + s d2
        A = np.column_stack([d1, -d2])  # pragma: no mutate (only ts[0] is used; the sign of d2 flips ts[1] alone)
        if abs(np.linalg.det(A)) < 1e-9:  # pragma: no mutate (float threshold: < and <= differ only on exact equality)
            return np.array([np.nan, np.nan])     # parallel arms => IC at infinity
        ts = np.linalg.solve(A, p2 - p1)
        ic = p1 + ts[0] * d1
        return ic

    # ------------------------- sweep & metrics --------------------------- #
    def solve_at_wheel_travel(self, travel_mm: float) -> CornerState:
        """The corner with its WHEEL CENTRE travel_mm (mm, + bump) above static.

        solve_at_travel moves the lower ball joint, and the wheel centre moves with it but not by the same amount:
        about 0.6 % more on the default corner, 4 % on steeply angled arms. Use this one wherever a result is quoted
        per mm of wheel travel or over a wheel-travel range."""
        joint, miss, tries = float(travel_mm), 1.0, 30  # pragma: no mutate (any start; it settles in under ten tries)
        while abs(miss) >= 1e-9 and tries > 0:  # pragma: no mutate (float threshold and iteration cap)
            state = self.solve_at_travel(joint)
            miss = travel_mm - float(state.wheel_center[2] - self.static.wheel_center[2])
            joint += miss
            tries -= 1  # pragma: no mutate (iteration cap)
        return state

    def sweep(self, travel_min=-30.0, travel_max=30.0, n=41):
        """
        Solve across a travel range. Marches outward from the static position in both
        directions, warm-starting each step from the previous solved pose so the
        solver stays on the physically correct branch instead of risking a jump to the
        mirror configuration at the extremes. Results are returned in ascending travel.
        """
        travels = np.linspace(travel_min, travel_max, n)
        # split into droop side (descending from 0) and bump side (ascending from 0)
        below = sorted([t for t in travels if t < 0], reverse=True)
        above = sorted([t for t in travels if t > 0])
        zero = [t for t in travels if t == 0]

        results = {}
        # solve static first as the anchor seed
        static = self.solve_at_travel(0.0)
        seed0 = np.concatenate([static.lower_outer, static.upper_outer,
                                static.tie_rod_outer])
        for t in zero:
            results[t] = static

        seed = seed0
        for t in above:
            st = self.solve_at_travel(t, seed=seed)
            seed = np.concatenate([st.lower_outer, st.upper_outer, st.tie_rod_outer])
            results[t] = st

        seed = seed0
        for t in below:
            st = self.solve_at_travel(t, seed=seed)
            seed = np.concatenate([st.lower_outer, st.upper_outer, st.tie_rod_outer])
            results[t] = st

        return [results[t] for t in travels]

    # ===================================================================== #
    #  Pushrod / rocker motion ratio  (REAL geometry when available)
    # ===================================================================== #
    def _rotate_about_axis(self, point, angle):
        """Rotate `point` about the rocker pivot/axis by `angle` (rad), Rodrigues."""
        hp = self.hp
        piv = _vec(hp.rocker_pivot)
        k = self._rocker_axis
        v = _vec(point) - piv
        c, s = np.cos(angle), np.sin(angle)
        rot = v * c + np.cross(k, v) * s + k * np.dot(k, v) * (1.0 - c)
        return piv + rot

    def _solve_rocker_angle(self, pushrod_outer, seed):
        """
        Find the rocker rotation (rad about its axis) such that the rocker's
        pushrod point sits exactly one pushrod-length from the (moved) pushrod
        outer. Returns the signed angle on the branch closest to `seed`.
        """
        hp = self.hp
        rp0 = _vec(hp.rocker_pushrod)

        def resid(theta):
            rp = self._rotate_about_axis(rp0, theta)
            return np.linalg.norm(rp - _vec(pushrod_outer)) - self.L_pushrod

        # Solved for the offset from the seed, starting at exactly 0: MINPACK's finite-difference step is relative to
        # the variable (and absolute only at exactly 0), so a warm seed of ~1e-17 rad, where a sweep crosses the static
        # rocker angle, gave a ~1e-25 rad step, a noise Jacobian, and a failed solve.
        # pragma: no mutate start (solver settings: the solve converges well inside them)
        sol = least_squares(lambda d: [resid(seed + d[0])], [0.0],
                            method="lm", max_nfev=200, xtol=1e-12, ftol=1e-12)
        # pragma: no mutate end
        return float(seed + sol.x[0]), float(abs(sol.fun[0]))

    def spring_length_at(self, state: CornerState, seed=0.0):
        """
        Installed spring/damper length (mm) at a solved corner state, by driving
        the real pushrod→rocker→spring chain. Returns (length, rocker_angle, ok).
        Direct-acting: the damper length itself, rocker angle 0. Requires a
        defined rocker or direct-acting damper; raises otherwise.
        """
        if not (self._has_rocker or self._has_direct):
            raise ValueError("No pushrod/rocker or direct-acting damper defined on these hardpoints.")
        hp = self.hp
        # from the solved joints, so a state built by hand (no pushrod_outer) works too
        pro = self._pushrod_outer_at(state.lower_outer, state.upper_outer, state.tie_rod_outer)
        if self._has_direct:
            return float(np.linalg.norm(_vec(hp.spring_inner) - pro)), 0.0, True
        theta, err = self._solve_rocker_angle(pro, seed=seed)
        rs = self._rotate_about_axis(_vec(hp.rocker_spring), theta)
        length = float(np.linalg.norm(rs - _vec(hp.spring_inner)))
        return length, theta, (err < 0.05)  # pragma: no mutate (float threshold: < and <= differ only on exact equality)

    def motion_ratio(self, spring_inner=None, rocker_pivot=None,
                     push_outer_local=None, d=5.0):
        """
        Installation / motion ratio of the corner.

        Convention: MR = spring (damper) travel / wheel travel, evaluated about
        static by central difference over ±`d` mm of wheel travel. With this
        convention the WHEEL rate is  k_wheel = k_spring * MR**2  (see
        `wheel_rate`). A typical FSAE pushrod car has MR in roughly 0.4–0.8.

        Behaviour:
          * If a full pushrod/rocker linkage is defined on the hardpoints, the
            REAL linkage is solved (pushrod drives the bell-crank, spring length
            read across the rocker) and the legacy positional arguments are
            ignored. This is the number you should trust.
          * Otherwise it falls back to the legacy DIRECT-ACTING PROXY: the
            spring is assumed to act along (spring_inner - rocker_pivot) at the
            lower ball joint. This is only a rough placeholder and is flagged as
            such by `motion_ratio_is_real()`.
        """
        # Fast path: the no-argument call (what the dynamics/roll-stiffness model
        # uses) depends only on the immutable hardpoints, so solve the linkage once
        # and cache it. The optimiser rebuilds VehicleDynamics on every trial setup
        # but only spring/ARB/camber knobs change between most trials — the geometry
        # (and hence MR) is identical, so without this each rebuild re-ran two
        # nonlinear linkage solves for nothing.
        if (spring_inner is None and rocker_pivot is None
                and push_outer_local is None and d == 5.0):
            cached = getattr(self, "_motion_ratio_cache", None)
            if cached is not None:
                return cached
            mr = self._compute_motion_ratio(None, None, None, 5.0)
            self._motion_ratio_cache = mr
            return mr
        return self._compute_motion_ratio(spring_inner, rocker_pivot,
                                          push_outer_local, d)

    def _compute_motion_ratio(self, spring_inner, rocker_pivot, push_outer_local, d):
        s_up = self.solve_at_travel(+d)
        s_dn = self.solve_at_travel(-d)
        wheel_disp = s_up.wheel_center[2] - s_dn.wheel_center[2]
        if abs(wheel_disp) < 1e-9:  # pragma: no mutate (float threshold: < and <= differ only on exact equality)
            return np.nan

        if self._has_rocker or self._has_direct:
            # Real linkage: change in installed spring length per wheel travel.
            l_up, th_up, ok_up = self.spring_length_at(s_up)
            l_dn, th_dn, ok_dn = self.spring_length_at(s_dn, seed=th_up)
            spring_disp = l_up - l_dn
            mr = abs(spring_disp / wheel_disp)
            return mr if (ok_up and ok_dn and np.isfinite(mr)) else np.nan

        # ---- legacy direct-acting proxy (no rocker defined) ----
        si = self.hp.spring_inner if spring_inner is None else spring_inner
        rp = self.hp.rocker_pivot if rocker_pivot is None else rocker_pivot
        if si is None or rp is None:
            # No actuation info at all: assume direct 1:1 along vertical.
            return 1.0
        if push_outer_local is None:
            p_up, p_dn = s_up.lower_outer, s_dn.lower_outer
        else:
            p_up = s_up.lower_outer + push_outer_local
            p_dn = s_dn.lower_outer + push_outer_local
        axis = _unit(_vec(si) - _vec(rp))
        spring_disp = np.dot(p_up - p_dn, axis)
        if abs(spring_disp) < 1e-9:  # pragma: no mutate (float threshold: < and <= differ only on exact equality)
            return np.nan
        return abs(spring_disp / wheel_disp)

    def motion_ratio_is_real(self) -> bool:
        """True when motion_ratio() uses the actual linkage, rocker or direct-acting (not the proxy)."""
        return bool(self._has_rocker or self._has_direct)

    def actuation_inner(self):
        """Chassis-side end of the link the pushrod outer drives: the rocker's pushrod point, or for a
        direct-acting damper its chassis mount, in mm (corner frame). None when neither is defined."""
        if self._has_direct:
            return _vec(self.hp.spring_inner)
        if self._has_rocker:
            return _vec(self.hp.rocker_pushrod)
        return None

    def actuation_inner_at(self, state: CornerState):
        """Chassis-side end of the pushrod at a solved corner state, in mm (corner frame): the rocker's pushrod point
        turned with the rocker to where the pushrod outer has moved it, or a direct-acting damper's chassis mount. At
        static ride height it is actuation_inner(); away from it the rocker has rotated, and the pushrod's line of
        action follows it. None when neither is defined."""
        if self._has_direct:
            return _vec(self.hp.spring_inner)
        if self._has_rocker:
            _length, theta, _ok = self.spring_length_at(state)
            return self._rotate_about_axis(_vec(self.hp.rocker_pushrod), theta)
        return None

    def wheel_rate(self, spring_rate_N_per_mm: float) -> float:
        """
        Vertical wheel rate (N/mm) from the spring rate, through the real motion
        ratio:  k_wheel = k_spring * MR**2, with MR = spring travel / wheel
        travel. This is the conversion that makes a quoted spring rate physically
        meaningful — without the rocker geometry the same spring gives a wildly
        different wheel rate.
        """
        mr = self.motion_ratio()
        if not np.isfinite(mr):
            return np.nan
        return float(spring_rate_N_per_mm * mr * mr)

    def motion_ratio_curve(self, travel_min=-25.0, travel_max=25.0, n=21):
        """
        Motion ratio as a function of wheel travel (rising/falling rate behaviour).
        Returns (travels, mr) where mr[i] = local d(spring)/d(wheel). NaN where the
        rocker can't be solved or no rocker is defined. Differentiated with a
        warm-started central difference so the rocker stays on one branch.
        """
        travels = np.linspace(travel_min, travel_max, n)
        if not (self._has_rocker or self._has_direct):
            return list(travels), [self.motion_ratio()] * n  # proxy: ~constant
        h = 1.0
        out = []
        seed = 0.0
        for t in travels:
            su = self.solve_at_travel(t + h)
            sd = self.solve_at_travel(t - h)
            lu, seed, ok_u = self.spring_length_at(su, seed=seed)
            ld, _, ok_d = self.spring_length_at(sd, seed=seed)
            wd = su.wheel_center[2] - sd.wheel_center[2]
            moved = abs(wd) > 1e-9  # pragma: no mutate (float threshold: < and <= differ only on exact equality)
            mr = abs((lu - ld) / wd) if moved and ok_u and ok_d else np.nan
            out.append(float(mr))
        return list(travels), out

    # ===================================================================== #
    #  Anti-dive / anti-squat  (side-view geometry)
    # ===================================================================== #
    def _path_slope_xz(self, point_name: str, state=None, d: float = 0.5) -> float:
        """d(x)/d(z) of a named carrier point as the wheel travels — the SIGNED
        side-view path slope, from the real solver.

        THIS, NOT A SHARED "SIDE-VIEW INSTANT CENTRE", IS WHAT ANTI-DIVE AND
        ANTI-SQUAT ACTUALLY NEED. The two are the same thing only for a planar
        linkage, and a double wishbone is not planar: the carrier steers and
        cambers as it travels, so its x-z PROJECTED motion is not a pure planar
        rotation and different points on it project to different apparent
        centres. That is not an approximation error, it is the projection being
        ill-defined.

        It is measurable. On the default geometry the classic wishbone-line
        construction gives a side-view centre at x = 1908.6 mm, while the
        contact patch's own converged motion gives 2050.4 mm — 7.4% apart, 26% on
        anti-squat. Both are "the" side-view instant centre; they just belong to
        different points. adapter.py's generic solver used the contact-patch/
        wheel-centre pair and this module used the wishbone lines, so the same car
        gave two different anti-squat numbers depending on which solver you were
        in, with no way to tell which was right.

        The virtual-work derivation settles it. The anti-effect is
        Fx * tan(phi) / dW, where tan(phi) = -d(x_P)/d(q) for the point P at which
        the longitudinal force acts — the contact patch for outboard brakes, the
        wheel centre for inboard drive. It is that point's OWN path that does the
        work, so it is that point's own slope that matters. No shared centre is
        needed and none is well-defined.

        Central difference on the solved poses: exact to the solver, and verified
        converged (2 mm, 0.5 mm and 0.1 mm steps agree to 7 significant figures).
        """
        base = state.travel if state is not None else 0.0
        up = self.solve_at_travel(base + d)
        dn = self.solve_at_travel(base - d)
        pu, pd = getattr(up, point_name), getattr(dn, point_name)
        dz = pu[2] - pd[2]
        if abs(dz) < 1e-12:  # pragma: no mutate (float threshold: < and <= differ only on exact equality)
            return float("nan")  # pragma: no mutate (float() ignores the case of "nan")
        return float((pu[0] - pd[0]) / dz)

    def _side_view_swing_arm(self, state=None):
        """
        Side-view (x–z plane) instant centre of the wishbone linkage — the point
        about which the wheel swings fore/aft, which sets anti-dive/anti-squat.

        Built from the EXACT motion of the two ball joints, the same way
        _instant_center builds the front view: each joint rotates about its
        wishbone's chassis pivot axis, so its velocity is axis x (joint - point on
        axis). Project into x-z and the instant centre is where the perpendiculars
        to the two projected velocities meet.

        WHY NOT THE TEXTBOOK CONSTRUCTION. The hand method draws each wishbone in
        side view as the line through its ball joint with the slope of its pivot
        axis, and intersects the two. That is exact only when the linkage is
        planar enough in x-z for the ball joint's real (three-dimensional,
        circular) path to project onto that line — the same assumption that made
        the old front-view midpoint construction wrong once the pickups were
        staggered.

        When the two constructions agree, and when they do not: if a pivot axis
        has no lateral (y) component, the joint's velocity is perpendicular to the
        axis's own side-view projection, so the velocity construction and the
        hand construction give the same line. The default geometry's axes are
        like that, and both give 1908.6 mm. Angle the axes in plan view (rear
        pickups 40 mm out on the upper arm and 30 mm in on the lower) and they
        part: 1852.4 mm by velocity, still 1908.6 mm by hand. The velocity form is
        the one that matches the solved motion; tests/test_mutation_gaps.py checks
        it against finite differences of the solved ball-joint positions.

        Returns NaNs when the perpendiculars are parallel (infinite swing arm =>
        zero anti-dive), which is the correct degenerate case.
        """
        hp = self.hp
        st = state if state is not None else self.static
        uo, lo = st.upper_outer, st.lower_outer

        def sv_perp(joint, front_inner, rear_inner):
            """Side-view line (point, direction) through `joint` on which the
            instant centre must lie: perpendicular to its projected velocity."""
            axis = _vec(rear_inner) - _vec(front_inner)
            r = _vec(joint) - _vec(front_inner)
            v = np.cross(axis, r)
            vx, vz = v[0], v[2]
            if abs(vx) < 1e-12 and abs(vz) < 1e-12:  # pragma: no mutate (float threshold: < and <= differ only on exact equality)
                return None
            return np.array([joint[0], joint[2]]), np.array([-vz, vx])

        up = sv_perp(uo, hp.upper_front_inner, hp.upper_rear_inner)
        lw = sv_perp(lo, hp.lower_front_inner, hp.lower_rear_inner)
        if up is None or lw is None:
            return np.array([np.nan, np.nan])
        p1, d1 = up
        p2, d2 = lw
        A = np.column_stack([d1, -d2])  # pragma: no mutate (only ts[0] is used; the sign of d2 flips ts[1] alone)
        if abs(np.linalg.det(A)) < 1e-9:  # pragma: no mutate (float threshold: < and <= differ only on exact equality)
            return np.array([np.nan, np.nan])
        ts = np.linalg.solve(A, p2 - p1)
        return p1 + ts[0] * d1

    def anti_dive_pct(self, cg_height: float, wheelbase: float,
                      brake_bias_front: float = 0.65, state=None) -> float:
        """
        Front anti-dive, percent. Anti-dive resists nose-dive under braking by
        reacting part of the longitudinal load transfer through the suspension
        links instead of the springs.

        Geometry: with the side-view instant centre (SVIC) at horizontal distance
        `Lsva` ahead of the contact patch and height `hsva` above ground, the
        side-view swing-arm angle is  tan(phi) = hsva / Lsva.  For an OUTBOARD
        (upright-mounted) front brake the standard result (Gillespie / Milliken)
        is:

            anti-dive%  =  tan(phi) * (wheelbase / cg_height) * brake_bias_front * 100
                        =  (hsva / Lsva) * (L / h) * bias_f * 100

        `brake_bias_front` is the fraction of total braking force at the front
        axle. 100% anti-dive fully cancels front-end pitch from braking; FSAE
        cars typically run 0–30% to keep braking feel and tyre-load sensitivity.
        Returns NaN if the SVIC is at infinity (zero anti-dive geometry).

        SIGN (this is the part that used to be wrong): tan(phi) is built from the
        SIGNED horizontal offset, not its magnitude. Anti-dive is positive only
        when the SVIC lies REARWARD of the front contact patch and above ground —
        the trailing-link sense, where the braking force's reaction through the
        links pushes the front of the chassis UP. An SVIC ahead of the patch (a
        leading-arm effect) is PRO-dive and must read negative. Taking abs() of
        the offset reported that geometry as positive anti-dive, so a car built
        with the stagger backwards was told it had the anti-dive it did not have.
        """
        # Outboard front brakes: the brake torque is reacted by the upright, so
        # the force acts at the CONTACT PATCH and it is the contact patch's own
        # path that does the virtual work. See _path_slope_xz for why a shared
        # side-view instant centre is the wrong object here.
        slope = self._path_slope_xz("contact_patch", state)
        if not np.isfinite(slope):
            return 0.0
        tan_phi = -slope              # SIGNED — see note above
        return float(tan_phi * (wheelbase / cg_height) * brake_bias_front * 100.0)

    def anti_squat_pct(self, cg_height: float, wheelbase: float,
                       drive_bias_rear: float = 1.0, state=None) -> float:
        """
        Rear anti-squat, percent. Anti-squat resists rear-end squat under
        acceleration. For an independent rear with INBOARD drive (chassis-mounted
        diff, half-shafts to the hubs) the reaction geometry uses the same
        side-view swing-arm construction as anti-dive:

            anti-squat%  =  tan(phi) * (wheelbase / cg_height) * drive_bias_rear * 100

        `drive_bias_rear` is the fraction of tractive force at this axle (1.0 for
        a RWD FSAE car). 100% anti-squat fully cancels acceleration squat.
        Returns NaN if undefined.

        REFERENCE POINT — this is what makes inboard drive different from a solid
        axle, and it used to be wrong here. With a CHASSIS-MOUNTED final drive
        the drive torque is reacted by the chassis, not by the suspension links;
        only the tractive force passes through the linkage, and it does so at
        WHEEL-CENTRE height. So the anti-squat line runs from the WHEEL CENTRE to
        the SVIC (Gillespie §7, Milliken §17) — not from the contact patch, which
        is the solid-axle/outboard-drive construction. Measuring from the patch
        instead adds the whole tyre radius (~228 mm on an FSAE car) to the
        vertical offset, which does not just inflate the number, it routinely
        flips its sign.

            tan(phi) = (z_svic - z_wc) / (x_wc - x_svic)

        SIGN: positive anti-squat needs the SVIC FORWARD of the rear wheel centre
        and ABOVE it, so the tractive reaction through the links lifts the rear.
        The offsets are signed; an SVIC on the wrong side is pro-squat and reads
        negative, as it should.

        ACCURACY OF THE WHEEL-CENTRE SHORTCUT — verified by static equilibrium,
        not by citation. Solving the upright as a rigid body (6 equations, 6 link
        unknowns) and comparing three load cases on the default geometry:

            solid axle, force at the contact patch      -40.3 %
            inboard drive, halfshaft torque modelled    +16.1 %
            wheel-centre shortcut (what this returns)   +17.1 %

        The shortcut is right to about 1 percentage point and the reference
        point is emphatically not cosmetic — patch versus wheel centre is a
        56-point swing that changes the sign. But the shortcut is EXACT only for
        a wheel with zero camber and zero scrub, because it moves the whole
        couple (wc - cp) x Fx onto the linkage, while physically only the
        component along the SPIN AXIS is reacted by the driveline. The rest is
        taken by the wheel bearings (camber term, 4.8% of the couple here) and
        by the tie rod (scrub term). At -1.5 deg camber and 9.7 mm scrub that
        leaves the shortcut ~1 pp optimistic, or about 6% relative.

        Left as the shortcut deliberately: it is the standard construction, the
        residual is small against the tyre data uncertainty this feeds, and the
        exact form needs a static solve rather than a kinematic one. Quantified
        here so nobody has to rediscover it, and pinned by
        test_anti_squat_shortcut_error_is_bounded.

        NOTE: this is the inboard-brake/inboard-drive layout (the usual FSAE
        rear). A solid axle or outboard drive reacts torque through the links and
        would use the contact-patch line; that is out of scope here and would
        mislead, so it is not approximated.
        """
        # Inboard drive: the chassis reacts the torque, so the tractive force
        # passes through the linkage at WHEEL-CENTRE height and it is the wheel
        # centre's own path that does the virtual work.
        slope = self._path_slope_xz("wheel_center", state)
        if not np.isfinite(slope):
            return 0.0
        #  SIGN OPPOSITE TO ANTI-DIVE, and this is not a convention choice.
        #  Virtual work gives anti = -Fx*S/dW with S = d(x_P)/d(q). Braking puts
        #  Fx REARWARD (+x) and traction puts it FORWARD (-x), so the same path
        #  slope produces opposite anti-effects:
        #      anti_dive  = -bias * S * L/h
        #      anti_squat = +bias * S * L/h
        #  Reusing anti-dive's -S here flipped anti-squat's sign — caught because
        #  it disagreed with adapter.py's generic solver by exactly a sign while
        #  matching in magnitude.
        tan_phi = slope
        return float(tan_phi * (wheelbase / cg_height) * drive_bias_rear * 100.0)

    def anti_lift_pct(self, cg_height: float, wheelbase: float,
                      brake_bias_rear: float = 0.40, state=None,
                      inboard_brakes: bool = False) -> float:
        """
        Rear anti-lift under braking, percent, for OUTBOARD rear brakes.

        Braking transfers load off the rear, so the rear EXTENDS; anti-lift is
        the share of that extension the links resist. With outboard brakes the
        caliper torque is reacted by the upright, so the braking force acts at
        the CONTACT PATCH and it is the patch's own path that does the virtual
        work (as for front anti-dive). Virtual work gives anti = -Fx*S/dW with
        S = d(x_cp)/d(q). Braking puts Fx rearward (+x) at both axles, but the
        load transfer has opposite sign at the rear (extension, not
        compression), so the rear result carries the OPPOSITE sign to
        anti-dive:

            anti-dive (front)  = -bias_f * S_cp * L/h * 100
            anti-lift (rear)   = +bias_r * S_cp * L/h * 100

        Positive when the side-view instant centre lies FORWARD of the rear
        contact patch and above ground. An SVIC behind the patch is PRO-lift:
        the links add to the rear rise instead of resisting it, and it reads
        negative. `brake_bias_rear` is the fraction of braking force at the
        rear axle (1 - front bias). Applying anti_dive_pct to a rear corner,
        with the front bias, is wrong in both magnitude and sign; this method
        exists so that nobody has to.

        INBOARD rear brakes (``inboard_brakes=True``: a rotor on the final drive
        or the halfshafts) react the brake torque at the chassis, exactly as an
        inboard drive reacts the drive torque, so only the braking force passes
        through the links, at WHEEL-CENTRE height: the wheel centre's path is
        the one that does the work, and anti-lift then shares anti-squat's
        reference, anti-lift = anti-squat x brake_bias_rear / drive_bias_rear.
        """
        ref = "wheel_center" if inboard_brakes else "contact_patch"
        slope = self._path_slope_xz(ref, state)
        if not np.isfinite(slope):
            return 0.0
        return float(slope * (wheelbase / cg_height) * brake_bias_rear * 100.0)

    def side_view_swing_arm_length(self, state=None) -> float:
        """Horizontal distance (mm) from contact patch to the side-view instant
        centre — the side-view swing-arm length. Long arm => little pitch
        coupling; short arm => lots.

        Sign matches anti_dive_pct: POSITIVE when the SVIC is REARWARD of the
        contact patch, which is the anti-dive sense for a front corner. (It was
        previously documented and returned the other way round, contradicting the
        anti-dive convention it exists to explain.)"""
        svic = self._side_view_swing_arm(state)
        if not np.all(np.isfinite(svic)):
            return np.inf
        st = state if state is not None else self.static
        return float(svic[0] - st.contact_patch[0])
