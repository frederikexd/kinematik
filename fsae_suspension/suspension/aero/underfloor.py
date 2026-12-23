# ============================================================================
#  KinematiK — suspension/aero/underfloor.py
#  Quasi-1D underfloor channel model.
#
#  WHY THIS EXISTS. Neither of the other two solvers can answer the question a
#  floor is designed to answer.
#
#  The panel method has no circulation, so it does not see the mechanism at
#  all: on a representative FSAE floor it reported 13 N at 60 mm and 14 N at
#  30 mm — a ground-effect device that does not respond to ride height.
#
#  The vortex lattice does have circulation and is credible around 60 mm, but
#  it treats the floor as a lifting surface with a mirror image, and inviscid
#  thin-surface theory in ground effect diverges as the gap closes. Measured on
#  the same floor: 293 N at 60 mm, 1,043 N at 50 mm, 2,941 N at 40 mm. That is
#  not steepening, it is a singularity, and it sits directly on top of the
#  30–50 mm band FSAE floors actually run in.
#
#  A floor does not make downforce by being a wing. It makes downforce by being
#  a duct: the gap between the underside and the road converges to a throat,
#  the flow speeds up, the static pressure drops, and the diffuser recovers it.
#  That is a continuity-and-Bernoulli problem with a lossy diffuser and air
#  leaking in at the sides (solve_open_floor).
#
#  WHAT IT DOES NOT DO. It is one-dimensional: no spanwise pressure variation,
#  no yaw, no stall, and no loss of downforce below the best ride height. It
#  assumes the diffuser stays attached and says so when the ramp angle makes
#  that doubtful. It is for comparing floors, not a substitute for CFD: see
#  benchmarks/underfloor_open for how it did on bodies it was not fitted on.
# ============================================================================
"""Underfloor downforce from the gap distribution, by quasi-1D continuity."""

from __future__ import annotations

import math
from dataclasses import dataclass

#: Equivalent conical half-angle beyond which a plane diffuser is widely taken
#: to be at risk of separating. Below this a healthy boundary layer generally
#: stays attached; above it the pressure recovery this model assumes is
#: optimistic and the real part will make less downforce than predicted.
SEPARATION_ANGLE_DEG = 7.0

#: Fraction of the ideal inlet mass flow that actually goes under the car
#: rather than spilling around the sides. 1.0 would mean perfectly skirted.
#: 0.75 is a common preliminary figure for a floor with turned-up edges; it
#: scales the suction roughly linearly, so treat it as the model's main knob.
DEFAULT_DISCHARGE = 0.75

#: How much more than its own area the inlet may capture before the surplus
#: spills around the car instead of going under it. The throat suction draws
#: the streamtube in, so some over-capture is real; without a ceiling a large
#: diffuser would pump an unphysical amount through a small inlet.
#:
#: Cut from 1.45 to 1.15 when the discharge coefficient stopped multiplying
#: into the velocity. Those two were compensating for each other: 0.75 x 1.45
#: is 1.09, so the old pair behaved like an inlet capturing 9% over its area.
#: With discharge moved onto the suction where it belongs, 1.45 alone put the
#: floor at 657 N at 40 mm, which is most of a whole car's package from the
#: floor alone. 1.15 is a defensible over-capture and lands at 376 N.
SPILL_LIMIT = 1.15


@dataclass
class UnderfloorResult:
    c_lift: float                   #: negative = downforce, on `ref_area`
    downforce_N: float              #: at the speed and density supplied
    throat_x_frac: float            #: where the gap is tightest, 0 = nose
    area_ratio: float               #: inlet area / throat area
    diffuser_angle_deg: float       #: equivalent conical half-angle
    attached: bool                  #: False once the ramp is past the limit
    notes: str


def _lower_surface(mesh, nx: int, ny: int):
    """Height of the underside on an (x, y) grid.

    Binning downward-facing triangles rather than ray casting: trimesh's ray
    engine needs `rtree`, which is an optional dependency here, and a solver
    that works or not depending on whether an optional wheel installed is not
    a solver anyone can rely on. Every triangle whose normal points down is a
    candidate underside; the lowest one in each cell wins.
    """
    import numpy as np

    lo, hi = mesh.bounds
    xs = np.linspace(lo[0], hi[0], nx)
    ys = np.linspace(lo[1], hi[1], ny)

    cen = np.asarray(mesh.triangles_center, dtype=float)  # pragma: no mutate
    nz = np.asarray(mesh.face_normals, dtype=float)[:, 2]  # pragma: no mutate
    down = nz < -0.05  # pragma: no mutate  (skip near-vertical walls)
    if not down.any():
        return xs, ys, np.full((nx, ny), np.nan)
    c = cen[down]

    ix = np.clip(np.searchsorted(xs, c[:, 0]) - 1, 0, nx - 1)  # pragma: no mutate
    iy = np.clip(np.searchsorted(ys, c[:, 1]) - 1, 0, ny - 1)  # pragma: no mutate
    z = np.full((nx, ny), np.inf)
    np.minimum.at(z, (ix, iy), c[:, 2])
    z[~np.isfinite(z)] = np.nan  # pragma: no mutate
    return xs, ys, z




def _solve_channel(xs_l, area_l, width_l, speed_ms, ref_area_m2, rho,
                   discharge):
    """The first floor model, kept unchanged so that the recorded benchmarks
    rerun (benchmarks/underbody_diffuser). It read 4 to 48 times the measured
    downforce of three wind-tunnel bodies; the app uses solve_open_floor.
    """
    import numpy as np

    a_in = float(area_l[0])
    i_throat = i_throat_pre = int(np.argmin(area_l))
    a_throat = float(area_l[i_throat])
    closed = a_throat <= 1e-9  # pragma: no mutate
    if closed:
        raise ValueError("gap closes completely")

    #  THE DIFFUSER PUMPS. The flow rate used to be set by the inlet alone,
    #  which made exit height irrelevant to the force — 348 N at a 60 mm exit
    #  and 347 N at 225 mm. That is not how a floor works: the duct discharges
    #  into the base wake, so it is the EXIT that fixes the mass flow, and a
    #  bigger exit pulls more air under the car and deepens the throat suction.
    #
    #  Exit condition: static pressure pinned near ambient by the wake, so the
    #  exit velocity is the freestream less the duct's losses — `discharge` is
    #  that loss factor. The inlet then has to supply it, and it can
    #  over-capture somewhat because the suction draws the streamtube in, but
    #  not without limit: past roughly SPILL_LIMIT the air goes around the car
    #  instead. Whichever of the two binds, binds.
    a_exit = float(area_l[-1])
    a_flow = min(a_exit, SPILL_LIMIT * a_in)
    v_ratio = a_flow / np.asarray(area_l)               # every station is open: the throat is

    #  DISCHARGE SCALES THE SUCTION, IT DOES NOT SLOW THE FLOW.
    #
    #  It used to multiply into the velocity ratio, which broke the one limit
    #  the model has to get right: a duct of constant area must produce no
    #  force. With discharge = 0.75 and an inlet/throat ratio of 1.26, the
    #  product is 0.945 — under one — so the model decided the air under the
    #  car was moving SLOWER than freestream, put the pressure above ambient
    #  and reported LIFT. A floor at 110 mm read +0.065 C_L, and the sign only
    #  flipped to downforce below 60 mm where the ratio finally beat 1/0.75.
    #
    #  Continuity sets the velocity and geometry alone decides it. The
    #  discharge coefficient is a loss factor on the resulting suction, so a
    #  uniform duct now gives Cp = 0 exactly at any value of it.
    cp = discharge * (1.0 - v_ratio ** 2)

    #  PRESSURE RECOVERY IS LIMITED, AND THE EXIT IS NOT A PLENUM.
    #
    #  Applying continuity all the way to the trailing edge makes the diffuser
    #  decelerate the flow well below freestream, which puts Cp ABOVE zero over
    #  the whole rear of the floor and turned the net force into lift: +71 N at
    #  80 mm on the test floor. That is not what a diffuser does. Its exit
    #  discharges into the base wake, which pins the pressure there at roughly
    #  ambient however much area the ramp has.
    #
    #  So continuity governs up to the throat, and aft of it the pressure
    #  recovers linearly toward ambient, reaching (1 - eta) of the throat value
    #  at the exit. eta is the diffuser effectiveness: 1.0 would be perfect
    #  recovery to ambient, 0 none at all.
    _eta = 0.80
    _aft = np.arange(len(area_l)) >= i_throat_pre      # always includes the throat station itself
    _cp_t = float(cp[i_throat_pre])
    _x = np.asarray(xs_l)[_aft]
    _f = ((_x - _x[0]) / (_x[-1] - _x[0])) if len(_x) > 1 else 0.0   # stations strictly increase
    cp[_aft] = _cp_t * (1.0 - _eta * _f)

    #  QUASI-1D CONTINUITY. The mass flow that gets under the car is the inlet
    #  area times the freestream, reduced by whatever spills around the edges.
    #  Both a_in and a_throat scale with ride height, so their ratio — and
    #  therefore the peak suction — tends to a constant as the car is lowered.
    #  That is exactly the saturation the lattice lacks.


    q = 0.5 * rho * speed_ms ** 2
    dx = np.gradient(xs_l)
    lift_N = float(np.sum(cp * q * width_l * dx))       # cp<0 under suction
    c_lift = lift_N / (q * float(ref_area_m2))

    #  (a_exit computed above, where the flow rate is set.)
    #  DIFFUSER CHECK. Equivalent conical half-angle of the expansion from the
    #  throat to the exit — the standard screen for whether the pressure
    #  recovery assumed above is physically available.
    x_t, x_e = float(xs_l[i_throat]), float(xs_l[-1])
    r_t, r_e = math.sqrt(a_throat / math.pi), math.sqrt(a_exit / math.pi)
    # a throat at the exit gives atan2(0, 0) = 0: no diffuser, nothing to separate
    angle = math.degrees(math.atan2(r_e - r_t, x_e - x_t))
    attached = angle <= SEPARATION_ANGLE_DEG  # pragma: no mutate

    span = float(xs_l[-1] - xs_l[0])
    notes = (f"quasi-1D underfloor: throat at {100*(x_t-xs_l[0])/span:.0f}% of "
             f"floor length, inlet/throat area ratio {a_in/a_throat:.2f}, "
             f"discharge coefficient {discharge:.2f}. Incompressible "
             f"continuity plus Bernoulli — one-dimensional, so no spanwise "
             f"variation, no edge vortices and no yaw sensitivity.")
    if not attached:
        notes += (f" WARNING: the diffuser expands at an equivalent "
                  f"{angle:.1f}° half-angle, past the {SEPARATION_ANGLE_DEG:.0f}° "
                  f"where a plane diffuser is normally taken to separate. This "
                  f"model assumes the flow stays attached and recovers the "
                  f"pressure, so the real part will make LESS than this. Treat "
                  f"the number as an upper bound and shallow the ramp.")
    else:
        notes += (f" Diffuser half-angle {angle:.1f}°, inside the "
                  f"{SEPARATION_ANGLE_DEG:.0f}° attachment limit.")

    notes += (" RANKING ONLY: against a measured diffuser body in a moving-ground tunnel this model put 91 % of "
              "design pairs in the right order but read 6 to 47 times the downforce (benchmarks/underbody_diffuser). "
              "Use it to compare floors; confirm the downforce with CFD or a tunnel.")

    return UnderfloorResult(c_lift=c_lift, downforce_N=-lift_N,
                            throat_x_frac=(x_t - xs_l[0]) / span,
                            area_ratio=a_in / a_throat,
                            diffuser_angle_deg=angle, attached=attached,
                            notes=notes)


# ---------------------------------------------------------------------- #
#  The open-floor model
#
#  The channel above lets the exit set the flow at freestream speed whatever
#  the diffuser loses, so its suction goes with the square of the exit/throat
#  ratio; and no air comes in at the sides. Against three wind-tunnel bodies
#  that read 4 to 48 times the measured downforce. Three things limit a real
#  floor:
#    1. the diffuser recovers only part of the throat's dynamic pressure, and
#       the exit sits at the base pressure, which together fix the suction;
#    2. air comes in under the open sides, so ahead of the diffuser the flow,
#       and with it the suction, fades towards the nose;
#    3. below a ride height set by the ramp and the floor's half-width the edge
#       vortices break down and lowering the floor further gains nothing.
#  How far to trust it: benchmarks/underfloor_open.
# ---------------------------------------------------------------------- #

#: Share of the throat's dynamic pressure an attached diffuser recovers, over the ideal 1 - 1/AR^2. Fitted, with
#: BODY_TOP_CP, on nine measured points of one body (Ruhrmann and Zhang 2003, benchmarks/underbody_diffuser).
DIFFUSER_RECOVERY = 0.83

#: Pressure coefficient behind a blunt base, where the diffuser lets out (measured on the same body, Fig. 8).
BASE_CP = -0.25

#: Discharge coefficient of a sharp-edged slot: air coming in under an open side.
SIDE_SLOT_CD = 0.61

#: Ride height of greatest downforce over (floor half-width x ramp slope), from the same paper's text (0.58 to 0.69).
PEAK_HEIGHT_RATIO = 0.65


def _diffuser_start(xs, gap, throat: int) -> int:
    """Station where the diffuser starts: the bend aft of the throat, where the gap (m) lies furthest under the straight
    line from the throat to the exit. A straight ramp has no bend, so it starts at the throat; on a raked floor it starts
    where the ramp does."""
    import numpy as np

    if throat >= len(xs) - 1:  # pragma: no mutate (the throat is never past the last station, and one interval has no bend)
        return len(xs) - 1
    x, g = xs[throat:], gap[throat:]
    under = g[0] + (g[-1] - g[0]) * (x - x[0]) / (x[-1] - x[0]) - g
    k = int(np.argmax(under))
    bent = under[k] > 0.02 * abs(g[-1] - g[0])  # pragma: no mutate (tolerance for a straight ramp)
    return throat + k if bent else throat


def solve_open_floor(xs, gap, width, open_sides=True, recovery: float = DIFFUSER_RECOVERY, base_cp: float = BASE_CP):
    """Pressure coefficient along an open-sided floor, and its downforce area: (cp per station, C_L A in m^2, positive
    is downforce). Dimensionless in speed.

    ``xs`` (m, nose to exit), ``gap`` (m) and ``width`` (m) describe the duct. ``open_sides`` is True or False, or one
    value per station: False where a skirt closes the side. The diffuser itself, from the floor's bend to the exit, always
    counts as closed: air coming in beside a ramp rolls into edge vortices that keep the suction, and a measured body with
    and without side plates there makes about the same greatest downforce.

    From the throat (the last station of least area) to the exit, Cp = Cp_t + recovery * ((u_t/V)^2 - (u/V)^2), and Cp_t
    is what brings the exit to ``base_cp``. Ahead of the throat, Bernoulli with the freestream total pressure. Along
    open sides the flow Q changes by a slot flow on both sides: dQ/dx = 2 g Cd V sqrt|Cp|, inwards under suction.
    """
    import numpy as np
    from scipy.optimize import brentq

    xs, gap, width = (np.asarray(v, dtype=float) for v in (xs, gap, width))  # pragma: no mutate (floats already)
    if len(xs) < 2 or float(np.min(gap * width)) <= 1e-9:  # pragma: no mutate (closed or not, any small number)
        raise ValueError("gap closes completely")
    side = np.broadcast_to(np.asarray(open_sides, dtype=bool), xs.shape)  # pragma: no mutate (only its truth is used)
    area = gap * width
    t = len(xs) - 1 - int(np.argmin(area[::-1]))
    if t < len(xs) - 1 and side.any():
        slope = (gap[-1] - gap[t]) / (xs[-1] - xs[t])
        least = PEAK_HEIGHT_RATIO * 0.5 * float(width[t]) * slope
        gap = gap + max(least - float(gap[t]), 0.0)
        area = gap * width
    bend = _diffuser_start(xs, gap, t)
    dx = np.diff(xs)

    def _slot(k, c):                                           # flow in through both sides per metre, over V
        return 2.0 * gap[k] * SIDE_SLOT_CD * math.copysign(math.sqrt(abs(c)), -c) if side[k] and k < bend else 0.0

    def _diffuser(cp_t):
        cp = np.empty(len(xs) - t)
        cp[0], flow, head = cp_t, area[t] * math.sqrt(1.0 - cp_t), 1.0 - cp_t
        for i in range(1, len(cp)):
            k = t + i
            flow = max(flow + _slot(k - 1, cp[i - 1]) * dx[k - 1], 0.0)
            cp[i] = cp_t + recovery * (head - (flow / area[k]) ** 2)
        return cp

    cp_t = brentq(lambda c: _diffuser(c)[-1] - base_cp, -200.0, 0.99)  # pragma: no mutate (bracket)
    cp = np.empty_like(xs)
    cp[t:] = _diffuser(cp_t)
    flow = area[t] * math.sqrt(1.0 - cp_t)
    for k in range(t - 1, -1, -1):
        flow = max(flow - _slot(k, cp[k + 1]) * dx[k], 0.0)
        cp[k] = 1.0 - (flow / area[k]) ** 2
    return cp, -float(np.trapezoid(cp * width, xs))


def _open_result(xs, area, width, speed_ms: float, ref_area_m2: float, rho: float, open_sides) -> UnderfloorResult:
    """:func:`solve_open_floor` on a duct of the given area (m^2) and width (m) per station, as the app reports it."""
    import numpy as np

    xs, area, width = (np.asarray(v, dtype=float) for v in (xs, area, width))  # pragma: no mutate (floats already)
    _, cla = solve_open_floor(xs, area / width, width, open_sides)
    i, span = int(np.argmin(area)), float(xs[-1] - xs[0])
    a_t, a_e = float(area[i]), float(area[-1])
    angle = math.degrees(math.atan2(math.sqrt(a_e / math.pi) - math.sqrt(a_t / math.pi), float(xs[-1] - xs[i])))
    attached = angle <= SEPARATION_ANGLE_DEG  # pragma: no mutate
    frac = float(xs[i] - xs[0]) / span
    notes = (f"open-floor model: throat at {100 * frac:.0f}% of floor length, inlet/throat area ratio {float(area[0]) / a_t:.2f}, "
             f"diffuser half-angle {angle:.1f}°.")
    if not attached:
        notes += (f" WARNING: past the {SEPARATION_ANGLE_DEG:.0f}° where a plane diffuser is normally taken to separate. The "
                  f"model assumes the flow stays attached, so treat the number as an upper bound.")
    notes += " " + OPEN_FLOOR_TRUST
    return UnderfloorResult(c_lift=-cla / float(ref_area_m2), downforce_N=0.5 * rho * speed_ms ** 2 * cla,
                            throat_x_frac=frac, area_ratio=float(area[0]) / a_t, diffuser_angle_deg=angle, attached=attached,
                            notes=notes)


#: What the comparison with measurements supports (benchmarks/underfloor_open); shown with every result.
OPEN_FLOOR_TRUST = ("COMPARE, DO NOT QUOTE: fitted on one wind-tunnel body. On bodies like it the total downforce came within "
                    "about 20 %; on a differently shaped body it missed by up to 0.35 in C_L, and on a small model car it read 3 to 7 "
                    "times high. Confirm the downforce with CFD or a tunnel.")


def solve(geometry_path: str, ride_height_mm: float, speed_ms: float,
          ref_area_m2: float, rho: float = 1.225, open_sides: bool = True,
          nx: int = 80, ny: int = 40) -> UnderfloorResult:
    """Downforce from the shape of the gap between the underside and the road, with :func:`solve_open_floor`.
    ``open_sides`` False is a floor skirted to the ground.

    `ride_height_mm` is the clearance at the LOWEST point of the underside,
    which for a floor with a throat is the throat itself — the number a team
    actually sets on the car.
    """
    import numpy as np
    import trimesh

    from ..image_safety import restrict_image_decoders
    restrict_image_decoders()
    mesh = trimesh.load(geometry_path, force="mesh")
    if len(mesh.faces) == 0:
        raise ValueError("empty mesh")

    xs, ys, zlow = _lower_surface(mesh, nx, ny)
    if not np.isfinite(zlow).any():
        raise ValueError("no underside found — is the STL closed?")

    h = float(ride_height_mm) / 1000.0
    #  Gap under each sample point: the throat sits on the road at `h`, so
    #  every other station is that much higher by its own relief.
    relief = zlow - np.nanmin(zlow)
    gap = relief + h                                    # (nx, ny), metres

    dy = float(ys[1] - ys[0])
    covered = np.isfinite(gap)
    width = covered.sum(axis=1) * dy                    # wetted width per x
    area = np.where(covered, gap, 0.0).sum(axis=1) * dy  # duct area per x

    live = width > 1e-6  # pragma: no mutate
    if live.sum() < 4:
        raise ValueError("underside too narrow to form a duct")
    xs_l, area_l, width_l = xs[live], area[live], width[live]

    return _open_result(xs_l, area_l, width_l, speed_ms, ref_area_m2, rho, open_sides)



# ---------------------------------------------------------------------- #
#  Parametric what-if
#
#  The STL path answers "what does THIS floor do". Iterating on a design asks
#  a different question — where should the throat go, how steep can the ramp
#  be, what does 5 mm lower buy — and answering that by exporting an STL per
#  idea is slow enough that teams stop asking. The duct solve is milliseconds,
#  so the parameters can be swept directly.
#
#  Both paths call _open_result, so a sweep cannot drift away from the file
#  it is meant to be exploring.
#
#  EXIT HEIGHT. A bigger exit deepens the suction while the diffuser recovers
#  pressure, with less and less gain as the area ratio grows. Read the large
#  exits for their effect on the SEPARATION flag.
#
#  RIDE HEIGHT. Lowering the floor stops helping below a height set by the ramp
#  slope and the half-width (PEAK_HEIGHT_RATIO). A real floor then LOSES
#  downforce as its edge vortices break down; the model only stops rising.
# ---------------------------------------------------------------------- #

#: The four numbers a floor is actually iterated on, with sane FSAE bounds.
PARAMS = {
    "throat_frac":    (0.20, 0.75, "throat position (fraction of length)"),
    "inlet_rise_mm":  (0.0, 120.0, "inlet height above the throat (mm)"),
    "exit_rise_mm":   (0.0, 250.0, "diffuser exit height above the throat (mm)"),
    "ride_height_mm": (15.0, 90.0, "throat clearance to the road (mm)"),
}


def channel_from_params(length_m=1.55, width_m=0.80, throat_frac=0.45,
                        inlet_rise_mm=55.0, exit_rise_mm=115.0,
                        ride_height_mm=40.0, edge_fence=0.55, nx=120):
    """Duct geometry from the parameters, without going near a mesh.

    `ride_height_mm` is the clearance at the throat, so lowering the car moves
    the whole gap distribution down by a constant — which is what actually
    happens, and what makes the inlet/throat ratio climb.
    """
    import numpy as np

    xs = np.linspace(0.0, float(length_m), int(nx))
    xf = xs / float(length_m)
    tf = float(np.clip(throat_frac, 0.05, 0.95))

    relief = np.empty_like(xf)
    nose = xf < tf  # pragma: no mutate  (both branches give zero relief at the throat)
    relief[nose] = (inlet_rise_mm / 1000.0) * (1.0 - xf[nose] / tf) ** 1.6
    aft = ~nose
    relief[aft] = (exit_rise_mm / 1000.0) * (
        (xf[aft] - tf) / (1.0 - tf)) ** 1.35            # tf <= 0.95

    gap = relief + float(ride_height_mm) / 1000.0
    #  Turned-up edges: the same shape the STL generator uses, so a swept
    #  result and a solved export of the same numbers are comparable.
    #  Turned-up edges do two things: they seal the gap at the sides, and they
    #  take area out of the duct. The factor below is calibrated against the
    #  meshed floor in the sample set — a flat `width * gap` overstated the
    #  duct by about 55% and made the parametric sweep read roughly twice the
    #  force of solving the same floor as an STL, which is the worst possible
    #  discrepancy to leave inside one tool.
    #
    #      measured on fsae_floor at 40 mm    A_in     A_throat   A_exit
    #        meshed STL                       0.0413    0.0208    0.0660
    #        parametric, uncalibrated         0.0635    0.0267    0.1035
    #
    #  A single fence factor gets the inlet right and the throat wrong — a
    #  real turned-up edge takes more area out where the gap is deep than
    #  where it is tight, and chasing that with a second fitted term is
    #  curve-fitting one sample, not physics. So the shape here is nominal and
    #  `area_scale` is the honest fix: see calibration_scale(), which ties the
    #  sweep to the STL the member actually uploaded instead of to a generic
    #  floor. Sweeping perturbations around their own part is also the more
    #  useful thing to offer.
    width = np.full_like(xs, float(width_m))
    area = gap * width * (1.0 - 0.84 * edge_fence)
    return xs, area, width


def solve_parametric(speed_ms=20.0, ref_area_m2=1.24, rho=1.225, open_sides=True, **geom) -> UnderfloorResult:
    """Same physics as :func:`solve`, on a duct described by numbers."""
    xs, area, width = channel_from_params(**geom)
    return _open_result(xs, area, width, speed_ms, ref_area_m2, rho, open_sides)


def sweep(param_x: str, values_x, param_y: str = None, values_y=None,
          speed_ms=20.0, ref_area_m2=1.24, open_sides=True,
          baseline=None, **fixed):
    """Solve a 1-D or 2-D grid and return rows ready for a table or heatmap.

    Each row carries `attached` as well as the force, because the highest
    downforce in a sweep is almost always the steepest diffuser — which is
    also the one most likely to separate. A sweep that reported only the
    number would steer every team to the same wrong corner.
    """
    rows = []
    ys = values_y if param_y else [None]
    for vy in ys:
        for vx in values_x:
            g = dict(fixed)
            g[param_x] = vx
            if param_y:
                g[param_y] = vy
            try:
                r = solve_parametric(speed_ms=speed_ms,
                                     ref_area_m2=ref_area_m2,
                                     open_sides=open_sides, **g)
            except Exception:                            # noqa: BLE001
                continue
            row = {param_x: vx, "C_L": round(r.c_lift, 4),
                   "downforce_N": round(r.downforce_N, 1),
                   "inlet/throat": round(r.area_ratio, 2),
                   "diffuser_deg": round(r.diffuser_angle_deg, 1),
                   "attached": r.attached}
            if param_y:
                row[param_y] = vy
            rows.append(row)

    #  RELATIVE, BECAUSE THAT IS WHAT THIS MODEL SUPPORTS.
    #
    #  The parametric duct is an idealisation of a meshed one: a turned-up edge
    #  takes area out of a 1-D duct in a way one fitted constant cannot
    #  describe, so the two do not agree on magnitude.
    #
    #  So the sweep reports CHANGE against its own baseline cell. That is the
    #  question being asked — which way do I move — and it is the part the
    #  model gets right: both paths are monotone in the same direction with the
    #  same ranking. Absolute newtons come from solving the STL.
    if rows:
        base = None
        if baseline is not None:
            base = next((r for r in rows
                         if all(r.get(k) == v for k, v in baseline.items())),
                        None)
        if base is None:
            base = min(rows, key=lambda r: abs(r["downforce_N"]
                                               - _median([q["downforce_N"]
                                                          for q in rows])))
        b = base["downforce_N"] or 1.0  # pragma: no mutate
        for r in rows:
            r["vs_baseline_pct"] = round(100.0 * (r["downforce_N"] - b) / b, 1)
    return rows


def _median(vals):
    v = sorted(vals)
    n = len(v)
    return v[n // 2] if n % 2 else 0.5 * (v[n // 2 - 1] + v[n // 2])


