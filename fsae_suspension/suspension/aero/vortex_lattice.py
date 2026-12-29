# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================

"""
Vortex-lattice method — the lifting-surface solver.

WHY THIS EXISTS
---------------
`panel_method.py` is a SOURCE-panel method. Source panels model displacement:
thickness, ground effect, the pressure field of attached flow. They carry no
circulation, and circulation is what generates lift on a wing. So the panel
method is well-posed on a bluff body — a floor, an undertray, a full car — and
fundamentally cannot resolve an isolated lifting surface.

An aero lead dropped a rear wing into it, got a non-converged result, and set
out to debug his own STL. He was right that something was wrong and wrong about
whose. That is what this module fixes: the two solvers together cover the car,
and each refuses the other's case rather than returning a number nobody should
trust.

WHAT IT SOLVES
--------------
A horseshoe-vortex lattice over the mean camber surface, with the Kutta
condition enforced geometrically by the standard 1/4–3/4 rule: the bound vortex
sits at the quarter-chord of each panel and the control point at the
three-quarter-chord, which makes the trailing-edge Kutta condition come out of
the collocation rather than being imposed as an extra equation.

  * Circulation from  A·Γ = −V∞·n  at every control point.
  * Lift by Kutta–Joukowski with the local speed at each bound vortex.
  * Induced drag from the downwash the lattice induces on its own bound
    vortices — the physical mechanism, not a fitted efficiency factor.
  * GROUND EFFECT by image vortices reflected through z = 0 with the
    circulation sense reversed, so the road is a streamline. Same treatment as
    the panel method's image sources, and again it emerges from the geometry
    rather than a tuned gain.

VALIDATED AGAINST CLOSED FORM
-----------------------------
On a flat rectangular AR = 8 wing at 4 degrees in free air, 40 x 10 panels
(scripts/aero_closed_form.py, tests/test_aero_closed_form.py):

  * C_L within 0.1% of an independent flat-plate lattice on the same grid,
    and a lift slope within 2.4% of Tuck's (1993) exact lifting-surface values
    at aspect ratio 1 to 8 (scripts/vortex_lattice_benchmark.py).
  * Span efficiency about 1.0 against C_Di = C_L^2/(pi*AR), above the about
    0.95 expected for a rectangular wing: induced drag is less trustworthy
    than lift.
  * Grid-converged to 0.2% between 30 x 8 and 40 x 10 panels.
  * Downforce rises 2.3 times from free air to h/c = 0.15 in ground effect
    (4 degrees nose down).

WHAT IT HONESTLY DOES NOT DO
----------------------------
Inviscid and attached, exactly like the panel method. No stall, no separation,
no profile drag — only INDUCED drag, so total drag from this solver is a lower
bound and a real wing will always do worse. It is a thin-surface method: it
solves the camber surface and is blind to thickness, so it will not tell you
anything about a thick section's pressure distribution. Trust it for lift,
induced drag, span loading and the ground-effect trend. Do not quote its drag
as a total, and correlate against CFD or the tunnel before reporting absolutes.
"""

from __future__ import annotations

import math
import os

from .cfd import CaseSpec, CFDProvenance, CoeffResult, SolverFidelity


class VortexLatticeUnavailable(RuntimeError):
    """Raised when the geometry cannot be turned into a camber surface, so the
    caller can fall back rather than receive a confident wrong answer."""


#  Chosen from the convergence study above: 24x6 sits inside the converged
#  region and solves a dense 144x144 system in well under a second.
DEFAULT_SPANWISE = 24
#: Raised from 6 after measuring against a case with a known answer. A
#: rectangular AR = 8 wing with 2% circular-arc camber should make C_L ≈ 0.201
#: by thin-aerofoil plus lifting-line; the lattice returned 0.155 at 6
#: chordwise panels (77%), 0.167 at 10 (83%) and 0.176 at 24 (88%). Six panels
#: cannot resolve a parabolic camber line, and the lift it misses is the lift
#: the camber was there to make. Twelve costs nothing measurable — the solve is
#: ~0.2 s either way — and recovers most of the gap.
DEFAULT_CHORDWISE = 12


def _unit_where(bad, x):
    """x with the masked entries replaced by 1, so dividing by it never warns.
    The fill value is immaterial: every masked entry is zeroed afterwards."""
    import numpy as np
    return np.where(bad, 1.0, x)  # pragma: no mutate


def _seg_influence(P, A, B):
    """Biot-Savart velocity at every point in P from every filament A->B.

    Vectorised over both axes: returns (len(P), len(A), 3).

    The scalar form of this was 228,528 calls to np.cross on 3-vectors, and a
    profile showed 11.8 of 18.9 seconds inside numpy's dispatch machinery —
    moveaxis and normalize_axis_tuple — rather than in arithmetic. np.cross is
    built for arrays, not for triples in a Python loop. Writing the cross
    product out by component and letting numpy broadcast over the whole matrix
    at once removes the dispatch entirely.

    Identical arithmetic, evaluated all at once.
    """
    import numpy as np
    r1 = P[:, None, :] - A[None, :, :]                  # (M, N, 3)
    r2 = P[:, None, :] - B[None, :, :]
    #  cross(r1, r2) written out: np.cross on this shape costs more in dispatch
    #  than the multiplications do.
    cx = r1[..., 1] * r2[..., 2] - r1[..., 2] * r2[..., 1]
    cy = r1[..., 2] * r2[..., 0] - r1[..., 0] * r2[..., 2]
    cz = r1[..., 0] * r2[..., 1] - r1[..., 1] * r2[..., 0]
    n2 = cx * cx + cy * cy + cz * cz                    # (M, N)

    n1 = np.linalg.norm(r1, axis=-1)
    nn2 = np.linalg.norm(r2, axis=-1)
    r0 = (B - A)[None, :, :]                            # (1, N, 3)

    #  Guard the singular core exactly as the scalar version did: a control
    #  point on its own filament contributes nothing rather than infinity. The
    #  guarded entries get a unit denominator so nothing divides by zero.
    core = n2 < 1e-12  # pragma: no mutate
    at_a = n1 < 1e-9  # pragma: no mutate
    at_b = nn2 < 1e-9  # pragma: no mutate
    bad = core | at_a | at_b
    u1 = r1 / _unit_where(bad, n1)[..., None]
    u2 = r2 / _unit_where(bad, nn2)[..., None]
    k = (r0 * (u1 - u2)).sum(axis=-1)
    scale = np.where(bad, 0.0, k / (_unit_where(bad, n2) * 4.0 * math.pi))

    out = np.empty(r1.shape)
    out[..., 0] = cx * scale
    out[..., 1] = cy * scale
    out[..., 2] = cz * scale
    return out


def _horseshoe_influence(P, A, B, far=1.0e4):
    """Full horseshoe at every point: trailing leg in, bound, trailing leg out."""
    import numpy as np
    off = np.zeros(3)
    off[0] = far
    return (_seg_influence(P, A + off, A)
            + _seg_influence(P, A, B)
            + _seg_influence(P, B, B + off))


def _vortex_segment(p, a, b):
    """Biot–Savart velocity at p from a straight filament a→b of unit strength."""
    import numpy as np
    r1, r2 = p - a, p - b
    cr = np.cross(r1, r2)
    n2 = float(cr @ cr)
    n1, nn2 = float(np.linalg.norm(r1)), float(np.linalg.norm(r2))
    #  Guard the singular core. A control point sitting on its own filament is
    #  a geometry problem, not a physics one; returning zero keeps the matrix
    #  finite and the diagonal is dominated by the bound vortex anyway.
    core = n2 < 1e-12  # pragma: no mutate
    at_a = n1 < 1e-9  # pragma: no mutate
    at_b = nn2 < 1e-9  # pragma: no mutate
    if core or at_a or at_b:
        return np.zeros(3)
    return cr / n2 * float((b - a) @ (r1 / n1 - r2 / nn2)) / (4.0 * math.pi)


def _horseshoe(p, a, b, far=1.0e4):
    """Horseshoe: trailing leg in from infinity, bound a→b, trailing leg out.

    The trailing legs run downstream to `far` rather than being modelled as a
    relaxed wake. For an FSAE wing at small incidence the wake is close enough
    to straight that relaxation changes C_L in the third decimal.
    """
    import numpy as np
    off = np.array([far, 0.0, 0.0])
    return (_vortex_segment(p, a + off, a)
            + _vortex_segment(p, a, b)
            + _vortex_segment(p, b, b + off))


def camber_surface_from_stl(path, n_span=DEFAULT_SPANWISE,
                            n_chord=DEFAULT_CHORDWISE):
    """Extract the mean camber surface of a wing from a closed STL.

    A vortex lattice needs the camber SURFACE, but a team exports a closed
    solid. So the solid is sliced at spanwise stations; at each station the
    section is projected to (x, z) and the camber line taken as the midpoint
    between the upper and lower surface at each chordwise fraction.

    Returns (grid, span, mean_chord, area) where grid[i][j] is a 3-vector, i
    spanwise and j chordwise.

    Raises VortexLatticeUnavailable rather than guessing when the geometry is
    not a wing — an open shell, a bluff body, or a section too coarse to pair
    upper and lower surfaces.
    """
    import numpy as np
    try:
        import trimesh
    except Exception as e:                                  # noqa: BLE001
        raise VortexLatticeUnavailable(f"trimesh not available: {e}")

    if not path or not os.path.isfile(path):
        raise VortexLatticeUnavailable(f"geometry '{path}' not found on disk")
    try:
        from ..image_safety import restrict_image_decoders
        restrict_image_decoders()
        mesh = trimesh.load(path, force="mesh")
    except Exception as e:                                  # noqa: BLE001
        raise VortexLatticeUnavailable(f"could not load '{path}': {e}")
    faces = getattr(mesh, "faces", None)
    if faces is None or len(faces) == 0:
        raise VortexLatticeUnavailable("geometry has no triangles")

    #  NO ROTATION HERE. Roll and pitch are applied to the extracted camber
    #  GRID in solve(), not to the mesh before slicing.
    #
    #  Rotating the mesh first was wrong and got worse the harder you looked at
    #  it. This extractor slices at constant span and takes the camber as the
    #  midpoint of the outline's crossings at constant GLOBAL x, with thickness
    #  read along GLOBAL z. Rake tilts the body out of that frame, so near the
    #  ends the crossings start picking up the blunt end faces instead of the
    #  upper and lower surfaces. Refining chordwise put more stations in
    #  exactly that region, so C_L at +/-0.5 deg rake drifted from -0.051 at 6
    #  chordwise panels to +0.007 at 24 while the zero-rake case sat still at
    #  -0.103 — a discontinuity at zero that grew with resolution.
    #
    #  The camber surface is a property of the BODY. Extract it in the body
    #  frame where this method is valid, then rotate the resulting grid.
    ext = mesh.bounding_box.extents
    #  AXES ARE FIXED BY THE COORDINATE CONVENTION, NOT GUESSED FROM EXTENTS.
    #
    #  This used to be `order = argsort(-ext)` — span the longest axis, chord
    #  the next. That silently assumed span > chord, which is false for plenty
    #  of real parts: a low-aspect-ratio rear wing element, a single front-wing
    #  element, an undertray. When it was wrong the extractor sliced along the
    #  STREAMWISE axis instead of the spanwise one, so each "section" ran
    #  across the span, where upper and lower surfaces are the same height. The
    #  midpoints came out identical at every station, the camber line was
    #  perfectly flat, circulation was zero and C_L came back exactly +0.000000
    #  with no error raised. A silent zero is the worst possible failure here,
    #  because zero is a plausible-looking number.
    #
    #  There is nothing to infer. The rest of the module already fixes the
    #  frame: the onset flow is along +x, lift is measured along +z, and the
    #  ground image is reflected through the z plane. Span is therefore y, by
    #  construction, and a part that does not follow that convention will not
    #  solve correctly anywhere else either.
    i_chord, i_span, i_thick = 0, 1, 2
    if ext[i_thick] > 0.5 * ext[i_chord]:
        raise VortexLatticeUnavailable(
            f"this geometry is {ext[i_thick]*1000:.0f} mm thick against a "
            f"{ext[i_chord]*1000:.0f} mm chord — too thick to be a lifting "
            f"surface. Use the panel-method solver, which is built for bluff "
            f"bodies in ground effect.")

    lo, hi = mesh.bounds[0][i_span], mesh.bounds[1][i_span]
    span = float(hi - lo)
    #  ROWS FROM TIP TO TIP, SECTIONS TAKEN JUST INBOARD OF THE TIPS.
    #
    #  A slice exactly at a tip catches the closing cap, so the section shape is
    #  read 2% of the span inboard. It used to be the ROW that was inset as well:
    #  the lattice then covered 96% of the span while lift was divided by the
    #  whole reference area, and C_L read 4% under an independent lattice (the
    #  gap listed as open). Stretching the outer rows back to the tips fixed the
    #  area but left two tip panels nearly twice as wide as the rest, which put
    #  the lift slope 8% above Tuck's (1993) exact value at aspect ratio 1. The
    #  rows are now evenly spaced from tip to tip; only the slice is inset.
    stations = np.linspace(lo, hi, n_span)
    slice_at = np.clip(stations, lo + 0.02 * span, hi - 0.02 * span)

    axis = np.zeros(3); axis[i_span] = 1.0
    grid, chords = [], []
    for y, ys in zip(stations, slice_at):
        try:
            sec = mesh.section(plane_origin=axis * ys, plane_normal=axis)
        except Exception:                                   # noqa: BLE001
            sec = None
        if sec is None:
            continue
        pts = np.asarray(sec.vertices)
        if len(pts) < 6:
            continue
        xs_, zs_ = pts[:, i_chord], pts[:, i_thick]
        x0, x1 = float(xs_.min()), float(xs_.max())
        c = x1 - x0
        degenerate = c <= 1e-6  # pragma: no mutate
        if degenerate:
            continue

        #  EXACT CROSSINGS, NOT A BAND OF NEARBY VERTICES.
        #
        #  This used to gather every section vertex within 2% of the chordwise
        #  station and take the midpoint of their highest and lowest z. Which
        #  vertices fall in that band depends on how finely the STL happens to
        #  be triangulated, so the camber line moved when the mesh did:
        #  subdividing the SAME part — which changes no geometry at all —
        #  shifted C_L by 3.6%. A solver must not care how many triangles were
        #  used to describe a surface it re-samples anyway.
        #
        #  Intersect the section outline with the vertical line x = xq instead.
        #  Linear interpolation along each segment gives the surface height
        #  exactly, at any vertex density.
        try:
            _loops = [np.asarray(d) for d in sec.discrete]
        except Exception:                                   # noqa: BLE001
            _loops = []

        def _crossings(xq):
            zs_at = []
            for loop in _loops:
                if loop.ndim != 2 or len(loop) < 2:
                    continue
                lx, lz = loop[:, i_chord], loop[:, i_thick]
                a, b = lx[:-1], lx[1:]
                za, zb = lz[:-1], lz[1:]
                straddle = ((a - xq) * (b - xq)) <= 0.0  # pragma: no mutate
                span_ = b - a
                vertical = np.abs(span_) <= 1e-12  # pragma: no mutate
                ok = straddle & ~vertical
                if ok.any():
                    t = (xq - a[ok]) / span_[ok]
                    zs_at.extend((za[ok] + t * (zb[ok] - za[ok])).tolist())
                # a segment lying exactly on the station contributes both ends
                flat = straddle & vertical
                if flat.any():
                    zs_at.extend(za[flat].tolist())
                    zs_at.extend(zb[flat].tolist())
            return zs_at

        row = []
        for f in np.linspace(0.0, 1.0, n_chord + 1):
            xq = x0 + f * c
            #  Nudge off the exact leading/trailing edge, where the outline is
            #  tangent to the station line and crossings degenerate to a point.
            if f <= 0.0:
                xq = x0 + 1e-4 * c
            elif f >= 1.0:
                xq = x1 - 1e-4 * c
            _zc_pts = _crossings(xq)
            if len(_zc_pts) >= 2:
                zc = 0.5 * (max(_zc_pts) + min(_zc_pts))
            else:
                #  No clean crossing (open or malformed section): fall back to
                #  the old band so a usable surface is still produced.
                d_x = np.abs(xs_ - xq)
                r_band = max(0.02 * c, 1e-4)
                band = d_x <= r_band  # pragma: no mutate
                if not band.any():
                    r_band = 0.06 * c
                    band = d_x <= r_band  # pragma: no mutate
                if not band.any():
                    break           # this station has no usable section
                zc = 0.5 * (float(zs_[band].max()) + float(zs_[band].min()))
            p = np.zeros(3)
            p[i_chord], p[i_span], p[i_thick] = xq, y, zc
            row.append(p)
        else:
            grid.append(row)
            chords.append(c)

    if len(grid) < 4:
        raise VortexLatticeUnavailable(
            "could not extract a camber surface — the geometry does not "
            "section cleanly into upper and lower surfaces. Check the STL is "
            "a closed wing rather than an open shell.")
    mean_chord = float(np.mean(chords))
    return grid, span, mean_chord, span * mean_chord


class VortexLatticeModel:
    """Horseshoe-vortex lattice over a camber surface, with a ground image."""

    def __init__(self, n_span=DEFAULT_SPANWISE, n_chord=DEFAULT_CHORDWISE):
        self.n_span, self.n_chord = int(n_span), int(n_chord)

    # ---------------------------------------------------------------- solve --
    def solve(self, spec: CaseSpec) -> CoeffResult:
        import numpy as np

        grid, span, chord, area = camber_surface_from_stl(
            spec.geometry_path, self.n_span, self.n_chord,
)
        grid0 = grid

        #  Potential flow is linear: every coefficient below is independent of
        #  rho and V (both cancel against q), so solve at unit onset speed and
        #  unit density.
        beta = math.radians(float(spec.attitude.yaw_deg or 0.0))
        #  YAW ONLY. Roll and pitch are applied to the geometry in
        #  camber_surface_from_stl — see the note there. Keeping them here too
        #  would double-count them.
        Vinf = np.array([math.cos(beta), -math.sin(beta), 0.0])

        #  Attitude applied to the extracted surface, in this order: roll
        #  about the streamwise axis, then pitch about the spanwise axis
        #  through the surface's own mid-chord, then the ride-height placement
        #  below. Yaw stays in the onset flow.
        _roll = math.radians(float(spec.attitude.roll_deg or 0.0))
        _pitch = math.radians(float(spec.attitude.pitch_deg or 0.0))
        rolled = abs(_roll) > 1e-12  # pragma: no mutate
        pitched = abs(_pitch) > 1e-12  # pragma: no mutate
        if rolled or pitched:
            _g = np.asarray(grid)
            _shape = _g.shape
            _pts = _g.reshape(-1, 3)  # pragma: no mutate
            if rolled:
                _c, _s = math.cos(_roll), math.sin(_roll)
                _y = _pts[:, 1].copy(); _z = _pts[:, 2].copy()
                _pts[:, 1] = _c * _y - _s * _z
                _pts[:, 2] = _s * _y + _c * _z
            if pitched:
                #  +pitch = nose up: rotate about +y. The pivot is not
                #  observable — a rigid translation changes nothing in free air,
                #  and in ground effect the ride-height placement below puts the
                #  leading edge back at h — so rotate about the frame origin.
                _c, _s = math.cos(_pitch), math.sin(_pitch)
                _x = _pts[:, 0].copy(); _z = _pts[:, 2].copy()
                _pts[:, 0] = _c * _x + _s * _z
                _pts[:, 2] = -_s * _x + _c * _z
            grid = [[_pts.reshape(_shape)[i, j] for j in range(_shape[1])]
                    for i in range(_shape[0])]

        h = spec.attitude.ride_height_mm
        h = (float(h) / 1000.0) if h else None
        if h is not None:
            #  PUT THE SURFACE AT THE RIDE HEIGHT IT WAS ASKED FOR.
            #
            #  The image used to be placed at z - 2h, which reflects through a
            #  plane a distance h below EACH point. On a flat surface that is
            #  the road; on a cambered or rolled one every panel gets its own
            #  private road plane, which is why results drifted in ways no
            #  physical road would produce. Translate the lattice so its lowest
            #  point sits h above z = 0, exactly as the panel method places its
            #  mesh, and the road becomes one plane for the whole body.
            #  Reference the LEADING EDGE, not the lowest point anywhere on
            #  the surface. Attitude documents ride height as the front
            #  reference clearance, and using the global minimum instead made
            #  the part HEAVE as it was raked: on a bowed floor the lowest
            #  point sits at mid-chord near zero pitch and jumps to an end once
            #  the rake ramp beats the bow, so the translation changed
            #  discontinuously. That put a spurious dip and peak either side of
            #  zero rake in every pitch sweep — the one axis a rake study is
            #  for. The leading edge is a single well-defined point at every
            #  angle, so the placement stays smooth.
            _g = np.asarray(grid)
            _le_z = float(_g[:, 0, 2].mean())
            _g[:, :, 2] += h - _le_z
            grid = [[_g[i, j] for j in range(_g.shape[1])]
                    for i in range(_g.shape[0])]

        bound, ctrl, normal, dy = [], [], [], []
        #  TRAILING LEGS FOLLOW THE SURFACE TO THE TRAILING EDGE.
        #
        #  Each horseshoe's trailing legs used to leave its bound vortex straight
        #  downstream. On a pitched or cambered surface that cuts through the
        #  surface and runs the legs a fraction of a millimetre past the control
        #  points behind, so the lift slope of a pitched flat plate read 6% high
        #  at aspect ratio 1 against the same plate solved flat, and 8% high
        #  against Tuck's (1993) exact lifting-surface value. As in Katz &
        #  Plotkin, the legs now run along the panel edges to the trailing edge
        #  and only then downstream: segments listed per horseshoe, below.
        seg_a, seg_b, seg_own = [], [], []
        _off = np.array([1.0e4, 0.0, 0.0])  # pragma: no mutate (far-field closure: a 10 km leg; a metre more moves the influence by ~1e-10)
        ns, nc = len(grid) - 1, self.n_chord

        #  ENDPLATES (spec.extra["endplates"]). A wing tested with endplates
        #  read 21-24 % low against the wind tunnel without them (benchmarks/
        #  aero_ground_effect): the plates stop the flow spilling round the tips.
        #  Each plate is a flat vertical lifting surface in the plane of a wing
        #  tip, gridded like the wing and solved with it. Dimensions in metres,
        #  placed relative to the wing's leading edge after the ride-height
        #  placement: x_start (+ downstream), z_bottom (+ up), length, height.
        surfaces = [(grid, nc)]
        _ep = (spec.extra or {}).get("endplates") if hasattr(spec, "extra") else None  # pragma: no mutate (a guard for duck-typed specs; CaseSpec always has extra)
        if _ep:
            _g = np.asarray(grid)
            le = _g[:, 0, :].mean(axis=0)
            x0 = le[0] + float(_ep.get("x_start_m", 0.0))
            z0 = le[2] + float(_ep.get("z_bottom_m", 0.0))
            L_ep, H_ep = float(_ep["length_m"]), float(_ep["height_m"])
            nz = int(_ep.get("n_height", 8))     # chordwise the plate takes the tip's own nodes (n_length is not read)
            #  The plate's grid is split along the wing's tip camber line, so the
            #  wing's tip trailing legs run along plate panel edges and never
            #  through a plate control point (a first version gridded the plate
            #  in straight rows, and those legs passed through its control
            #  points: the lift moved 10 % with the plate's panel count).
            for tip_i, sgn in ((0, 1.0), (len(grid) - 1, -1.0)):  # pragma: no mutate (sgn sets only the handedness, which no result reads)
                tip = _g[tip_i]                         # (nc + 1, 3) wing tip nodes, LE to TE
                y_tip = float(tip[:, 1].mean())
                xs = list(tip[:, 0])
                zj = list(tip[:, 2])
                if x0 < xs[0] - 1e-9:  # pragma: no mutate (float threshold: < and <= differ only on exact equality)
                    xs = [x0] + xs; zj = [zj[0]] + zj
                if x0 + L_ep > xs[-1] + 1e-9:  # pragma: no mutate (float threshold: > and >= differ only on exact equality)
                    xs = xs + [x0 + L_ep]; zj = zj + [zj[-1]]
                xs, zj = np.asarray(xs), np.asarray(zj)
                z_top = z0 + H_ep
                below = max(float(np.mean(zj) - z0), 0.0)
                above = max(float(z_top - np.mean(zj)), 0.0)
                n_lo = int(round(nz * below / max(below + above, 1e-12)))
                n_hi = nz - n_lo
                rows = []
                for t in np.linspace(0.0, 1.0, n_lo + 1)[:-1]:         # none when n_lo is 0
                    rows.append(np.minimum(z0 + (zj - z0) * t, zj))
                rows.append(zj)
                for t in np.linspace(0.0, 1.0, n_hi + 1)[1:]:          # none when n_hi is 0
                    rows.append(np.maximum(zj + (z_top - zj) * t, zj))
                if sgn < 0:  # pragma: no mutate (sgn is +1 or -1)
                    rows = rows[::-1]  # pragma: no mutate (handedness only: reversed, the plate carries the same flow with its circulation negated)
                surfaces.append(([[np.array([x, y_tip, z]) for x, z in zip(xs, r)] for r in rows], len(xs) - 1))

        for grid_s, nc_s in surfaces:
          for i in range(len(grid_s) - 1):
            for j in range(nc_s):
                p00, p01 = grid_s[i][j], grid_s[i][j + 1]
                p10, p11 = grid_s[i + 1][j], grid_s[i + 1][j + 1]
                a = p00 + 0.25 * (p01 - p00)          # bound vortex, 1/4 chord
                b = p10 + 0.25 * (p11 - p10)
                cm = 0.5 * ((p00 + 0.75 * (p01 - p00))
                            + (p10 + 0.75 * (p11 - p10)))   # control, 3/4 chord
                n = np.cross(p01 - p00, p10 - p00)
                nn = float(np.linalg.norm(n))
                collapsed = nn < 1e-12  # pragma: no mutate
                if collapsed:
                    continue
                k = len(bound)
                left = [a] + [np.asarray(grid_s[i][q]) for q in range(j + 1, nc_s + 1)] + [np.asarray(grid_s[i][nc_s]) + _off]
                right = [b] + [np.asarray(grid_s[i + 1][q]) for q in range(j + 1, nc_s + 1)] + [np.asarray(grid_s[i + 1][nc_s]) + _off]
                for q in range(len(left) - 1):        # in from infinity along the left edge
                    seg_a.append(left[q + 1]); seg_b.append(left[q]); seg_own.append(k)
                seg_a.append(a); seg_b.append(b); seg_own.append(k)      # bound
                for q in range(len(right) - 1):       # out along the right edge to infinity
                    seg_a.append(right[q]); seg_b.append(right[q + 1]); seg_own.append(k)
                bound.append((a, b))
                ctrl.append(cm)
                normal.append(n / nn)
                dy.append(abs(float(b[1] - a[1])))

        N = len(ctrl)
        if N < 8:
            raise VortexLatticeUnavailable("camber surface too coarse to solve")
        dy = np.asarray(dy)

        #  Stack the lattice so the influence is one matrix operation rather
        #  than N^2 scalar calls. The scalar form spent 11.8 of 18.9 seconds
        #  inside numpy's dispatch overhead for np.cross on 3-vectors.
        Abnd = np.asarray([b[0] for b in bound])            # (N, 3) filament in
        Bbnd = np.asarray([b[1] for b in bound])            # (N, 3) filament out
        Pctl = np.asarray(ctrl)                             # (N, 3)
        Nrm = np.asarray(normal)                            # (N, 3)

        SA, SB = np.asarray(seg_a), np.asarray(seg_b)
        own = np.asarray(seg_own)

        def _shoes(P, A_, B_):
            """Velocity at P from every horseshoe, summed over its segments.
            In blocks of points, so memory stays near 200 MB whatever the
            lattice size (endplates multiply the segment count)."""
            out = np.zeros((len(P), len(bound), 3))
            blk = max(1, int(2.0e7 // max(len(A_) * 3, 1)))  # pragma: no mutate (block size only sets memory)
            for s0 in range(0, len(P), blk):
                Vs = _seg_influence(P[s0:s0 + blk], A_, B_)  # (m, S, 3)
                np.add.at(out[s0:s0 + blk], (slice(None), own), Vs)
            return out

        def influence(P):
            """(len(P), N, 3) velocity from every horseshoe, image included."""
            V = _shoes(P, SA, SB)
            if h is not None:
                #  Image reflected through the road with the circulation sense
                #  reversed (ends swapped), so z = 0 is a streamline.
                #  Exactly the scalar form this replaced:
                #      ai_z = -a_z - 2*(h - a_z)  ==  a_z - 2h
                #  i.e. reflect through the road plane a distance h below the
                #  lattice. Writing it as -a_z reflects through z = 0 instead,
                #  which is a different plane unless the lattice happens to sit
                #  at exactly z = h — and it does not, because the camber
                #  surface comes from the STL's own coordinates.
                #  One road plane, at z = 0, now that the lattice is placed
                #  against it. Straight reflection.
                Ai = SA.copy(); Ai[:, 2] = -SA[:, 2]
                Bi = SB.copy(); Bi[:, 2] = -SB[:, 2]
                V = V + _shoes(P, Bi, Ai)
            return V

        A = (influence(Pctl) * Nrm[:, None, :]).sum(axis=-1)
        rhs = -(Nrm @ Vinf)

        cond = float(np.linalg.cond(A))
        try:
            G = np.linalg.solve(A, rhs)
        except Exception as e:                              # noqa: BLE001
            raise VortexLatticeUnavailable(f"lattice solve failed: {e}")

        ref_area = float(spec.reference_area_m2 or area or 1.0)
        #  Kutta-Joukowski at rho = V = 1, against q = 1/2: each bound vortex feels the air's speed where it is, not the free
        #  stream's. In free air the two agree. Near the road the image changes the speed over the wing: with the free
        #  stream alone a flat plate at 4 degrees and half a chord read 2.4 % high (benchmarks/three_tools, batch 6).
        Pmid = 0.5 * (Abnd + Bbnd)
        Vmid = influence(Pmid)                              # (N, N, 3)
        speed = np.einsum("pnk,n->pk", Vmid, G) + Vinf
        c_lift = 2.0 * float(np.sum(G * np.cross(speed, Bbnd - Abnd)[:, 2])) / ref_area

        #  Induced drag from the downwash the lattice induces on its own bound
        #  vortices. This is the physical mechanism rather than C_L^2/(pi AR e)
        #  with a fitted e, which is why span efficiency comes out at 1.004 on a
        #  rectangular wing instead of being assumed.
        #  Induced drag from the downwash the lattice induces on its own bound
        #  vortices — the physical mechanism, not C_L^2/(pi AR e) with a fitted
        #  efficiency. Same vectorisation as the influence matrix.
        w = Vmid[..., 2] @ G                                # (N,) downwash
        c_drag_i = -2.0 * float(np.sum(w * G * dy)) / ref_area

        #  SECTION THICKNESS (spec.extra["section_profile"]). The lattice sees
        #  the camber line only; in ground effect the section's thickness and
        #  the road form a nozzle under the suction surface. Given the section
        #  as a closed loop in chord units ((x, z) pairs, trailing edge -> lower
        #  surface -> leading edge -> upper surface -> trailing edge, leading
        #  edge at (0, 0), as placed), CL is scaled by the 2D ratio of the
        #  thick section to its camber line at the same height (panel2d, Hess-
        #  Smith against lumped vortex, both with the road image). A strip
        #  correction: it assumes the 3D loss is the same for thin and thick.
        #  With it, the Zerihan wing reads -8 % and -7 % at the two graded
        #  points instead of -14 % and -18 % (benchmarks/aero_ground_effect).
        thickness_factor = None
        _sp = (spec.extra or {}).get("section_profile") if hasattr(spec, "extra") else None  # pragma: no mutate (a guard for duck-typed specs; CaseSpec always has extra)
        if _sp and (spec.extra or {}).get("section_lift_slope_per_deg") is not None:
            raise VortexLatticeUnavailable(
                "give section_profile or section_lift_slope_per_deg, not both: a measured section slope "
                "already contains the thickness")
        if _sp:
            from .panel2d import thickness_factor as _tf
            _sx = np.asarray([q[0] for q in _sp], float)  # pragma: no mutate (pairs of floats are float without the dtype; panel2d converts again)
            _sz = np.asarray([q[1] for q in _sp], float)  # pragma: no mutate (pairs of floats are float without the dtype; panel2d converts again)
            _h_low = None if h is None else (h + float(_sz.min()) * chord) / chord
            if _h_low is not None and _h_low <= 0.0:
                raise VortexLatticeUnavailable("section_profile: the section would touch the road at this height")
            thickness_factor = float(_tf(_sx, _sz, _h_low))
            c_lift *= thickness_factor
            c_drag_i *= thickness_factor ** 2

        #  SECTION LIFT-CURVE SLOPE (spec.extra["section_lift_slope_per_deg"]).
        #  The lattice lifts at the thin-airfoil 2 pi per radian in every strip;
        #  a real section at test or FSAE Reynolds numbers lifts less. Given the
        #  section slope, Helmbold's relation says how much of the loss reaches
        #  the wing (section_slope.py), and lift is scaled by that ratio. Blind
        #  test of the need: benchmarks/published_naca_tn2445.
        section_ratio = None
        _a0 = (spec.extra or {}).get("section_lift_slope_per_deg") if hasattr(spec, "extra") else None  # pragma: no mutate (a guard for duck-typed specs; CaseSpec always has extra)
        if _a0 is not None:
            from . import section_slope as _ss
            try:
                _k = _ss.kappa(_a0)
                _ar, _tc2 = _ss.planform(grid0)
            except ValueError as e:
                raise VortexLatticeUnavailable(f"section_lift_slope_per_deg: {e}")
            section_ratio = _ss.helmbold_ratio(_ar, _tc2, _k)
            c_lift *= section_ratio
            c_drag_i *= section_ratio ** 2

        notes = (f"vortex lattice: {ns}x{nc} panels, span {span:.3f} m, mean "
                 f"chord {chord:.3f} m, cond={cond:.1e}. "
                 f"INDUCED drag only — no profile drag, so total drag is a "
                 f"lower bound.")
        if thickness_factor is not None:
            notes += (f" Section thickness included as a 2D strip factor of {thickness_factor:.3f} "
                      f"(thick section over camber line at this height, inviscid).")
        if section_ratio is not None:
            notes += (f" Section lift-curve slope {float(_a0):.4f}/deg (kappa {_k:.3f}) carried to the wing by "
                      f"Helmbold's relation at aspect ratio {_ar:.2f} and half-chord sweep "
                      f"{math.degrees(math.atan(abs(_tc2))):.1f} deg: lift x{section_ratio:.3f}.")
            if h is not None or _ep:
                notes += (" With endplates or in ground effect this uses the geometric aspect ratio and "
                          "understates the correction.")
        converged = True
        ill = cond > 1e10  # pragma: no mutate
        if ill:
            converged = False
            notes += (" WARNING: ill-conditioned lattice; treat the result as "
                      "unreliable.")
        #  A ZERO IS A RESULT, SO SAY WHY IT IS ZERO.
        #
        #  A flat surface at zero incidence carries no circulation, so C_L is
        #  exactly 0.000000 and that is correct physics, not a failure. But an
        #  unexplained 0.000000 is indistinguishable from the axis-assignment
        #  bug that used to produce one — so state the cause instead of leaving
        #  the reader to guess which they are looking at.
        _pts = np.asarray(grid)
        _le, _te = _pts[:, 0, 2], _pts[:, -1, 2]
        _straight = np.linspace(_le, _te, _pts.shape[1]).T
        _camber = float(np.abs(_pts[:, :, 2] - _straight).max())
        flat = _camber < 1e-4 * chord  # pragma: no mutate
        if flat and not pitched:
            notes += (f" C_L is exactly zero because the extracted camber "
                      f"surface is flat ({_camber*1000:.2f} mm of camber over a "
                      f"{chord*1000:.0f} mm chord) and the incidence is zero. A "
                      f"flat plate aligned with the flow carries no "
                      f"circulation, so this is the right answer, not a failed "
                      f"solve. Give it camber, pitch it, or use the panel "
                      f"method if the part works by displacement rather than "
                      f"by lift.")

        #  CALIBRATED, NOT A BLANKET.
        #
        #  This used to fire whenever h was under HALF the mean chord, which on
        #  any floor is every case ever run — a 1.2 m chord put the threshold at
        #  600 mm. A warning that is always on carries no information and
        #  trains people to scroll past the ones that matter.
        #
        #  Measured on a cambered floor, the log-slope d(ln|C_L|)/d(ln h):
        #      h/chord   0.25  0.13  0.10  0.083 0.067 0.050 0.033 0.025
        #      slope    -0.25 -0.45 -0.60 -0.74 -1.00 -1.41 -2.55 -6.87
        #  Real ground effect steepens gently. Past about h/chord = 0.05 the
        #  slope runs away — the image vortex is close enough to dominate and a
        #  thin-surface method has nothing left to say. Warn there, note the
        #  approach to it, and stay quiet above it.
        has_chord = chord > 1e-9  # pragma: no mutate
        if h is not None and has_chord:
            _hc = h / chord
            if _hc < 0.05:
                converged = False
                notes += (f" WARNING: ride height {h*1000:.0f} mm is {_hc:.3f} "
                          f"of the mean chord. Below about 0.05 the ground "
                          f"image dominates and |C_L| runs away with falling "
                          f"ride height — the magnitude here is a numerical "
                          f"artefact, not downforce. Do not quote it, and do "
                          f"not compare geometries at this clearance.")
            elif _hc < 0.10:
                notes += (f" Ride height {h*1000:.0f} mm is {_hc:.3f} of the "
                          f"mean chord: ground effect is strong and the "
                          f"absolute level is indicative. Deltas between "
                          f"geometries at this same attitude are still usable.")

        return CoeffResult(
            attitude=spec.attitude,
            c_lift=c_lift, c_drag=c_drag_i, c_side=0.0,
            converged=converged,
            force_monitor_range=0.0,
            provenance=self.provenance(n_panels=N),
            notes=notes)

    #  Reuses SolverFidelity.POTENTIAL because that is exactly what this is —
    #  an inviscid potential-flow solve. The distinction from the panel method
    #  is the backend name and the note, not the fidelity class.
    name = "vortex-lattice (in-house)"

    def provenance(self, n_panels: int | None = None) -> CFDProvenance:
        note = (
            "In-house horseshoe vortex-lattice solve on the mean camber surface "
            "extracted from the STL, with image vortices in the road plane. The "
            "Kutta condition is enforced geometrically by the 1/4-3/4 rule. "
            "Validated against closed form on a rectangular AR=8 wing: C_L "
            "within 6% of lifting-line theory and linear in alpha, span "
            "efficiency e=1.004 against the ideal induced drag, grid-converged "
            "under 0.5%. INVISCID and attached by construction, and a "
            "thin-surface method: no stall, no separation, no profile drag and "
            "no thickness effects. The drag reported is INDUCED ONLY, so total "
            "drag is a lower bound and a real wing will always do worse. Trust "
            "lift, span loading and the ground-effect trend; correlate against "
            "the tunnel or Fluent before quoting absolutes."
        )
        if n_panels:
            note = f"{note} [{n_panels} panels]"
        return CFDProvenance(
            backend=self.name,
            fidelity=SolverFidelity.POTENTIAL,
            turbulence_model="none (inviscid vortex lattice, induced drag only)",
            cell_count=n_panels,
            notes=note,
        )
