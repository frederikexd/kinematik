# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  Module: statics_check — checks on link forces that need no solver
# ============================================================================
"""
Two checks on a corner's link forces that anyone can redo by hand, for KinematiK's own results and for a team's.

**Tie rod from the kingpin moment.** The upright meets the rest of the car at the two ball joints, the tie-rod outer
joint and the tyre. Ball joints carry no moment, so about the line through them (the kingpin axis) every wishbone
force drops out, including a pushrod or damper that rides on a wishbone. What is left is the tie rod and the loads at
the wheel, so the tie-rod force is one division:

    T = -M_k / lever,   M_k = moment of the wheel loads about the kingpin axis,
                        lever = ((tie_rod_outer - lower_ball_joint) x u_tierod) . k

with T in tension positive and u_tierod pointing from the outer joint to the inner one. A pushrod or damper mounted
on the upright does sit off the axis; then its force enters too and must be given.

**Force balance.** The forces the six links put on the upright, added to the wheel loads, must sum to zero. Given a
team's link force vectors, the residual says at once whether they solved the same wheel load (a wrong corner or an
old load case shows up here first).

Axes and units are KinematiK's: SAE corner axes (x rearward, y outboard, z up), mm, N, N*mm.
"""

from __future__ import annotations

import numpy as np

from .loadpath import WheelLoad


def _v(p) -> np.ndarray:
    return np.asarray(p, dtype=float).reshape(3)


def kingpin_axis(state) -> tuple[np.ndarray, np.ndarray]:
    """(point in mm, unit vector) of the line from the lower to the upper ball joint in this solved position."""
    lo, uo = _v(state.lower_outer), _v(state.upper_outer)
    d = uo - lo
    n = float(np.linalg.norm(d))
    if n < 1e-9:  # pragma: no mutate (float threshold)
        raise ValueError("The ball joints coincide: there is no kingpin axis.")
    return lo, d / n


def applied_moment_about_kingpin_Nmm(state, load: WheelLoad) -> float:
    """Moment (N*mm) of the wheel loads about the kingpin axis: the contact-patch force at the patch, the aligning
    torque, the shaft-reacted longitudinal force and any hub force at the wheel centre, and any hub moment."""
    lo, k = kingpin_axis(state)
    cp, wc = _v(state.contact_patch), _v(state.wheel_center)
    m = np.cross(cp - lo, [load.Fx, load.Fy, load.Fz]) + np.array([0.0, 0.0, float(load.Mz)])
    m = m + np.cross(wc - lo, np.array([float(load.Fx_wc), 0.0, 0.0]) + _v(load.F_wc_extra))
    m = m + _v(load.M_wc_extra)
    return float(np.dot(m, k))


def _lever_mm(state, outer, inner) -> float:
    lo, k = kingpin_axis(state)
    o = _v(outer)
    u = _v(inner) - o
    u = u / np.linalg.norm(u)
    return float(np.dot(np.cross(o - lo, u), k))


def tie_rod_lever_mm(kin, state) -> float:
    """Signed lever (mm) of a unit tie-rod tension about the kingpin axis."""
    return _lever_mm(state, state.tie_rod_outer, kin.hp.tie_rod_inner)


def tie_rod_from_kingpin_N(kin, state, load: WheelLoad, pushrod_N: float | None = None) -> float:
    """Tie-rod force (N, tension positive) that the kingpin moment balance requires.

    `pushrod_N` (tension positive) is needed only when the pushrod or damper is mounted on the upright; on a
    wishbone it acts through a ball joint and drops out, and it is ignored."""
    m = applied_moment_about_kingpin_Nmm(state, load)
    if getattr(kin, "_pushrod_body", None) == "upright" and state.pushrod_outer is not None:
        if pushrod_N is None:
            raise ValueError("The pushrod is on the upright, so its force enters the kingpin balance: pass pushrod_N.")
        m += float(pushrod_N) * _lever_mm(state, state.pushrod_outer, kin.actuation_inner_at(state))
    lever = tie_rod_lever_mm(kin, state)
    if abs(lever) < 1e-6:  # pragma: no mutate (float threshold)
        raise ValueError("The tie rod passes through the kingpin axis: it cannot react a steering moment.")
    return -m / lever


def check_tie_rod(kin, state, load: WheelLoad, tie_rod_N: float, pushrod_N: float | None = None,
                  rel_tol: float = 0.10, abs_tol_N: float = 100.0) -> dict:
    """Compare a tie-rod force (N, tension positive), KinematiK's or a team's, with the kingpin moment balance.

    Passes within rel_tol of the expected force or abs_tol_N, whichever is larger. Returns the expected force, the
    given one, the moment the given force reacts against the moment the loads apply, and the verdict."""
    expected = tie_rod_from_kingpin_N(kin, state, load, pushrod_N)
    tol = max(rel_tol * abs(expected), abs_tol_N)
    applied = applied_moment_about_kingpin_Nmm(state, load)
    return {
        "expected_N": expected,
        "given_N": float(tie_rod_N),
        "difference_N": float(tie_rod_N) - expected,
        "tolerance_N": tol,
        "applied_moment_Nmm": applied,
        "reacted_moment_Nmm": -float(tie_rod_N) * tie_rod_lever_mm(kin, state),
        "lever_mm": tie_rod_lever_mm(kin, state),
        "passes": abs(float(tie_rod_N) - expected) <= tol,
    }


def force_balance_residual_N(load: WheelLoad, link_forces_on_upright_N) -> np.ndarray:
    """Net force (N) on the corner: the wheel loads plus the force each link puts on it. ~0 when the link forces
    belong to this wheel load. `link_forces_on_upright_N` is an iterable of 3-vectors in the corner's axes."""
    total = _v(load.force())
    for f in link_forces_on_upright_N:
        total = total + _v(f)
    return total


LINKS = ("UF", "UR", "LF", "LR", "TR", "PR")


def check_link_forces(kin, state, load: WheelLoad, forces_N: dict, rel_tol: float = 0.10,
                      abs_tol_N: float = 100.0) -> dict:
    """Hold a set of link forces (N, tension positive, keyed UF UR LF LR TR PR), a team's or anyone's, to the two
    sums on this corner's geometry, and set KinematiK's own forces beside them.

    Returns:
      balance_N: the net force (N) that the given forces and the wheel load leave on the corner, each force taken
        along its link as KinematiK places it; balance_share is its size over the wheel load's. Exact for two-force
        links. When the pushrod rides on a wishbone away from its ball joint, that wishbone's legs also bend, so the
        axial balance is then approximate (balance_exact says which).
      tie_rod: check_tie_rod on the given tie-rod force, or None if none was given.
      links: per link, the given force, KinematiK's, and the difference (N, and % of the given force).
    """
    from .loadpath import solve_member_forces
    mf = solve_member_forces(kin, state, load)
    given = {m: float(forces_N[m]) for m in LINKS if forces_N.get(m) is not None and m in mf.axes}
    bal = force_balance_residual_N(load, [given[m] * mf.axes[m] for m in given])
    wheel = float(np.linalg.norm(_v(load.force())))
    exact = mf.model == "two-force"
    if not exact and state.pushrod_outer is not None:
        bj = _v(state.upper_outer if getattr(kin, "_pushrod_body", None) == "upper" else state.lower_outer)
        exact = float(np.linalg.norm(_v(state.pushrod_outer) - bj)) < 1.0   # pragma: no mutate (mm threshold)
    links = {}
    for m in [x for x in LINKS if x in mf.forces]:
        g, k = given.get(m), float(mf.forces[m])
        links[m] = {"given_N": g, "kinematik_N": k,
                    "difference_N": None if g is None else k - g,
                    "difference_pct": None if not g else 100.0 * (k - g) / abs(g)}
    tie = (check_tie_rod(kin, state, load, given["TR"], given.get("PR"), rel_tol, abs_tol_N)
           if "TR" in given else None)
    return {"balance_N": bal, "balance_share": float(np.linalg.norm(bal)) / wheel if wheel else 0.0,
            "balance_exact": exact, "all_links": set(given) == set(mf.axes), "tie_rod": tie, "links": links,
            "model": mf.model}


def self_check(kin, state, load: WheelLoad) -> dict:
    """Solve the corner with KinematiK and hold its tie-rod force (N) to the kingpin moment balance, to 1e-6 N."""
    from .loadpath import solve_member_forces
    mf = solve_member_forces(kin, state, load)
    return check_tie_rod(kin, state, load, mf.forces["TR"], mf.forces.get("PR"), rel_tol=1e-6, abs_tol_N=1e-6)
