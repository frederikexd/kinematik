"""Statics checks on link forces (suspension/statics_check.py): a hand-worked corner, KinematiK held to the kingpin
moment balance, and a wrong tie-rod force or a wrong wheel's forces flagged."""
from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest

from suspension import loadpath as lp
from suspension import statics_check as sc
from suspension.kinematics import Hardpoints, SuspensionKinematics


def _hand_corner():
    """Vertical kingpin through the origin, patch 50 mm outboard and 100 mm down, tie rod 100 mm behind the axis
    pointing straight inboard. Worked by hand in the docstring of test_hand_worked_braking."""
    state = SimpleNamespace(lower_outer=np.zeros(3), upper_outer=np.array([0.0, 0.0, 300.0]),
                            tie_rod_outer=np.array([100.0, 0.0, 100.0]),
                            contact_patch=np.array([0.0, 50.0, -100.0]), wheel_center=np.array([0.0, 50.0, 150.0]),
                            pushrod_outer=None)
    kin = SimpleNamespace(hp=SimpleNamespace(tie_rod_inner=np.array([100.0, -300.0, 100.0])))
    return kin, state


def test_hand_worked_braking():
    """1000 N rearward at the patch: (cp - lo) x F = (0, 50, -100) x (1000, 0, 0), z part = -50 000 N*mm. The tie rod
    lever is ((100, 0, 100) x (0, -1, 0)) . z = -100 mm, so T = -(-50 000) / (-100) = -500 N (compression)."""
    kin, st = _hand_corner()
    load = lp.WheelLoad(Fx=1000.0)
    assert sc.applied_moment_about_kingpin_Nmm(st, load) == pytest.approx(-50_000.0)
    assert sc.tie_rod_lever_mm(kin, st) == pytest.approx(-100.0)
    assert sc.tie_rod_from_kingpin_N(kin, st, load) == pytest.approx(-500.0)


def test_hand_worked_moments_and_hub_loads():
    kin, st = _hand_corner()
    # an aligning torque acts straight about the (vertical) axis
    assert sc.applied_moment_about_kingpin_Nmm(st, lp.WheelLoad(Mz=12_000.0)) == pytest.approx(12_000.0)
    # a shaft-reacted Fx sits at the wheel centre, 50 mm outboard: same lever about a vertical axis as at the patch
    assert sc.applied_moment_about_kingpin_Nmm(st, lp.WheelLoad(Fx_wc=1000.0)) == pytest.approx(-50_000.0)
    # vertical and lateral loads have no moment about a vertical axis through the patch's x
    assert sc.applied_moment_about_kingpin_Nmm(st, lp.WheelLoad(Fz=3000.0, Fy=-2000.0)) == pytest.approx(0.0)
    # a hub moment counts by its component along the axis
    assert sc.applied_moment_about_kingpin_Nmm(st, lp.WheelLoad(M_wc_extra=(5.0, 7.0, 9.0))) == pytest.approx(9.0)
    assert sc.applied_moment_about_kingpin_Nmm(st, lp.WheelLoad(F_wc_extra=(1000.0, 0.0, 0.0))) \
        == pytest.approx(-50_000.0)


def test_degenerate_geometry_is_refused():
    kin, st = _hand_corner()
    st.upper_outer = st.lower_outer.copy()
    with pytest.raises(ValueError, match="ball joints coincide"):
        sc.kingpin_axis(st)
    kin, st = _hand_corner()
    kin.hp.tie_rod_inner = np.array([0.0, 0.0, 200.0])         # inner joint on the axis: the rod points at it
    st.tie_rod_outer = np.array([0.0, 0.0, 100.0])
    with pytest.raises(ValueError, match="passes through the kingpin axis"):
        sc.tie_rod_from_kingpin_N(kin, st, lp.WheelLoad(Fx=1.0))


LOADS = [
    lp.WheelLoad(Fz=1000.0), lp.WheelLoad(Fy=-1000.0), lp.WheelLoad(Fx=1000.0), lp.WheelLoad(Fx_wc=1000.0),
    lp.WheelLoad(Mz=20_000.0), lp.WheelLoad(M_wc_extra=(15_000.0, 8_000.0, 0.0)),
    lp.WheelLoad(Fx=1129.0, Fy=-1523.0, Fz=1360.0, Mz=-23_900.0, M_wc_extra=(18_500.0, 8_700.0, 0.0)),
]


@pytest.mark.parametrize("travel", [-20.0, 0.0, 25.0])
@pytest.mark.parametrize("load", LOADS)
def test_kinematik_tie_rod_obeys_the_kingpin_balance(travel, load):
    kin = SuspensionKinematics(Hardpoints.default())
    res = sc.self_check(kin, kin.solve_at_travel(travel), load)
    assert res["passes"], res
    assert res["reacted_moment_Nmm"] == pytest.approx(res["applied_moment_Nmm"], abs=1e-3)


@pytest.mark.parametrize("attach", ["lower", "upper"])
def test_pushrod_on_a_wishbone_drops_out(attach):
    kin = SuspensionKinematics(replace(Hardpoints.default(), pushrod_attach=attach))
    st, load = kin.solve_at_travel(10.0), LOADS[-1]
    tr = lp.solve_member_forces(kin, st, load).forces["TR"]
    assert sc.tie_rod_from_kingpin_N(kin, st, load) == pytest.approx(tr, rel=1e-6)
    assert sc.tie_rod_from_kingpin_N(kin, st, load, pushrod_N=1e6) == pytest.approx(tr, rel=1e-6)   # ignored


def test_pushrod_on_the_upright_needs_its_force():
    hp = Hardpoints.default()
    hp = replace(hp, pushrod_attach="upright", pushrod_outer=hp.lower_outer + np.array([0.0, -30.0, 40.0]))
    kin = SuspensionKinematics(hp)
    st, load = kin.solve_at_travel(5.0), LOADS[-1]
    with pytest.raises(ValueError, match="pass pushrod_N"):
        sc.tie_rod_from_kingpin_N(kin, st, load)
    assert sc.self_check(kin, st, load)["passes"]


def test_a_wrong_tie_rod_force_is_flagged():
    kin = SuspensionKinematics(Hardpoints.default())
    st, load = kin.solve_at_travel(0.0), LOADS[-1]
    right = lp.solve_member_forces(kin, st, load).forces["TR"]
    assert sc.check_tie_rod(kin, st, load, right * 1.05)["passes"]          # within 10 %
    bad = sc.check_tie_rod(kin, st, load, right * 0.03)                     # a few percent of the right force
    assert not bad["passes"]
    assert bad["difference_N"] == pytest.approx(right * 0.03 - right)
    assert abs(bad["reacted_moment_Nmm"]) < 0.05 * abs(bad["applied_moment_Nmm"])


def test_force_balance_catches_the_other_wheel():
    hp = Hardpoints.default()          # pushrod on the upright: every member is two-force, so axial forces balance
    kin = SuspensionKinematics(replace(hp, pushrod_attach="upright",
                                       pushrod_outer=hp.lower_outer + np.array([0.0, -30.0, 40.0])))
    st = kin.solve_at_travel(0.0)
    outer = lp.WheelLoad(Fx=1129.0, Fy=-1523.0, Fz=1360.0)
    inner = lp.WheelLoad(Fx=1129.0, Fy=-396.0, Fz=698.0)
    mf = lp.solve_member_forces(kin, st, outer)
    assert mf.model == "two-force"
    on_upright = [mf.forces[m] * mf.axes[m] for m in ("UF", "UR", "LF", "LR", "TR", "PR")]
    assert np.linalg.norm(sc.force_balance_residual_N(outer, on_upright)) < 1e-6
    # the same forces against the other wheel's load are off by the difference between the two loads
    off = sc.force_balance_residual_N(inner, on_upright) - sc.force_balance_residual_N(outer, on_upright)
    assert off == pytest.approx(inner.force() - outer.force())


def _upright_pushrod_corner():
    hp = Hardpoints.default()
    return SuspensionKinematics(replace(hp, pushrod_attach="upright",
                                        pushrod_outer=hp.lower_outer + np.array([0.0, -30.0, 40.0])))


def test_check_link_forces_passes_kinematiks_own_forces():
    kin = _upright_pushrod_corner()
    st, load = kin.solve_at_travel(0.0), LOADS[-1]
    own = lp.solve_member_forces(kin, st, load).forces
    res = sc.check_link_forces(kin, st, load, own)
    assert res["balance_exact"] and res["all_links"]
    assert res["balance_share"] < 1e-9
    assert res["tie_rod"]["passes"]
    assert all(abs(v["difference_N"]) < 1e-6 for v in res["links"].values())


def test_check_link_forces_flags_the_other_wheel_and_a_low_tie_rod():
    kin = _upright_pushrod_corner()
    st = kin.solve_at_travel(0.0)
    outer = lp.WheelLoad(Fx=1129.0, Fy=-1523.0, Fz=1360.0, Mz=-23_900.0)
    inner = lp.WheelLoad(Fx=1129.0, Fy=-396.0, Fz=698.0, Mz=-2_400.0)
    inner_forces = lp.solve_member_forces(kin, st, inner).forces
    res = sc.check_link_forces(kin, st, outer, inner_forces)          # forces for one wheel, load of the other
    assert res["balance_share"] > 0.3
    own = dict(lp.solve_member_forces(kin, st, outer).forces)
    own["TR"] *= 0.03
    low = sc.check_link_forces(kin, st, outer, own)
    assert not low["tie_rod"]["passes"]
    assert abs(low["links"]["TR"]["difference_pct"]) == pytest.approx(100.0 * (1 / 0.03 - 1), rel=1e-9)


def test_check_link_forces_with_missing_links_and_a_bending_wishbone():
    kin = SuspensionKinematics(Hardpoints.default())                  # pushrod on the lower wishbone, off the joint
    st, load = kin.solve_at_travel(0.0), LOADS[-1]
    res = sc.check_link_forces(kin, st, load, {"UF": 100.0, "LR": -800.0, "TR": None})
    assert res["tie_rod"] is None and not res["all_links"]
    assert res["links"]["UR"]["given_N"] is None and res["links"]["UR"]["difference_pct"] is None
    assert res["model"] == "wishbone-pushrod" and not res["balance_exact"]
    near = Hardpoints.default()
    kin2 = SuspensionKinematics(replace(near, pushrod_attach="upper", pushrod_outer=near.upper_outer + 0.01))
    st2 = kin2.solve_at_travel(0.0)
    assert sc.check_link_forces(kin2, st2, load, lp.solve_member_forces(kin2, st2, load).forces)["balance_exact"]
    zero = sc.check_link_forces(kin, st, lp.WheelLoad(), {})
    assert zero["balance_share"] == 0.0
