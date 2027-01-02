"""Link loads per kN and per g (suspension/link_loads.py), on the default corner."""
from dataclasses import replace

import numpy as np
import pytest

from suspension import link_loads as ll
from suspension import loadpath as lp
from suspension.kinematics import Hardpoints, SuspensionKinematics


@pytest.fixture(scope="module")
def corner():
    kin = SuspensionKinematics(Hardpoints.default())
    return kin, ll.unit_table(kin)


def _car(**kw):
    base = dict(mass_kg=300.0, cg_height_mm=300.0, wheelbase_mm=1550.0, track_front_mm=1200.0,
                track_rear_mm=1180.0, weight_dist_front=0.46, brake_bias_front=0.62)
    base.update(kw)
    return ll.CarInputs(**base)


def test_unit_table_matches_the_solver_and_balances(corner):
    kin, tab = corner
    s = kin.solve_at_travel(0.0)
    for name, (_label, wl) in ll.UNIT_CASES.items():
        direct = lp.solve_member_forces(kin, s, wl).forces
        assert tab[name] == pytest.approx({m: direct[m] for m in tab[name]}, abs=1e-9)
        assert ll.equilibrium_imbalance(kin, wl) < 1e-6
    assert tab["_residual_N"] < 1e-6
    assert tab["_model"] in ("two-force", "wishbone-pushrod")


def test_superposition_equals_a_direct_solve(corner):
    kin, tab = corner
    wl = lp.WheelLoad(Fz=1800.0, Fy=-900.0, Fx=400.0, Fx_wc=-250.0)
    direct = lp.solve_member_forces(kin, kin.solve_at_travel(0.0), wl).forces
    got = ll.link_forces_N(tab, 1800.0, Fy_inboard_N=900.0, Fx_cp_N=400.0, Fx_wc_N=-250.0)
    assert got == pytest.approx({m: direct[m] for m in got}, abs=1e-6)


def test_aero_term_is_half_the_axle_downforce_per_wheel(corner):
    _kin, tab = corner
    aero = ll.aero_N_per_kg(tab)
    assert aero == pytest.approx(ll.link_forces_N(tab, ll.G / 2.0))


def test_alignment_turns_the_wheel_about_the_ball_joints():
    hp = replace(Hardpoints.default(), static_camber=0.0, static_toe=0.0)
    same = ll.align_hardpoints(hp)
    for k in ("wheel_center", "contact_patch", "tie_rod_outer"):
        assert np.allclose(getattr(same, k), getattr(hp, k))
    cam = ll.align_hardpoints(hp, camber_deg=-2.0)
    lo = np.asarray(hp.lower_outer)
    for k in ("wheel_center", "contact_patch"):           # a rigid turn about the lower ball joint
        assert np.linalg.norm(getattr(cam, k) - lo) == pytest.approx(np.linalg.norm(getattr(hp, k) - lo))
    assert cam.contact_patch[1] > hp.contact_patch[1]     # top in, so the bottom of the wheel moves outboard
    assert cam.wheel_center[1] < hp.wheel_center[1]       # the wheel centre sits above the lower ball joint: inboard
    assert np.allclose(cam.upper_outer, hp.upper_outer) and np.allclose(cam.tie_rod_outer, hp.tie_rod_outer)
    toe = ll.align_hardpoints(hp, toe_in_deg=1.0)
    assert not np.allclose(toe.tie_rod_outer, hp.tie_rod_outer)  # the steering arm turns with the upright
    assert cam.static_camber == 0.0 and toe.static_toe == 0.0
    # toe-in: a point ahead of the kingpin (-x) moves inboard (-y) on the right-hand corner
    ahead = hp.lower_outer + np.array([-100.0, 0.0, 0.0])
    moved = ll._rot(ahead, hp.upper_outer - hp.lower_outer, 1.0, hp.lower_outer)
    assert moved[1] < ahead[1]


def test_air_spring_rate_scales_with_the_static_force():
    assert ll.air_spring_rate_N_mm(700.0, 0.7, 0.028) == pytest.approx(0.028 * 1000.0)
    with pytest.raises(ValueError):
        ll.air_spring_rate_N_mm(700.0, 0.0, 0.028)


def test_per_g_rows_follow_the_load_transfer(corner):
    kin, tab = corner
    tables = {"front": tab, "rear": tab}
    car = _car()
    t = ll.per_g_table(tables, car, kin, kin, g_levels=(1.0,))
    fz0 = {a: ll.static_wheel_load_N(car, a) for a in ("front", "rear")}
    assert fz0["front"] == pytest.approx(300.0 * ll.G * 0.46 / 2.0)
    for axle, rows in t.items():
        by = {r["case"]: r for r in rows}
        st, out, inn = by["static"], by["lateral, outer (left turn)"], by["lateral, inner (right turn)"]
        assert out["Fz_N"] + inn["Fz_N"] == pytest.approx(2 * fz0[axle])          # transfer moves load, adds none
        assert out["Fy_inboard_N"] == pytest.approx(out["Fz_N"])                  # 1 g, pushed inboard
        assert inn["Fy_inboard_N"] == pytest.approx(-inn["Fz_N"])                 # inner wheel: outboard
        assert out["links"] == pytest.approx(ll.link_forces_N(tab, out["Fz_N"], out["Fz_N"]))
        assert st["delta"] == pytest.approx({m: 0.0 for m in st["delta"]})
        brk = by["braking"]
        share = 0.62 if axle == "front" else 0.38
        assert brk["Fx_N"] == pytest.approx(share * 300.0 * ll.G / 2.0)
        dW = 300.0 * ll.G * 0.300 / 1.550
        assert brk["Fz_N"] == pytest.approx(fz0[axle] + (dW / 2 if axle == "front" else -dW / 2))
        assert brk["links"] == pytest.approx(ll.link_forces_N(tab, brk["Fz_N"], Fx_cp_N=brk["Fx_N"]))
    inb = ll.per_g_table(tables, _car(rear_brakes_inboard=True, front_brakes_inboard=True), kin, kin, (1.0,))
    rb = [r for r in inb["rear"] if r["case"].startswith("braking")][0]
    assert rb["case"] == "braking (inboard brakes)"
    assert rb["links"] == pytest.approx(ll.link_forces_N(tab, rb["Fz_N"], Fx_wc_N=rb["Fx_N"]))


def test_the_trail_goes_through_both_published_points():
    """54.46 N·m at 2258 N and 1046 N load; 3.303 N·m at 245.3 N and 106.52 N load (J. Phys. Conf. Ser. 1478 012032)."""
    assert ll.tire_trail_mm(1046.0) == pytest.approx(54.46 / 2258.0 * 1000.0, rel=0.002)
    assert ll.tire_trail_mm(106.52) == pytest.approx(3.303 / 245.3 * 1000.0, rel=0.005)
    assert ll.tire_trail_mm(1046.0, 30.0) == pytest.approx(30.0)
    assert ll.tire_trail_mm(-50.0) == 0.0                                          # a lifted wheel has none
    assert ll.tire_trail_mm(700.0, 0.0) == 0.0


def test_cornering_rows_carry_the_aligning_moment(corner):
    kin, tab = corner
    tables = {"front": tab, "rear": tab}
    off = ll.per_g_table(tables, _car(), kin, kin, (1.2,))
    on = ll.per_g_table(tables, _car(tire_trail_mm=24.1), kin, kin, (1.2,))
    s = kin.solve_at_travel(0.0)
    for axle in ("front", "rear"):
        for a, b in zip(off[axle], on[axle], strict=True):
            assert a["Mz_Nm"] == 0.0
            if not b["case"].startswith("lateral"):
                assert b["Mz_Nm"] == 0.0 and b["links"] == pytest.approx(a["links"])
                continue
            # the same as a direct solve with the lateral force moved rearward by the trail
            t = ll.tire_trail_mm(b["Fz_N"])
            assert b["Mz_Nm"] == pytest.approx(-b["Fy_inboard_N"] * t / 1000.0)
            wl = lp.WheelLoad(Fz=b["Fz_N"], Fy=-b["Fy_inboard_N"], Mz=b["Mz_Nm"] * 1000.0)
            direct = lp.solve_member_forces(kin, s, wl).forces
            assert b["links"] == pytest.approx({m: direct[m] for m in b["links"]}, abs=1e-6)
            assert ll.equilibrium_imbalance(kin, wl) < 1e-6                        # balanced with the moment included
            assert abs(b["links"]["TR"]) > abs(a["links"]["TR"])                   # adds to the caster trail
    out = next(r for r in on["front"] if "outer" in r["case"])
    assert out["Mz_Nm"] < 0.0                                                      # turns an outer wheel out of the corner


def test_roll_modes_and_transfer_bookkeeping(corner):
    kin, _tab = corner
    split = ll.vehicle(_car(roll_mode="split", roll_split_front=0.6), kin, kin)
    assert ll.roll_share_front(split) == pytest.approx(0.6)
    springs = ll.vehicle(_car(spring_rate_front=30.0, spring_rate_rear=30.0, arb_front=200.0), kin, kin)
    assert 0.5 < ll.roll_share_front(springs) < 1.0       # a front bar moves the share forward
    assert abs(ll.transfer_check_N_m(_car(), kin, kin, 1.0)) < 1e-6
    with pytest.raises(ValueError):
        ll.vehicle(_car(roll_mode="split", roll_split_front=1.0), kin, kin)
    with pytest.raises(ValueError):
        ll.vehicle(_car(roll_mode="magic"), kin, kin)


def test_lock_record_is_deterministic():
    a, ha = ll.lock_record({"b": 2.0, "a": 1.0})
    b, hb = ll.lock_record({"a": 1.0, "b": 2.0})
    _c, hc = ll.lock_record({"a": 1.0, "b": 2.5})
    assert a == b and ha == hb and ha != hc and len(ha) == 64


def _panel(extra=""):
    from pathlib import Path

    from streamlit.testing.v1 import AppTest
    root = str(Path(__file__).resolve().parents[1])
    src = (f"import sys\nsys.path.insert(0, {root!r})\n"
           "from suspension.kinematics import Hardpoints, SuspensionKinematics\n"
           "from suspension.dynamics import VehicleParams\n"
           "from ui import link_loads\n"
           "k = SuspensionKinematics(Hardpoints.default())\n"
           f"{extra}"
           "link_loads.render(k, k, VehicleParams(), rear_is_own=False)\n")
    at = AppTest.from_string(src, default_timeout=120)
    at.run()
    return at


@pytest.mark.parametrize("mode", ["springs", "air", "split"])
def test_panel_draws_both_tables_checks_and_a_checksum(mode):
    import re
    import streamlit as st  # noqa: F401  (AppTest needs streamlit importable)
    at = _panel()
    at.radio(key="ll_roll").set_value(mode).run()
    assert not at.exception and not at.error
    assert len(at.dataframe) == 4                              # Table 1 and Table 2, front and rear
    assert any(re.fullmatch(r"[0-9a-f]{64}", c.value or "") for c in at.code)
    assert any(m.value.startswith("- Equilibrium") for m in at.markdown)
    assert any("Rear corner tab" in i.value for i in at.info)  # the rear reuses the front corner here
    at.toggle(key="ll_delta").set_value(True).run()
    assert not at.exception
    assert at.number_input(key="ll_trail").value == 24.0
    tr = [float(at.dataframe[2].value["TR"].iloc[1])]
    at.number_input(key="ll_trail").set_value(0.0).run()
    assert not at.exception
    assert abs(tr[0]) > abs(float(at.dataframe[2].value["TR"].iloc[1]))        # the panel's trail reaches the table


def test_g_levels_are_parsed_forgivingly():
    from ui.link_loads import _parse_g
    assert _parse_g("1.0, 0.5; 0.5, x, 9") == (0.5, 1.0)
    assert _parse_g("nothing") == (0.5, 1.0, 1.5)


def test_each_table_is_named_for_the_feature_report():
    """Front and rear tables of the same shape used to merge in the report, and a table from an earlier run with
    other links shown stayed beside the current one. Each table is now headed, so the latest version replaces it."""
    at = _panel(extra=(
        "import streamlit as st\n"
        "_orig = st.dataframe\n"
        "def _rec(*a, **k):\n"
        "    st.session_state.setdefault('heads', []).append(st.session_state.pop('_ax_next_heading', None))\n"
        "    return _orig(*a, **k)\n"
        "st.dataframe = _rec\n"))
    heads = at.session_state["heads"]
    assert len(heads) == 4 and len(set(heads)) == 4 and all(heads)
    assert sum("front corner" in h for h in heads) == 2 and sum("rear corner" in h for h in heads) == 2
    assert sum("Table 1" in h for h in heads) == 2 and sum("Table 2" in h for h in heads) == 2


def test_switching_workspace_drops_captured_feature_results():
    """Captured results feed the feature report; they must not follow the user into another workspace."""
    import ast
    from pathlib import Path
    from types import SimpleNamespace
    src = (Path(__file__).resolve().parents[1] / "streamlit_app.py").read_text()
    fn = next(n for n in ast.parse(src).body if isinstance(n, ast.FunctionDef) and n.name == "get_store")
    ns = {"st": SimpleNamespace(session_state={}), "_FEATURE_RESULTS_KEY": "_kinematik_feature_results",
          "_in_preview": lambda: False, "_make_store": lambda: SimpleNamespace(ledger={})}
    ws = {"id": "manchester"}
    ns["_active_workspace_ctx"] = lambda: SimpleNamespace(workspace_id=ws["id"])
    exec(compile(ast.Module([fn], []), "<get_store>", "exec"), ns)
    ss = ns["st"].session_state
    ns["get_store"]()
    ss["_kinematik_feature_results"] = {"compliance": {"artifacts": [{"title": "team data"}]}}
    ns["get_store"]()                                        # same workspace: kept
    assert "_kinematik_feature_results" in ss
    ws["id"] = "another team"
    ns["get_store"]()                                        # switched: gone
    assert "_kinematik_feature_results" not in ss
