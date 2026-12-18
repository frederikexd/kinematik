"""The 'Check your own link forces' panel (ui/link_check.py): parsing, the table, and the panel passing KinematiK's own
forces and flagging a tie rod that cannot react the kingpin moment."""
from dataclasses import replace
from pathlib import Path

import pytest

from suspension import loadpath as lp
from suspension import statics_check as sc
from suspension.kinematics import Hardpoints, SuspensionKinematics
from ui import link_check as lc


def test_parse_force():
    assert lc.parse_force("") is None and lc.parse_force(None) is None and lc.parse_force("abc") is None
    assert lc.parse_force(" -512.5 ") == -512.5
    assert lc.parse_force("12,5") == 12.5
    assert lc.parse_force("100", "lbf") == pytest.approx(444.82216152605)


def test_results_rows_in_both_units():
    kin = SuspensionKinematics(Hardpoints.default())
    st, load = kin.solve_at_travel(0.0), lp.WheelLoad(Fx=1000.0, Fy=-1500.0, Fz=1500.0)
    res = sc.check_link_forces(kin, st, load, {"TR": -400.0})
    rows = lc.results_rows(res, "N")
    assert [r["Link"][:2] for r in rows] == list(sc.LINKS)
    tr = rows[4]
    assert tr["Yours (N)"] == -400.0 and tr["Difference (% of yours)"] is not None
    assert rows[0]["Yours (N)"] is None and rows[0]["Difference (% of yours)"] is None
    lbf = lc.results_rows(res, "lbf")
    assert lbf[4]["Yours (lbf)"] == pytest.approx(-400.0 / lc.LBF_TO_N, abs=0.05)


#: the pushrod on the upper wishbone at its ball joint, as on many FS cars: every link force is axial
AT_JOINT = ("from dataclasses import replace\n"
            "h = Hardpoints.default()\n"
            "k = SuspensionKinematics(replace(h, pushrod_attach='upper', pushrod_outer=h.upper_outer + 0.01))\n")
DEFAULT = "k = SuspensionKinematics(Hardpoints.default())\n"


def _kin(corner):
    hp = Hardpoints.default()
    if corner == AT_JOINT:
        hp = replace(hp, pushrod_attach="upper", pushrod_outer=hp.upper_outer + 0.01)
    return SuspensionKinematics(hp)


def _panel(forces: dict, unit="N", fx=1000.0, fy=-1500.0, fz=1500.0, mz=-20.0, corner=DEFAULT):
    from streamlit.testing.v1 import AppTest
    root = str(Path(__file__).resolve().parents[1])
    src = (f"import sys\nsys.path.insert(0, {root!r})\n"
           "from suspension.kinematics import Hardpoints, SuspensionKinematics\n"
           "from ui import link_check\n"
           f"{corner}"
           "link_check.render(k, k)\n")
    at = AppTest.from_string(src, default_timeout=120)
    at.run()
    at.number_input(key="lc_fx").set_value(fx)
    at.number_input(key="lc_fy").set_value(fy)
    at.number_input(key="lc_fz").set_value(fz)
    at.number_input(key="lc_mz").set_value(mz)
    at.radio(key="lc_unit").set_value(unit)
    for m, v in forces.items():
        at.text_input(key="lc_f_" + m).input(str(v))
    at.run()
    return at


def _own_forces(corner=DEFAULT, **load):
    kin = _kin(corner)
    wl = lp.WheelLoad(**(load or dict(Fx=1000.0, Fy=-1500.0, Fz=1500.0, Mz=-20_000.0)))
    return lp.solve_member_forces(kin, kin.solve_at_travel(0.0), wl).forces


def test_panel_starts_empty_without_errors():
    import streamlit as st  # noqa: F401  (AppTest needs streamlit importable)
    at = _panel({})
    assert not at.exception and not at.error
    assert any("tie-rod force" in i.value for i in at.info)


def test_panel_passes_kinematiks_own_forces():
    at = _panel({m: round(v, 3) for m, v in _own_forces(AT_JOINT).items()}, corner=AT_JOINT)
    assert not at.exception and not at.error
    msgs = [s.value for s in at.success]
    assert any(m.startswith("Force balance") for m in msgs) and any(m.startswith("Tie rod") for m in msgs)
    assert len(at.dataframe) == 1


def test_panel_flags_forces_from_the_other_wheel():
    other = _own_forces(AT_JOINT, Fx=1000.0, Fy=-400.0, Fz=700.0, Mz=-2_000.0)
    at = _panel({m: round(v, 3) for m, v in other.items()}, corner=AT_JOINT)
    assert not at.exception
    assert any(e.value.startswith("Force balance") and "do not belong" in e.value for e in at.error)


def test_panel_flags_a_tie_rod_that_cannot_react_the_kingpin_moment():
    own = _own_forces()
    own["TR"] *= 0.03
    at = _panel({m: round(v, 3) for m, v in own.items()})
    assert not at.exception
    assert any(e.value.startswith("Tie rod") for e in at.error)


def test_panel_takes_forces_in_lbf():
    at = _panel({"TR": round(_own_forces()["TR"] / lc.LBF_TO_N, 4)}, unit="lbf")
    assert not at.exception
    assert any(s.value.startswith("Tie rod") and "lbf" in s.value for s in at.success)
    assert any("Force balance needs all the links" in i.value for i in at.info)


def test_panel_steered_and_inboard_and_a_bad_corner():
    own = _own_forces()
    at = _panel({"TR": round(own["TR"], 3)})
    at.number_input(key="lc_steer").set_value(3.0)
    at.checkbox(key="lc_inboard").check()
    at.radio(key="lc_axle").set_value("rear")
    at.run()
    assert not at.exception
    assert len(at.dataframe) == 1


def test_panel_reports_a_failed_solve():
    from streamlit.testing.v1 import AppTest
    root = str(Path(__file__).resolve().parents[1])
    src = (f"import sys\nsys.path.insert(0, {root!r})\n"
           "import numpy as np\n"
           "from dataclasses import replace\n"
           "from suspension.kinematics import Hardpoints, SuspensionKinematics\n"
           "from ui import link_check\n"
           "k = SuspensionKinematics(Hardpoints.default())\n"
           "class Broken:\n"
           "    hp = k.hp\n"
           "    def solve_at_travel(self, t):\n"
           "        raise RuntimeError('no solution at this travel')\n"
           "link_check.render(Broken(), k)\n")
    at = AppTest.from_string(src, default_timeout=120)
    at.run()
    at.text_input(key="lc_f_TR").input("100")
    at.run()
    assert any("no solution at this travel" in e.value for e in at.error)


def test_balance_not_judged_when_the_pushrod_bends_a_wishbone():
    """The default corner's pushrod rides on the lower wishbone away from the ball joint, so axial forces alone need
    not balance: the panel says so instead of failing correct forces, and still runs the tie-rod check."""
    at = _panel({m: round(v, 3) for m, v in _own_forces().items()})
    assert not at.exception and not at.error
    assert any("not judged" in i.value for i in at.info)
    assert any(s.value.startswith("Tie rod") for s in at.success)
    kin = SuspensionKinematics(Hardpoints.default())
    assert not sc.check_link_forces(kin, kin.solve_at_travel(0.0), lp.WheelLoad(Fz=1.0), {})["balance_exact"]


def test_panel_asks_for_the_tie_rod_when_it_is_missing():
    at = _panel({"UF": 100})
    assert not at.exception and not at.error
    assert any("Enter the tie-rod force" in i.value for i in at.info)
