"""The Third element panel (ui/third_element.py): it draws for a rocker corner, reports the module's own summary and
refuses a left-side point with the module's message."""
from pathlib import Path

ROOT = str(Path(__file__).resolve().parents[1])


def _panel(setup="", front="k", rear="None"):
    from streamlit.testing.v1 import AppTest
    src = (f"import sys\nsys.path.insert(0, {ROOT!r})\n"
           "from suspension.kinematics import Hardpoints, SuspensionKinematics\n"
           "from ui import third_element\n"
           "k = SuspensionKinematics(Hardpoints.default())\n"
           f"{setup}"
           f"third_element.render({front}, {rear})\n")
    at = AppTest.from_string(src, default_timeout=120)
    at.run()
    return at


def test_the_panel_reports_the_element_for_a_rocker_corner():
    from suspension.kinematics import Hardpoints, SuspensionKinematics
    from suspension.third_element import ThirdElement, summary
    at = _panel()
    assert not at.exception and not at.error
    assert at.radio(key="te_axle").options == ["Front"]
    kin = SuspensionKinematics(Hardpoints.default())
    want = summary(ThirdElement(kin, kin.hp.rocker_spring).analyse())
    assert any(m.value == want for m in at.markdown)
    at.number_input(key="te_Front_k").set_value(100.0).run()
    want = summary(ThirdElement(kin, kin.hp.rocker_spring).analyse(rate_n_per_mm=100.0))
    assert any(m.value == want for m in at.markdown)


def test_both_axles_are_offered_when_both_have_rockers():
    at = _panel(rear="k")
    assert at.radio(key="te_axle").options == ["Front", "Rear"]
    at.radio(key="te_axle").set_value("Rear").run()
    assert not at.exception and at.number_input(key="te_Rear_y").value == 335.0


def test_a_left_side_point_is_refused_with_the_modules_reason():
    at = _panel()
    at.number_input(key="te_Front_y").set_value(-335.0).run()
    assert any("RIGHT rocker" in w.value for w in at.warning)
    assert not at.exception


def test_nothing_is_drawn_without_a_rocker():
    at = _panel(setup="hp = Hardpoints.default()\nhp.actuation = 'direct'\nd = SuspensionKinematics(hp)\n",
                front="d", rear="None")
    assert not at.exception and not at.expander and not at.markdown
