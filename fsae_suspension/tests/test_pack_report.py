"""The battery airflow report prints what was entered and what the models give, and nothing it was not told."""
import math

import numpy as np
import pytest

from suspension import pack_fan as pf
from suspension import pack_report as pr
from suspension.cell_library import cell_params, duct_air
from suspension.pack_thermal import PackLayout

NAME = "Sony/Murata US18650VTC6"
FAN = pf.PackFan(1.0, 1.0, points=((0.0, 1500.0), (30.0, 1000.0), (60.0, 0.0)), count=2, air_c=35.0)


def _run(name="Lid", rows=72, cols=9, opening=20.0, gap=None):
    cell, _ = cell_params(NAME, r_dc_ohm=0.025, pitch_mm=23.5)
    lay = PackLayout(rows=rows, cols=cols, series=108, parallel=6, cell=cell, ambient_c=35.0)
    return pr.PackRun(name, lay, FAN, duct_air(NAME), NAME, 25.0, 49.3, 1500.0, 53.2, opening, gap)


@pytest.mark.parametrize("run", [_run(), _run(opening=0.0), _run(gap=pf.Bypass(8.0, 2))])
def test_the_dot_is_on_the_fans_curve(run):
    r = run.airflow()
    total, pressure = run.needed_pa(r.cfm)
    assert total == pytest.approx(r.cfm + r.bypass_cfm) and pressure == pytest.approx(FAN.pressure_pa(total), rel=1e-3)
    assert pf.opening_pressure_pa(100.0, 0.0) == 0.0


def test_the_average_current_is_the_panels_load():
    t = np.linspace(0.0, 80.0, 400001)
    load = 0.4 + np.clip(np.sin(2.0 * math.pi * t / 8.0), 0.0, 1.0)
    assert pr.CURRENT_RMS_OF_PEAK == pytest.approx(math.sqrt(np.mean(load ** 2)), rel=1e-4)


def test_the_words():
    runs = [_run("Lid | top"), _run("Side", 36, 18, 0.0, pf.Bypass(8.0, 2))]
    text = pr.report_markdown(runs, date="29 December 2026", made_for="Hana", made_by="Sam", conclusion="Look at the holes.\nThen fans.",
                              assumed="the cells")
    for r in runs:
        cfm = r.airflow().cfm
        assert f"{cfm * 0.0283168:.1f} m³/min ({cfm:.0f} cfm) | {100 * cfm / 120:.0f} % | 53 °C |" in text
    for said in ("For Hana. By Sam. 29 December 2026.", "Look at the holes.\nThen fans.", "**Assumed:** the cells",
                 "| What differs | Lid / top | Side |", "| 72 x 9 | 36 x 18 |", "| 20 cm² | left out |", "| none | 2 x 8 mm |",
                 "| The same for every layout | Value |", "parallel | 108s6p |", "per cell | 6.7 A |", "one cell | 25 mΩ |",
                 "airflow | 2 x 1.70 m³/min |", "Time | 25 min |",
                 "not been compared with a measured battery"):
        assert said in text, said
    bare = pr.report_markdown(runs[:1], date="today")
    assert "What differs" not in bare and "| What | Value |" in bare
    assert "Conclusion" not in bare and "Assumed" not in bare and "Warnings" not in bare and "\ntoday. Made with" in bare
    tight = _run()
    tight.layout.cell.pitch_mm = 20.0
    assert "- Lid: Cell pitch 20 mm is under" in pr.report_markdown([tight], date="today")


def test_the_report_says_how_much_the_resistance_matters():
    a, b = _run(), _run("Side")
    assert "% higher" not in pr.report_markdown([a, b], date="today")
    a.hottest_more_r_c, b.hottest_more_r_c = 61.4, 58.0
    assert "40 % higher than entered, the hottest cell reaches Lid: 61 °C, Side: 58 °C." in pr.report_markdown([a, b], date="today")
    assert "reaches 61 °C." in pr.report_markdown([a], date="today") and "40 % higher" in pr.resistance_note(61.4)


def test_the_pdf():
    pytest.importorskip("reportlab")
    assert pr.report_pdf([_run(), _run("Side", 36, 18)], date="today", conclusion="a < b & c").startswith(b"%PDF")


def test_the_chart():
    pytest.importorskip("matplotlib")
    other = _run("Other fan")
    other.fan = pf.PackFan(100.0, 500.0)
    assert pr.chart_png([_run(), _run("Side", 36, 18), other]).startswith(b"\x89PNG")


def test_the_panel_saves_and_removes_layouts():
    from streamlit.testing.v1 import AppTest

    def page():
        from tests.test_pack_report import _run
        from ui import pack_report
        pack_report.render(_run())
    at = AppTest.from_function(page, default_timeout=60).run()
    assert not at.exception and not at.text_area
    at.text_input(key="pcm_rep_name_0").set_value("Lid, 20 cm²")
    at.button(key="pcm_rep_add").click().run()
    at.button(key="pcm_rep_add").click().run()
    assert [r.name for r in at.session_state["pcm_report_runs"]] == ["Lid, 20 cm²", "Layout 2"]
    at.button(key="pcm_rep_make").click().run()
    assert not at.exception
    for _ in range(4):
        at.button(key="pcm_rep_add").click().run()
    assert at.button(key="pcm_rep_add").disabled and len(at.session_state["pcm_report_runs"]) == 6
    at.button(key="pcm_rep_pop").click().run()
    assert len(at.session_state["pcm_report_runs"]) == 5 and not at.exception
