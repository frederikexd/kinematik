"""The gap between the exhaust channel and the fans: the areas by hand, the airflow against its own root finder, and what must
happen when the gap grows."""
import math

import numpy as np
import pytest
from scipy.optimize import brentq

from suspension import fan_gap as fg
from suspension import pack_fan as pf
from suspension import pack_report as pr
from suspension.cell_library import cell_params, duct_air
from suspension.pack_thermal import CellParams, PackLayout

NAME = "Sony/Murata US18650VTC6"
FAN = pf.PackFan(1.0, 1.0, points=((0.0, 300.0), (60.0, 150.0), (100.0, 0.0)), count=2, air_c=35.0)
GAP = fg.FanGap(20.0, 400.0, fan_mm=92.0, open_sides=2, wall_length_mm=1000.0)


def _run(name=NAME, opening=0.0, stint=120.0):
    lay = PackLayout(rows=20, cols=6, series=20, parallel=6, cell=CellParams(pitch_mm=24.0), ambient_c=35.0)
    return pr.PackRun("x", lay, FAN, duct_air(name), name, 25.0, 50.0, stint, 0.0, opening)


def test_areas_by_hand():
    assert GAP.exit_cm2(0.0, 2) == pytest.approx(20 * 184 / 100)                                   # only under the fans
    beside, rest = 2 * 2 * 92 * 10 / 100, 20 * (400 - 184) / 100
    assert GAP.exit_cm2(10.0, 2) == pytest.approx(36.8 + 1 / math.sqrt(1 / beside ** 2 + 1 / rest ** 2))
    assert GAP.exit_cm2(1e6, 2) == pytest.approx(80.0, rel=1e-4)                                   # the whole channel
    assert GAP.exit_cm2(10.0, 9) == pytest.approx(80.0)                                            # fans cover all of it
    assert GAP.wall_g(10.0) == pytest.approx(1.0 * 0.0023 * 0.010 * 2700 * 1000)                   # 62.1 g
    over = fg.FanGap(20.0, 400.0, layers=2).over_the_cells(8.0, _run())
    assert over.width_mm == 8.0 and over.count * 65.2 == pytest.approx(20 / 2 * 24.0)              # one layer's 240 mm
    assert fg.in_series_cm2(3.0, 0.0) == fg.in_series_cm2(0.0, 3.0) == 0.0


@pytest.mark.parametrize("a, b", [(20.0, 35.0), (80.0, 5.0)])
def test_two_holes_in_series_lose_what_one_equal_hole_loses(a, b):
    both = pf.opening_pressure_pa(70.0, a) + pf.opening_pressure_pa(70.0, b)
    assert pf.opening_pressure_pa(70.0, fg.in_series_cm2(a, b)) == pytest.approx(both)


@pytest.mark.parametrize("tops_open", [False, True])
@pytest.mark.parametrize("inlet", [0.0, 50.0])
def test_the_sweep_against_a_root_finder_and_its_shape(tops_open, inlet):
    run, gap = _run(), fg.FanGap(20.0, 400.0, wall_length_mm=1000.0, inlet_cm2=inlet)
    points = fg.sweep(run, gap, 40.0, tops_open)
    assert [p.gap_mm for p in points] == [0, 2.5, 5, 7.5, 10, 15, 20, 25, 30, 40]
    for p in points:
        over = pf.Bypass(p.gap_mm, 20 * 24.0 / 65.2) if tops_open and p.gap_mm else None

        def spare(q, area=p.exit_cm2, over=over):
            pa = pf.pack_pressure_pa(q, run.layout, run.air) + pf.opening_pressure_pa(q, area)
            total = q + pf.bypass_cfm(pa, run.layout, over, run.air)
            return FAN.pressure_pa(total) - pa - pf.opening_pressure_pa(total, inlet)
        want = brentq(spare, 1e-6, 200.0)
        assert p.cfm == pytest.approx(want, rel=1e-6) and (p.over_cfm > 0) == (over is not None)
        assert p.wall_g == pytest.approx(6.21 * p.gap_mm)
    flow, hot = [p.cfm for p in points], [p.hottest_c for p in points]
    if tops_open:
        assert flow[-1] < min(flow[:-1]) and hot[-1] > hot[0]                  # a big gap lets the air skip the cells
        return
    assert np.all(np.diff(flow) > 0) and np.all(np.diff(np.diff(flow) / np.diff([p.gap_mm for p in points])) < 0)
    assert hot[0] > hot[-1] > 35.0
    most = fg.enough_mm(points)
    assert np.interp(most, [p.gap_mm for p in points], flow) == pytest.approx(flow[0] + 0.9 * (flow[-1] - flow[0]))


def test_the_hottest_cell_uses_the_chosen_cell():
    from suspension.pack_thermal import cooling_band
    run = _run()
    cell, _ = cell_params(NAME, r_dc_ohm=0.025, pitch_mm=24.0)
    lay = PackLayout(rows=20, cols=6, series=20, parallel=6, cell=cell, ambient_c=35.0)
    t = np.arange(0.0, 120.25, 0.5)
    cur = 0.4 * 50.0 + 50.0 * np.clip(np.sin(2 * np.pi * t / 8), 0, 1)
    band = cooling_band(lay, t, cur, airflow=duct_air(NAME, run.airflow().cfm))
    flow = run.airflow().cfm
    assert fg.hottest_cell_c(run, flow) == max(v for k, v in band.items() if k != "result")
    assert fg.hottest_cell_c(_run("Generic 21700 (defaults)"), flow) != fg.hottest_cell_c(run, flow)
    assert run.average_cell_a() == pytest.approx(math.sqrt(np.mean(cur[1:] ** 2)) / 6, rel=5e-3)


def test_the_words_and_the_pdf():
    pytest.importorskip("reportlab")
    run = _run()
    points = fg.sweep(run, GAP, 40.0)
    text = fg.report_markdown(run, GAP, points, date="today", made_for="Hana", conclusion="Take 20 mm.", assumed="the cells")
    for said in ("For Hana. today.", "Take 20 mm.", "**Assumed:** the cells", "| Extra wall |", "| 20 x 400 mm |", "| left out |",
                 f"**{fg.enough_mm(points):.0f} mm gives 90 % of the airflow that 40 mm adds.**", "| 40 |", " 248 g |"):
        assert said in text, said
    bare = fg.report_markdown(run, fg.FanGap(20.0, 400.0, inlet_cm2=50.0), points, date="today")
    assert "Extra wall" not in bare and "Conclusion" not in bare and "Assumed" not in bare and "| 50 cm² |" in bare
    both = fg.report_markdown(run, GAP, points, fg.sweep(run, GAP, 40.0, True), date="today")
    assert "Tops open: between the cells" in both and "air can also go over them" in both and "**With the tops closed off, " in both
    assert fg.report_pdf(run, GAP, points, points, date="today").startswith(b"%PDF")


def test_the_chart():
    pytest.importorskip("matplotlib")
    points = [fg.GapPoint(g, 1.0, 50.0 + g, 0.0, 60.0 - g / 10, 0.0) for g in (0.0, 10.0, 40.0)]
    assert fg.chart_png(points).startswith(b"\x89PNG") and fg.chart_png(points, points).startswith(b"\x89PNG")


def test_the_apps_chart_shows_the_points():
    from ui.fan_gap import figure
    points = [fg.GapPoint(g, 1.0, 50.0 + g, 0.0, 60.0 - g / 10, 0.0) for g in (0.0, 10.0, 40.0)]
    assert [tuple(t.y) for t in figure(points).data] == [(50.0, 60.0, 90.0), (60.0, 59.0, 56.0)]
    assert len(figure(points, points).data) == 4


def test_the_panel():
    from streamlit.testing.v1 import AppTest

    def page():
        from tests.test_fan_gap import _run
        from ui import fan_gap
        fan_gap.render(_run())
    at = AppTest.from_function(page, default_timeout=120).run()
    assert not at.exception and not at.dataframe
    at.checkbox(key="pcm_gap_tops").check()
    at.button(key="pcm_gap_run").click().run()
    assert not at.exception and len(at.dataframe[0].value) == 10
    at.button(key="pcm_gap_make").click().run()
    assert not at.exception
    at.number_input(key="pcm_gap_w").set_value(30.0).run()
    assert any("changed since this sweep" in c.value for c in at.caption)
