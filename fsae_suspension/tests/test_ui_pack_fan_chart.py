"""The battery airflow chart: its lines, marks and words must be the numbers suspension/pack_fan.py gives."""
import numpy as np
import pytest

from suspension import pack_fan as pf
from suspension.pack_thermal import CellParams, PackLayout
from ui import pack_fan_chart as chart

LAYOUT = PackLayout(rows=20, cols=21, cell=CellParams(pitch_mm=27.0))            # the app's default pack
FAN = pf.PackFan(100.0, 150.0, air_c=35.0)
CURVE = pf.PackFan(1.0, 1.0, points=((0, 150), (20, 70), (40, 50), (60, 40), (80, 25), (100, 0)), air_c=35.0)


def _lines(fig):
    return {t.name: t for t in fig.data if t.mode == "lines"}


def _marks(fig):
    return [(t.x[0], t.y[0]) for t in fig.data if t.mode == "markers"]


def test_without_channels_there_is_one_crossing():
    fig, r = chart.airflow_figure(LAYOUT, FAN), pf.pack_airflow(LAYOUT, FAN)
    assert list(_lines(fig)) == ["Fan, in 35 °C air", "Pack"]
    assert _marks(fig) == [(r.cfm, r.pressure_pa)]
    assert "57 of the fan's 100 cfm goes between the cells" in fig.layout.title.text
    for none in (pf.Bypass(0.0, 2), pf.Bypass(5.0, 0)):
        assert len(chart.airflow_figure(LAYOUT, FAN, none).data) == len(fig.data)


@pytest.mark.parametrize("fan", [FAN, CURVE])
@pytest.mark.parametrize("gap", [pf.Bypass(10.0, 2), pf.Bypass(20.0, 3), pf.Bypass(5.0)])
def test_marks_sit_on_the_lines_and_the_parts_add_up(fan, gap):
    fig, r = chart.airflow_figure(LAYOUT, fan, gap), pf.pack_airflow(LAYOUT, fan, bypass=gap)
    closed = pf.pack_airflow(LAYOUT, fan)
    fan_line, shut, opened = _lines(fig).values()
    (x_open, y_open), (x_shut, y_shut) = _marks(fig)
    assert (x_open, x_shut) == (pytest.approx(r.cfm + r.bypass_cfm), closed.cfm) and x_open > x_shut
    for x, y, pack in ((x_open, y_open, opened), (x_shut, y_shut, shut)):
        assert np.interp(x, fan_line.x, fan_line.y) == pytest.approx(y, rel=0.01)
        assert np.interp(x, pack.x, pack.y) == pytest.approx(y, rel=0.01)
    words = fig.layout.annotations[0].text
    assert f"<b>{x_open:.0f} cfm</b>" in words and f"{r.cfm:.0f} between the cells" in words
    assert f"{round(x_open) - round(r.cfm)} around them" in words
    assert f"{r.cfm:.0f} cfm goes between the cells instead of {closed.cfm:.0f}" in fig.layout.title.text
    assert ("channels" in opened.name) == (gap.count > 1)


def test_an_entered_curve_keeps_its_corners():
    line = _lines(chart.airflow_figure(LAYOUT, CURVE))["Fan, in 35 °C air"]
    for q in (20.0, 40.0, 60.0, 80.0):
        assert q in line.x and line.y[list(line.x).index(q)] == CURVE.pressure_pa(q)


def test_a_fan_behind_an_opening_with_the_chosen_cell():
    from suspension.cell_library import duct_air
    air, behind = duct_air("Sony/Murata US18650VTC6"), FAN.through_opening(20.0)
    fig, r = chart.airflow_figure(LAYOUT, behind, free_cfm=100.0, opening_cm2=20.0, air=air), pf.pack_airflow(LAYOUT, behind, air)
    assert list(_lines(fig)) == ["Fan, in 35 °C air, through 20 cm²", "Pack"] and _marks(fig) == [(r.cfm, r.pressure_pa)]
    assert f"{r.cfm:.0f} of the fan's 100 cfm" in fig.layout.title.text and fig.layout.xaxis.range[1] == pytest.approx(102.0)
