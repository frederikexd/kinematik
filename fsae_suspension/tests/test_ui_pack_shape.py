"""The battery cooling panel: the pack's shape, its smallest opening and the chosen cell's size reach the numbers shown."""
import re
from pathlib import Path

import pytest

from suspension import pack_fan as pf
from suspension.cell_library import duct_air
from suspension.pack_thermal import CellParams, PackLayout

APP = (Path(__file__).resolve().parents[1] / "streamlit_app.py").read_text(encoding="utf-8")


def test_the_panel_passes_shape_opening_and_cell_on():
    panel = APP[APP.index("# ---- PCM COOLING BUFFER"):APP.index("#  DFMEA WORKBENCH")]
    for used in ('key="pcm_across"', 'key="pcm_open_cm2"', "_cl.duct_air(_cell_name)", "through_opening(float(_open_cm2))",
                 "_pf.pack_airflow(_layout, _fan, _air, bypass=_gap)", "_r_link, float(_stint))"):
        assert used in panel, used
    band = APP[APP.index("def _pcm_cooling_band"):APP.index("def _tab_should_run")]
    assert "_cl.duct_air(cell_name, cfm)" in band and "stint_s" in band


@pytest.mark.parametrize("cells, across, grid", [(420, 0, (20, 21)), (648, 72, (72, 9)), (648, 36, (36, 18)), (50, 400, (50, 1)),
                                                 (100, 30, (30, 4))])
def test_the_grid(cells, across, grid):
    lines = re.findall(r"^ +(_rows = min.*|_cols = max.*)$", APP, re.M)
    names = {"_ncells": cells, "_across": across}
    assert len(lines) == 2
    exec("\n".join(lines), names)                                              # the panel's own two lines
    assert (names["_rows"], names["_cols"]) == grid and grid[0] * grid[1] >= cells


def test_a_wide_pack_gets_more_air_than_a_deep_one():
    air, fan, cell = duct_air("Sony/Murata US18650VTC6"), pf.PackFan(150.0, 200.0, air_c=35.0), CellParams(pitch_mm=23.5)
    wide, deep = (pf.pack_airflow(PackLayout(rows=r, cols=c, cell=cell), fan, air).cfm for r, c in ((72, 9), (36, 18)))
    assert wide > 1.2 * deep
