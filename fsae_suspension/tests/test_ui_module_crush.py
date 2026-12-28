"""The module structure panel: what it shows must be what suspension/module_crush.py gives."""
import pytest

from suspension import module_crush as mc
from ui import module_crush as panel

apptest = pytest.importorskip("streamlit.testing.v1")
FR4 = mc.MATERIALS_60C["G10 / FR4"]


def _run():
    def page():
        from ui import module_crush
        module_crush.render(cells_kg_per_module=8.4)
    at = apptest.AppTest.from_function(page, default_timeout=60).run()
    assert not at.exception
    return at


def _expected(d, sections, length, kg=12.0, mat=FR4, row=None):
    row = row or panel.EXAMPLE_ROW[d][1]
    return panel.verdict(mc.check_direction(d, kg, sections, length, *mat, modules_in_row=row))


def _shown(at):
    return {m.value for kind in ("success", "warning", "error") for m in getattr(at, kind)}


def test_the_example():
    at = _run()
    want = {d: _expected(d, [mc.flat_plate(w, 6.0)] * 2, x) for d, (x, w) in panel.EXAMPLE.items()}
    assert _shown(at) == {words for _, words in want.values()} and all("estimate" in w for w in _shown(at))
    assert [want[d][0] for d in mc.RULE_G] == ["warning", "success", "success"]
    assert at.warning[0].value.startswith("**SES column math: passes, factor 2.3 ")
    assert "2 columns carry 21887 N before buckling, the load is 9418 N." in at.warning[0].value
    assert "If the ends can rotate: factor 0.58 " in at.warning[0].value
    assert "passes, factor 146 " in want["vertical"][1] and not any("e+" in w for w in _shown(at))
    assert any("8.4 kg" in c.value and "per module" in c.value for c in at.caption)
    assert any("does not replace the SES" in c.value for c in at.caption)


def test_the_material_the_row_the_mass_and_the_shape_count():
    at = _run()
    at.selectbox(key="_mcr_mat").select("PC, Makrolon 2405").run()
    pc, loose = mc.MATERIALS_60C["PC, Makrolon 2405"], [mc.flat_plate(70.0, 6.0)] * 2
    kind, words = _expected("longitudinal", loose, 300.0, mat=pc)
    assert kind == "error" and "too weak" in words and words in {e.value for e in at.error}
    at.number_input(key="_mcr_longitudinal_row").set_value(5).run()
    assert _expected("longitudinal", loose, 300.0, mat=pc, row=5)[1] in _shown(at)
    at.selectbox(key="_mcr_longitudinal_shape").select(panel.BOX).run()
    at.number_input(key="_mcr_kg").set_value(13.0).run()
    assert _expected("longitudinal", [mc.hollow_box(70.0, 70.0, 3.0)], 300.0, 13.0, pc, 5)[1] in _shown(at)
    assert any("at most 12 kg" in w.value for w in at.warning)


def test_own_material_own_section_and_impossible_sizes():
    at = _run()
    at.selectbox(key="_mcr_mat").select(panel.OWN_MATERIAL).run()
    at.selectbox(key="_mcr_vertical_shape").select(panel.OWN).run()
    assert _expected("vertical", [mc.Section(420.0, 1260.0)] * 2, 70.0, mat=(15000.0, 150.0))[1] in _shown(at)
    at.selectbox(key="_mcr_lateral_shape").select(panel.BOX).run()
    at.number_input(key="_mcr_lateral_bt").set_value(40.0).run()
    assert any("Check the sizes" in e.value for e in at.error) and not at.exception


def test_the_words_for_each_outcome():
    good = _expected("lateral", [mc.flat_plate(70.0, 6.0)], 100.0, row=1)
    assert good[0] == "success" and "1 column carries" in good[1] and "mm long" in good[1]
    weak = _expected("lateral", [mc.flat_plate(5.0, 1.0)], 100.0, row=1)
    assert weak[0] == "error" and "too weak at any length" in weak[1]
    assert "over 1 m long" in _expected("lateral", [mc.hollow_box(150, 70, 3)], 100.0, row=1)[1]
