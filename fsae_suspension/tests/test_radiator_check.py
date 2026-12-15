"""suspension/radiator_check.py: the design check rebuilt from KinematiK's own pieces (radiator_geometry, cooling), its
input checks, the command line and the app panel."""
import json

import pytest

from suspension import cooling
from suspension import radiator_check as rc
from suspension import radiator_geometry as rg


# a made-up radiator and design point, not any team's
MADE_UP = dict(core_height_mm=300.0, core_width_mm=250.0, core_depth_mm=32.0, tube_rows=2, fin_pitch_mm=1.6,
               coolant_lpm=30.0, coolant_in_c=65.0, air_m3_h=1500.0, air_in_c=30.0, target_kw=8.0)


def _dp(**kw):
    base = dict(MADE_UP)
    base.update(kw)
    return rc.RadiatorDesignPoint(**base)


def test_air_density_is_the_ideal_gas_at_sea_level():
    assert rc.air_density_kg_m3(30.0) == pytest.approx(101325.0 / (287.05 * 303.15), rel=1e-12)


def test_the_check_is_kinematiks_geometry_and_crossflow_models():
    dp = _dp()
    res = rc.check(dp)
    water = cooling.coolant("water")
    m_c = 30.0 / 60000.0 * water.rho_kg_m3
    m_a = 1500.0 / 3600.0 * 101325.0 / (287.05 * 303.15)
    assert res["coolant_mass_flow_kg_s"] == pytest.approx(m_c, rel=1e-12)
    assert res["air_mass_flow_kg_s"] == pytest.approx(m_a, rel=1e-12)
    assert res["face_velocity_m_s"] == pytest.approx(1500.0 / 3600.0 / (0.300 * 0.250), rel=1e-12)
    assert res["air_limit_kw"] == pytest.approx(m_a * rg.AIR_CP_J_KGK * 35.0 / 1000.0, rel=1e-12)
    assert res["air_limit_half_flow_kw"] == pytest.approx(0.5 * res["air_limit_kw"], rel=1e-12)

    def heat(ua):
        return cooling.radiator_heat_w(ua_w_per_k=ua, air_mass_flow_kg_s=m_a, coolant_mass_flow_kg_s=m_c,
                                       coolant_cp_j_kgk=water.cp_j_kgk, coolant_in_c=65.0, air_in_c=30.0)["q_w"]
    assert heat(res["ua_needed_w_per_k"]) == pytest.approx(8000.0, rel=1e-9)
    assert [r["fin_gap_mm"] for r in res["rows"]] == [6.0, 8.0, 10.0]
    for r in res["rows"]:
        gap = r["fin_gap_mm"] / 1000.0
        core = rg.FlatTubeCore(core_height_m=0.300, core_width_m=0.250, core_depth_m=0.032,
                               n_channels=int((0.300 + gap) // (0.002 + gap)), channel_inner_height_m=0.0014,
                               channel_inner_depth_m=0.032 - 2 * 0.0003 * 2, fins_per_row=round(0.250 / 0.0016),
                               fin_rows_per_gap=1, rows_stacked=True, gap_m=gap, channel_wall_m=0.0003)
        ua = rg.ua_from_geometry(core, m_a, m_c, 30.0, 65.0)["ua_w_per_k"]
        assert (r["n_tubes"], r["fins_per_row"]) == (core.n_channels, 156)
        assert r["ua_w_per_k"] == pytest.approx(ua, rel=1e-12)
        assert r["q_kw"] == pytest.approx(heat(ua) / 1000.0, rel=1e-12)
        assert r["ua_factored_w_per_k"] == pytest.approx(1.4 * ua, rel=1e-12)
        assert r["q_factored_kw"] == pytest.approx(heat(1.4 * ua) / 1000.0, rel=1e-12)
        assert r["extra_factor_needed"] == pytest.approx(res["ua_needed_w_per_k"] / (1.4 * ua), rel=1e-12)


def test_a_target_the_flows_cannot_carry_has_no_ua_and_the_factor_is_left_out():
    res = rc.check(_dp(target_kw=20.0))          # more than the 17.1 kW the air can carry
    assert res["ua_needed_w_per_k"] is None
    assert all(r["extra_factor_needed"] is None for r in res["rows"])
    assert "No UA reaches 20 kW" in rc.summary(res)
    assert "Still missing" not in rc.summary(res)


def test_input_checks():
    with pytest.raises(ValueError, match="must all be positive"):
        rc.check(_dp(tube_rows=0))
    with pytest.raises(ValueError, match="must all be positive"):
        rc.check(_dp(air_m3_h=0.0))
    with pytest.raises(ValueError, match="enter hotter than the air"):
        rc.check(_dp(coolant_in_c=25.0))


def test_summary_and_command_line(tmp_path, capsys):
    s = rc.summary(rc.check(_dp()))
    assert "UA needed for 8 kW: 333 W/K." in s
    assert "Plain fins: 4.7 to 4.9 kW. Times 1.4: 6.1 to 6.3 kW." in s
    assert "17.1 kW at full flow, 8.5 kW at half." in s
    assert "Still missing to reach the target: 1.40 to 1.47 times the factored UA." in s
    cfg = tmp_path / "radiator.json"
    cfg.write_text(json.dumps(MADE_UP))
    assert rc.main(["--config", str(cfg)]) == 0
    assert capsys.readouterr().out.strip() == s


def test_inputs_that_cannot_make_a_radiator_are_refused_not_rated():
    with pytest.raises(ValueError, match="no depth is left for the coolant"):
        rc.check(_dp(core_depth_mm=6.0, tube_rows=6, tube_wall_mm=0.5))     # 6 rows of 2 × 0.5 mm walls = 6 mm
    rc.check(_dp(core_depth_mm=6.1, tube_rows=6, tube_wall_mm=0.5))         # just under: rated
    with pytest.raises(ValueError, match="too short for two tubes with a 8 mm fin gap"):
        rc.check(_dp(core_height_mm=11.9, fin_gaps_mm=[8.0]))                # 2 mm tube + 8 mm gap + 2 mm tube = 12
    assert rc.check(_dp(core_height_mm=12.0, fin_gaps_mm=[8.0]))["rows"][0]["n_tubes"] == 2
    for bad in (dict(fin_gaps_mm=[]), dict(fin_gaps_mm=[8.0, 0.0]), dict(tube_inner_height_mm=0.0),
                dict(tube_wall_mm=0.0), dict(model_factor=0.0)):
        with pytest.raises(ValueError, match="fin gaps, the tube's inner height and wall, and the model factor"):
            rc.check(_dp(**bad))


def test_every_assumption_reaches_the_check():
    base = rc.check(_dp())
    one_gap = rc.check(_dp(fin_gaps_mm=[8.0]))
    assert one_gap["rows"] == [base["rows"][1]]
    for kw in (dict(tube_inner_height_mm=2.0), dict(tube_wall_mm=0.5), dict(coolant_key="eg50")):
        assert rc.check(_dp(**kw))["rows"] != base["rows"]


def test_gap_text_and_saved_inputs():
    from ui import radiator_check as ui
    assert ui.parse_gaps("6, 8;10 ,") == [6.0, 8.0, 10.0]
    for bad in ("", "0", "6, -1", "six"):
        with pytest.raises(ValueError):
            ui.parse_gaps(bad)
    vals = ui.session_values_from_json(dict(MADE_UP, fin_gaps_mm=[7, 9], coolant_key="EG50", model_factor=1))
    assert vals["rc_rows"] == 2 and isinstance(vals["rc_rows"], int)
    assert vals["rc_h"] == 300.0 and isinstance(vals["rc_f"], float)
    assert vals["rc_gaps"] == "7, 9" and vals["rc_cool"] == "eg50"
    assert vals["rc_air_mode"] == "Air flow (m³/h)"
    assert "rc_air_mode" not in ui.session_values_from_json({"core_height_mm": 300})
    for bad, msg in ((["not", "a", "dict"], "one JSON object"), ({"colour": "red"}, "unknown field"),
                     ({"core_height_mm": 5.0}, "outside 10 to 2000"), ({"tube_rows": True}, "Tube rows"),
                     ({"core_height_mm": "300"}, "Core height"), ({"fin_gaps_mm": 8}, "must be a list"),
                     ({"fin_gaps_mm": [0]}, "at least one fin gap")):
        with pytest.raises(ValueError, match=msg):
            ui.session_values_from_json(bad)


def _panel():
    from streamlit.testing.v1 import AppTest
    return AppTest.from_string("from ui import radiator_check\nradiator_check.render()\n", default_timeout=60).run()


def test_app_panel_runs_the_check():
    at = _panel()
    assert not at.exception
    assert [t.value for t in at.text] == [rc.summary(rc.check(_dp()))]
    assert len(at.dataframe) == 1 and len(at.dataframe[0].value) == 3
    at.number_input(key="rc_tc").set_value(25.0).run()
    assert any("enter hotter than the air" in e.value for e in at.error)


def test_app_panel_takes_every_assumption_and_an_air_speed():
    at = _panel()
    at.text_input(key="rc_gaps").set_value("8").run()
    at.number_input(key="rc_ti").set_value(2.0).run()
    at.number_input(key="rc_tw").set_value(0.4).run()
    at.selectbox(key="rc_cool").set_value("eg30").run()
    at.radio(key="rc_air_mode").set_value("Air speed through the core (m/s)").run()
    at.number_input(key="rc_air_v").set_value(4.0).run()
    want = rc.summary(rc.check(_dp(fin_gaps_mm=[8.0], tube_inner_height_mm=2.0, tube_wall_mm=0.4,
                                   coolant_key="eg30", air_m3_h=4.0 * 0.300 * 0.250 * 3600.0)))
    assert [t.value for t in at.text] == [want]
    at.text_input(key="rc_gaps").set_value("eight").run()
    assert any("fin gaps must be numbers" in e.value for e in at.error)


def test_app_panel_loads_a_saved_file_and_reproduces_the_command_line(tmp_path, capsys):
    cfg = dict(MADE_UP, core_height_mm=349.0, tube_rows=3, fin_gaps_mm=[7.0], coolant_key="eg50", target_kw=12.0)
    path = tmp_path / "radiator.json"
    path.write_text(json.dumps(cfg))
    assert rc.main(["--config", str(path)]) == 0
    cli = capsys.readouterr().out.strip()
    at = _panel()
    at.radio(key="rc_air_mode").set_value("Air speed through the core (m/s)").run()
    at.file_uploader(key="rc_upload").set_value(("radiator.json", path.read_bytes(), "application/json")).run()
    assert not at.exception
    assert [t.value for t in at.text] == [cli]
    assert at.radio(key="rc_air_mode").value == "Air flow (m³/h)"
    at.run()                                         # the same file again is not re-applied over later edits
    at.number_input(key="rc_q").set_value(13.0).run()
    assert "UA needed for 13 kW" in at.text[0].value
    bad = ("bad.json", json.dumps({"core_height_mm": 1.0}).encode(), "application/json")
    at.file_uploader(key="rc_upload").set_value(bad).run()
    assert any("Could not load the file: Core height" in e.value for e in at.error)
    at.file_uploader(key="rc_upload").set_value(("junk.json", b"\xff\xfe", "application/json")).run()
    assert any("Could not load the file" in e.value for e in at.error)


def test_downloaded_inputs_are_the_command_line_config():
    from ui import radiator_check as ui
    dp = _dp(fin_gaps_mm=[7.0])
    cfg = {f: getattr(dp, f) for f in dp.__dataclass_fields__}
    assert rc.RadiatorDesignPoint(**json.loads(json.dumps(cfg))) == dp
    assert ui.session_values_from_json(json.loads(json.dumps(cfg)))["rc_gaps"] == "7"


def test_the_panel_shows_for_ice_cars_too():
    """The ICE switch skips the EV body by raising _PowertrainModeSkip; a radiator check is as much an engine
    team's question, so the panel must be drawn before that raise, inside the same tab."""
    import pathlib
    src = (pathlib.Path(__file__).resolve().parents[1] / "streamlit_app.py").read_text(encoding="utf-8")
    tab = src.index("with tab_ev:")
    panel = src.index("_rc_ui.render()", tab)
    skip = src.index("raise _PowertrainModeSkip", tab)
    assert tab < panel < skip
    assert src.count("_rc_ui.render()") == 1
