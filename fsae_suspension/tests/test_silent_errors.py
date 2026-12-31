"""Errors that disappear: what used to fail without a word now says so, and the number of silent handlers only goes down."""
import ast
import json
import pathlib
from types import SimpleNamespace

import numpy as np
import pytest

from suspension import (fit_forecast, fullcar3d, ggv, laptime, live_geometry, pack_thermal, process_library, project,
                        report_store, throttle_return_ingest, transient, workspace)
from suspension import lapsim, myth_entity_engine, tiremodel
from suspension.dynamics import VehicleDynamics, VehicleParams
from suspension.kinematics import Hardpoints, SuspensionKinematics
from suspension.unreadable_files import keep_copy

ROOT = pathlib.Path(__file__).resolve().parents[1]
#  Handlers that catch everything and do nothing (pass, continue). Lower these when you remove some.
LIMITS = {"streamlit_app.py": 85, "ui": 104, "suspension": 77}


def _silent(path) -> int:
    n = 0
    for h in ast.walk(ast.parse(path.read_text(encoding="utf-8"))):
        if isinstance(h, ast.ExceptHandler) and (h.type is None or ast.unparse(h.type) in ("Exception", "BaseException")):
            n += all(isinstance(b, (ast.Pass, ast.Continue)) for b in h.body)
    return n


@pytest.mark.parametrize("where", LIMITS)
def test_no_new_silent_handlers(where):
    p = ROOT / where
    n = sum(_silent(f) for f in ([p] if p.is_file() else sorted(p.rglob("*.py"))))
    assert n <= LIMITS[where], (f"{where} has {n} handlers that catch every error and say nothing, the limit is "
                                f"{LIMITS[where]}. Show or log what went wrong, or catch only the error you expect.")
    assert n == LIMITS[where], f"Nice, {where} is down to {n}. Lower its limit here."


def _veh():
    hp = Hardpoints.default()
    return VehicleDynamics(VehicleParams(), front_kin=SuspensionKinematics(hp), rear_kin=SuspensionKinematics(hp),
                           tire=tiremodel.default_tire())


def _drawn():
    d = Hardpoints.default().as_dict()
    d["upper_outer"] = [float(v) + 7.0 for v in d["upper_outer"]]
    return d


# --- the geometry on the screens ------------------------------------------------------------------------------- #
@pytest.mark.parametrize("screen", ["ghost_topology", "inverse_genesis", "kinematik_stochastic", "morphmesh",
                                    "omnicore", "phantom_envelope", "simulforge"])
def test_every_screen_uses_the_corner_drawn_in_kinematics(screen):
    import importlib
    hp, note = importlib.import_module(f"ui.{screen}")._hardpoints_from_session({"hp": _drawn()})
    assert np.allclose(hp.upper_outer, _drawn()["upper_outer"])
    assert note == "live hardpoints from the Kinematics tab"


def test_unreadable_geometry_is_named():
    hp, note = live_geometry.hardpoints_from_session({"hp": {"upper_outer": [1, 2, 3]}})
    assert np.allclose(hp.upper_outer, Hardpoints.default().upper_outer)
    assert note.startswith(live_geometry.DEFAULT_NOTE) and "could not be read" in note
    applied = Hardpoints.default()
    assert live_geometry.hardpoints_from_session({"hardpoints": applied, "hp": _drawn()})[0] is applied
    assert live_geometry.hardpoints_from_session({})[1] == live_geometry.DEFAULT_NOTE


# --- results that carry a fallback say so ---------------------------------------------------------------------- #
def test_transient_names_what_it_could_not_read(monkeypatch):
    assert transient.TransientParams.from_vehicle(_veh()).notes == []

    def broken(*_a, **_k):
        raise ValueError("no solution")
    v = _veh()
    monkeypatch.setattr(v, "motion_ratios", broken)
    monkeypatch.setattr(v, "roll_center_height", broken)
    solver = transient.TransientSolver(v)
    assert [("motion ratios" in n, "roll centers" in n) for n in solver.p.notes] == [(True, False), (False, True)]
    track = transient.TransientParams.from_vehicle(SimpleNamespace(p=SimpleNamespace(mass=250.0)))
    assert track.mass == 250.0 and "typical FSAE values" in track.notes[0]


def test_lapsim_names_a_mass_it_could_not_read():
    v = _veh()
    assert lapsim.LapSimulator(v)._setup_warnings == []
    v.p.mass = float("nan")
    assert "mass could not be read" in lapsim.LapSimulator(v)._setup_warnings[0]


def test_lap_time_says_when_the_downforce_grip_is_the_simple_scale(monkeypatch):
    track = laptime.default_autocross()
    pt = laptime.Powertrain()
    assert "optimistic" not in laptime.simulate_lap(_veh(), track, pt).warning

    def broken(*_a, **_k):
        raise ValueError("no limit")
    monkeypatch.setattr(ggv.GGVGenerator, "_max_lateral_g_at_speed", broken)
    assert "optimistic at speed" in laptime.simulate_lap(_veh(), track, pt).warning


def test_ggv_says_when_wheel_lift_was_not_checked(monkeypatch):
    v = _veh()
    gen = ggv.GGVGenerator(v, ggv.GGVParams())
    real, calls = v.lateral_load_transfer, []

    def last_call_fails(g, *a, **k):
        import inspect
        if inspect.stack()[1].function == "_max_lateral_g_at_speed":
            calls.append(g)
            raise ValueError("no loads")
        return real(g, *a, **k)
    monkeypatch.setattr(v, "lateral_load_transfer", last_call_fails)
    gen._max_lateral_g_at_speed(15.0)
    assert calls and any("lifted inner wheel" in w for w in gen.warnings)


def test_a_fan_that_is_not_a_number_is_named():
    good = pack_thermal.Fan(x_mm=10.0, y_mm=10.0)
    assert pack_thermal._fan_is_usable(good)
    for bad in (pack_thermal.Fan(x_mm=None, y_mm=10.0), pack_thermal.Fan(x_mm=float("nan"), y_mm=10.0), object()):
        assert not pack_thermal._fan_is_usable(bad)


def test_fit_forecast_names_a_neighbor_it_could_not_check():
    v = np.array([[x, y, z] for x in (0, 1) for y in (0, 1) for z in (0, 1)], float) * 100.0
    f = [[0, 1, 3], [0, 3, 2], [4, 6, 7], [4, 7, 5], [0, 4, 5], [0, 5, 1], [2, 3, 7], [2, 7, 6], [0, 2, 6], [0, 6, 4],
         [1, 5, 7], [1, 7, 3]]
    rep = fit_forecast.mesh_report(dict(verts=v.tolist(), faces=f, size_mm=[100, 100, 100]))
    boxes = {"Radiator": {"centre": [500, 0, 0], "size": [50, 50, 50]}, "Motor": {"centre": [0, 0, 0]}}
    fit = fit_forecast.slot_fit(rep, (150, 150, 150), (0, 0, 0), boxes)
    assert fit["unchecked_neighbors"] == ["Motor"]
    assert any("Not checked against “Motor”" in i["text"] for i in fit_forecast.solidworks_forecast(rep, fit))
    assert fit_forecast.slot_fit(rep, (150, 150, 150), (0, 0, 0), boxes, exclude=("Motor",))["unchecked_neighbors"] == []


def test_a_part_that_cannot_be_drawn_is_named():
    hp = Hardpoints.default()
    ok = dict(name="Box", l_mm=100, w_mm=100, h_mm=100, x_mm=0, y_mm=0, z_mm=300)
    bad = dict(name="Broken wing", mesh=dict(verts=[[0, 0, 0], [1, 0, 0], [0, 1, 0]], faces=[["a"]]))
    fig = fullcar3d.build_full_car_figure(hp, VehicleParams(), custom_parts=[ok, bad])
    assert len(fig._skipped_parts) == 1 and fig._skipped_parts[0].startswith("Broken wing")


def test_bench_log_counts_the_rows_it_left_out():
    text = "force_N,deflection_mm\n10,1\n20,2\nsmudged,3\n40,4\n50,5\n60,6\n"
    fit = throttle_return_ingest.spring_rate_from_bench_log(text.encode())
    assert fit.n_points == 5 and any("1 row(s)" in f.message for f in fit.findings)


# --- files that cannot be read are kept ------------------------------------------------------------------------ #
def test_keep_copy_keeps_each_version_once(tmp_path):
    p = tmp_path / "a.json"
    p.write_text("one")
    first = keep_copy(str(p))
    assert keep_copy(str(p)) == first and pathlib.Path(first).read_text() == "one"
    p.write_text("two")
    assert keep_copy(str(p)) != first and len(list(tmp_path.iterdir())) == 3
    assert keep_copy(str(tmp_path / "missing")) is None


def test_saving_over_an_unreadable_project_keeps_the_old_file(tmp_path):
    p = tmp_path / "project.json"
    p.write_text('{"decisions": [1, 2')
    b = project.JSONFileBackend(str(p))
    b.write({"x": 1})
    b.write({"x": 2})
    assert b.read() == {"x": 2} and (tmp_path / "project.json.unreadable").read_text() == '{"decisions": [1, 2'
    assert len(list(tmp_path.iterdir())) == 2


def test_an_unreadable_process_library_is_kept(tmp_path):
    x, c = tmp_path / "lib.xlsx", tmp_path / "lib.csv"
    x.write_bytes(b"not a workbook")
    assert len(process_library.load_library(str(x), str(c))) > 0
    assert (tmp_path / "lib.xlsx.unreadable").read_bytes() == b"not a workbook"


def test_unreadable_team_rules_are_kept(tmp_path):
    p = tmp_path / "rules.json"
    p.write_text("{broken")
    author = myth_entity_engine.MythAuthor(local_path=str(p))
    assert author._read_local() == {"entities": [], "relationships": []}
    assert (tmp_path / "rules.json.unreadable").read_text() == "{broken"


def test_a_workspace_file_that_cannot_be_read_is_kept(tmp_path):
    cls = next(v for k, v in vars(workspace).items() if isinstance(v, type) and hasattr(v, "_readable"))
    b = object.__new__(cls)
    b.dir, b.path, b.workspace_id = str(tmp_path), str(tmp_path / "ws.json"), "w1"
    (tmp_path / "ws.json").write_text("{broken")
    b.write({"workspace_id": "w1"})
    assert json.loads((tmp_path / "ws.json").read_text())["workspace_id"] == "w1"
    assert (tmp_path / "ws.json.unreadable").read_text() == "{broken"


def test_a_report_from_a_newer_version_stays_in_the_list():
    rows = [dict(id="1", title="Uprights", author="A", added_later=3), dict(title="no id")]
    assert [r.title for r in report_store.deserialize_reports(rows)] == ["Uprights"]


# --- the combustion Publish button ----------------------------------------------------------------------------- #
def test_combustion_publish_reaches_the_ledger():
    from streamlit.testing.v1 import AppTest
    at = AppTest.from_string(f"""
import sys
sys.path.insert(0, {str(ROOT)!r})
import streamlit as st
from suspension import interfaces
from ui import ice_powertrain
st.session_state.setdefault("ledger", interfaces.blank_ledger().as_dict())
ice_powertrain.render()
""", default_timeout=120).run()
    at.button(key="ice_publish").click().run()
    assert not at.exception and any(s.value == "Published." for s in at.success)
    from suspension.interfaces import IntegrationLedger
    row = IntegrationLedger.from_dict(at.session_state["ledger"]).get("powertrain")
    assert row.peak_torque_nm > 0 and row.peak_power_kw > 0
