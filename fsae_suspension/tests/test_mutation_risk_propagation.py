# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""Word-for-word golden for cross-discipline risk propagation (suspension/risk_propagation.py).

Every coupling channel is changed up, down, not at all, from and to undeclared, and to non-numeric values, against
ledgers with and without the limits the solver bridges read (over and under each limit); interface edits are
propagated and rendered; the DFMEA mapping runs over the seed log and hand-made rows at three overlap thresholds.
Every effect, summary, suggestion and Markdown line is pinned.

Regenerate after a deliberate change: KINEMATIK_REGOLD=1 pytest tests/test_mutation_risk_propagation.py
"""
from __future__ import annotations

import json
import os
from pathlib import Path

import pytest

from suspension import dfmea
from suspension import risk_propagation as rp
from suspension.interfaces import SubsystemInterface, blank_ledger

GOLD = Path(__file__).parent / "golden" / "risk_propagation.json"


def _ledgers() -> dict:
    def lim(load=7000.0, airflow=0.20, torque=200.0, upright=8000.0, susp=True):
        led = blank_ledger()
        led.driveline_torque_limit_nm = torque
        led.upright_design_load_n = upright
        led.total_cooling_airflow_cms = airflow
        if susp:
            led.set(SubsystemInterface(name="suspension", mount_load_n=load))
        else:
            led.interfaces.pop("suspension", None)
        return led

    class Broken:
        def __getattr__(self, name):
            raise RuntimeError(f"no {name}")

    return {"blank": blank_ledger(), "limits": lim(), "over": lim(load=9000.0, airflow=0.001),
            "edge": lim(load=8000.0, airflow=0.1, torque=230.0), "no_susp": lim(susp=False),
            "susp_undeclared": lim(load=None), "zero_air": lim(airflow=0.0), "broken": Broken()}


VALUES = [(30.0, 35.0), (35.0, 30.0), (10.0, 10.0), (None, 5.0), (5.0, None), (None, None), ("x", "y"),
          ((600.0, 20.0), (700.0, 20.0)), (150.0, 230.0), (150.0, 190.0), (1000.0, 5000.0), (0, 0.0),
          (3618.0, 3619.0), ("12", "11")]


def _eff(e) -> list:
    d = e.as_dict()
    return [d["source_subsystem"], d["source_channel"], d["target_subsystem"], d["mechanism"][:40], d["direction"],
            d["confidence"], d["dfmea_failure_modes"], d["severity_hint"], d["detail"],
            None if d["delta_value"] is None else round(d["delta_value"], 9), d["delta_unit"], e.headline()]


def _propagate() -> dict:
    out = {}
    keys = sorted(rp._COUPLING_INDEX) + [("chassis", "nothing"), ("ghost", "mass_kg")]
    for lname, led in _ledgers().items():
        for sub, ch in keys:
            for ov, nv in VALUES:
                out[f"{lname}|{sub}|{ch}|{ov}|{nv}"] = [_eff(e) for e in rp.propagate_change(led, sub, ch, ov, nv)]
    return out


def _edits() -> dict:
    led = _ledgers()["limits"]
    S = SubsystemInterface
    pairs = {
        "new_powertrain": (None, S(name="powertrain", mass_kg=40.0, peak_torque_nm=230.0, heat_reject_w=5000.0)),
        "powertrain_up": (S(name="powertrain", mass_kg=40.0, peak_torque_nm=150.0, cg_z_mm=300.0),
                          S(name="powertrain", mass_kg=45.0, peak_torque_nm=190.0, cg_z_mm=280.0)),
        "same": (S(name="chassis", mass_kg=30.0), S(name="chassis", mass_kg=30.0)),
        "no_couplings": (S(name="chassis", env_x_mm=100.0), S(name="chassis", env_x_mm=120.0, voltage_v=12.0)),
        "aero": (S(name="aerodynamics", downforce_n_at_v=(600.0, 20.0), drag_n_at_v=(200.0, 20.0)),
                 S(name="aerodynamics", downforce_n_at_v=(700.0, 20.0), drag_n_at_v=(180.0, 20.0),
                   mount_load_n=900.0)),
        "neutral_only": (S(name="powertrain", cg_z_mm=300.0), S(name="powertrain", cg_z_mm=300.0, max_temp_c=60.0)),
        "brakes_down": (S(name="brakes", brake_torque_nm=900.0), S(name="brakes", brake_torque_nm=700.0)),
    }
    out = {}
    for name, (o, n) in pairs.items():
        r = rp.propagate_interface_edit(led, o, n)
        out[name] = {"report": json.loads(json.dumps(r.as_dict(), default=list)), "effects": [_eff(e) for e in r.effects], "worst": r.worst_direction(),
                     "touched": r.touched_failure_modes(),
                     "md": rp.build_propagation_markdown(r), "md_team": rp.build_propagation_markdown(r, "UCT", "2027"),
                     "md_season": rp.build_propagation_markdown(r, season="2027")}
    empty = rp.PropagationReport(notes=["a note", "another"])
    out["empty_md"] = rp.build_propagation_markdown(empty, "T")
    neutral = rp.PropagationReport(changes=[("chassis", "mass_kg", 1, 1), ("chassis", "odd_channel", 1, 2)], effects=[
        rp.Effect("chassis", "mass_kg", "suspension", "line one\nline two", rp.Direction.NEUTRAL, rp.Confidence.JUDGEMENT),
        rp.Effect("chassis", "odd_channel", "x", "m", rp.Direction.BETTER, rp.Confidence.COUPLED, ["A", "B", "A"],
                  delta_value=-2.5, delta_unit=""),
        rp.Effect("chassis", "mass_kg", "y", "m", rp.Direction.WORSE, rp.Confidence.MEASURED, ["B", "C"],
                  delta_value=0.0, delta_unit="kg")], notes=["n1"])
    out["mixed"] = {"md": rp.build_propagation_markdown(neutral), "summary": neutral.summary(),
                    "worst": neutral.worst_direction(), "heads": [e.headline() for e in neutral.effects]}
    only_better = rp.PropagationReport(effects=[neutral.effects[1]])
    only_neutral = rp.PropagationReport(effects=[neutral.effects[0]])
    out["worst"] = [only_better.worst_direction(), only_neutral.worst_direction(), rp.PropagationReport().worst_direction()]
    return out


def _dfmea() -> dict:
    led = _ledgers()["limits"]
    S = SubsystemInterface
    reports = {
        "torque": rp.propagate_interface_edit(led, S(name="powertrain", peak_torque_nm=150.0, heat_reject_w=4000.0,
                                                     peak_current_a=200.0),
                                              S(name="powertrain", peak_torque_nm=230.0, heat_reject_w=6000.0,
                                                peak_current_a=250.0)),
        "lighter": rp.propagate_interface_edit(led, S(name="chassis", mass_kg=35.0, cg_z_mm=300.0),
                                               S(name="chassis", mass_kg=30.0, cg_z_mm=280.0)),
        "aero": rp.propagate_interface_edit(led, S(name="aerodynamics", mount_load_n=500.0, drag_n_at_v=(200.0, 20.0)),
                                            S(name="aerodynamics", mount_load_n=900.0, drag_n_at_v=(250.0, 20.0))),
        "neutral": rp.PropagationReport(effects=[rp.Effect("a", "b", "c", "m", rp.Direction.NEUTRAL,
                                                           rp.Confidence.COUPLED, ["Driveshaft / CV failure"]),
                                                 rp.Effect("a", "b", "c", "m", rp.Direction.WORSE,
                                                           rp.Confidence.COUPLED, ["Driveshaft / CV failure"])]),
        "blank_fields": rp.PropagationReport(effects=[rp.Effect("a", "b", "c", "m", rp.Direction.BETTER,
                                                                rp.Confidence.JUDGEMENT, ["None", "xxxx"])]),
    }
    rows = [{"Failure Mode": "Shaft fails", "Severity": 5, "Occurrence": "x", "Detection": 3}] + dfmea.seed_rows() + [
        {"Failure Mode": "Driveshaft CV joint cracks", "Item / Component": "Halfshaft", "Subsystem": "Powertrain",
         "Severity": 8, "Occurrence": 10, "Detection": 4, "Owner": "pt"},
        {"Failure Mode": "Driveshaft CV joint cracks", "Item / Component": "Halfshaft", "Subsystem": "Powertrain",
         "Severity": 8, "Occurrence": 1, "Detection": 4, "Owner": "pt2"},
        {"Failure Mode": "Shaft fails", "Severity": 5, "Occurrence": "x", "Detection": 3},
        {"Failure Mode": "Lap time slow", "Severity": 3, "Occurrence": 5, "Detection": 5, "Owner": "veh"},
        {"Failure Mode": "Lap time slow on the brakes", "Severity": 3, "Occurrence": 1, "Detection": 5},
        {"Failure Mode": "Mount bracket bolt fatigue", "Item / Component": "Aero mount", "Severity": 6,
         "Occurrence": 3, "Detection": 2},
        {"Failure Mode": "Coolant pump cavitates", "Severity": 7, "Occurrence": 4, "Detection": 6},
        {"Failure Mode": "thermal", "Severity": 2, "Occurrence": 2, "Detection": 2},
        {"Severity": 4, "Occurrence": 4, "Detection": 4},
        {"Severity": 4, "Occurrence": 4, "Detection": 4, "Failure Mode": "x"},
    ]
    out = {}
    for name, r in reports.items():
        for mo in (1, 2, 3):
            out[f"{name}|{mo}"] = rp.dfmea_deltas(r, rows, min_overlap=mo)
        out[f"{name}|default"] = rp.dfmea_deltas(r, rows)
    return json.loads(json.dumps(out, default=str))


def _small() -> dict:
    texts = ["shaft/cv failure", "Driveshaft / CV failure", "a b", "Sprocket / output-shaft failure", "", "x", "Lap",
             "Upright / mount overload", "  THERMAL   derate!! ", "a-b c_d e.f", "LV bus under-capacity"]
    rows = ["Tooth root yields under peak chain tension", "shaft cv fails", "hub bearing", "", "lap time",
            "overheat derate", "LV brownout supply", "x", "thermal"]
    return {
        "tokenise": [sorted(rp._tokenise(t)) for t in texts] + [sorted(rp._tokenise(123))],
        "expand": [sorted(rp._expand(rp._tokenise(t))) for t in texts],
        "matches": [[rp._fm_matches(t, r, mo) for r in rows for mo in (0, 1, 2, 3)] for t in texts],
        "matches_default": [[rp._fm_matches(t, r) for r in rows] for t in texts],
        "flip": [rp._flip(d).value for d in rp.Direction],
        "magnitude": [rp._magnitude(a, b) for a, b in ((1, 3), (3, 1), ("2", "5"), (None, 1), ("x", 1), (1, None))],
        "direction": [[c.direction_for(o, n).value for o, n in VALUES] for c in rp.COUPLINGS],
        "labels": rp.CHANNEL_LABELS,
        "confidence": [[c.value, c.label, c.evidence_grade.value] for c in rp.Confidence],
        "catalog": rp.coupling_catalog(),
        "index": {f"{k[0]}|{k[1]}": [c.target_subsystem for c in v] for k, v in rp._index().items()},
        "solvers": {
            "mass": [rp._solver_mass_to_laptime(None, a, b) for a, b in ((1.0, 2.0), ("x", 1.0))],
            "torque": [rp._solver_torque_to_driveline(led, 0, t) for led in _ledgers().values()
                       if not hasattr(led, "__getattr__") for t in (100.0, 200.0, 230.0, "x", None)],
            "heat": [rp._solver_heat_to_cooling(led, 0, q) for led in _ledgers().values()
                     if not hasattr(led, "__getattr__") for q in (1000.0, 3618.0, 3619.0, 1e6, "x")],
            "upright": [rp._solver_torque_to_upright(led, 0, 0) for led in _ledgers().values()
                        if not hasattr(led, "__getattr__")],
        },
        "effect_dict": rp.Effect("a", "peak_power_kw", "b", "m", rp.Direction.WORSE, rp.Confidence.COUPLED,
                                 delta_value=1.5, delta_unit="kW").as_dict(),
    }


def _cases() -> dict:
    return {"propagate": _propagate, "edits": _edits, "dfmea": _dfmea, "small": _small}


def _want() -> dict:
    return json.loads(GOLD.read_text(encoding="utf-8"))


_CASES = _cases()
if os.environ.get("KINEMATIK_REGOLD"):
    GOLD.write_text(json.dumps({k: json.loads(json.dumps(f(), ensure_ascii=False, default=str))
                                for k, f in _CASES.items()}, ensure_ascii=False, indent=0) + "\n", encoding="utf-8")


def test_the_golden_names_every_case():
    assert set(_CASES) == set(_want())


@pytest.mark.parametrize("case", sorted(_CASES))
def test_every_case_word_for_word(case):
    got = json.loads(json.dumps(_CASES[case](), ensure_ascii=False, default=str))
    assert got == _want()[case], case
