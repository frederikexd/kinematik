# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""Word-for-word golden for the Proof Engine (suspension/proof_engine.py).

Three ledgers (estimates, a mixed set with measured and stale evidence and overrides, a sparse one) go through every
default objective: the uncertainty report, the objective grade at three share floors, the proof plan with the default
and hand-made actions, and both Markdown renders. The grade and staleness tables, the quantity helpers on good, bad
and missing dates, the aggregation rules, the objective surrogates at and past their clamps, and contracts created,
judged on every verdict, tampered with and rendered are pinned too. Everything runs on a fixed date.

Regenerate after a deliberate change: KINEMATIK_REGOLD=1 pytest tests/test_mutation_proof_engine.py
"""
from __future__ import annotations

import datetime as dt
import inspect
import json
import math
import os
from dataclasses import asdict
from pathlib import Path

import pytest

from tests._golden import _same

from suspension import proof_engine as pe
from suspension.interfaces import SubsystemInterface, blank_ledger

GOLD = Path(__file__).parent / "golden" / "proof_engine.json"
TODAY = dt.date(2026, 7, 17)
G = pe.EvidenceGrade


def _r(v):
    if isinstance(v, float):
        return v if not math.isfinite(v) else float(f"{v:.10g}")
    if isinstance(v, dict):
        return {str(k): _r(x) for k, x in v.items()}
    if isinstance(v, (list, tuple)):
        return [_r(x) for x in v]
    if isinstance(v, G):
        return v.value
    return v


def _ledgers() -> dict:
    a = blank_ledger()
    a.set(SubsystemInterface(name="chassis", mass_kg=45.0, cg_z_mm=300.0, is_estimate=True))
    a.set(SubsystemInterface(name="powertrain", mass_kg=60.0, cg_z_mm=320.0, peak_power_kw=68.0, heat_reject_w=3200.0,
                             is_estimate=True))
    a.set(SubsystemInterface(name="cooling", mass_kg=6.0, cooling_airflow_cms=0.14, is_estimate=False))
    b = blank_ledger()
    b.set(SubsystemInterface(name="chassis", mass_kg=40.0, cg_z_mm=290.0, cg_x_mm=800.0, is_estimate=False,
                             updated_on="2025-11-01T10:00"))
    b.set(SubsystemInterface(name="powertrain", mass_kg=70.0, cg_z_mm=330.0, cg_x_mm=1200.0, peak_power_kw=85.0,
                             peak_torque_nm=230.0, heat_reject_w=5000.0, power_draw_w=400.0, peak_current_a=300.0,
                             is_estimate=True, updated_on="2026-07-10"))
    b.set(SubsystemInterface(name="cooling", mass_kg=8.0, cooling_airflow_cms=0.2, power_draw_w=150.0,
                             is_estimate=False))
    b.set(SubsystemInterface(name="aerodynamics", mass_kg=12.0, mount_load_n=900.0, downforce_n_at_v=(600.0, 20.0),
                             brake_torque_nm=50.0, is_estimate=True))
    b.set(SubsystemInterface(name="brakes", brake_torque_nm=600.0, cooling_airflow_cms=0.05, is_estimate=False))
    c = blank_ledger()
    c.set(SubsystemInterface(name="electrics", power_draw_w=250.0, voltage_v=400.0, is_estimate=True))
    return {"estimates": (a, None),
            "mixed": (b, {"chassis.mass_kg": {"grade": "measured", "measured_on": "2026-05-01", "source": "scales"},
                          "powertrain.cg_z_mm": {"grade": "guess"},
                          "cooling.cooling_airflow_cms": {"grade": "verified", "measured_on": "2024-01-01"},
                          "nothing.here": {"grade": "measured"}}),
            "sparse": (c, {})}


ACTIONS = [pe.EvidenceAction("cheap", "Cheap check", "workshop", 0.5, ["mass_kg", "cg_z_mm"], G.MEASURED, "do it"),
           pe.EvidenceAction("free", "Free check", "desk", 0.0, ["peak_power_kw"], G.VERIFIED),
           pe.EvidenceAction("worse", "Re-guess", "meeting", 1.0, ["mass_kg"], G.GUESS),
           pe.EvidenceAction("none", "Nothing", "x", 1.0, ["no_channel"], G.VERIFIED)]


def _rep(r) -> dict:
    d = asdict(r)
    d["grade"] = r.grade.value
    return _r(d)


def _objectives() -> dict:
    out = {}
    for ln, (led, ov) in _ledgers().items():
        qs = pe.build_uncertainty_ledger(led, ov)
        out[f"{ln}|qs"] = [_r(q.as_dict()) for q in qs]
        out[f"{ln}|car"] = _r(pe.aggregate(qs))
        out[f"{ln}|grades"] = _r(pe.aggregate_grades(qs))
        for o in pe.DEFAULT_OBJECTIVES:
            rep = pe.analyze_objective(o, qs, TODAY)
            plan = pe.plan_proofs(o, qs, today=TODAY)
            plan2 = pe.plan_proofs(o, qs, ACTIONS, today=TODAY)
            out[f"{ln}|{o.key}"] = {
                "obj": [o.key, o.label, o.unit, o.confidence, o.better, inspect.cleandoc(o.doc)[:40]],
                "report": _rep(rep), "plan": _r(asdict(plan)), "plan2": _r(asdict(plan2)),
                "grade": [_r(list(pe.objective_grade(o, qs, today=TODAY))),
                          _r(list(pe.objective_grade(o, qs, rep, share_floor=0.5, today=TODAY))),
                          _r(list(pe.objective_grade(o, qs, rep, share_floor=2.0, today=TODAY)))],
                "md": pe.render_proof_plan_md(plan, rep), "md_frame": pe.render_proof_plan_md(plan2, rep, "ISO 8855")}
    return out


def _parts() -> dict:
    out = {"grades": [[g.value, g.base_rel_unc, g.rank, g.label] for g in G],
           "stale": [[_r(pe.effective_rel_unc(g, d)) for d in (-5, 0, 0.5, 90, 180, 270, 365, 1000, 1e9)] for g in G],
           "stale_default": [pe.effective_rel_unc(g) for g in G]}
    q = pe.Quantity("s.mass_kg", "s", "mass_kg", "s mass", 20.0, "kg", G.MEASURED, "2026-07-01", "scales")
    rows = []
    for mo in ("", "2026-07-01", "2026-07-17T09:00", "2026-07-01T09:00", "2027-01-01", "bad-date", "2026-01-17", "2025-07-17"):
        for v in (20.0, -20.0, 0.0):
            q2 = pe.Quantity("k", "s", "mass_kg", "l", v, "kg", G.MEASURED, mo)
            rows.append([mo, v, q2.age_days(TODAY), _r(q2.rel_unc(TODAY)), _r(q2.abs_unc(TODAY))])
    out["quantity"] = rows
    out["age_today"] = pe.Quantity("k", "s", "c", "l", 1.0, "u", G.GUESS, "2000-01-01").age_days() > 9000
    out["rel_default"] = [_r(pe.Quantity("k", "s", "c", "l", 1.0, "u").rel_unc()),
                          _r(pe.Quantity("k", "s", "c", "l", 3.0, "u").abs_unc())]
    out["as_dict"] = q.as_dict()
    out["from_dict"] = [pe.Quantity.from_dict({"key": "a", "subsystem": "b", "channel": "c", "label": "d", "value": 1,
                                               "unit": "u", "junk": 9}).as_dict(),
                        pe.Quantity.from_dict({**q.as_dict(), "grade": "verified"}).as_dict()]

    def Q(sub, ch, v, g=G.ESTIMATE):
        return pe.Quantity(f"{sub}.{ch}", sub, ch, f"{sub} {ch}", v, "u", g)
    sets = {"weighted": [Q("a", "mass_kg", 10), Q("b", "mass_kg", 30), Q("a", "cg_z_mm", 100), Q("b", "cg_z_mm", 300),
                         Q("c", "cg_z_mm", 900)],
            "no_mass": [Q("a", "cg_z_mm", 100, G.GUESS), Q("b", "cg_x_mm", 300, G.VERIFIED), Q("c", "cg_x_mm", 500)],
            "zero_mass": [Q("a", "mass_kg", 0.0), Q("b", "mass_kg", 5.0), Q("a", "cg_z_mm", 100), Q("c", "cg_z_mm", 50)],
            "masses_cancel": [Q("a", "mass_kg", 5.0), Q("b", "mass_kg", -5.0), Q("c", "mass_kg", 1.0),
                              Q("a", "cg_z_mm", 100), Q("b", "cg_z_mm", 200)],
            "den_zero": [Q("a", "mass_kg", 5.0), Q("b", "mass_kg", -5.0), Q("a", "cg_z_mm", 100),
                         Q("b", "cg_z_mm", 300)],
            "minmax": [Q("a", "peak_power_kw", 50), Q("b", "peak_power_kw", 70, G.MEASURED),
                       Q("a", "cooling_airflow_cms", 0.3), Q("b", "cooling_airflow_cms", 0.1, G.GUESS),
                       Q("a", "heat_reject_w", 100), Q("b", "heat_reject_w", 200), Q("a", "power_draw_w", 7),
                       Q("a", "voltage_v", 400), Q("a", "brake_torque_nm", 9), Q("b", "mount_load_n", 4),
                       Q("c", "peak_torque_nm", 1), Q("c", "peak_current_a", 2)],
            "empty": [],
            "neg_total": [Q("a", "mass_kg", 5.0), Q("b", "mass_kg", -6.0), Q("a", "cg_z_mm", 100), Q("c", "cg_z_mm", 300)],
            "zero_total": [Q("a", "mass_kg", 5.0), Q("b", "mass_kg", -5.0), Q("a", "cg_z_mm", 100),
                           Q("c", "cg_z_mm", 300)],
            "small_total": [Q("a", "mass_kg", 5.0), Q("b", "mass_kg", -4.5), Q("a", "cg_z_mm", 100),
                            Q("c", "cg_z_mm", 300)],
            "small_den": [Q("a", "mass_kg", 0.5), Q("a", "cg_z_mm", 100), Q("c", "cg_z_mm", 300)]}
    out["aggregate"] = {k: [_r(pe.aggregate(v)), _r(pe.aggregate_grades(v))] for k, v in sets.items()}
    objs = {o.key: o for o in pe.DEFAULT_OBJECTIVES}
    cars = [{}, {"mass_kg": 240.0, "cg_z_mm": 290.0, "peak_power_kw": 70.0}, {"peak_power_kw": 100.0},
            {"peak_power_kw": 20.0}, {"peak_power_kw": 30.0}, {"heat_reject_w": 3000.0, "cooling_airflow_cms": 0.0},
            {"heat_reject_w": 3000.0, "cooling_airflow_cms": 0.1}, {"power_draw_w": 600.0, "mass_kg": 200.0},
            {"heat_reject_w": 1.0, "cooling_airflow_cms": -1.0}, {"heat_reject_w": 3000.0}]
    out["surrogates"] = {k: [_r(o.fn(c)) for c in cars] for k, o in objs.items()}
    flat = pe.Objective("flat", "Flat", "u", lambda car: 1.0, "exact", "lower")
    qs = sets["minmax"]
    out["flat"] = [_rep(pe.analyze_objective(flat, qs, TODAY)), _r(list(pe.objective_grade(flat, qs, today=TODAY))),
                   _r(list(pe.objective_grade(flat, [], today=TODAY))), _rep(pe.analyze_objective(flat, [], TODAY))]
    zero = [pe.Quantity("z.mass_kg", "z", "mass_kg", "z", 0.0, "kg", G.MEASURED)]
    out["zero_value"] = _rep(pe.analyze_objective(objs["total_mass_kg"], zero, TODAY))
    many = [pe.Quantity(f"s{i}.mass_kg", f"s{i}", "mass_kg", f"s{i} mass", 10.0 + i, "kg",
                        G.MODELLED if i % 2 else G.ESTIMATE) for i in range(15)]
    mrep = pe.analyze_objective(objs["total_mass_kg"], many, TODAY)
    out["many"] = [_rep(mrep), pe.render_proof_plan_md(pe.plan_proofs(objs["total_mass_kg"], many, today=TODAY), mrep)]
    lap = pe.analyze_objective(objs["laptime_s"], many, TODAY)
    out["other_report"] = [_r(list(pe.objective_grade(objs["total_mass_kg"], sets["minmax"], lap, today=TODAY))),
                           _r(list(pe.objective_grade(objs["total_mass_kg"], many, mrep,
                                                      share_floor=mrep.attributions[-1].share, today=TODAY))),
                           _r(list(pe.objective_grade(objs["total_mass_kg"], many, mrep,
                                                      share_floor=mrep.attributions[0].share, today=TODAY)))]
    out["actions"] = [[a.key, a.label, a.tool, a.hours, a.channels, a.resulting_grade.value, a.brief[:30]]
                      for a in pe.DEFAULT_ACTIONS]
    out["objectives"] = [[o.key, o.label, o.unit, o.confidence, o.better, inspect.cleandoc(o.doc)] for o in pe.DEFAULT_OBJECTIVES]
    out["meta"] = [pe._PLAUSIBILITY_SIGMA, [v.value for v in pe.Verdict], dict(pe._CHANNEL_META)]
    return out


def _contracts() -> dict:
    q = pe.Quantity("chassis.mass_kg", "chassis", "mass_kg", "chassis mass", 45.0, "kg", G.ESTIMATE, "2026-07-01")
    act = pe.DEFAULT_ACTIONS[0]
    out = {}
    c = pe.create_contract(act, q, 40.0, 50.0, "fits the budget", author="FT", today=TODAY, contract_id="vc_1")
    out["created"] = _r(c.as_dict())
    out["auto_id"] = pe.create_contract(act, q, 40, 50, "note", today=TODAY).id
    out["auto_id_other"] = pe.create_contract(act, q, 40, 50, "other note", today=TODAY).id
    out["today_default"] = pe.create_contract(act, q, 40, 50, "n").created_on == dt.date.today().isoformat()
    out["edge_band"] = _r(pe.create_contract(act, q, 45.0, 45.0, "point band", today=TODAY).as_dict())
    try:
        pe.create_contract(act, q, 50.0, 40.0, "inverted", today=TODAY)
        out["inverted"] = "created"
    except ValueError as e:
        out["inverted"] = str(e)
    for m in (45.0, 40.0, 50.0, 39.99, 50.01, c.plaus_lo, c.plaus_hi, c.plaus_lo - 0.01, c.plaus_hi + 0.01, 1000.0):
        j = pe.judge_result(c, m, today=TODAY)
        out[f"judge|{m}"] = [_r(j.as_dict()), j.verify_seal(), pe.render_contract_brief_md(j, act, "ISO")]
    out["judge_default_day"] = pe.judge_result(c, 45.0).judged_on == dt.date.today().isoformat()
    out["original_untouched"] = [c.status, c.result_value, c.verify_seal()]
    t = pe.ValidationContract.from_dict({**c.as_dict(), "pass_hi": 60.0, "extra": 1})
    out["tampered"] = [t.verify_seal(), t.compute_seal() != c.seal]
    try:
        pe.judge_result(t, 45.0, today=TODAY)
        out["tampered_judge"] = "judged"
    except ValueError as e:
        out["tampered_judge"] = str(e)
    blank = pe.ValidationContract.from_dict({**c.as_dict(), "seal": ""})
    out["no_seal"] = [blank.verify_seal(), blank.compute_seal() == c.seal]
    out["payload"] = c._payload()
    out["briefs"] = [pe.render_contract_brief_md(c), pe.render_contract_brief_md(c, act),
                     pe.render_contract_brief_md(pe.create_contract(act, q, 1, 2, "n", today=TODAY, contract_id="x"),
                                                 pe.EvidenceAction("k", "l", "t", 1, [], G.GUESS))]
    return out


def _cases() -> dict:
    return {"objectives": _objectives, "parts": _parts, "contracts": _contracts}


_CASES = _cases()
if os.environ.get("KINEMATIK_REGOLD"):
    GOLD.write_text(json.dumps({k: json.loads(json.dumps(f(), ensure_ascii=False, default=str))
                                for k, f in _CASES.items()}, ensure_ascii=False, indent=0) + "\n", encoding="utf-8")


def _want():
    return json.loads(GOLD.read_text(encoding="utf-8"))


def test_the_golden_names_every_case():
    assert set(_CASES) == set(_want())


@pytest.mark.parametrize("case", sorted(_CASES))
def test_every_case_word_for_word(case):
    _same(json.loads(json.dumps(_CASES[case](), ensure_ascii=False, default=str)), _want()[case], case, rel=1e-9, abs_=2e-8)
