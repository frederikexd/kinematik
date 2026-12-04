# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""Word-for-word golden for the Phantom Car margin audit (suspension/phantom_car.py).

Two decks (all estimates, and a mixed one with measured, guessed and stale evidence) are audited under charters at
three percentiles with the demo declarations, the seeded ones, and a grid of hand-made declarations on every consumed
channel and on subsystem channels: hedged by fractions and multiples of sigma either way, with and without a design
factor, high- and low-adverse, plus keys that match nothing. Broken and missing seals, custom objectives, the
standard-normal helpers, the odds wording, the adverse-direction probe and the car-delta translation are pinned too,
and every docket is rendered. Everything runs on a fixed date.

Regenerate after a deliberate change: KINEMATIK_REGOLD=1 pytest tests/test_mutation_phantom_car.py
"""
from __future__ import annotations

import datetime as dt
import json
import math
import os
from dataclasses import asdict
from pathlib import Path

import pytest

from suspension import phantom_car as pc
from suspension import proof_engine as pe
from suspension.interfaces import SubsystemInterface, blank_ledger

GOLD = Path(__file__).parent / "golden" / "phantom_car.json"
TODAY = dt.date(2026, 7, 17)


def _r(v):
    if isinstance(v, float):
        return v if not math.isfinite(v) else float(f"{v:.10g}")
    if isinstance(v, dict):
        return {str(k): _r(x) for k, x in v.items()}
    if isinstance(v, (list, tuple)):
        return [_r(x) for x in v]
    return v


def _decks() -> dict:
    a = blank_ledger()
    a.set(SubsystemInterface(name="chassis", mass_kg=45.0, cg_z_mm=300.0, mount_load_n=4200.0, is_estimate=True))
    a.set(SubsystemInterface(name="powertrain", mass_kg=60.0, cg_z_mm=320.0, peak_power_kw=68.0, peak_torque_nm=180.0,
                             heat_reject_w=3200.0, is_estimate=True))
    a.set(SubsystemInterface(name="accumulator", mass_kg=55.0, peak_current_a=180.0, power_draw_w=350.0,
                             is_estimate=True))
    a.set(SubsystemInterface(name="cooling", mass_kg=6.0, cooling_airflow_cms=0.14, is_estimate=True))
    b = blank_ledger()
    b.set(SubsystemInterface(name="chassis", mass_kg=40.0, cg_z_mm=290.0, mount_load_n=3000.0, is_estimate=False,
                             updated_on="2025-06-01"))
    b.set(SubsystemInterface(name="powertrain", mass_kg=70.0, cg_z_mm=330.0, peak_power_kw=85.0,
                             heat_reject_w=5000.0, power_draw_w=200.0, is_estimate=True))
    b.set(SubsystemInterface(name="cooling", mass_kg=8.0, cooling_airflow_cms=0.2, power_draw_w=150.0,
                             is_estimate=False))
    ov = {"chassis.mass_kg": {"grade": "measured", "measured_on": "2026-07-01"},
          "powertrain.heat_reject_w": {"grade": "guess"}, "cooling.cooling_airflow_cms": {"grade": "verified"}}
    c = blank_ledger()
    c.set(SubsystemInterface(name="accumulator", mass_kg=10.0, voltage_v=400.0, is_estimate=True))
    c.set(SubsystemInterface(name="frame", mass_kg=20.0, mount_load_n=100.0, is_estimate=False))
    aging = {"frame.mass_kg": {"grade": "modelled", "measured_on": "2025-11-16"}}
    return {"estimates": pe.build_uncertainty_ledger(a), "mixed": pe.build_uncertainty_ledger(b, ov),
            "aging": pe.build_uncertainty_ledger(c, aging)}


def _grid(cars: dict) -> list:
    decs = []
    keys = ["accumulator.voltage_v"] + sorted(cars) + ["accumulator.mass_kg", "powertrain.cg_z_mm", "powertrain.mass_kg", "chassis.mount_load_n",
                           "nothing.here", "car.voltage_v"]
    for key in keys:
        cq = cars.get(key)
        nominal, sigma = (cq.value, cq.sigma) if cq else (100.0, 10.0)
        for adverse in ("high", "low"):
            d = 1.0 if adverse == "high" else -1.0
            for dz in (-1.0, -0.2, 0.0, 0.3, 1.0, 1.64, 2.5, 6.0):
                decs.append(pc.MarginDeclaration(f"c{dz:+}", key, adverse, nominal + d * dz * sigma, 1.0, "r"))
            for f in (1.1, 1.5):
                decs.append(pc.MarginDeclaration(f"f{f}", key, adverse, nominal, f, ""))
    return decs


def _audit_dict(a) -> dict:
    d = asdict(a)
    return _r(d)


def _audits() -> dict:
    out = {}
    for dn, qs in _decks().items():
        cars = pc.car_quantities(qs, TODAY)
        out[f"{dn}|cars"] = _r({k: asdict(v) for k, v in cars.items()})
        out[f"{dn}|seed"] = [d.as_dict() for d in pc.seed_declarations(qs, TODAY)]
        out[f"{dn}|demo"] = _r([d.as_dict() for d in pc.demo_declarations(qs, TODAY)])
        for pct in (90.0, 95.0, 99.9):
            ch = pc.create_charter(pct, note="n", author="a", today=TODAY)
            for name, decs in (("demo", pc.demo_declarations(qs, TODAY)), ("seed", pc.seed_declarations(qs, TODAY)),
                               ("grid", _grid(cars))):
                a = pc.audit(ch, decs, qs, today=TODAY)
                out[f"{dn}|{pct}|{name}"] = _audit_dict(a)
                out[f"{dn}|{pct}|{name}|md"] = pc.render_docket_md(a, "ISO 8855" if pct == 95.0 else "")
        flat = pe.Objective("flat", "Flat", "u", lambda car: 1.0, "exact", "lower")
        up = pe.Objective("up", "Mass up is good", "kg", lambda car: car.get("mass_kg", 0.0), "exact", "higher")
        a = pc.audit(pc.create_charter(95.0, today=TODAY), pc.demo_declarations(qs, TODAY), qs, [flat, up], TODAY)
        out[f"{dn}|custom_objectives"] = _audit_dict(a)
        out[f"{dn}|no_decls"] = pc.render_docket_md(pc.audit(pc.create_charter(95.0, today=TODAY), [], qs,
                                                             today=TODAY))
    return out


def _parts() -> dict:
    qs = _decks()["estimates"]
    cars = pc.car_quantities(qs, TODAY)
    out = {"phi": [_r(pc.phi(z)) for z in (-3.0, -1.0, 0.0, 0.5, 1.0, 1.6449, 2.0, 6.0, 9.0)]}
    zs = []
    for p in (50.0, 50.0001, 75.0, 84.13, 95.0, 97.72, 99.9, 99.99999, 100.0, 120.0, 10.0):
        try:
            zs.append(_r(pc.z_from_percentile(p)))
        except ValueError as e:
            zs.append(str(e))
    out["z"] = zs
    out["consts"] = [pc.ALIGN_TOL_SIGMA, pc.NAKED_SIGMA, pc.ANTI_SIGMA, pc.TWO_CARS_SIGMA, pc._MAX_BETA_FOR_ODDS,
                     [list(x) for x in pc.DEFAULT_CONSUMPTION]]
    out["odds"] = [pc._odds_en(pc.ConsumerPhantom("c", b, 1, o)) for b, o in
                   ((0.0, 1.0), (-1.0, 1.0), (7.0, 0.0), (2.0, 43.96), (3.1, 1033.5), (0.5, 0.0))]
    out["channel_of"] = [pc._channel_of(k) for k in ("car.mass_kg", "a.b.c", "plain", "")]
    base = pe.aggregate(qs)
    out["adverse"] = {f"{o.key}|{ch}|{s}": pc._objective_adverse_dir(o, base, ch, s)
                      for o in pe.DEFAULT_OBJECTIVES for ch in ("mass_kg", "cg_z_mm", "peak_power_kw",
                                                                "heat_reject_w", "cooling_airflow_cms", "voltage_v")
                      for s in (0.0, 5.0, -2.0)}
    probe = pe.Objective("p", "P", "u", lambda car: -car.get("mass_kg", 0.0), "exact", "higher")
    out["adverse_higher"] = [pc._objective_adverse_dir(probe, base, "mass_kg", 1.0),
                             pc._objective_adverse_dir(probe, {}, "mass_kg", 0.0)]
    mk = pc.MarginDeclaration
    acc = pc.resolve_quantity("accumulator.mass_kg", qs, cars, TODAY)
    pt_cg = pc.resolve_quantity("powertrain.cg_z_mm", qs, cars, TODAY)
    out["resolve"] = [_r(asdict(x)) if x else None for x in (
        acc, pt_cg, pc.resolve_quantity("car.mass_kg", qs, cars, TODAY), pc.resolve_quantity("nope", qs, cars, TODAY),
        pc.resolve_quantity("chassis.mount_load_n", qs, cars))]
    out["delta"] = [_r(list(pc._as_car_delta(mk("c", k, "high", v), cq, cars))) for k, v, cq in (
        ("accumulator.mass_kg", 60.0, acc), ("powertrain.cg_z_mm", 400.0, pt_cg), ("car.mass_kg", 200.0,
                                                                                    cars["car.mass_kg"]),
        ("ghost.voltage_v", 5.0, acc), ("car.voltage_v", 7.0, acc))]
    ch = pc.create_charter(95.0, note="n", author="a", today=TODAY)
    out["charter"] = [ch.as_dict(), _r(ch.z), ch.verify_seal(), ch._payload(),
                      pc.create_charter(95, today=TODAY).as_dict(), pc.create_charter(95).created_on ==
                      dt.date.today().isoformat(), pc.create_charter(90.0, fos_rule="twice", today=TODAY).as_dict()]
    t = pc.MarginCharter.from_dict({**ch.as_dict(), "percentile": 80.0, "junk": 1})
    u = pc.MarginCharter.from_dict({**ch.as_dict(), "seal": ""})
    out["broken"] = [t.verify_seal(), u.verify_seal(), _audit_dict(pc.audit(t, [], qs, today=TODAY)),
                     pc.render_docket_md(pc.audit(u, [], qs, today=TODAY)),
                     pc.audit(t, [], qs).generated_on == dt.date.today().isoformat()]
    out["decl"] = [mk.from_dict({"consumer": "c", "quantity_key": "k", "adverse": "low", "assumed_value": 1.0,
                                 "x": 2}).as_dict()]
    j = pc._judge_declaration(mk("c", "k", "high", 10.0, 1.2), pc.CarQuantity("k", "k", "l", 0.0, "u", 0.0, "guess"),
                              1.6)
    out["judge_zero"] = _r(asdict(j))
    cq = pc.CarQuantity("k", "k", "l", 100.0, "u", 4.0, "estimate")
    out["judge_edges"] = [[v, f.verdict] for v in (99.0, 101.0, 108.0, 104.0, 98.9, 101.1, 108.1, 103.9)
                          for f in [pc._judge_declaration(mk("c", "k", "high", v), cq, 1.5)]]
    solo = [mk("solo", "car.mass_kg", "high", cars["car.mass_kg"].value + 0.5 * cars["car.mass_kg"].sigma)]
    out["solo"] = _audit_dict(pc.audit(pc.create_charter(95.0, today=TODAY), solo, qs, today=TODAY))
    return out


def _cases() -> dict:
    return {"audits": _audits, "parts": _parts}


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
    assert json.loads(json.dumps(_CASES[case](), ensure_ascii=False, default=str)) == _want()[case], case
