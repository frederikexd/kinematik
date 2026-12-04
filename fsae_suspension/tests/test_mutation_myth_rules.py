# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""Word-for-word golden for every discipline myth rule (suspension/myth_rules/).

Each rule's check runs on claims built from its own keyword groups (each phrase alone, with the first phrase of
every other group, and with the groups before it), on its reference claim and on number-bearing variants, under
every context shape its module accepts. The verdict, explanation, grounding, sources and provenance of every
answer are pinned, so a changed keyword, threshold or sentence shows up here. The claims themselves are stored in
the golden (built from the rule source at regold time), so a mutated source cannot change what is asked.

Regenerate after a deliberate change: KINEMATIK_REGOLD=1 pytest tests/test_mutation_myth_rules.py
"""
from __future__ import annotations

import ast
import json
import os
from pathlib import Path

import pytest

from suspension import mythbuster as mb
from suspension.myth_rules import (aerodynamics, brakes, cooling, electrics, powertrain, structures,
                                   suspension_balance, tires)

GOLD = Path(__file__).parent / "golden" / "myth_rules.json"
MODULES = {"aerodynamics": aerodynamics, "brakes": brakes, "cooling": cooling, "electrics": electrics,
           "powertrain": powertrain, "structures": structures, "suspension_balance": suspension_balance,
           "tires": tires}
# Numbers in every unit the rules read, low and high, so thresholds on both sides are crossed.
NUMBERS = ["40 kW", "85 kW", "150 kW", "2000 rpm", "5500 rpm", "9000 rpm", "60 Nm", "130 Nm", "400 Nm",
           "60 km/h", "120 km/h", "200 km/h", "300 V", "600 V", "50 A", "200 A", "60 degC", "5 mm", "1.5 g",
           "280 kg", "2 bar", "3 deg"]


def _env(**kw):
    from suspension.pt_integration import motor_envelope
    return motor_envelope(**{"peak_torque_nm": 130, "peak_power_kw": 85, "redline_rpm": 5500, **kw})


def _exact_env():
    """An envelope with round numbers, so a claim can sit exactly on a rule's threshold."""
    e = _env()
    e.base_speed_rpm, e.redline_rpm, e.peak_power_kw, e.continuous_power_kw = 4000.0, 6000.0, 80.0, 40.0
    return e


class _Duck:
    def __init__(self, **kw):
        self.__dict__.update(kw)


def _contexts(module: str) -> dict:
    """name -> context, every shape the module's rules accept (and a few they must shrug off)."""
    out = {"none": None, "empty": {}, "junk": 42}
    if module == "powertrain":
        P = powertrain.PowertrainContext
        out.update({"ctx": P(env=_env(), gear_final_drive=3.2),
                    "ctx_exact": P(env=_exact_env(), gear_final_drive=4.0, wheel_r_m=0.2285),
                    "ctx_tiny": P(env=_env(peak_torque_nm=1.5, peak_power_kw=0.5, redline_rpm=12000)),
                    "half_env": _Duck(peak_power_kw=80.0),
                    "ctx_nogear": P(env=_env()),
                    "ctx_small": P(env=_env(peak_torque_nm=60, peak_power_kw=30, redline_rpm=12000),
                                   gear_final_drive=4.5, wheel_r_m=0.2),
                    "bare_env": _env(),
                    "dict_env": {"env": _env(), "gear_final_drive": 4.0, "wheel_r_m": 0.2},
                    "dict_pt": {"powertrain": _env()},
                    "dict_noenv": {"gear_final_drive": 4.0}})
    elif module == "aerodynamics":
        out.update({"coeffs": {"cda": 1.1, "cla": 3.3, "downforce_n_at_v": (600.0, 20.0), "mass_kg": 280.0},
                    "cla_only": {"cla": 3.3}, "cda_only": {"cda": 1.1}, "zero_cda": {"cla": 2.0, "cda": 0.0},
                    "small_cda": {"cla": 2.0, "cda": 0.5}})
    elif module == "tires":
        from suspension import tiremodel
        t = tiremodel.default_tire()
        out.update({"tire": t, "dict_tire": {"tire": t, "Fz_N": 800.0}, "dict_tires": {"tires": t, "load_n": 1500.0},
                    "dict_noload": {"tire": t}, "dict_load_only": {"Fz_N": 800.0},
                    "half_tire": _Duck(FNOMIN=900.0), "dict_light": {"tire": t, "Fz_N": 300.0}})
    elif module == "suspension_balance":
        from suspension.dynamics import VehicleParams
        vp = VehicleParams()
        out.update({"vp": vp, "dict_veh": {"veh": vp}, "dict_susp": {"suspension": vp},
                    "half_vp": _Duck(cg_height=0.3)})
    elif module == "brakes":
        from suspension.throttle_return import ReturnResistance, ReturnSpring, check_return_redundancy

        def s(n, c, o):
            return ReturnSpring(name=n, torque_closed_Nm=c, torque_open_Nm=o)
        weak = [s("primary", 5.0, 6.0), s("backup", 0.2, 0.3)]
        good = [s("primary", 2.0, 3.0), s("backup", 2.0, 3.0)]
        tight = [s("a", 1.15, 1.3), s("b", 1.15, 1.3)]
        out.update({"rr_fail": check_return_redundancy(weak, resistance=ReturnResistance(friction_Nm=0.4),
                                                       margin_target=1.0),
                    "rr_pass": check_return_redundancy(good, ReturnResistance(friction_Nm=0.3)),
                    "rr_tight": check_return_redundancy(tight, ReturnResistance(friction_Nm=1.0), margin_target=0.10,
                                                        tight_band=1.0),
                    "dict_rr": {"return_result": check_return_redundancy(good, ReturnResistance(friction_Nm=0.3))},
                    "dict_springs_fail": {"springs": weak, "resistance": ReturnResistance(friction_Nm=0.4),
                                          "margin_target": 2.5},
                    "dict_springs_margin": {"springs": good, "margin_target": 9.0},
                    "duck_verdict": _Duck(verdict="FAIL"), "duck_worst": _Duck(worst_case="x"),
                    "duck_no_margin": _Duck(verdict="FAIL", worst_case="without 'a'"),
                    "dict_duck_verdict": {"return_result": _Duck(verdict="PASS")},
                    "dict_springs_pass": {"springs": good},
                    "dict_springs_empty": {"springs": []},
                    "dict_rr_junk": {"return_result": object(), "springs": "nope"},
                    "garbage": {"springs": [object()]}})
    return out


# --------------------------------------------------------------------------- claims (regold time only)
def _groups(fn_node: ast.FunctionDef) -> list:
    """The phrase groups of every claim.has(...) / has_all(...) call in a rule, in source order."""
    out = []
    for n in ast.walk(fn_node):
        if isinstance(n, ast.Call) and getattr(n.func, "attr", "") in ("has", "has_all"):
            ph = [a.value for a in n.args if isinstance(a, ast.Constant) and isinstance(a.value, str)]
            if ph:
                out.append((n.lineno, n.col_offset, ph))
    return [g for _, _, g in sorted(out)]


def _claims_for(module, fn_name: str) -> list:
    src = Path(module.__file__).read_text(encoding="utf-8")
    fn = next(n for n in ast.walk(ast.parse(src)) if isinstance(n, ast.FunctionDef) and n.name == fn_name)
    gs = _groups(fn)
    firsts = [g[0] for g in gs]
    out = [" ".join(firsts)]
    for i, g in enumerate(gs):
        for p in g:
            out += [p, " ".join([p] + firsts[:i] + firsts[i + 1:]), " ".join(firsts[:i] + [p]),
                    " ".join([p] + firsts[i + 1:])]
    ref = getattr(getattr(module, fn_name), "reference_claim", None)
    if ref:
        out.append(ref)
    base = [x for x in (ref, " ".join(firsts)) if x]
    out += [f"{b} {n}" for b in base for n in NUMBERS]
    out += [f"{b} {n} {m}" for b in base for n in NUMBERS[3:9] for m in NUMBERS[:3] + NUMBERS[6:9]]
    out += EXTRA.get(f"{module.__name__.rsplit('.', 1)[1]}.{fn_name}", [])
    seen, uniq = set(), []
    for c in out:
        if c not in seen:
            seen.add(c)
            uniq.append(c)
    return uniq


# Claims aimed at a rule's numeric thresholds (against the round-number envelope in _exact_env, the stock one and
# the tiny one), which the keyword combinations alone never reach.
EXTRA = {
    "powertrain._r_power_caps_rpm": [f"capping power to 80 kW limits us to {r} rpm"
                                     for r in ("5800", "5799.5", "6199.5", "6200", "6000", "5390", "5600")],
    "powertrain._r_continuous_vs_peak": [f"continuous power is {k} kW" for k in
                                         ("80.5", "80.4", "81", "44", "36", "40", "43", "56", "80", "59", "85.5")]
                                        + ["steady power output"],
    "powertrain._r_base_speed": [f"peak power happens at {r} rpm" for r in
                                 ("4200", "4220", "4000", "3000", "3790", "5390", "5660", "6000")]
                                + ["base speed is the full power point", "peak power comes at max rpm"],
    "powertrain._r_top_speed": [f"top speed is {v} km/h" for v in ("129", "136.3", "120", "150", "200", "148",
                                                                    "155.8", "140.5")] + ["velocity"],
    "powertrain._r_torque_at_rpm": [f"torque is {t} Nm at {r} rpm" for t, r in
                                    (("130", "3000"), ("141", "3000"), ("140.5", "3000"), ("120", "3000"),
                                     ("130", "4000"), ("100", "5800"), ("1.5", "100"), ("3", "100"),
                                     ("1", "11000"), ("0.2", "11000"), ("139", "5500"))],
}


def _rule_functions() -> list:
    """(module name, rule name, check function name) for every registered rule of every module."""
    out = []
    for m, mod in MODULES.items():
        for r in mod.RULES:
            out.append((m, r.name, r.check.__name__))
    return out


def _outcome(o) -> list | None:
    if o is None:
        return None
    return [getattr(o.verdict, "value", o.verdict), o.explanation, o.grounding, list(o.sources or ()), o.provenance]


def _run(module: str, fn_name: str, claims: list) -> dict:
    mod = MODULES[module]
    fn = getattr(mod, fn_name)
    table, grid = [], {}
    for cname, ctx in _contexts(module).items():
        row = []
        for c in claims:
            try:
                o = _outcome(fn(mb.parse_claim(c), ctx))
            except Exception as e:                      # a rule that raises is an answer too
                o = ["raised", type(e).__name__]
            if o not in table:
                table.append(o)
            row.append(table.index(o))
        grid[cname] = row
    return {"outcomes": json.loads(json.dumps(table, ensure_ascii=False)), "grid": grid}


def _rules_table() -> list:
    return [[r.name, r.discipline, r.check.__name__, list(r.keywords_any),
             [list(g) for g in r.keywords_all_of], r.priority, r.description,
             getattr(r.check, "reference_claim", None)]
            for mod in MODULES.values() for r in mod.RULES]


def _want() -> dict:
    return json.loads(GOLD.read_text(encoding="utf-8"))


def _cases(want: dict | None = None) -> dict:
    """case name -> function computing it; the claims come from the golden (or are built when regolding)."""
    out = {"rules": _rules_table}
    for m, rname, fname in _rule_functions():
        claims = (want or {}).get(f"{m}.{fname}", {}).get("claims")
        if claims is None:
            claims = _claims_for(MODULES[m], fname)
        out[f"{m}.{fname}"] = (lambda m=m, f=fname, c=claims: {"claims": c, **_run(m, f, c)})
    return out


if os.environ.get("KINEMATIK_REGOLD"):
    GOLD.write_text(json.dumps({k: f() for k, f in _cases().items()}, ensure_ascii=False, indent=0) + "\n",
                    encoding="utf-8")

_WANT = _want()
_CASES = _cases(_WANT)


def test_the_golden_names_every_case():
    assert set(_CASES) == set(_WANT)


@pytest.mark.parametrize("case", sorted(_CASES))
def test_every_rule_word_for_word(case):
    got = json.loads(json.dumps(_CASES[case](), ensure_ascii=False))
    assert got == _WANT[case], case


def test_every_phrase_is_written_lower_case():
    """ParsedClaim.has compares phrases as written against the lower-cased claim, so a phrase must be lower-case."""
    def original(tree):
        """Every node, minus the mutated copies of a function (under mutmut a rule file also holds those)."""
        for top in tree.body:
            name = getattr(top, "name", "")
            if "__mutmut_" in name and not name.endswith("__mutmut_orig"):
                continue
            yield from ast.walk(top)
    for mod in MODULES.values():
        for n in original(ast.parse(Path(mod.__file__).read_text(encoding="utf-8"))):
            if not isinstance(n, ast.Call):
                continue
            if getattr(n.func, "attr", "") in ("has", "has_all"):
                nodes = n.args
            elif getattr(n.func, "id", "") == "Rule":
                nodes = [k.value for k in n.keywords if k.arg in ("keywords_any", "keywords_all_of")]
            else:
                continue
            for a in (x for node in nodes for x in ast.walk(node)):
                if isinstance(a, ast.Constant) and isinstance(a.value, str):
                    assert a.value == a.value.lower(), a.value
