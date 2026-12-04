# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""Word-for-word golden for the myth-buster engine (suspension/mythbuster.py).

Every reviewed rule's reference claim, cross-subsystem coupling claims, numeric claims the fallback checks against a
limit, off-topic and empty claims go through the default engine with and without context (a bare powertrain context,
a discipline bundle and a bundle that steers the fallback). A private engine exercises registration, duplicates,
priority order, a rule that raises, one that declines, the decorator, the discipline filter, the reference list and
its limit; the claim parser reads every unit with commas, signs and repeats. Every field of every result is pinned.

Regenerate after a deliberate change: KINEMATIK_REGOLD=1 pytest tests/test_mutation_mythbuster.py
"""
from __future__ import annotations

import json
import os
from pathlib import Path

import pytest

from suspension import mythbuster as mb

GOLD = Path(__file__).parent / "golden" / "mythbuster.json"


def _res(r) -> dict:
    return {"verdict": getattr(r.verdict, "value", r.verdict), "rule": r.matched_rule, "explanation": r.explanation,
            "discipline": r.discipline, "values": r.user_values, "provenance": r.provenance,
            "declined": list(r.declined_rules), "grounding": r.grounding, "sources": list(r.sources),
            "as_dict": r.as_dict(), "correction_is_explanation": r.correction == r.explanation}


def _ctx():
    from suspension.myth_rules.powertrain import PowertrainContext
    from suspension.pt_integration import motor_envelope
    return PowertrainContext(env=motor_envelope(peak_torque_nm=130, peak_power_kw=85, redline_rpm=5500),
                             gear_final_drive=3.2)


CLAIMS = ["", "   ", "the sky is blue", "what colour is a banana", "more power doesn't affect suspension",
          "aero affects the brakes", "the frame doesn't affect cooling", "we draw 90 kW at 300 V",
          "we draw 70 kW at 300 V", "a 600 V pack is fine", "twice the vertical load gives twice the grip",
          "capping power to 80 kW means we can't rev past 7000 rpm", "lighter cars accelerate faster",
          "a stiffer chassis is always better", "tyre pressure has no effect on grip",
          "the brakes overheat after 3 laps at 600 degC", "1,200 rpm and 45 Nm and 1,200 rpm and -3 kW",
          "  Bigger Wing More Downforce Faster  ", "voltage affects aero",
          "more weight on the tyres gives more traction", "a bigger caliper gives shorter stops",
          "keep the roll centre low", "a low cog is good", "rear wing adds drag", "welding weakens aluminium",
          "the battery should be as high as possible", "aluminium is lighter than steel"]


def _default() -> dict:
    mb._ensure_rulesets_loaded()
    claims = CLAIMS + [r.check.reference_claim for r in mb.all_rules()
                       if getattr(r.check, "reference_claim", None)]
    class Raising(dict):
        def get(self, *a):
            raise RuntimeError("no")
    ctxs = {"none": None, "pt": _ctx(), "bundle": {"powertrain": _ctx(), "_discipline": "aerodynamics"},
            "steer": {"_discipline": "brakes"}, "junk": 7, "raising": Raising()}
    return {f"{cn}|{c}": _res(mb.check(c, ctx)) for cn, ctx in ctxs.items() for c in claims}


def _engine() -> dict:
    out = {}
    e = mb.MythEngine()
    out["empty_unknown"] = _res(e.check("anything at all"))
    out["empty_disc"] = e.disciplines()
    out["empty_vehicle"] = _res(e.check("brake rotor temperature and coolant"))
    many = mb.MythEngine()
    for i in range(10):
        def ref(claim, ctx, i=i):
            return mb.CheckOutcome(mb.Verdict.MYTH, f"r{i}", grounding="physics")
        ref.reference_claim = f"ref {i}"
        many.register(mb.Rule(f"r{i:02d}", "z", ref, keywords_any=("ref",)))
    out["many_refs"] = [_res(r)["rule"] for r in many.reference_myths()]

    class Duck:
        verdict, explanation, provenance = mb.Verdict.TRUE, "duck", "pd"

    def ducky(claim, ctx):
        return Duck()
    dk = mb.MythEngine()
    dk.register(mb.Rule("duck", "d", ducky))
    out["duck"] = _res(dk.check("anything"))
    extra = [mb.Rule("zz.temp", "zz", lambda c, x: None), mb.Rule("zz.temp2", "zz", lambda c, x: None)]
    try:
        mb.register(extra[0])
        mb.register_many(extra[1:])
        out["registered"] = [r.name for r in mb.all_rules("zz")]
    finally:
        for r in extra:
            if r in mb.DEFAULT_ENGINE._rules:
                mb.DEFAULT_ENGINE._rules.remove(r)

    def boom(claim, ctx):
        raise KeyError("x")

    def decline(claim, ctx):
        return None

    def yes(claim, ctx):
        return mb.CheckOutcome(mb.Verdict.TRUE, f"yes {ctx!r} {claim.numbers}", provenance="p",
                               grounding="computed", sources=["s1"])
    yes.reference_claim = "widget 5 kW"

    def maybe(claim, ctx):
        return mb.CheckOutcome(mb.Verdict.DEPENDS, "maybe", sources=None)
    maybe.reference_claim = "widget gadget"
    decline.reference_claim = ""
    e.register(mb.Rule("b.boom", "beta", boom, keywords_any=("widget",), priority=1))
    e.register(mb.Rule("a.decline", "alpha", decline, keywords_any=("widget",), priority=1))
    e.register_many([mb.Rule("c.yes", "gamma", yes, keywords_any=("widget",), keywords_all_of=(("kw",),),
                             priority=5),
                     mb.Rule("d.maybe", "gamma", maybe, keywords_any=("gadget",), priority=3)])
    f = mb.FunctionRule("e.fn", "delta", keywords_any=["thing"], keywords_all_of=[["x", "y"]], priority=2)(yes)
    e.register(f)
    g = mb.FunctionRule("f.doc", "delta")(maybe)
    out["fn"] = [f.name, f.discipline, list(f.keywords_any), [list(x) for x in f.keywords_all_of], f.priority,
                 f.description, g.description, list(g.keywords_any), g.priority]

    def documented(claim, ctx):
        """  Says what it does.  """
    out["fn_doc"] = mb.FunctionRule("g", "d")(documented).description
    out["fn_desc"] = mb.FunctionRule("h", "d", description="given")(documented).description
    try:
        e.register(mb.Rule("c.yes", "gamma", yes))
        out["dup"] = "registered"
    except ValueError as ex:
        out["dup"] = str(ex)
    out["order"] = [r.name for r in e.rules()]
    out["gamma"] = [r.name for r in e.rules("gamma")]
    out["none_disc"] = [r.name for r in e.rules(None)]
    out["disc"] = e.disciplines()
    for c in ("widget 5 kW", "widget", "gadget", "thing x", "thing y z", "widget gadget 2 kW", "nothing"):
        out[f"check|{c}"] = _res(e.check(c, {"gamma": "G", "beta": "B"}))
        out[f"check_plain|{c}"] = _res(e.check(c, "CTX"))
    out["refs"] = [_res(r) for r in e.reference_myths()]
    out["refs_gamma"] = [_res(r) for r in e.reference_myths("gamma", context={"gamma": 1})]
    out["refs_limit"] = [_res(r) for r in e.reference_myths(limit=1)]
    out["refs_zero"] = [_res(r) for r in e.reference_myths(limit=0)]
    out["refs_default_count"] = len(mb.reference_myths())
    out["refs_pt"] = [_res(r) for r in mb.reference_myths("powertrain", _ctx(), limit=3)]
    out["disciplines"] = mb.disciplines()
    out["rule_count"] = len(mb.all_rules())
    out["rules_pt"] = [r.name for r in mb.all_rules("powertrain")]
    try:
        mb.CheckOutcome(mb.Verdict.TRUE, "x", grounding="vibes")
        out["bad_grounding"] = "accepted"
    except ValueError as ex:
        out["bad_grounding"] = str(ex)
    out["groundings"] = [mb.CheckOutcome(mb.Verdict.TRUE, "x", grounding=gr).grounding
                         for gr in ("computed", "physics", "asserted")]
    p = mb.preliminary(mb.Verdict.MYTH, "Direction only.  ", need="Load the model.")
    q = mb.preliminary(mb.Verdict.TRUE, "x", need="n", provenance="given")
    out["prelim"] = [[getattr(o.verdict, "value", o.verdict), o.explanation, o.grounding, o.provenance, list(o.sources)]
                     for o in (p, q)]
    r = mb.MythResult(verdict="weird", matched_rule="m", explanation="e")
    out["str_verdict"] = r.as_dict()
    return out


def _parser() -> dict:
    texts = ["", None, "  80 kW at 5,500 rpm and 85kw  ", "-3.5 Nm, +2 Nm", "1,234.5 V 12 A 3 Ah 4 Wh 5 ohm",
             "60 km/h 40 mph 12 m/s", "70 degC 3 C 20 W 300 kg 1.5 g 900 N", "2 bar 30 psi 100 kPa 5 mm 2 m2 3 deg",
             "50 hp 12 rpm 13 rpm", "x kW", "1e3 rpm", ".5 mm", "1,2,3 kW"]
    out = {}
    for t in texts:
        c = mb.parse_claim(t)
        out[str(t)] = [c.text, c.lower, c.numbers, [list(x) for x in c.all_numbers], c.num("kw"), c.num("zz", 9.0),
                       c.has("kw", "rpm"), c.has_all("kw", "rpm"), c.has(), c.has_all()]
    out["to_float"] = [mb._to_float(s) for s in ("1,234", "x", None, "3.5", "")]
    return out


def _cases() -> dict:
    return {"default": _default, "engine": _engine, "parser": _parser}


_CASES = _cases()
if os.environ.get("KINEMATIK_REGOLD"):
    GOLD.write_text(json.dumps({k: json.loads(json.dumps(f(), ensure_ascii=False, default=str))
                                for k, f in _CASES.items()}, ensure_ascii=False, indent=0) + "\n", encoding="utf-8")


def _want():
    return json.loads(GOLD.read_text(encoding="utf-8"))


def test_the_golden_names_every_case():
    assert set(_CASES) == set(_want())


@pytest.mark.parametrize("case", sorted(_CASES))
def test_every_claim_word_for_word(case):
    assert json.loads(json.dumps(_CASES[case](), ensure_ascii=False, default=str)) == _want()[case], case
