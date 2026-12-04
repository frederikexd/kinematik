# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""Word-for-word golden for the general reasoner behind the myth-buster's fallback (suspension/myth_reasoner.py).

Claims built from every topic's keyword groups (the first phrase of each group, and each phrase with the others'
first), numeric claims, questions and assertions, coupling claims and off-topic text go through assess() with no
discipline and with each discipline picked; the assertion detector, domain test, source attachment (twice, to pin
that it adds the block once) and the topic plumbing are pinned too, with a topic that raises and one that declines
slotted in for the duration.

Regenerate after a deliberate change: KINEMATIK_REGOLD=1 pytest tests/test_mutation_myth_reasoner.py
"""
from __future__ import annotations

import json
import os
from dataclasses import asdict
from pathlib import Path

import pytest

from suspension import mythbuster as mb
from suspension import myth_reasoner as mr

GOLD = Path(__file__).parent / "golden" / "myth_reasoner.json"


def _v(r):
    return None if r is None else asdict(r)


def _claims() -> list:
    out = []
    for t in mr._TOPICS:
        firsts = [g[0] for g in t.any_of]
        out.append(" ".join(firsts))
        for i, g in enumerate(t.any_of):
            for p in g:
                out.append(" ".join(firsts[:i] + [p] + firsts[i + 1:]))
    out += ["", "   ", "what is base speed?", "how do dampers work", "is 90 kW ok?", "we draw 90 kW at 300 V",
            "we draw 70 kW at 600 V", "a 400 V pack at 200 A", "more power doesn't affect suspension",
            "the sky is blue", "banana", "the chassis is red", "does the chassis flex", "the tyres are round",
            "Our Brakes Are Great", "the car is fine", "springs?", "the damper", "regen recovers 30% of energy",
            "the motor makes 85 kW", "the upright is 3 mm thick and stronger", "the frame is always stiff",
            "the brakes are hot?", "voltage doesn't affect aero", "the brakes don't affect cooling",
            "wiring affects the brakes"]
    seen, uniq = set(), []
    for c in out:
        if c not in seen:
            seen.add(c)
            uniq.append(c)
    return uniq


def _assess() -> dict:
    discs = [None, "brakes", "aerodynamics", "suspension", "powertrain", "chassis", "nonsense"]
    out = {}
    for c in _claims():
        pc = mb.parse_claim(c)
        for d in discs:
            out[f"{d}|{c}"] = _v(mr.assess(pc, discipline=d))
    out["no_lower"] = _v(mr.assess(object()))
    out["none_lower"] = _v(mr.assess(type("C", (), {"lower": None})()))
    return out


def _parts() -> dict:
    texts = ["", "   ", "what is it?", "what is it", "how fast", "is there grip", "the car is fast", "90 kw",
             "x = y", "faster", "does it matter", "are there 3", "should we", "the brakes doesn't", "?", "a so b",
             "the springs?", "the brakes are hot?"]
    claims = {t: mb.parse_claim(t) for t in texts}
    out = {"assert_plain": [mr._looks_like_assertion(t) for t in texts],
           "assert_claim": [mr._looks_like_assertion(t, claims[t]) for t in texts],
           "assert_none": [mr._looks_like_assertion(None), mr._looks_like_assertion("is 9 kW ok?", mb.parse_claim("9 kW"))],
           "domain": [mr._is_domain_relevant(t) for t in texts + ["tyre", "the motor", "rulebook"]],
           "counts": [mr.topic_count(), mr.coupling_edge_count()],
           "v": [asdict(mr._v("myth", "e")), asdict(mr._v("true", "e", discipline="d", fsae_rule=True, provenance="p")),
                 asdict(mr._v("depends", "e", provenance=""))],
           "matches": [[t.matches(c) for c in ("brake bias", "downforce always", "")] for t in mr._TOPICS[:6]]}
    r = mr._v("depends", "base.", discipline="brakes")
    once = mr._attach_sources(r, "brake rotor temperature").explanation
    twice = mr._attach_sources(r, "brake rotor temperature").explanation
    off = mr._attach_sources(mr._v("depends", "x"), "banana", domain_relevant=False).explanation
    nod = mr._attach_sources(mr._v("depends", "y"), "the motor", domain_relevant=True).explanation
    out["sources"] = [once, twice == once, off, nod]

    def boom(c):
        raise RuntimeError("x")

    def none(c):
        return None

    def rule(c):
        return mr._v("true", "fsae.", fsae_rule=True)

    def rule_noted(c):
        return mr._v("true", "fsae." + mr._FSAE_NOTE, fsae_rule=True)
    extra = [mr._Topic("t.boom", [["zqx"]], boom, priority=999), mr._Topic("t.none", [["zqx"]], none, priority=998),
             mr._Topic("t.rule", [["zqx"], ["one"]], rule, priority=997),
             mr._Topic("t.noted", [["zqx"], ["two"]], rule_noted, priority=996),
             mr._Topic("t.low", [["zqx"]], lambda c: mr._v("myth", "low."), discipline="zz", priority=-5)]
    mr._TOPICS.extend(extra)

    def via_decorator(c):
        return mr._v("true", "decorated.")
    mr._topic("t.deco", [["zqx"], ["three"]], discipline="zz", priority=995)(via_decorator)
    extra.append(mr._TOPICS[-1])
    mr._topic("t.plain", [["zqx"], ["four"]])(via_decorator)
    extra.append(mr._TOPICS[-1])
    out["plain"] = [extra[-1].discipline, extra[-1].priority]
    extra[-2], extra[-1] = extra[-1], extra[-2]
    out["decorated"] = [extra[-1].name, extra[-1].any_of, extra[-1].discipline, extra[-1].priority,
                        extra[-1].respond is via_decorator]
    try:
        out["injected"] = {f"{d}|{c}": _v(mr.assess(mb.parse_claim(c), discipline=d))
                           for c in ("zqx one", "zqx two", "zqx three", "zqx") for d in (None, "zz")}
    finally:
        for t in extra:
            mr._TOPICS.remove(t)
    return out


def _cases() -> dict:
    return {"assess": _assess, "parts": _parts}


_CASES = _cases()
if os.environ.get("KINEMATIK_REGOLD"):
    GOLD.write_text(json.dumps({k: json.loads(json.dumps(f(), ensure_ascii=False)) for k, f in _CASES.items()},
                               ensure_ascii=False, indent=0) + "\n", encoding="utf-8")


def _want():
    return json.loads(GOLD.read_text(encoding="utf-8"))


def test_the_golden_names_every_case():
    assert set(_CASES) == set(_want())


@pytest.mark.parametrize("case", sorted(_CASES))
def test_every_claim_word_for_word(case):
    assert json.loads(json.dumps(_CASES[case](), ensure_ascii=False)) == _want()[case], case
