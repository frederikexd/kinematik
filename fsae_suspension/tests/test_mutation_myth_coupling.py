# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""Word-for-word golden for the cross-subsystem 'does X affect Y' reasoner (suspension/myth_coupling.py).

Every ordered pair of subsystems is asked with an independence and a coupling phrase, every subject phrase and every
polarity phrase is resolved on its own, and the edge cases (empty, no polarity, one subject, upper case) are asked
too. Each verdict, explanation, subject pair and discipline is pinned.

Regenerate after a deliberate change: KINEMATIK_REGOLD=1 pytest tests/test_mutation_myth_coupling.py
"""
from __future__ import annotations

import json
import os
from dataclasses import asdict
from pathlib import Path

import pytest

from suspension import myth_coupling as mc

GOLD = Path(__file__).parent / "golden" / "myth_coupling.json"


def _v(r):
    return None if r is None else asdict(r)


def _pairs() -> dict:
    out = {}
    firsts = {sid: ph[0] for sid, ph in mc._SUBJECTS}
    for a, pa in firsts.items():
        for b, pb in firsts.items():
            if a == b:
                continue
            out[f"{a}|{b}|neg"] = _v(mc.assess_coupling(f"{pa} doesn't affect {pb}"))
            out[f"{a}|{b}|pos"] = _v(mc.assess_coupling(f"{pa} affects {pb}"))
    return out


def _phrases() -> dict:
    return {
        "subjects": {ph: mc._resolve_subject(f"xx {ph} yy") for _, phs in mc._SUBJECTS for ph in phs},
        "excluded": {ph: mc._resolve_subject(f"{ph} and grip", exclude=sid) for sid, phs in mc._SUBJECTS for ph in phs},
        "neg": {p: mc._polarity(f"a {p} b") for p in mc._NEG_AFFECT},
        "pos": {p: mc._polarity(f"a {p} b") for p in mc._POS_AFFECT},
        "neg_claims": {p: _v(mc.assess_coupling(f"the motor {p} the springs")) for p in mc._NEG_AFFECT},
        "pos_claims": {p: _v(mc.assess_coupling(f"the radiator {p} the handling")) for p in mc._POS_AFFECT},
    }


def _edges() -> dict:
    claims = ["", None, "   ", "power and suspension", "power affects", "drag affects nothing", "the wing affects",
              "THE MOTOR DOES NOT AFFECT THE SPRINGS", "  Braking affects the suspension  ",
              "the springs affect the motor power", "grip affects the frame stiffness", "cg affects the weight",
              "cooling affects wiring and the brakes", "the rotor affects the radiator",
              "suspension geometry affects the springs", "voltage affects aero", "wiring doesn't affect the brakes",
              "the brakes affect the coolant", "the brakes do not affect the radiator", "mass affects cg",
              "lap time affects power", "a heavier car affects the handling", "the frame affects tyre grip",
              "tyre grip affects the frame and the tyre grip", "the frame affects grip and the frame"]
    return {"claims": {str(c): _v(mc.assess_coupling(c)) for c in claims}, "ids": mc.subject_ids(),
            "edges": mc.edge_count(), "first": mc._resolve_subject("tyre grip and brake bias and cooling"),
            "none": mc._resolve_subject("nothing to see")}


def _cases() -> dict:
    return {"pairs": _pairs, "phrases": _phrases, "edges": _edges}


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
