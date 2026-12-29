# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  suspension/rules_fsae.py — the ruleset, with its provenance attached
# ============================================================================
"""
The FSAE limits a car can be checked against, as data, with a loud label on the tin.

WHY THIS MODULE IS SHAPED THE WAY IT IS

A rulebook encoded into an engineering tool is a liability unless three things
travel with every number it emits:

  1. WHICH DOCUMENT it came from, by title and revision.
  2. WHETHER THAT DOCUMENT IS BINDING. The ruleset loaded here is the
     published 2027 rulebook, version 1.0. Rules still move: a later version,
     an event's own rules, or another series (Formula Student has its own)
     can say something else, so every report names the version it used.
  3. WHAT THE CHECK COULD NOT SEE. Most of a rulebook is not a number. It is
     "must be operable by an untrained person in ten seconds" and "must be
     visible from all angles". Those cannot be checked from a CSV, and a
     report that lists only the numeric checks reads like a clean bill of
     health. So every check run here is counted against the rules that were
     NOT checked, and that ratio is printed.

So: every renderer prints the banner with the version, and `check_*` returns
findings that name their rule by id.

WHAT IS ACTUALLY CHECKABLE

Two kinds:

  DECLARED — the numbers a member typed. Pack energy, module mass, system
  voltage, motor power, and for the whole car (`check_vehicle`) wheelbase,
  track, wheel travel, steering play and rollover. Cheap, and catches the
  design-stage mistakes.

  MEASURED — the numbers in their own log. This is the one worth having: the
  power and voltage limits are not "don't exceed 80 kW", they are "don't
  exceed it continuously for 100 ms, or on a 500 ms moving average" (EV.3.4.1).
  That is an algorithm, and it is the same algorithm the event's Energy Meter
  runs. A team that logs pack voltage and current can therefore be told, from
  last week's endurance run, exactly how many 60-second penalties they would
  have taken — before the competition, not after.

Rule text is PARAPHRASED throughout, deliberately and tightly. The ids and the
numeric limits are facts and are reproduced exactly; the prose is not the
toolkit's to redistribute. Always read the actual rule before acting.

Pure Python + NumPy. Self-test: python3 -m suspension.rules_fsae
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field as _dcfield, replace
from collections.abc import Sequence

import numpy as np
from . import rulebook as _rulebook
from ._num import vec as _vec


__all__ = ["RULESET", "Ruleset", "Rule", "Finding", "RULES",
           "check_declared", "check_measured", "check_vehicle", "banner", "rules_by_section",
           "RULES_FS", "RULES_FSUK", "ruleset", "active_rules", "rule_id"]


# =========================================================================== #
#  Provenance
# =========================================================================== #
@dataclass(frozen=True)
class Ruleset:
    title: str
    revision: str
    published: str
    binding: bool
    note: str
    comment_url: str = ""

    def label(self) -> str:
        return f"{self.title} (rev {self.revision}, {self.published})"


RULESET = Ruleset(
    title="Formula SAE Rules 2027",
    revision="1.0",
    published="1 September 2026",
    binding=True,
    note=("Checked against the published rulebook, version 1.0. A later "
          "version, your event's own rules, or another series such as "
          "Formula Student can differ."),
)


def ruleset() -> Ruleset:
    """The rulebook of the chosen competition (suspension/rulebook.py): `RULESET`, or Formula Student's."""
    b = _rulebook.current()
    if b.key == "fsae":  # pragma: no mutate (RULESET says the same)
        return RULESET
    return Ruleset(b.title, b.version.removeprefix("version "), b.published, True, b.note)


def banner() -> list[str]:
    """The label that must appear on every artifact carrying a rules verdict.

    Not optional and not configurable. A rules check whose version can be
    turned off is a rules check that will eventually be quoted without it.
    """
    rules = ruleset()
    return [
        f"> **{rules.title}** · version {rules.revision}, "
        f"{rules.published}.",
        ">",
        f"> {rules.note}",
        ">",
        "> Check every finding against the current rules for your "
        "competition year before acting on it, and read the actual rule text "
        "— what follows is a paraphrase written to be checkable, not to be "
        "authoritative.",
    ]


# =========================================================================== #
#  The rules, as data
# =========================================================================== #
@dataclass(frozen=True)
class Rule:
    rid: str
    section: str
    title: str
    requirement: str            # paraphrase — see the module docstring
    limit: float | None = None
    unit: str = ""
    checkable: bool = False     # can this be checked from numbers we hold?
    key: str = ""               # in another rulebook: the RULES entry that asks the same


RULES: tuple[Rule, ...] = (
    # ---- V.1, V.3, IN.11 The whole car ------------------------------------ #
    Rule("V.1.2", "V.1", "Wheelbase",
         "The wheelbase must be at least this long.", 1525.0, "mm", True),
    Rule("V.1.3.2", "V.1", "Track ratio",
         "The smaller track must be at least this share of the larger one.",
         75.0, "%", True),
    Rule("V.3.1.1", "V.3", "Wheel travel",
         "Front and rear need at least this much usable wheel travel, with a "
         "driver seated.", 50.0, "mm", True),
    Rule("V.3.2.5", "V.3", "Steering free play",
         "Total free play at the steering wheel must stay below this.",
         7.0, "deg", True),
    Rule("IN.11.2.2", "IN.11", "Rollover on the tilt table",
         "The car must not roll at this tilt, with the tallest driver and all "
         "fluids in it.", 60.0, "deg", True),

    # ---- EV.3 Electrical Limitations ------------------------------------- #
    Rule("EV.3.3.1", "EV.3", "Maximum power",
         "Power measured by the event Energy Meter must stay at or below the "
         "limit.", 80.0, "kW", True),
    Rule("EV.3.3.2", "EV.3", "Maximum voltage",
         "Voltage between any two points must stay at or below the limit.",
         600.0, "V DC", True),
    Rule("EV.3.3.3", "EV.3", "Low-speed regeneration",
         "The powertrain must not regenerate below the speed threshold.",
         5.0, "km/h", True),
    Rule("EV.3.4.1", "EV.3", "What counts as a violation",
         "A power or voltage excursion counts once it persists continuously "
         "for the dwell time, or once a moving average over the averaging "
         "window exceeds the limit.", 0.100, "s continuous", True),
    Rule("EV.3.4.1b", "EV.3", "Violation moving-average window",
         "The second test applies a moving average over this window.",
         0.500, "s window", True),
    Rule("EV.3.5.2", "EV.3", "Endurance penalty",
         "Each violation during Endurance carries a time penalty.",
         60.0, "s per violation", True),
    Rule("EV.3.2.4", "EV.3", "Energy Meter in the path",
         "All tractive-system power must flow through the event Energy "
         "Meter.", None, "", False),
    Rule("EV.3.1.1", "EV.3", "Reverse",
         "Driving the vehicle in reverse under motor power is prohibited.",
         None, "", False),
    Rule("EV.3.1.3", "EV.3", "Torque algorithms",
         "Any control unit adjusting requested wheel torque may only reduce "
         "the driver's request, never increase it.", None, "", False),

    # ---- EV.4 Components -------------------------------------------------- #
    Rule("EV.4.2", "EV.4", "Motor controller",
         "Motors must connect to the tractive battery through a motor "
         "controller; no direct connection.", None, "", False),
    Rule("EV.4.7.1", "EV.4", "APPS / brake plausibility trip",
         "Plausibility fails when the mechanical brakes are engaged while "
         "the accelerator signals more than this share of pedal travel.",
         25.0, "% pedal travel", True),
    Rule("EV.4.7.2", "EV.4", "APPS / brake plausibility reset",
         "After a trip, motor power stays shut down until the accelerator "
         "falls below this share of pedal travel.", 5.0, "% pedal travel",
         True),
    Rule("EV.4.3.6", "EV.4", "Container labelling",
         "Each tractive battery container must carry the school name and "
         "vehicle number, the ISO 7010-W012 warning symbol at the minimum "
         "triangle size, and the required text.", 100.0, "mm triangle side",
         False),

    # ---- EV.5 Energy Storage ---------------------------------------------- #
    Rule("EV.5.1.1a", "EV.5", "Module static voltage",
         "Each module's static voltage must stay at or below the limit.",
         120.0, "V DC", True),
    Rule("EV.5.1.1b", "EV.5", "Module energy",
         "Each module's contained energy must stay at or below the limit, "
         "computed as maximum stack voltage times nominal cell capacity.",
         6.0, "MJ", True),
    Rule("EV.5.1.1c", "EV.5", "Module mass",
         "Each module's mass must stay at or below the limit.", 12.0, "kg",
         True),
    Rule("EV.5.4.1", "EV.5", "Isolation relays and fuse",
         "Every tractive battery pack needs at least one fuse and two or more "
         "normally-open isolation relays opening both poles.", 2.0,
         "relays minimum", True),
    Rule("EV.5.4.5", "EV.5", "Relay hold-up",
         "A capacitor may hold the isolation relays closed after shutdown for "
         "no longer than this.", 250.0, "ms", False),
    Rule("EV.5.5.1b", "EV.5", "MSD height",
         "The manual service disconnect must sit above this height from the "
         "ground.", 350.0, "mm minimum", True),
    Rule("EV.5.5.1d", "EV.5", "MSD operation time",
         "An untrained person must be able to operate the manual service "
         "disconnect within this time, without tools or removing bodywork.",
         10.0, "s maximum", False),
    Rule("EV.5.6.1a", "EV.5", "Precharge target",
         "The precharge circuit must bring the intermediate circuit to at "
         "least this share of tractive-system voltage before the second "
         "isolation relay closes.", 90.0, "%", True),
    Rule("EV.5.6.3d", "EV.5", "Discharge circuit rating",
         "The discharge circuit must handle maximum tractive-system voltage "
         "for at least this long.", 15.0, "s minimum", False),
    Rule("EV.5.6.5", "EV.5", "Precharge relay type",
         "The precharge relay must be a mechanical type.", None, "", False),

    # ---- EV.8 Shutdown system --------------------------------------------- #
    Rule("EV.8.5.2", "EV.8", "Cell temperature",
         "Every cell must stay below this, or below its datasheet maximum if "
         "that is lower.", 60.0, "°C", True),
    Rule("EV.8.6.3", "EV.8", "IMD response value",
         "The insulation monitoring device's response value must be set at or "
         "above this, relative to the maximum tractive-system voltage.",
         500.0, "ohm/V minimum", True),
    Rule("EV.8.7.2", "EV.8", "BSPD trip",
         "The brake-system plausibility device must open the shutdown circuit "
         "when hard braking coincides with tractive-system current "
         "corresponding to this DC power at nominal pack voltage, for longer "
         "than the dwell.", 5.0, "kW", True),
    Rule("EV.8.7.2b", "EV.8", "BSPD dwell",
         "The BSPD trip condition must persist longer than this before the "
         "shutdown circuit opens.", 0.5, "s", True),
    Rule("EV.8.1.4", "EV.8", "Shutdown branches normally open",
         "The BMS, IMD and BSPD branches of the shutdown circuit must be "
         "normally open.", None, "", False),

    # ---- T.9 Electrical (shared) ------------------------------------------ #
    Rule("T.9.1.1", "T.9", "High voltage threshold",
         "Voltage above this counts as high voltage and pulls in the "
         "labelling and isolation requirements.", 60.0, "V DC", True),
)


# --------------------------------------------------------------------------- #
#  The same questions in the Formula Student rulebook
# --------------------------------------------------------------------------- #
def _same(key: str, rid: str, **changes) -> Rule:
    """The Formula Student rule that asks what `key` asks in RULES, under its own number."""
    base = next(r for r in RULES if r.rid == key)  # pragma: no mutate (runs once, while the module loads)
    return replace(base, rid=rid, section=rid.split(".")[0], key=key, **changes)  # pragma: no mutate (as above)


#: Formula Student Rules 2027, version 1.1. `key` names the Formula SAE rule with the same question, which is how the
#: checks below find it. Not in this rulebook: a speed below which regeneration is banned, a violation after a fixed
#: dwell time, a time penalty per violation, and the plausibility check of brake against accelerator pedal.
RULES_FS: tuple[Rule, ...] = (
    _same("V.1.2", "T 2.9.1"),
    _same("V.1.3.2", "T 2.9.2"),
    _same("V.3.1.1", "T 2.5.1"),
    _same("V.3.2.5", "T 2.8.4"),
    _same("IN.11.2.2", "IN 7.1.3", requirement="All wheels must stay on the table at this tilt, with the tallest "
          "driver and all fluids in it."),
    _same("EV.3.3.1", "EV 2.2.1", requirement="Power at the outlet of the battery container must stay at or below "
          "the limit."),
    Rule("EV 2.2.2", "EV 2", "Maximum current", "Current at the outlet of the battery container must stay at or below "
         "the limit.", 500.0, "A", True, key="current"),
    _same("EV.3.3.2", "EV 4.1.1"),
    _same("EV.3.4.1b", "D 10.4.1", title="What counts as a violation", requirement="A power, current or voltage "
          "excursion counts once its moving average over this window exceeds the limit."),
    Rule("D 10.4.2", "D 10", "Penalty for a violation", "Each violation disqualifies the team's fastest valid run of "
         "the discipline.", None, "", False, key="penalty"),
    _same("EV.3.2.4", "EV 4.6.4", title="Data logger in the path", requirement="All current that supplies the tractive "
          "system must flow through the event's data logger."),
    _same("EV.3.1.1", "EV 2.2.4", requirement="Wheels must not be spun in reverse."),
    _same("EV.4.2", "EV 2.1.4", requirement="Motors must connect to the battery through a motor controller."),
    _same("EV.4.3.6", "EV 5.3.5", requirement="Each battery container's lid must show the vehicle number, the "
          "university's name and the electrical system officer's phone number.", limit=20.0, unit="mm letter height"),
    _same("EV.5.1.1a", "EV 5.3.4", title="Section voltage", requirement="Each section of the battery, between the "
          "container's walls, must stay at or below the limit."),
    _same("EV.5.1.1b", "EV 5.3.4", title="Section energy", requirement="Each section's energy must stay at or below the "
          "limit, computed as maximum voltage times nominal cell capacity."),
    _same("EV.5.1.1c", "EV 5.3.4", title="Section mass", requirement="Each section's mass must stay at or below the limit."),
    _same("EV.5.4.1", "EV 5.4.1", requirement="Every battery container needs at least one fuse and two or more normally "
          "open isolation relays that open both poles."),
    _same("EV.5.4.5", "EV 6.1.5", requirement="Opening the isolation relays may be delayed after a shutdown for no "
          "longer than this."),
    _same("EV.5.5.1b", "EV 4.8.1", title="HVD height", requirement="The high voltage disconnect must sit above this "
          "height from the ground."),
    _same("EV.5.5.1d", "EV 4.8.2", title="HVD operation time", requirement="A trained person must be able to remove the "
          "high voltage disconnect within this time, without tools or removing bodywork."),
    _same("EV.5.6.1a", "EV 5.7.1", limit=95.0),
    _same("EV.5.6.5", "EV 5.7.2"),
    Rule("EV 6.1.5", "EV 6", "Discharge time", "After the shutdown circuit opens, the tractive system must drop below "
         "60 V DC within this time.", 5.0, "s maximum", True, key="discharge"),
    _same("EV.8.5.2", "EV 5.8.4"),
    _same("EV.8.6.3", "EV 6.3.3"),
    _same("EV.8.7.2", "T 11.6.1", requirement="The brake system plausibility device must open the shutdown circuit "
          "when hard braking coincides with this power to the motors, for longer than the dwell."),
    _same("EV.8.7.2b", "T 11.6.2"),
    _same("EV.8.1.4", "EV 6.1.7", title="Shutdown circuit fails open", requirement="Every part of the shutdown circuit "
          "must open it when it loses power or is disconnected."),
)

#: Formula Student UK: the same rules, with what the UK 2027 supplement, version 1.0, replaces or adds. Its definition of
#: a violation (D9.4.1) names power and voltage, not current.
RULES_FSUK: tuple[Rule, ...] = tuple(
    replace(r, rid="D9.4.1", requirement="A power or voltage excursion counts once its moving average over this window "
            "exceeds the limit.") if r.key == "EV.3.4.1b" else
    replace(r, rid="D9.4.2") if r.key == "penalty" else
    replace(r, rid="EV4.8.2", requirement=r.requirement.replace("A trained", "An untrained")) if r.key == "EV.5.5.1d" else r
    for r in RULES_FS) + (
    _same("EV.4.7.1", "EV6.3.11", requirement="With the mechanical brakes on, motor torque must go to zero when the "
          "accelerator asks for more than this share, or for more than 5 kW, for longer than 0.5 s."),
    _same("EV.4.7.2", "EV6.3.12"),
)

_BOOK_RULES: dict[str, tuple[Rule, ...]] = {"fsae": RULES, "fs": RULES_FS, "fsuk": RULES_FSUK}
_BY_KEY: dict[str, dict[str, Rule]] = {b: {r.key or r.rid: r for r in rows} for b, rows in _BOOK_RULES.items()}
_BY_ID: dict[str, Rule] = {r.rid: r for rows in (RULES_FSUK, RULES_FS, RULES) for r in rows}


def active_rules() -> tuple[Rule, ...]:
    """The rules of the chosen competition (suspension/rulebook.py)."""
    return _BOOK_RULES[_rulebook.current().key]


def _rule(key: str) -> Rule | None:
    """The chosen competition's rule for a question, or None if its rulebook doesn't ask it."""
    return _BY_KEY[_rulebook.current().key].get(key)


def rule_id(key: str) -> str:
    """The number of that rule in the chosen rulebook; the Formula SAE number if it has none."""
    r = _rule(key)
    return r.rid if r else key


def rules_by_section() -> dict[str, list[Rule]]:
    out: dict[str, list[Rule]] = {}
    for r in active_rules():
        out.setdefault(r.section, []).append(r)
    return out


def limit(rid: str) -> float | None:
    """The number in a rule, in the rule's unit; `rid` is the Formula SAE number of the question."""
    r = _rule(rid)
    return r.limit if r else None


# =========================================================================== #
#  Findings
# =========================================================================== #
@dataclass
class Finding:
    rid: str
    severity: str               # ok · watch · violation · unknown
    message: str
    value: float | None = None
    limit: float | None = None
    unit: str = ""

    @property
    def rule(self) -> Rule | None:
        return _BY_ID.get(self.rid)


def _cmp(rid: str, value: float | None, *, at_most: bool = True,
         watch_frac: float = 0.95, what: str = "") -> Finding:
    """One numeric comparison, with a 'watch' band below the limit.

    The band exists because a car at 79.4 kW against an 80 kW limit has not
    broken a rule and is not safe either: the limit is enforced on a meter
    that is not yours, calibrated on a day that is not today.
    """
    r = _rule(rid)
    rid, lim = r.rid, r.limit
    if value is None or lim is None or not np.isfinite(value):
        return Finding(rid, "unknown",
                       f"{r.title}: nothing to check it against — "
                       f"{what or 'the value was not given'}.",
                       None, lim, r.unit)
    if at_most:
        if value > lim:
            return Finding(rid, "violation",
                           f"{r.title}: {value:g} {r.unit} exceeds the "
                           f"{lim:g} {r.unit} limit.", value, lim, r.unit)
        if value >= lim * watch_frac:  # pragma: no mutate (float threshold: the two comparisons differ only on exact equality)
            return Finding(rid, "watch",
                           f"{r.title}: {value:g} {r.unit} is within "
                           f"{100*(1-watch_frac):.0f} % of the {lim:g} "  # pragma: no mutate (100 vs 101 rounds the same)
                           f"{r.unit} limit — no margin for a meter that is "
                           f"not yours.", value, lim, r.unit)
        return Finding(rid, "ok",
                       f"{r.title}: {value:g} {r.unit} against a {lim:g} "
                       f"{r.unit} limit.", value, lim, r.unit)
    if value < lim:  # pragma: no mutate (equality is caught by the watch band above)
        return Finding(rid, "violation",
                       f"{r.title}: {value:g} {r.unit} is below the required "
                       f"{lim:g} {r.unit}.", value, lim, r.unit)
    return Finding(rid, "ok",
                   f"{r.title}: {value:g} {r.unit} meets the {lim:g} "
                   f"{r.unit} minimum.", value, lim, r.unit)


# =========================================================================== #
#  Declared checks — the numbers a member typed
# =========================================================================== #
def check_declared(params: dict[str, float]) -> list[Finding]:
    """Check what the member stated. Absent values become `unknown`, never
    `ok` — an unchecked rule is not a passed rule."""
    out: list[Finding] = []
    out.append(_cmp("EV.3.3.1", params.get("power_kw"),
                    what="no motor power stated"))
    out.append(_cmp("EV.3.3.2", params.get("pack_v_max"),
                    what="no maximum system voltage stated"))
    out.append(_cmp("EV.5.1.1a", params.get("module_v"),
                    what="no per-module static voltage stated"))
    out.append(_cmp("EV.5.1.1c", params.get("module_kg"),
                    what="no per-module mass stated"))

    #  Module energy is stated in kWh by every team and limited in MJ by the
    #  rules, which is exactly the kind of unit seam that produces a confident
    #  wrong answer. Converted here once, and the conversion is printed.
    mod_kwh = params.get("module_kwh")
    if mod_kwh is not None and np.isfinite(mod_kwh):
        f = _cmp("EV.5.1.1b", float(mod_kwh) * 3.6)
        f.message += f"  (converted: {mod_kwh:g} kWh × 3.6 = " \
                     f"{mod_kwh * 3.6:g} MJ)"
        out.append(f)
    else:
        out.append(_cmp("EV.5.1.1b", None,
                        what="no per-module energy stated"))

    #  A whole-pack figure cannot pass or fail a per-module rule, but it can
    #  tell you how many modules the pack must split into — which is the
    #  question the member actually has.
    pack_kwh = params.get("pack_kwh")
    if pack_kwh is not None and np.isfinite(pack_kwh):
        n_min = int(np.ceil(float(pack_kwh) * 3.6 / limit("EV.5.1.1b")))
        out.append(Finding(
            rule_id("EV.5.1.1b"), "watch" if n_min > 1 else "ok",
            f"Module count: a {pack_kwh:g} kWh pack "
            f"({pack_kwh * 3.6:.2f} MJ) must be divided into at least "
            f"**{n_min} modules** to keep each one under the "
            f"{limit('EV.5.1.1b'):g} MJ limit — before any voltage or mass "
            f"limit is considered, which may force more.",
            float(pack_kwh) * 3.6, limit("EV.5.1.1b"), "MJ"))
    return out


def _floor(x: float) -> float:
    """Down to one decimal, so that a value just under a minimum never prints as if it met it."""
    return math.floor(x * 10.0) / 10.0


def check_vehicle(params: dict[str, float]) -> list[Finding]:
    """The whole car against V.1, V.3 and the tilt test: `wheelbase_mm`,
    `track_front_mm`, `track_rear_mm`, `travel_front_mm` and `travel_rear_mm`
    (total usable, mm), `steering_play_deg`, `cg_height_mm` with the driver in, `front_weight_pct`.
    Absent values become `unknown`, never `ok`.

    The rollover angle is that of a rigid car: atan(half the track / CG
    height), with the track where the CG sits between the two axles, or that of
    the narrower axle if `front_weight_pct` is not given. Soft springs and tires let a real car lean
    out and roll earlier, so a small margin is no margin.
    """
    def _get(k: str) -> float | None:
        v = params.get(k)
        return float(v) if v is not None and np.isfinite(v) and v > 0 else None  # pragma: no mutate (nothing on a car is 1 mm)

    def _at_least(rid: str, value: float | None, what: str) -> Finding:
        return _cmp(rid, value, at_most=False, what=what)  # pragma: no mutate (None reads as False)

    out = [_at_least("V.1.2", _get("wheelbase_mm"), "no wheelbase stated")]
    tf, tr, cg = _get("track_front_mm"), _get("track_rear_mm"), _get("cg_height_mm")
    both = tf is not None and tr is not None
    out.append(_at_least("V.1.3.2", _floor(100.0 * min(tf, tr) / max(tf, tr)) if both else None,
                        "front and rear track are both needed"))
    travel = [v for v in (_get("travel_front_mm"), _get("travel_rear_mm")) if v is not None]
    out.append(_at_least("V.3.1.1", min(travel) if len(travel) == 2 else None,
                        "front and rear wheel travel are both needed"))
    play = params.get("steering_play_deg")
    out.append(_cmp("V.3.2.5", play, what="no steering free play stated"))
    share = _get("front_weight_pct")
    at_cg = None if not both else min(tf, tr) if share is None else tr + (tf - tr) * share / 100.0
    roll = math.degrees(math.atan(at_cg / 2.0 / cg)) if both and cg is not None else None
    out.append(_at_least("IN.11.2.2", None if roll is None else _floor(roll),
                        "both tracks and the CG height with driver are needed"))
    return out


# =========================================================================== #
#  Measured checks — the team's own log, scored the way the meter scores it
# =========================================================================== #
def _runs_over(mask: np.ndarray, t: np.ndarray, min_s: float
               ) -> list[tuple[float, float]]:
    """Contiguous True runs lasting at least `min_s`."""
    out: list[tuple[float, float]] = []
    i, n = 0, int(mask.size)
    while i < n:
        if mask[i]:
            j = i
            while j + 1 < n and mask[j + 1]:
                j += 1
            if float(t[j] - t[i]) >= min_s:
                out.append((float(t[i]), float(t[j])))
            i = j + 1
        else:
            i += 1
    return out


def _moving_average(y: np.ndarray, win: int) -> np.ndarray:
    if win <= 1 or y.size < win:  # pragma: no mutate (a one-sample window is the series itself)
        return y
    return np.convolve(y, np.ones(win) / win, mode="same")


@dataclass
class MeasuredResult:
    findings: list[Finding] = _dcfield(default_factory=list)
    power_events: list[tuple[float, float, str]] = _dcfield(
        default_factory=list)
    voltage_events: list[tuple[float, float, str]] = _dcfield(
        default_factory=list)
    regen_events: list[tuple[float, float, str]] = _dcfield(
        default_factory=list)
    current_events: list[tuple[float, float, str]] = _dcfield(
        default_factory=list)
    peak_kw: float = math.nan
    peak_v: float = math.nan
    peak_a: float = math.nan
    per_violation_s: float | None = 60.0     # None: it costs the fastest run instead of time
    sample_rate_hz: float = math.nan
    rate_adequate: bool = False

    @property
    def n_violations(self) -> int:
        return len(self.power_events) + len(self.voltage_events) + len(self.current_events)

    @property
    def endurance_penalty_s(self) -> float:
        """Seconds added to endurance; NaN when a violation costs the run instead (Formula Student)."""
        return self.n_violations * (math.nan if self.per_violation_s is None else self.per_violation_s)


def check_measured(t: Sequence[float], pack_v: Sequence[float],
                   pack_i: Sequence[float],
                   speed_ms: Sequence[float] | None = None
                   ) -> MeasuredResult:
    """Score a log the way the chosen rulebook defines a violation.

    Formula SAE (EV.3.4.1) has two independent tests, both of which count: a
    continuous excursion of at least the dwell time, and a moving average over
    the averaging window that crosses the limit. Overlapping detections are
    merged so one excursion is not counted twice. Formula Student has only the
    moving average (D 10.4.1), and it also counts current above 500 A.
    """
    res = MeasuredResult(per_violation_s=limit("EV.3.5.2"))
    t = _vec(t)
    v = _vec(pack_v)
    i = _vec(pack_i)
    good = np.isfinite(np.vstack([t, v, i])).all(axis=0)
    t, v, i = t[good], v[good], i[good]
    if t.size < 8:
        res.findings.append(Finding(rule_id("EV.3.4.1" if limit("EV.3.4.1") else "EV.3.4.1b"), "unknown",
                                    "Too few usable samples to score."))
        return res

    dt = np.diff(t)
    dt = dt[dt > 0]
    med = float(np.median(dt)) if dt.size else math.nan  # pragma: no mutate (an empty median is NaN either way)
    res.sample_rate_hz = 1.0 / med     # med is positive or NaN
    dwell = limit("EV.3.4.1")          # Formula Student has none
    window = limit("EV.3.4.1b")        # in every rulebook
    #  A 10 Hz log cannot resolve a 100 ms dwell. Saying so is the finding;
    #  scoring it anyway and reporting zero violations would be worse than
    #  saying nothing.
    res.rate_adequate = bool(np.isfinite(res.sample_rate_hz)
                             and res.sample_rate_hz >= 2.0 / (dwell or window))

    kw = v * i / 1000.0
    res.peak_kw = float(np.nanmax(kw))
    res.peak_v = float(np.nanmax(v))
    p_lim = limit("EV.3.3.1")
    v_lim = limit("EV.3.3.2")
    win_n = max(1, int(round(window / med))) if med > 0 else 1  # pragma: no mutate (med is positive or NaN, never 0)

    checks = [(kw, p_lim, res.power_events), (v, v_lim, res.voltage_events)]
    a_lim = limit("current")
    if a_lim is not None:
        res.peak_a = float(np.nanmax(i))
        if "current" in _rule("EV.3.4.1b").requirement:
            checks.append((i, a_lim, res.current_events))
    for series, lim, sink in checks:
        cont = _runs_over(series > lim, t, dwell) if dwell else []
        avg = _runs_over(_moving_average(series, win_n) > lim, t, 0.0)
        merged: list[tuple[float, float, str]] = [
            (a, b, f"continuous > {dwell*1000:.0f} ms") for a, b in cont]  # pragma: no mutate (1000 vs 1001 rounds the same)
        for a, b in avg:
            if not any(not (b < ea or a > eb) for ea, eb, _k in merged):
                merged.append((a, b, f"{window*1000:.0f} ms moving average"))  # pragma: no mutate (1000 vs 1001 rounds the same)
        merged.sort()
        sink.extend(merged)

    res.findings.append(_cmp("EV.3.3.1", res.peak_kw))
    res.findings.append(_cmp("EV.3.3.2", res.peak_v))
    if a_lim is not None:
        res.findings.append(_cmp("current", res.peak_a))

    if limit("EV.3.3.3") is None:
        return res                     # no rule on regeneration at low speed
    if speed_ms is not None:
        s = _vec(speed_ms)[good] if _vec(
            speed_ms).size == good.size else _vec(speed_ms)
        n = min(s.size, kw.size)
        if n > 8:
            thresh = limit("EV.3.3.3") / 3.6      # km/h → m/s
            bad = (kw[:n] < -0.1) & (s[:n] >= 0) & (s[:n] < thresh)  # pragma: no mutate (float thresholds: the comparisons differ only on exact equality)
            for a, b in _runs_over(bad, t[:n], 0.0):
                res.regen_events.append((a, b, "regen below the speed floor"))
            res.findings.append(Finding(
                "EV.3.3.3",
                "violation" if res.regen_events else "ok",
                (f"{len(res.regen_events)} regeneration episodes below "
                 f"{limit('EV.3.3.3'):g} km/h."
                 if res.regen_events else
                 f"No regeneration recorded below "
                 f"{limit('EV.3.3.3'):g} km/h."),
                float(len(res.regen_events)), 0.0, "episodes"))
    else:
        res.findings.append(Finding(
            "EV.3.3.3", "unknown",
            "No speed channel, so low-speed regeneration was not checked."))
    return res


# =========================================================================== #
#  Coverage — what was NOT checked matters as much as what was
# =========================================================================== #
def coverage() -> tuple[int, int]:
    """(checkable rules encoded, total rules encoded). Both are a fraction of
    the real rulebook, which is the point of printing them."""
    rows = active_rules()
    return sum(1 for r in rows if r.checkable), len(rows)


def _selftest() -> int:  # pragma: no mutate block (a self-test, not the feature)
    fails = 0

    def chk(name, cond, detail=""):
        nonlocal fails
        print(f"  {'PASS' if cond else 'FAIL'}  {name}"
              + (f"   {detail}" if detail and not cond else ""))
        if not cond:
            fails += 1

    print("· provenance")
    chk("ruleset is the published one", RULESET.binding is True)
    chk("banner names the version", any("version 1.0" in b for b in banner()))

    print("· declared")
    f = {x.rid: x for x in check_declared({"power_kw": 95.0})}
    chk("over-power flagged", f["EV.3.3.1"].severity == "violation")
    f = {x.rid: x for x in check_declared({"power_kw": 79.0})}
    chk("just-under flagged as watch", f["EV.3.3.1"].severity == "watch")
    f = {x.rid: x for x in check_declared({})}
    chk("absent value is unknown, never ok",
        f["EV.3.3.1"].severity == "unknown")

    print("· measured")
    t = np.arange(0, 20, 0.01)
    v = np.full_like(t, 400.0)
    i = np.full_like(t, 150.0)                    # 60 kW baseline
    i[(t > 5.0) & (t < 5.3)] = 250.0              # 100 kW for 300 ms
    r = check_measured(t, v, i, speed_ms=np.full_like(t, 20.0))
    chk("power violation caught", len(r.power_events) >= 1,
        str(r.power_events))
    chk("penalty is 60 s each",
        r.endurance_penalty_s == 60.0 * r.n_violations)
    chk("no false voltage violation", not r.voltage_events)
    chk("rate adequacy detected", r.rate_adequate)

    i2 = np.full_like(t, 150.0)                   # clean run
    r2 = check_measured(t, v, i2, speed_ms=np.full_like(t, 20.0))
    chk("clean run is clean", r2.n_violations == 0, str(r2.n_violations))

    slow_t = np.arange(0, 20, 0.2)                # 5 Hz
    r3 = check_measured(slow_t, np.full_like(slow_t, 400.0),
                        np.full_like(slow_t, 150.0))
    chk("slow log flagged as unresolvable", not r3.rate_adequate)

    print("· coverage")
    ck, tot = coverage()
    chk("coverage reports both numbers", 0 < ck <= tot)

    print(f"\n{'ALL PASS' if not fails else f'{fails} FAILURES'}")
    return 1 if fails else 0


if __name__ == "__main__":  # pragma: no mutate block (the command-line entry point)
    import sys
    sys.exit(_selftest())
