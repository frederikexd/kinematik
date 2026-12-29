# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  suspension/rulebook.py — which competition's rules the checks follow
# ============================================================================
"""The competitions KinematiK knows, and the numbers in which their rulebooks differ.

Most Formula Student and Formula SAE events build on one of two rulebooks: the Formula SAE Rules, or the Formula Student
Rules that Formula Student Germany publishes. An event can add rules of its own. A competition is listed here only when
its own rules were read, so an event that is missing (the Czech Republic, Austria, Australasia, Japan...) has to be
checked against its handbook, with the rulebook it builds on as the start.

`current()` is the rulebook the checks use: what `using()` sets for a block of code, else the choice made in the app,
else Formula SAE. Numbers that are the same everywhere (wheelbase, wheel travel, 80 kW, 600 V, the battery's section
limits, the 40/40/20 g) stay with the check that uses them.
"""
from __future__ import annotations

import contextlib
import contextvars
import re
import sys
from collections.abc import Iterator
from dataclasses import dataclass, field, replace

__all__ = ["Rulebook", "Scoring", "BOOKS", "DEFAULT", "get", "current", "using", "from_text"]


@dataclass(frozen=True)
class Scoring:
    """Points of one timed event: `speed` points for being fast on top of the `kept` points of a finisher. No points for
    speed beyond `slowest` times the best time. `power` is the exponent. The formula runs on 1/time (`squares_the_gap`
    False) or on the squared gap to the slowest scoring time."""
    speed: float
    kept: float
    slowest: float
    power: int = 1
    squares_the_gap: bool = False

    def points(self, time_s: float, best_s: float, slowest_s: float | None = None) -> float:
        """Points (unitless) for `time_s` with `best_s` the best time, in s; `slowest_s` replaces the slowest scoring time."""
        worst = slowest_s or self.slowest * best_s
        if worst <= best_s:  # pragma: no mutate (no two times are exactly equal)
            return self.speed + self.kept
        if self.squares_the_gap:
            part = max(worst - time_s, 0.0) / (worst - best_s)
        else:
            part = ((worst / time_s) ** self.power - 1.0) / ((worst / best_s) ** self.power - 1.0)
        part = min(max(part, 0.0), 1.0)
        return float(self.speed * (part * part if self.squares_the_gap else part) + self.kept)


@dataclass(frozen=True)
class Rulebook:
    """One competition's rules, as far as KinematiK's checks need them. Loads in N, lengths in mm."""
    key: str
    competition: str                                   # as shown in the app
    title: str
    version: str
    published: str
    note: str
    tube_sizes: dict[str, tuple[float, float, float, float]]   # size -> I mm⁴, area mm², outside diameter mm, wall mm
    tube_class_size: dict[str, str]                    # member class -> size, where it differs from Formula SAE's
    belt_n: float                                      # one shoulder or lap belt's attachment
    belt_antisub_n: float
    belt_shared_n: float
    belt_note: str
    scoring: dict[str, Scoring]                        # accel, skid, auto, endur
    precharge_fraction: float
    status_light: str                                  # "TSSI" (reports faults) or "TSAL" (reports high voltage)
    wing_push: str
    wing_push_short: str
    max_current_a: float | None                        # at the battery's outlet
    fuel_limit_l_per_100km: float | None               # no efficiency points above it
    cite: dict[str, str] = field(default_factory=dict)

    def label(self) -> str:
        """Title and version, for every result that rests on the rules."""
        return f"{self.title}, {self.version}"

    def ref(self, topic: str) -> str:
        """The clause for a topic, with the rulebook it is in."""
        return f"{self.title}, {self.cite[topic]}"


_FSAE = Rulebook(
    key="fsae", competition="Formula SAE", title="Formula SAE Rules 2027", version="version 1.0",
    published="1 September 2026",
    note=("Checked against the published rulebook, version 1.0. A later version, your event's own rules, or another "
          "series such as Formula Student can differ."),
    # F.3.4.1. Size D's rule says 35.0 mm and names 1.375 in (34.93 mm) as an example, so that one is let through.
    tube_sizes={"A": (11320.0, 173.0, 25.0, 2.0), "B": (8509.0, 114.0, 25.0, 1.2),
                "C": (6695.0, 91.0, 25.0, 1.2), "D": (18015.0, 126.0, 34.9, 1.2)},
    tube_class_size={},
    belt_n=15000.0, belt_antisub_n=15000.0, belt_shared_n=30000.0,
    belt_note=("Every attachment must carry at least 15 kN before it fails, and 30 kN where two belts share one point or "
               "a lap and an anti-submarine mount are less than 125 mm apart (Formula SAE Rules 2027, F.7.9.1 and "
               "T.2.4.3). A lap or shoulder belt's bolt is at least 10 mm, or the belt maker's size if that is smaller "
               "(T.2.5.8, T.2.6.4). The belt tension is a screening estimate; size the tab for the larger of the two."),
    # D.9.4, D.10.4, D.11.4, D.12.13; endurance's 25 are for its laps
    scoring={"accel": Scoring(95.5, 4.5, 1.50), "skid": Scoring(71.5, 3.5, 1.25, power=2),
             "auto": Scoring(118.5, 6.5, 1.45), "endur": Scoring(250.0, 25.0, 1.45)},
    precharge_fraction=0.90, status_light="TSSI",
    wing_push=("Rules note: inspectors may push on an aero device at any point and in any direction. If it moves a lot, "
               "they may push with about 200 N: it should not bend more than 25 mm, and less than 5 mm may stay "
               "(Formula SAE Rules 2027, IN.6.2)."),
    wing_push_short="about 200 N at any point and direction, at most 25 mm of bending and less than 5 mm left (IN.6.2)",
    max_current_a=None, fuel_limit_l_per_100km=26.0,
    cite={"tubes": "F.3.4.1", "belts": "F.7.9.1", "board": "EV.7.5.7", "coolant": "T.5.4", "light": "EV.6.1.7",
          "pack": "F.10.5", "fuel": "D.13.4.5", "precharge": "EV.5.6.1"},
)

_FS = Rulebook(
    key="fs", competition="Formula Student (Germany)", title="Formula Student Rules 2027", version="version 1.1",
    published="25 November 2026",
    note=("Checked against the published rulebook, version 1.1. Many events in Europe build on it and add rules in "
          "their own handbook: check that too."),
    # T 3.2.1: no outside diameter is asked for. T 3.2.5: below size C's wall and inertia a tube doesn't count at all.
    tube_sizes={"A": (11320.0, 173.0, 0.0, 2.0), "B": (8509.0, 119.0, 0.0, 1.2), "C": (6695.0, 91.0, 0.0, 1.2)},
    # a bent member needs a support tube instead of a larger size (T 3.2.6); high-voltage parts need a full impact
    # structure (EV 4.4.2, T 3.15.2); the shoulder bar's bracing isn't named, so it is held to size B
    tube_class_size={"bent_upper_side_impact": "B", "ts_component_protection": "B", "shoulder_harness_bracing": "B"},
    belt_n=13000.0, belt_antisub_n=6500.0, belt_shared_n=19500.0,
    belt_note=("Shoulder and lap belt attachments must carry 13 kN each and anti-submarine attachments 6.5 kN. A lap and "
               "an anti-submarine belt less than 100 mm apart must carry 19.5 kN together (Formula Student Rules 2027, "
               "T 4.5.3 and T 4.5.4). A bracket on the frame needs two 8 mm bolts of grade 8.8 or stronger (T 4.5.2). "
               "The belt tension is a screening estimate; size the tab for the larger of the two."),
    # D 9.1.1 with Tables 1 and 9. Driving without a driver gives other points, which are not in here.
    scoring={"accel": Scoring(47.5, 2.5, 1.70, squares_the_gap=True), "skid": Scoring(47.5, 2.5, 1.35, squares_the_gap=True),
             "auto": Scoring(90.0, 10.0, 1.40, squares_the_gap=True), "endur": Scoring(225.0, 25.0, 1.50, squares_the_gap=True)},
    precharge_fraction=0.95, status_light="TSAL",
    wing_push=("Rules note: an aero device must withstand 200 N spread over at least 225 cm² with no more than 10 mm of "
               "bending, and 50 N at any point and in any direction with no more than 25 mm (Formula Student Rules "
               "2027, T 8.3)."),
    wing_push_short="200 N over at least 225 cm² with at most 10 mm of bending, and 50 N at any point with at most 25 mm (T 8.3)",
    max_current_a=500.0, fuel_limit_l_per_100km=None,
    cite={"tubes": "T 3.2.1", "belts": "T 4.5.3", "board": "EV 4.3.6", "coolant": "T 7.2", "light": "EV 4.10",
          "pack": "EV 5.5.8 and T 3.3.1", "fuel": "D 9.4", "precharge": "EV 5.7.1", "current": "EV 2.2.2"},
)

_FSUK = replace(
    _FS, key="fsuk", competition="Formula Student UK", version="with the UK supplement, version 1.0",
    published="15 October 2026",
    note=("Checked against the Formula Student UK 2027 Supplementary Rules, version 1.0, and the Formula Student Rules "
          "2027 they build on. Cars built to the Formula SAE Rules may enter, but have to meet these rules too."),
    # D4.4, D5.4, D6.4, D7.8. Acceleration's five points for the run-off of the six fastest are left out.
    scoring={"accel": Scoring(65.0, 5.0, 1.50), "skid": Scoring(70.0, 5.0, 1.25, power=2),
             "auto": Scoring(95.0, 5.0, 1.45), "endur": Scoring(225.0, 25.0, 1.45)},
    wing_push=_FS.wing_push[:-1] + ". In the UK inspectors may use less force and scale the bending allowed (T8.3.3).",
    fuel_limit_l_per_100km=26.0,
    cite={**_FS.cite, "fuel": "D7.9.6 of the UK supplement"},
)

BOOKS: dict[str, Rulebook] = {b.key: b for b in (_FSAE, _FS, _FSUK)}
DEFAULT = "fsae"
_override: contextvars.ContextVar[str | None] = contextvars.ContextVar("kinematik_rulebook", default=None)


def get(key: str | None) -> Rulebook:
    """The rulebook with this key; an unknown or missing key gives Formula SAE's."""
    return BOOKS.get(key or DEFAULT, BOOKS[DEFAULT])


def _app_choice() -> str | None:
    """What the user chose in the app, or None outside a running session. Streamlit is only looked at when it is already
    loaded, so a script or a test never pays for it."""
    st = sys.modules.get("streamlit")
    if st is None:
        return None
    try:
        from streamlit.runtime.scriptrunner import get_script_run_ctx
        return st.session_state.get("rulebook") if get_script_run_ctx(suppress_warning=True) is not None else None  # pragma: no mutate (only a warning)
    except Exception:  # pragma: no cover (an app that is shutting down)
        return None


def current() -> Rulebook:
    """The rulebook the checks follow right now."""
    return get(_override.get() or _app_choice())


@contextlib.contextmanager
def using(key: str | None) -> Iterator[Rulebook]:
    """Follow the rulebook `key` inside a `with` block; None keeps the current one."""
    token = _override.set(key or _override.get())
    try:
        yield current()
    finally:
        _override.reset(token)


def from_text(text: str) -> str | None:
    """The competition a request names, as a key of `BOOKS`, or None if it names none. An event that builds on the
    Formula Student Rules gives those; its own additions are not known here."""
    t = text.lower()
    if re.search(r"\bfs[- ]?uk\b|formula student (?:in the )?uk\b|silverstone", t):
        return "fsuk"
    if re.search(r"\bfs(?:g|cz|n|s|ea|east)\b|\bfs[- ](?:germany|austria|czech|east|netherlands|spain)\b|formula student|hockenheim", t):
        return "fs"
    if re.search(r"\bfsae\b|formula sae", t):
        return "fsae"
    return None
