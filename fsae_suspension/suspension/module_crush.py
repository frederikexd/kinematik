# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================

"""
Does a battery module's own structure keep its cells from being crushed at 40 g?

Formula SAE Rules 2027 v1.0, F.10.3 (paraphrased; read the rule itself): the structure of a module, without its cells and
without the container, must keep the cells from being crushed at 40 g forward/aft, 40 g left/right and 20 g up/down.
A team shows it by testing an identical module without cells, or from the module's cross sections. A cross section
counts only where it is one unbroken area that runs the whole length, with its smallest moment of inertia.

The main result follows the "Column Math" of the 2027 Structural Equivalency Spreadsheet (SES, steel tube, v1.2):

  1. the load: one module's mass times the acceleration times the number of modules in a row in that direction, because
     the last one takes the push of the others,
  2. the structure: separate areas are separate columns, all counted as the smallest one. Leaving the smallest out is
     allowed, so the best choice is found (`credited`),
  3. each column's strength: Johnson's curve when short, Euler's when long, with half its length as the effective length,
     and the material's stiffness and yield strength at 60 °C,
  4. it passes when the strength is at least the load: the SES adds no safety factor.

Half the length means both ends are held rigidly. A plate in a slot, or with one bolt at each end, can rotate there and
buckles at down to a quarter of that load. The SES does not look at thin walls buckling by themselves either. So a second,
cautious factor is given next to it: ends free to rotate, and thin box walls checked.

Honest scope: a hand calculation, compared with the SES itself and an independent solver, not with a measured module. It
does not replace the SES. `pack_attachment` gives the load on the pack's own mounts. Not covered: joints and the bond lines that make plates one section, the module's
attachments (F.10.3.2), bending, holes (leave them out of the area first), and the container.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

from . import rulebook as _rulebook

G_MS2 = 9.81
#: Acceleration the module's structure must withstand in each direction, g (F.10.3.1).
RULE_G = {"longitudinal": 40.0, "lateral": 40.0, "vertical": 20.0}
MODULE_MAX_KG = 12.0          # heaviest module the rules allow, kg (EV.5.1.1)
SES_END_FACTOR = 0.5          # effective over real length in the SES: both ends held rigidly (unitless)
FREE_END_FACTOR = 1.0         # the same for ends free to rotate (unitless)
POISSON = 0.3                 # for the wall-buckling limit of a box (unitless)
WALL_K = 4.0                  # wall-buckling coefficient of a long wall held along both edges (unitless)


#: Stiffness and yield strength at 60 °C (MPa) from the material list of the 2027 SES. Printed parts are weaker across
#: their layers: use values for the direction of the load.
MATERIALS_60C = {
    "G10 / FR4": (19800.0, 215.0), "GPO-3": (7000.0, 130.0),
    "PC, Makrolon 2405": (2400.0, 49.5), "PC, Fortus": (1766.0, 46.0), "PC FR, Bambu Lab (Z-axis)": (1600.0, 11.0),
    "PC + 10 % glass, Makrolon 9415": (3750.0, 42.0), "PC + 30 % glass, Makrolon 8035": (5500.0, 45.0),
    "PEI, Ultem 9085": (2300.0, 39.0), "PEKK, Antero 800NA": (2800.0, 60.0), "PEKK, Antero 840CN03": (2900.0, 50.0),
    "PA12, HP 3D High Reusability": (700.0, 25.0), "PA12 + 35 % carbon, Stratasys 12CF": (1900.0, 27.0),
    "ABS, LG injection molded": (2100.0, 26.0), "ABS + PC, Bayblend FR3010": (2200.0, 46.0), "CPVC, Corzan": (1900.0, 34.0),
    "Aluminum 6061-T6, not welded": (69000.0, 240.0), "Steel, not welded": (200000.0, 305.0),
}


def _positive(what: str, *values: float) -> None:
    if not all(0.0 < v < math.inf for v in values):
        raise ValueError(f"{what} must be positive")


@dataclass(frozen=True)
class Section:
    """One unbroken area that runs the whole length: area (mm²), smallest moment of inertia (mm⁴), and, for thin
    walls, the largest width over thickness of a wall held along both edges (0 = none)."""
    area_mm2: float
    i_min_mm4: float
    wall_ratio: float = 0.0

    def __post_init__(self):
        _positive("area and moment of inertia", self.area_mm2, self.i_min_mm4)


#: Fewest attachments of a battery pack by its mass (up to kg, count), and the load each must carry, N (F.10.5.7).
PACK_ATTACHMENTS = ((20.0, 4), (30.0, 6), (40.0, 8), (math.inf, 10))
PACK_ATTACHMENT_N = 15000.0
CORNER_ATTACHMENTS = 8        # fewest when there is one at every corner of the modules (F.10.5.6)


FS_ATTACHMENTS = 2            # fewest in the Formula Student rules (EV 5.5.9)


def pack_attachment(pack_kg: float, corners: bool, attachments: int = 4) -> tuple[int, float]:
    """How many attachments a battery pack of `pack_kg` (kg, container included) needs to the chassis, and the load each
    must withstand (N), by the chosen competition's rules. Formula SAE, in any direction, by one of the two methods of
    F.10.5.5: at the `corners` of the modules, a quarter of the pack's mass at 40 g each; or load based, 15 kN each,
    with more of them the heavier the pack. Formula Student (EV 5.5.8, T 3.3.1): the whole pack at 40 g lengthwise or
    sideways, here shared evenly by the `attachments` it has; `corners` changes nothing."""
    _positive("the pack's mass and the number of attachments", pack_kg, attachments)
    if _rulebook.current().key != "fsae":
        return FS_ATTACHMENTS, pack_kg * RULE_G["longitudinal"] * G_MS2 / attachments
    if corners:
        return CORNER_ATTACHMENTS, pack_kg * RULE_G["longitudinal"] * G_MS2 / 4.0
    return next(n for limit, n in PACK_ATTACHMENTS if pack_kg < limit), PACK_ATTACHMENT_N


def flat_plate(width_mm: float, thickness_mm: float) -> Section:
    """A flat plate or strip (mm), not joined to its neighbors along its length."""
    _positive("width and thickness", width_mm, thickness_mm)
    a, t = max(width_mm, thickness_mm), min(width_mm, thickness_mm)
    return Section(a * t, a * t ** 3 / 12.0)


def hollow_box(width_mm: float, height_mm: float, wall_mm: float) -> Section:
    """Four walls joined along their whole length into a box: outside width and height, wall thickness (mm)."""
    a, b = max(width_mm, height_mm), min(width_mm, height_mm)
    ai, bi = a - 2.0 * wall_mm, b - 2.0 * wall_mm
    _positive("wall thickness and the space inside the box", wall_mm, bi)
    return Section(a * b - ai * bi, (a * b ** 3 - ai * bi ** 3) / 12.0, wall_ratio=ai / wall_mm)


def column_strength_n(section: Section, length_mm: float, e_mpa: float, strength_mpa: float,
                      end_factor: float = SES_END_FACTOR, walls: bool = False) -> tuple[float, str]:
    """The load (N) one column of this length (mm) carries, and what stops it: "crushing", "buckling" or, with
    `walls`, "wall buckling" of a thin box. Stiffness and yield strength in MPa, at 60 °C. `end_factor` is the effective
    length over the real one (unitless): 0.5 for ends held rigidly, as in the SES, 1 for ends free to rotate."""
    _positive("length, stiffness, strength and end factor", length_mm, e_mpa, strength_mpa, end_factor)
    limits = [(strength_mpa, "crushing")]
    if walls and section.wall_ratio:
        wall = WALL_K * math.pi ** 2 * e_mpa / (12.0 * (1.0 - POISSON ** 2)) / section.wall_ratio ** 2
        limits.append((wall, "wall buckling"))
    limit, why = min(limits)
    euler = math.pi ** 2 * e_mpa * section.i_min_mm4 / (end_factor * length_mm) ** 2 / section.area_mm2
    if euler < limit / 2.0:  # pragma: no mutate (slender: Euler; both curves give the same load at the turn)
        return euler * section.area_mm2, "buckling"
    return limit * (1.0 - limit / (4.0 * euler)) * section.area_mm2, why      # stocky: Johnson


def longest_column_mm(section: Section, load_n: float, e_mpa: float, strength_mpa: float,
                      end_factor: float = SES_END_FACTOR) -> float:
    """The longest this column can be (mm) and still carry `load_n` (N); 0 if it is crushed at any length. Without thin
    walls buckling, as in the SES."""
    _positive("load, stiffness, strength and end factor", load_n, e_mpa, strength_mpa, end_factor)
    short = section.area_mm2 * strength_mpa                                        # at no length: no buckling
    if load_n >= short:  # pragma: no mutate (exactly the crushing load is an edge no float hits)
        return 0.0
    ei = math.pi ** 2 * e_mpa * section.i_min_mm4
    p = load_n
    if 2.0 * load_n > short:  # pragma: no mutate (stocky: Johnson; both curves meet at half the crushing load)
        p = short ** 2 / (4.0 * (short - load_n))
    return math.sqrt(ei / p) / end_factor


def credited(sections: Sequence[Section], length_mm: float, e_mpa: float, strength_mpa: float,
             end_factor: float = SES_END_FACTOR, walls: bool = False) -> tuple[int, Section, float, str]:
    """How many of these separate areas to count, the section each counts as, and what they carry together (N).

    All counted areas count as the smallest area and the smallest moment of inertia among them. Small ones may be
    left out, so every choice is tried and the strongest is returned: (count, section, total N, what stops it).
    Length in mm, stiffness and strength in MPa."""
    if not sections:
        raise ValueError("at least one cross section is needed")
    choices = []
    for a_min in sections:
        for i_min in sections:
            kept = [s for s in sections if s.area_mm2 >= a_min.area_mm2 and s.i_min_mm4 >= i_min.i_min_mm4]
            if not kept:
                continue
            worst = Section(min(s.area_mm2 for s in kept), min(s.i_min_mm4 for s in kept),
                            max(s.wall_ratio for s in kept))
            one, why = column_strength_n(worst, length_mm, e_mpa, strength_mpa, end_factor, walls)
            choices.append((len(kept), worst, one * len(kept), why))
    return max(choices, key=lambda c: c[2])


@dataclass(frozen=True)
class DirectionResult:
    """One direction, by the SES's column math: load on the module's structure and what it carries (N), their ratio
    (unitless; it passes at 1), the columns counted, the section each counts as, what stops them, and the longest they
    could be (mm). Then the cautious ratio, with ends free to rotate and thin walls checked, and what stops them there."""
    direction: str
    load_n: float
    strength_n: float
    factor: float
    columns: int
    section: Section
    limited_by: str
    longest_mm: float
    cautious_factor: float
    cautious_limited_by: str


def check_direction(direction: str, module_kg: float, sections: Sequence[Section], length_mm: float, e_mpa: float,
                    strength_mpa: float, *, modules_in_row: int) -> DirectionResult:
    """Check one direction ("longitudinal", "lateral" or "vertical") of a module of `module_kg` (kg, cells and busbars
    included). `sections` are the separate areas that run the whole `length_mm` (mm) in that direction. Stiffness and
    yield strength in MPa, at 60 °C. `modules_in_row` is how many modules stand behind each other in that direction."""
    if direction not in RULE_G:
        raise ValueError(f"direction must be one of {', '.join(RULE_G)}")
    _positive("mass and number of modules", module_kg, modules_in_row)
    load = module_kg * RULE_G[direction] * G_MS2 * modules_in_row
    n, sec, strength, why = credited(sections, length_mm, e_mpa, strength_mpa)
    _, _, low, low_why = credited(sections, length_mm, e_mpa, strength_mpa, FREE_END_FACTOR, walls=True)
    return DirectionResult(direction, load, strength, strength / load, n, sec, why,
                           longest_column_mm(sec, load / n, e_mpa, strength_mpa), low / load, low_why)
