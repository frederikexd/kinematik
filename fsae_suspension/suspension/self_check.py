# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""A result a team can share after checking KinematiK on its own measurement, without sharing the measurement.

The text holds only how far off the prediction was, never a temperature, flow, heat or size. It is not a blind test:
nothing was registered beforehand, and the person who checks it can see both numbers. It is worth having because every
registered test so far was scored by the author."""
from __future__ import annotations

ISSUES = "https://github.com/frederikexd/kinematik/issues/new?template=own_check.yml"


def share_text(what: str, off: str, inside: str, *, notes: tuple = ()) -> str:
    """The lines to copy. what: what was predicted and from what. off: how far off, with its unit (% or °C). inside: whether the
    measurement was in the reported range."""
    from .consistency_check import tool_version
    return "\n".join([f"KinematiK {tool_version()}, checked on our own measurement", f"What: {what}", f"Result: {off}, {inside}",
                      *(f"Note: {n}" for n in notes), "Not a registered blind test. No temperatures, currents, flows or sizes in this text.",
                      "Checked by (name, or leave out): "])


def signed(value: float, unit: str) -> str:
    """The prediction's error in words, such as '1.5 °C too high'. value and unit: the same unit, % or °C."""
    if abs(value) < 0.05:
        return f"within 0.1 {unit}"
    return f"{abs(value):.1f} {unit} too {'high' if value > 0 else 'low'}"
