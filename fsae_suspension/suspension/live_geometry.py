"""The suspension geometry the session is working on, read in one place (coordinates in mm).

Seven screens each had their own copy of this, and six of them looked only under `hardpoints`, which InverseGenesis
fills. The Kinematics tab keeps its points under `hp`, so those six ran on the default corner whatever the user drew.
"""
from __future__ import annotations

from .kinematics import Hardpoints
from ._num import vec as _vec

DEFAULT_NOTE = "default FSAE front corner (no live hardpoints set)"
_SOURCES = (("hardpoints", "applied InverseGenesis geometry"),
            ("hp", "live hardpoints from the Kinematics tab"))


def hardpoints_from_session(ss) -> tuple[Hardpoints, str]:
    """(front hardpoints in mm, one line saying where they came from), from a session-state mapping.

    A set applied from InverseGenesis wins, then the Kinematics tab, then the default corner. Geometry that is there
    but cannot be read is skipped, and the line says so.
    """
    unreadable = ""
    for key, note in _SOURCES:
        raw = ss.get(key)
        if isinstance(raw, Hardpoints):
            return raw, note + unreadable
        if not isinstance(raw, dict) or not raw:
            continue
        try:
            kw = {k: (_vec(v) if isinstance(v, (list, tuple)) else v)
                  for k, v in raw.items() if k in Hardpoints.__dataclass_fields__}
            return Hardpoints(**kw), note + unreadable
        except (TypeError, ValueError) as exc:
            unreadable += f" (⚠️ the {note} could not be read: {exc})"
    return Hardpoints.default(), DEFAULT_NOTE + unreadable
