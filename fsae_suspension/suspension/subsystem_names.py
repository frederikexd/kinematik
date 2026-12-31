"""The names and emoji of the eight subsystems, so the verdicts, the document templates and the CAD export all say the same (text, no units)."""
from __future__ import annotations

_VC_SUBSYS = [
    ("suspension",       "🩷", "Suspension / Dynamics"),
    ("aerodynamics",     "💛", "Aerodynamics"),
    ("powertrain",       "❤️", "Powertrain"),
    ("electrics",        "💙", "Electrics"),
    ("brakes",           "🧡", "Brakes"),
    ("cooling",          "🩵", "Cooling"),
    ("chassis",          "💜", "Chassis / Frame"),
    ("data-acquisition", "💚", "Data Acquisition"),
]
_VC_LABEL = {k: lab for k, _e, lab in _VC_SUBSYS}
_VC_EMOJI = {k: e for k, e, _lab in _VC_SUBSYS}
