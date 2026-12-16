"""Same problem, confirmed: the scope a blind registration must state, and the team must confirm, before it is locked.

A blind comparison only means something if both sides solved the same problem. A link-load registration once locked
the front-right corner while the team's calculator solved the front-left; both sets of forces balanced their own
wheel's loads exactly, and the comparison missed on every link for a reason no model could fix. The team's files
had not said which corner, and nobody asked.

So every new registration carries a ``scope`` block: what is predicted, where on the car, in which convention, at
which condition, and the team's own words confirming those four lines match what they will compare. ``check_scope``
refuses a registration without it. The message to send the team is in docs/registration-checklist.md.

    python -m suspension.registration_scope registration.json
"""
from __future__ import annotations

import argparse
import datetime as _dt
import json
import sys

#: The four lines both sides must agree on, and what each one must say.
REQUIRED_SCOPE = {
    "what": "the quantity predicted, as the team will log or compute it (e.g. axial force in each link; the IR "
            "sensor's reading)",
    "where": "which corner, side and part (e.g. front-left, the inside wheel in this turn; the front rotor the "
             "working sensor faces)",
    "convention": "axes, sign and units (e.g. car axes, + tension, N; °C as the sensor reports it)",
    "condition": "the state it is predicted at (e.g. shock length and steer angle; the load case; the session)",
}


def check_scope(registration: dict) -> None:
    """Raise ValueError naming every scope line that is missing or empty, and a missing or undated team
    confirmation. Returns None when the registration states its scope and the team has confirmed it."""
    problems = []
    scope = registration.get("scope") if isinstance(registration, dict) else None
    if not isinstance(scope, dict):
        raise ValueError("no scope block: state what, where, convention and condition, and record the team's "
                         "confirmation, before locking")
    for key, meaning in REQUIRED_SCOPE.items():
        value = scope.get(key)
        if not isinstance(value, str) or not value.strip():
            problems.append(f"scope.{key} is missing: {meaning}")
    confirmed = scope.get("team_confirmed")
    if not isinstance(confirmed, dict):
        problems.append("scope.team_confirmed is missing: the date and the team's own words confirming the "
                        "lines above")
    else:
        quote = confirmed.get("quote")
        if not isinstance(quote, str) or not quote.strip():
            problems.append("scope.team_confirmed.quote is missing: the team's own words")
        try:
            _dt.date.fromisoformat(str(confirmed.get("date")))
        except ValueError:
            problems.append("scope.team_confirmed.date must be a date such as 2026-12-18")
    if problems:
        raise ValueError("; ".join(problems))


def main(argv=None) -> bool:
    """Command line: check a registration.json file's scope and print what is missing. True when ready to lock."""
    ap = argparse.ArgumentParser(description="Check a blind registration states and confirms its scope.")
    ap.add_argument("registration", help="path to registration.json")
    args = ap.parse_args(argv)
    with open(args.registration, encoding="utf-8") as fh:
        data = json.load(fh)
    try:
        check_scope(data)
    except ValueError as e:
        print(f"Not ready to lock: {e}")
        return False
    print("Scope stated and confirmed by the team: ready to lock.")
    return True


if __name__ == "__main__":  # pragma: no cover
    sys.exit(0 if main() else 1)
