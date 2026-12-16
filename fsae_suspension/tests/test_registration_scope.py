"""A new blind registration states what, where, convention and condition, and records the team's confirmation."""
import json
import pathlib
import re

import pytest

from suspension import registration_scope as rs

GOOD = {"scope": {
    "what": "axial force in each of the six front links",
    "where": "front-left, the inside wheel in this turn",
    "convention": "car axes, + tension, N",
    "condition": "shock 7.779 in, steer 5.744 deg, combined braking and cornering at 35 mph",
    "team_confirmed": {"date": "2026-12-18", "quote": "Yes, front-left, that's what our calculator solves."},
}}


def _with(**changes):
    reg = json.loads(json.dumps(GOOD))
    for k, v in changes.items():
        if v is None:
            reg["scope"].pop(k, None)
        else:
            reg["scope"][k] = v
    return reg


def test_a_stated_and_confirmed_scope_passes():
    assert rs.check_scope(GOOD) is None


@pytest.mark.parametrize("reg", [{}, {"scope": "front-left"}, "not a dict"])
def test_no_scope_block_is_refused(reg):
    with pytest.raises(ValueError, match="no scope block"):
        rs.check_scope(reg)


@pytest.mark.parametrize("key", list(rs.REQUIRED_SCOPE))
@pytest.mark.parametrize("bad", [None, "", "   ", 3])
def test_each_line_must_be_stated(key, bad):
    with pytest.raises(ValueError, match=f"scope.{key} is missing"):
        rs.check_scope(_with(**{key: bad}))


def test_every_missing_line_is_named_at_once():
    with pytest.raises(ValueError) as e:
        rs.check_scope(_with(where=None, condition=""))
    assert "scope.where" in str(e.value) and "scope.condition" in str(e.value)
    assert "scope.what" not in str(e.value)


def test_the_team_must_confirm_in_its_own_words_on_a_date():
    with pytest.raises(ValueError, match="team_confirmed is missing"):
        rs.check_scope(_with(team_confirmed=None))
    with pytest.raises(ValueError, match="team_confirmed is missing"):
        rs.check_scope(_with(team_confirmed="yes"))
    with pytest.raises(ValueError, match="quote is missing"):
        rs.check_scope(_with(team_confirmed={"date": "2026-12-18", "quote": " "}))
    with pytest.raises(ValueError, match="quote is missing"):
        rs.check_scope(_with(team_confirmed={"date": "2026-12-18"}))
    for date in (None, "", "18/12/2026", "soon"):
        with pytest.raises(ValueError, match="must be a date"):
            rs.check_scope(_with(team_confirmed={"date": date, "quote": "Yes."}))


def test_command_line(tmp_path, capsys):
    ok = tmp_path / "ok.json"
    ok.write_text(json.dumps(GOOD))
    assert rs.main([str(ok)]) is True
    assert "ready to lock" in capsys.readouterr().out
    bad = tmp_path / "bad.json"
    bad.write_text(json.dumps(_with(where=None)))
    assert rs.main([str(bad)]) is False
    out = capsys.readouterr().out
    assert out.startswith("Not ready to lock:") and "scope.where" in out


def test_the_checklist_names_the_same_four_lines():
    doc = (pathlib.Path(__file__).resolve().parents[2] / "docs" / "registration-checklist.md").read_text(
        encoding="utf-8")
    rows = re.findall(r"^\| `(\w+)` \|", doc, flags=re.M)
    assert rows == list(rs.REQUIRED_SCOPE)
    assert "team_confirmed" in doc and "python -m suspension.registration_scope" in doc
