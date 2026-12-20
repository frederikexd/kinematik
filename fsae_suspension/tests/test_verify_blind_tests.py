"""scripts/verify_blind_tests.py: the order, checksum and frozen-file checks, on throwaway git repositories."""
import hashlib
import importlib.util
import subprocess
from pathlib import Path

import pytest

_spec = importlib.util.spec_from_file_location(
    "verify_blind_tests", Path(__file__).resolve().parents[1] / "scripts" / "verify_blind_tests.py")
vbt = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(vbt)

F = "fsae_suspension/benchmarks/t1"


def _git(root, *a):
    subprocess.run(["git", "-C", str(root), *a], check=True, capture_output=True)


def _commit(root, files: dict, msg="c"):
    for name, text in files.items():
        p = root / name
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(text)
    _git(root, "add", "-A")
    _git(root, "-c", "user.name=t", "-c", "user.email=t@t", "commit", "-q", "-m", msg)
    return subprocess.run(["git", "-C", str(root), "rev-parse", "HEAD"], capture_output=True).stdout.decode().strip()


def _reg(pred: str, claim: str | None = None, extra: str = ""):
    digest = claim or hashlib.sha256(pred.encode()).hexdigest()
    return {f"{F}/predictions.json": pred,
            f"{F}/REGISTRATION.md": f"| File | sha256 |\n|---|---|\n| predictions.json | `{digest}` |\n{extra}"}


@pytest.fixture
def repo(tmp_path):
    _git(tmp_path, "init", "-q")
    _commit(tmp_path, {"README.md": "x"})
    return tmp_path


def _test(**kw):
    t = {"id": "t1", "folder": F, "registration": ["REGISTRATION.md"], "results": ["RESULTS.md"], "status": "scored"}
    t.update(kw)
    return t


def test_a_clean_registration_then_results(repo):
    reg = _commit(repo, _reg('{"a": 1}'))
    res = _commit(repo, {f"{F}/RESULTS.md": "hit"})
    r = vbt.check_test(repo, _test())
    assert (r["flags"], r["reg"], r["res"]) == ([], reg, res)
    assert r["notes"] == ["1 checksum verified"]


def test_results_in_the_same_commit_are_flagged(repo):
    files = _reg('{"a": 1}')
    files[f"{F}/RESULTS.md"] = "hit"
    _commit(repo, files)
    assert vbt.check_test(repo, _test())["flags"] == ["registration and results first appear in the same commit"]


def test_a_wrong_checksum_and_a_missing_file_are_flagged(repo):
    _commit(repo, _reg('{"a": 1}', claim="0" * 64, extra="| other.json | `" + "1" * 64 + "` |\n"))
    r = vbt.check_test(repo, _test(results=[]))
    assert r["flags"] == ["checksum of predictions.json at registration does not match the claim",
                          "checksum claimed for other.json, which is not in the registration commit"]
    r = vbt.check_test(repo, _test(results=[], private_files="team data"))
    assert r["flags"] == ["checksum of predictions.json at registration does not match the claim"]
    assert r["notes"] == ["0 checksums verified", "1 for files held privately (team data), verifiable only with those files"]


def test_a_changed_prediction_is_flagged_unless_listed_as_an_amendment(repo):
    _commit(repo, _reg('{"a": 1}'))
    c = _commit(repo, {f"{F}/predictions.json": '{"a": 2}'})
    _commit(repo, {f"{F}/RESULTS.md": "hit"})
    _commit(repo, {f"{F}/RESULTS.md": "hit, with a note"})
    r = vbt.check_test(repo, _test())
    assert r["flags"] == [f"predictions.json changed after registration, in {c[:7]}"]
    r = vbt.check_test(repo, _test(amendments={c[:7]: "typo"}))
    assert r["flags"] == []
    assert r["notes"][1] == "predictions.json amended in " + c[:7] + ": typo"
    assert r["notes"][2].startswith("results edited in 1 later commit: ")


def test_inline_and_json_claims_and_relative_paths(repo):
    pred = '{"a": 1}'
    d = hashlib.sha256(pred.encode()).hexdigest()
    model = "print(1)\n"
    m = hashlib.sha256(model.encode()).hexdigest()
    _commit(repo, {f"{F}/predictions.json": pred, "fsae_suspension/suspension/m.py": model,
                   f"{F}/REGISTRATION.md": f"sha256 of `predictions.json`: `{d}`\n",
                   f"{F}/registration.json": '{"model_files_sha256": {"suspension/m.py": "' + m + '"}, "n": "' + "2" * 64 + '"}'})
    r = vbt.check_test(repo, _test(registration=["REGISTRATION.md", "registration.json"], results=[]))
    assert (r["flags"], r["notes"]) == ([], ["2 checksums verified"])
    assert vbt.repo_path(F, "../t2/x.py")[0] == "fsae_suspension/benchmarks/t2/x.py"
    assert vbt.repo_path(F, "docs/a.md") == ["docs/a.md"]


def test_no_registration_and_missing_results(repo):
    assert vbt.check_test(repo, _test())["flags"] == ["registration not found in history"]
    _commit(repo, _reg('{"a": 1}'))
    assert vbt.check_test(repo, _test())["flags"] == ["results listed but not found in history"]


def test_the_scoreboard_marks_flags(repo):
    _commit(repo, _reg('{"a": 1}'))
    _commit(repo, {f"{F}/RESULTS.md": "hit"})
    t = _test(title="Wing", domain="Aero", verdict="1 hit", source="a paper")
    ok = vbt.check_test(repo, t)
    bad = dict(ok, flags=["something"])
    assert "| [Wing](" + F + ") | Aero | scored | 1 hit |" in vbt.scoreboard(repo, [t], [ok])
    assert vbt.scoreboard(repo, [t], [ok]).count("| ok |") == 1
    assert "| ok | author |" in vbt.scoreboard(repo, [t], [ok])
    assert "| ok | a lab |" in vbt.scoreboard(repo, [dict(t, scored_by="a lab")], [ok])
    assert "| FLAG |" in vbt.scoreboard(repo, [t], [bad])
    assert "| as described |" in vbt.scoreboard(repo, [dict(t, status="listed_apart", listed_apart="why")], [bad])


def test_first_push_finds_the_earliest_push_that_contains_a_commit(repo):
    a = _commit(repo, {"a.txt": "1"})
    b = _commit(repo, {"b.txt": "2"})
    pushes = [("2026-01-01T00:00:00Z", "f" * 40), ("2026-01-02T00:00:00Z", a), ("2026-01-03T00:00:00Z", b)]
    assert vbt.first_push(repo, a, pushes) == "2026-01-02T00:00:00Z"
    assert vbt.first_push(repo, b, pushes) == "2026-01-03T00:00:00Z"
    assert vbt.first_push(repo, b, pushes[:2]) is None
    t = _test(title="T", domain="D", verdict="v", source="s", results=[], registration=["a.txt"], folder=".")
    r = dict(id="t1", flags=[], notes=[], reg=a, res=None)
    assert "(pushed 2026-01-02T00:00:00Z)" in vbt.scoreboard(repo, [t], [r], pushes)


def test_same_push_is_found_only_when_both_arrive_together(repo):
    a = _commit(repo, {"a.txt": "1"})
    b = _commit(repo, {"b.txt": "2"})
    r = dict(id="t1", flags=[], notes=[], reg=a, res=b)
    assert vbt.same_push(repo, r, [("2026-01-03T00:00:00Z", b)]) == "2026-01-03T00:00:00Z"
    assert vbt.same_push(repo, r, [("2026-01-02T00:00:00Z", a), ("2026-01-03T00:00:00Z", b)]) is None
    assert vbt.same_push(repo, dict(r, res=None), [("2026-01-03T00:00:00Z", b)]) is None
    assert vbt.same_push(repo, r, []) is None
