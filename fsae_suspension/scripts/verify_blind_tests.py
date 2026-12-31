"""Check every registered blind test against the git history, and write the scoreboard (BLIND_TESTS.md).

    python scripts/verify_blind_tests.py            # check, print, exit 1 on any unexpected flag
    python scripts/verify_blind_tests.py --write    # also rewrite BLIND_TESTS.md at the repository root
    python scripts/verify_blind_tests.py --github   # also ask GitHub when each commit was first pushed

The tests are listed in benchmarks/blind_tests.json. For each one it checks, from git alone:
  1. ORDER: the commit that first added the registration is a strict ancestor of the commit that first added the
     results. Ancestry is fixed by the hashes, so it cannot be faked without rewriting every later commit.
  2. CHECKSUMS: every sha256 the registration claims (markdown tables and JSON model_files entries) matches the file
     as it stood in the registration commit.
  3. FROZEN: every file the registration commit put in the test folder is unchanged since, apart from commits listed
     under 'amendments' with a reason.
Commit dates are printed but prove little: an author sets them. --github adds GitHub's own record of when each commit
was first pushed (its public events log, which keeps about 90 days), an independent clock. Needs a full clone
(not shallow) and, for --github, network access.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import re
import subprocess
import sys
import urllib.request
from pathlib import Path

HERE = Path(__file__).resolve().parent
REGISTRY = HERE.parent / "benchmarks" / "blind_tests.json"
HEX64 = re.compile(r"^[0-9a-f]{64}$")
MD_ROW = re.compile(r"^\|\s*([^|`]+?)\s*\|\s*`([0-9a-f]{64})`\s*\|", re.M)
MD_INLINE = re.compile(r"sha256 of `([^`]+)`:\s*`([0-9a-f]{64})`")
OWNER_REPO = "frederikexd/kinematik"


def git(root, *args, check=True):
    r = subprocess.run(["git", "-C", str(root), *args], capture_output=True)
    if check and r.returncode != 0:
        raise RuntimeError(f"git {' '.join(args)}: {r.stderr.decode().strip()}")
    return r


def repo_path(folder: str, name: str) -> list[str]:
    """Candidate repository paths for a name given relative to the test folder, the repository or the package."""
    if name.startswith(("fsae_suspension/", "docs/")):
        return [name]
    parts = []
    for p in (folder + "/" + name).split("/"):
        if p == "..":
            parts.pop()
        elif p not in ("", "."):
            parts.append(p)
    return ["/".join(parts), name, "fsae_suspension/" + name]


def exists_at(root, commit, path) -> bool:
    return git(root, "cat-file", "-e", f"{commit}:{path}", check=False).returncode == 0


def first_commit(root, paths: list[str]) -> str | None:
    """The oldest commit (by ancestry) that added any of these paths."""
    found = []
    for p in paths:
        out = git(root, "log", "--diff-filter=A", "--format=%H", "--", p).stdout.decode().split()
        if out:
            found.append(out[-1])
    if not found:
        return None
    oldest = found[0]
    for c in found[1:]:
        if c != oldest and git(root, "merge-base", "--is-ancestor", c, oldest, check=False).returncode == 0:
            oldest = c
    return oldest


def claimed_checksums(text: str, is_json: bool) -> list[tuple[str, str]]:
    if not is_json:
        return MD_ROW.findall(text) + MD_INLINE.findall(text)
    out = []

    def walk(x, key=""):
        if isinstance(x, dict):
            for k, v in x.items():
                walk(v, k)
        elif isinstance(x, list):
            for v in x:
                walk(v, key)
        elif isinstance(x, str) and HEX64.match(x) and ("/" in key or "." in key):
            out.append((key, x))
    walk(json.loads(text))
    return out


def check_test(root, t: dict) -> dict:
    folder = t["folder"]
    reg_paths = [repo_path(folder, n)[0] for n in t["registration"]]
    res_paths = [repo_path(folder, n)[0] for n in t.get("results", [])]
    flags, notes = [], []
    reg = first_commit(root, reg_paths)
    if reg is None:
        return {"id": t["id"], "flags": ["registration not found in history"], "notes": [], "reg": None, "res": None}
    res = first_commit(root, res_paths) if res_paths else None
    if t.get("results_commit"):
        res = git(root, "rev-parse", t["results_commit"]).stdout.decode().strip()
    if t.get("results") and res is None:
        flags.append("results listed but not found in history")
    if res is not None:
        if res == reg:
            flags.append("registration and results first appear in the same commit")
        elif git(root, "merge-base", "--is-ancestor", reg, res, check=False).returncode != 0:
            flags.append("registration commit is not an ancestor of the results commit")
    # checksums claimed by the registration, against the files as registered
    n_ok, n_private = 0, 0
    for p in reg_paths:
        if not exists_at(root, reg, p):
            continue
        text = git(root, "show", f"{reg}:{p}").stdout.decode("utf-8", "replace")
        for name, digest in claimed_checksums(text, p.endswith(".json")):
            cands = [c for c in repo_path(folder, name) if exists_at(root, reg, c)]
            if not cands:
                if t.get("private_files"):
                    n_private += 1
                else:
                    flags.append(f"checksum claimed for {name}, which is not in the registration commit")
                continue
            got = hashlib.sha256(git(root, "show", f"{reg}:{cands[0]}").stdout).hexdigest()
            if got != digest:
                flags.append(f"checksum of {name} at registration does not match the claim")
            else:
                n_ok += 1
    notes.append(f"{n_ok} checksum{'s' if n_ok != 1 else ''} verified")
    if n_private:
        notes.append(f"{n_private} for files held privately ({t['private_files']}), verifiable only with those files")
    # files the registration put in the folder must not change afterwards
    amend = t.get("amendments", {})
    frozen = git(root, "ls-tree", "-r", "--name-only", reg, "--", folder).stdout.decode().split()
    frozen = [f for f in frozen if f not in res_paths and "__pycache__" not in f]
    for f in frozen:
        later = git(root, "log", "--format=%H", f"{reg}..HEAD", "--", f).stdout.decode().split()
        for c in later:
            ok = [k for k in amend if c.startswith(k)]
            if ok:
                notes.append(f"{f.split('/')[-1]} amended in {c[:7]}: {amend[ok[0]]}")
            else:
                flags.append(f"{f.split('/')[-1]} changed after registration, in {c[:7]}")
    if res is not None:
        edits = set()
        for p in res_paths:
            edits |= set(git(root, "log", "--format=%H", f"{res}..HEAD", "--", p).stdout.decode().split())
        if edits:
            notes.append(f"results edited in {len(edits)} later commit{'s' if len(edits) != 1 else ''}: "
                         + ", ".join(sorted(c[:7] for c in edits)))
    return {"id": t["id"], "flags": flags, "notes": notes, "reg": reg, "res": res}


def commit_date(root, c):
    return git(root, "show", "-s", "--format=%ci", c).stdout.decode().strip() if c else ""


def github_pushes(owner_repo=OWNER_REPO, pages=3):
    """(created_at, head sha) of each push to main from GitHub's public events log, oldest first."""
    out = []
    for page in range(1, pages + 1):
        url = f"https://api.github.com/repos/{owner_repo}/events?per_page=100&page={page}"
        if not url.startswith("https://api.github.com/"):
            raise ValueError(f"refusing to fetch {url}")
        req = urllib.request.Request(url, headers={"Accept": "application/vnd.github+json"})
        with urllib.request.urlopen(req, timeout=30) as r:  # nosec B310 (fixed https://api.github.com URL, checked above)
            events = json.loads(r.read().decode())
        if not events:
            break
        for e in events:
            pl = e.get("payload") or {}
            if e.get("type") == "PushEvent" and pl.get("ref") == "refs/heads/main" and pl.get("head"):
                out.append((e["created_at"], pl["head"]))
    return sorted(out)


_REACH: dict = {}


def _reachable(root, head):
    """Every commit a pushed head contains (empty if this clone lacks it), one git call per head, cached."""
    key = (str(root), head)
    if key not in _REACH:
        r = git(root, "rev-list", f"{head}^{{commit}}", check=False)
        _REACH[key] = frozenset(r.stdout.decode().split()) if r.returncode == 0 else frozenset()
    return _REACH[key]


def _full_sha(root, commit):
    key = (str(root), "sha", commit)
    if key not in _REACH:
        r = git(root, "rev-parse", "--verify", "-q", f"{commit}^{{commit}}", check=False)
        _REACH[key] = r.stdout.decode().strip() if r.returncode == 0 else None
    return _REACH[key]


def first_push(root, commit, pushes):
    sha = _full_sha(root, commit)
    if sha is None:
        return None
    for when, head in pushes:
        if sha in _reachable(root, head):
            return when
    return None


def same_push(root, r, pushes):
    """The push time, if GitHub's log shows the registration and the results arriving in one push."""
    if not (r["reg"] and r["res"]):
        return None
    rp, sp = first_push(root, r["reg"], pushes), first_push(root, r["res"], pushes)
    return rp if rp and rp == sp else None


EXPECTED = {"listed_apart"}
STATUS = {"scored": "scored", "not_scored": "not scored", "waiting": "waiting for data", "withheld": "withheld",
          "listed_apart": "listed apart"}


def scoreboard(root, tests, results, pushes=None) -> str:
    by_id = {r["id"]: r for r in results}
    lines = [
        "# Blind tests: the full record",
        "",
        "Every blind test registered in its own folder, scored or not, misses included. Older tests whose limits were",
        "set before the run (measured radiators, a diffuser body, a wing in ground effect, an air-cooled pack and others)",
        "are recorded in BENCHMARK.md and not yet in this list. Generated by",
        "`fsae_suspension/scripts/verify_blind_tests.py` from `fsae_suspension/benchmarks/blind_tests.json`; rerun it on",
        "a full clone to check every line below against the git history.",
        "",
        "**What is checked.** *Order*: the registration commit is an ancestor of the results commit, which the hashes",
        "fix. *Checksums*: every sha256 the registration claims matches the file as registered. *Frozen*: nothing the",
        "registration committed has changed since, except listed amendments. Commit dates are shown but are set by the",
        "author; GitHub's own push times, where shown, are an independent clock. 'Scored by' says who scored each test:",
        "so far the author, every time. For one of them the team made the comparison itself.",
        "",
        "| Test | Domain | Status | Verdict | Registered | Results | Check | Scored by |",
        "|---|---|---|---|---|---|---|---|",
    ]
    for t in tests:
        r = by_id[t["id"]]
        check = "ok" if not r["flags"] else ("as described" if t["status"] in EXPECTED else "FLAG")
        reg = f"`{r['reg'][:7]}` {commit_date(root, r['reg'])[:16]}" if r["reg"] else ""
        res = f"`{r['res'][:7]}` {commit_date(root, r['res'])[:16]}" if r["res"] else ""
        if pushes is not None:
            rp = first_push(root, r["reg"], pushes) if r["reg"] else None
            sp = first_push(root, r["res"], pushes) if r["res"] else None
            reg += f" (pushed {rp})" if rp else ""
            res += f" (pushed {sp})" if sp else ""
        link = f"[{t['title']}]({t['folder']})"
        lines.append(f"| {link} | {t['domain']} | {STATUS[t['status']]} | {t['verdict']} | {reg} | {res} | {check} "
                     f"| {t.get('scored_by', 'author')} |")
    lines += ["", "## Notes and flags", ""]
    for t in tests:
        r = by_id[t["id"]]
        items = [f"flag: {f}" for f in r["flags"]] + r["notes"]
        if t.get("listed_apart"):
            items.insert(0, "listed apart: " + t["listed_apart"])
        lines.append(f"- **{t['title']}** ({t['source']}): " + "; ".join(items) + ".")
    return "\n".join(lines) + "\n"


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--write", action="store_true")
    ap.add_argument("--github", action="store_true")
    ap.add_argument("--registry", default=str(REGISTRY))
    a = ap.parse_args(argv)
    root = Path(git(HERE, "rev-parse", "--show-toplevel").stdout.decode().strip())
    if git(root, "rev-parse", "--is-shallow-repository").stdout.decode().strip() == "true":
        print("shallow clone: run `git fetch --unshallow` first", file=sys.stderr)
        return 2
    tests = json.loads(Path(a.registry).read_text())["tests"]
    results = [check_test(root, t) for t in tests]
    pushes = github_pushes() if a.github else None
    if pushes is not None:
        matched = sum(bool(r["reg"] and first_push(root, r["reg"], pushes)) for r in results)
        print(f"GitHub: {len(pushes)} pushes to main in its events log; {matched} registrations matched to a push")
        for r in results:
            same = same_push(root, r, pushes)
            if same:
                r["flags"].append(f"registration and results first reached GitHub in the same push, {same}")
    bad = 0
    for t, r in zip(tests, results):
        expected = t["status"] in EXPECTED
        mark = "ok  " if not r["flags"] else ("note" if expected else "FLAG")
        bad += bool(r["flags"]) and not expected
        print(f"{mark} {t['id']}: " + "; ".join(r["flags"] + r["notes"]))
    if a.write:
        (root / "BLIND_TESTS.md").write_text(scoreboard(root, tests, results, pushes))
    outside = sum(1 for t in tests if t.get("scored_by", "author").split(";")[0] != "author")
    print(f"{len(tests)} tests, {bad} unexpected flag{'s' if bad != 1 else ''}, {outside} scored by an outside scorer")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
