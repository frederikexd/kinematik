# ============================================================================
#  KinematiK — streamlit_app.py may only get smaller
# ============================================================================
"""ui/__init__.py says the app file is frozen for additions. Nothing checked it, and between October and December 2026 the
file still grew by about 1,800 lines. This is the check. New screens go in ui/, calculations and text in suspension/."""
import ast
from pathlib import Path

_ROOT = Path(__file__).resolve().parents[1]

#: Most lines streamlit_app.py may have. Lower it after moving something out. Never raise it.
LIMIT = 11_863
#: Lines it may stay under the limit before the limit has to come down too.
SLACK = 400


#: Screens and calculations with a function longer than this many lines, and how many of those there may be. Lower the second
#: number after splitting one. Never raise it.
LONG, LONG_LIMIT = 200, 36


def _lines() -> int:
    return len((_ROOT / "streamlit_app.py").read_text(encoding="utf-8").splitlines())


def test_the_app_file_does_not_grow():
    n = _lines()
    assert n <= LIMIT, (
        f"streamlit_app.py has {n:,} lines and the limit is {LIMIT:,}. Put the new screen in ui/ (one module with a "
        "render()) and calculations or text in suspension/, and keep only the call here. Please don't raise the limit.")


def test_the_limit_follows_the_file_down():
    n = _lines()
    assert LIMIT - n <= SLACK, (
        f"Nice, streamlit_app.py is down to {n:,} lines. Lower LIMIT in this file to {n + 50:,} so it stays that way.")


def test_no_new_very_long_functions():
    files = [_ROOT / "streamlit_app.py", *(_ROOT / "ui").rglob("*.py"), *(_ROOT / "suspension").rglob("*.py")]
    found = [f"{f.name}: {n.name} ({n.end_lineno - n.lineno + 1} lines)" for f in files
             for n in ast.walk(ast.parse(f.read_text(encoding="utf-8")))
             if isinstance(n, ast.FunctionDef) and n.end_lineno - n.lineno + 1 > LONG]
    assert len(found) <= LONG_LIMIT, (f"{len(found)} functions are longer than {LONG} lines, the limit is {LONG_LIMIT}. Split "
                                      "the new one into named steps: " + "; ".join(sorted(found)))
    assert len(found) == LONG_LIMIT, f"Nice, down to {len(found)} functions over {LONG} lines. Lower LONG_LIMIT to that."
