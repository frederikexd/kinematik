# ============================================================================
#  KinematiK — streamlit_app.py may only get smaller
# ============================================================================
"""ui/__init__.py says the app file is frozen for additions. Nothing checked it, and between October and December 2026 the
file still grew by about 1,800 lines. This is the check. New screens go in ui/, calculations and text in suspension/."""
from pathlib import Path

_ROOT = Path(__file__).resolve().parents[1]

#: Most lines streamlit_app.py may have. Lower it after moving something out. Never raise it.
LIMIT = 23_850
#: Lines it may stay under the limit before the limit has to come down too.
SLACK = 400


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
