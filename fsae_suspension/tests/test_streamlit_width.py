# ============================================================================
#  KinematiK — no Streamlit argument that is about to disappear
# ============================================================================
"""Streamlit replaced ``use_container_width=True`` with ``width='stretch'`` and says the old form will be removed.
requirements.txt takes the newest Streamlit 1.x, so a restart of the app could bring that version in and break every
button and table that still uses it."""
import subprocess
import sys
from pathlib import Path

import pytest

_ROOT = Path(__file__).resolve().parents[1]
_FILES = [_ROOT / "streamlit_app.py", *sorted((_ROOT / "ui").rglob("*.py")), *sorted((_ROOT / "suspension").rglob("*.py"))]


def test_no_old_width_argument():
    old = [str(p.relative_to(_ROOT)) for p in _FILES if "use_container_width" in p.read_text(encoding="utf-8")]
    assert not old, f"use width='stretch' instead of use_container_width=True in: {old}"


def test_streamlit_knows_the_new_form():
    """In a fresh interpreter, because a test that ran the app leaves its wrapped buttons behind."""
    pytest.importorskip("streamlit")
    names = ("button", "download_button", "form_submit_button", "dataframe", "data_editor", "plotly_chart", "pyplot")
    code = ("import inspect, streamlit as st\n"
            f"print([n for n in {names!r} if 'width' not in inspect.signature(getattr(st, n)).parameters])")
    out = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, check=True, cwd=_ROOT).stdout
    assert out.strip().splitlines()[-1] == "[]", f"this Streamlit has no width argument for {out}"
