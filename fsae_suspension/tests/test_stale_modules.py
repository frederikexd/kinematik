# ============================================================================
#  KinematiK — after an update, the running app must not mix old and new files
# ============================================================================
"""The server can keep imported files in memory when the app is updated. The app drops them when a file changed. This
covers ui/ as well as suspension/: a tab gets its helpers from ui/shell.py, and an old copy of that file next to a new app
file would break the tab."""
import ast
import os
import sys
import types
from pathlib import Path

import pytest

APP = Path(__file__).resolve().parents[1] / "streamlit_app.py"


@pytest.fixture
def drop(monkeypatch, tmp_path):
    """The app's own function, with one loaded ui file and one loaded suspension file whose age can be changed."""
    src = APP.read_text(encoding="utf-8")
    node = next(n for n in ast.parse(src).body
                if isinstance(n, ast.FunctionDef) and n.name == "_drop_stale_suspension_modules")
    cache = types.SimpleNamespace(clear=lambda: None)
    ns = {"os": os, "st": types.SimpleNamespace(cache_data=cache, cache_resource=cache)}
    exec(compile(ast.Module([node], []), str(APP), "exec"), ns)  # noqa: S102 — trusted repo source
    mods = {k: v for k, v in sys.modules.items() if k.split(".")[0] not in ("suspension", "ui")}
    files = {}
    for name in ("ui.shell", "suspension.units"):
        files[name] = tmp_path / f"{name}.py"
        files[name].write_text("x = 1\n")
        mods[name] = types.SimpleNamespace(__file__=str(files[name]))
    monkeypatch.setattr(sys, "modules", mods)
    monkeypatch.setattr(sys, "_kinematik_module_stamps", None, raising=False)
    return ns["_drop_stale_suspension_modules"], mods, files


@pytest.mark.parametrize("name", ["ui.shell", "suspension.units"])
def test_a_changed_file_drops_both_packages(drop, name):
    fn, mods, files = drop
    assert fn() is False and fn() is False      # first run, then nothing changed
    os.utime(files[name], (1, 1))
    assert fn() is True
    assert "ui.shell" not in mods and "suspension.units" not in mods


def test_a_file_opened_later_is_not_a_change(drop, tmp_path):
    fn, mods, _files = drop
    fn()
    late = tmp_path / "late.py"
    late.write_text("x = 1\n")
    mods["ui.brakes"] = types.SimpleNamespace(__file__=str(late))
    assert fn() is False and fn() is False


def test_the_update_from_a_version_that_ignored_ui(drop):
    fn, mods, files = drop
    sys._kinematik_module_stamps = {"suspension.units": os.path.getmtime(files["suspension.units"])}
    assert fn() is True and "ui.shell" not in mods
