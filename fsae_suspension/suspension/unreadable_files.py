"""Keep a copy of a data file that cannot be read, before anything writes over it (whole files, sizes in bytes)."""
from __future__ import annotations

import logging
import os
import shutil

_log = logging.getLogger(__name__)


def keep_copy(path: str) -> str | None:
    """Copy `path` to `<path>.unreadable` (then .unreadable2, 3 ...) and return the copy's path; the same bytes are
    kept only once. None when the copy could not be made: then the caller must not write over the original."""
    try:
        with open(path, "rb") as f:
            data = f.read()
        n = 1
        while True:
            copy = f"{path}.unreadable{'' if n == 1 else n}"
            if not os.path.exists(copy):
                shutil.copyfile(path, copy)
                _log.warning("%s could not be read; its contents are kept in %s", path, copy)
                return copy
            with open(copy, "rb") as f:
                if f.read() == data:
                    return copy
            n += 1
    except OSError as exc:
        _log.warning("%s could not be read or copied: %s", path, exc)
        return None
