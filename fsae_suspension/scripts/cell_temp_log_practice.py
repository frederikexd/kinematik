"""Open practice for suspension.cell_temp_log on lab drives of one cell (benchmarks/cell_temp_log/README.md).

Data: Kollmeyer, Panasonic 18650PF Li-ion Battery Data, Mendeley Data, doi 10.17632/wykht8y7tg.1, CC BY 4.0. In every drive,
20 minutes are fitted and the next 20 predicted, starting every 10 minutes. The last 15 % of each drive, a nearly empty cell,
is left out. The air is the chamber's set temperature from the file name, because many files have no measured one.

    python scripts/cell_temp_log_practice.py FOLDER_WITH_THE_MAT_FILES
"""
from __future__ import annotations

import re
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from suspension import cell_temp_log as ctl  # noqa: E402

PART_S, STEP_S, USED = 1200, 600, 0.85         # s fitted and s predicted, s between starts, share of the drive used
DRIVES = ("US06", "HWFT", "UDDS", "LA92", "NN", "Cycle")
SKIP = ("Trise", "EIS", "Pause", "Charge")


def load(path) -> tuple[np.ndarray, np.ndarray, np.ndarray, float]:
    """(s, RMS current in A over each second, cell temperature in °C, chamber's set temperature in °C) of one drive."""
    from scipy.io import loadmat
    m = loadmat(path, squeeze_me=True, struct_as_record=False)["meas"]
    t, i, c = (np.asarray(getattr(m, k), float) for k in ("Time", "Current", "Battery_Temp_degC"))
    ok = np.isfinite(t) & np.isfinite(i) & np.isfinite(c)
    t, i, c = t[ok], i[ok], c[ok]
    k = np.r_[True, np.diff(t) > 0]
    t, i, c = t[k] - t[0], i[k], c[k]
    g = np.arange(0.0, t[-1], 1.0)
    total = np.r_[0.0, np.cumsum(0.5 * (i[1:] ** 2 + i[:-1] ** 2) * np.diff(t))]
    minus, degrees = re.search(r"(n?)(\d+)degC", Path(path).name).groups()
    air = float(degrees) * (-1.0 if minus else 1.0)
    return g, np.sqrt(np.maximum(np.diff(np.interp(np.r_[g, g[-1] + 1.0], t, total)), 0.0)), np.interp(g, t, c), air


def windows(path, whole_degrees: bool):
    """Each 20 + 20 minute case of a drive: air (°C), load ratio, error of the highest temperature (°C), worst error (°C), share
    of the time inside the range, the further rise above the air (°C)."""
    g, i, c, air = load(path)
    for s in range(0, int(g.size * USED) - 2 * PART_S, STEP_S):
        w = slice(s, s + 2 * PART_S)
        t, cur, temp = g[w] - g[s], i[w], np.round(c[w]) if whole_degrees else c[w]
        try:
            f = ctl.fit(t[:PART_S], cur[:PART_S], t[:PART_S], temp[:PART_S], air)
        except ValueError:                      # warmed up less than the tool asks for
            continue
        p = ctl.predict(f, t, cur)
        k = slice(PART_S, p["temp_c"].size)
        y, e, r = temp[k], p["temp_c"][k] - temp[k], 0.5 * whole_degrees
        yield (f.air_c, float(np.mean(cur[PART_S:] ** 2) / np.mean(cur[:PART_S] ** 2)), float(p["temp_c"][k].max() - y.max()),
               float(np.abs(e).max()), float(np.mean((y >= p["low_c"][k] - r) & (y <= p["high_c"][k] + r))), float(y.max() - f.air_c))


def main(folder: str) -> None:
    files = [f for f in sorted(Path(folder).rglob("*.mat"))
             if any(k in f.name for k in DRIVES) and not any(k in str(f) for k in SKIP)]
    for whole in (False, True):
        w = np.array([x for f in files for x in windows(f, whole)])
        warm, load_ok = w[:, 0] >= ctl.COLDEST_AIR_C, (w[:, 1] >= ctl.LOAD_RATIO[0]) & (w[:, 1] <= ctl.LOAD_RATIO[1])
        print(f"{'whole degrees' if whole else 'as measured'}: {len(files)} drives")
        for name, k in (("air at 10 °C or warmer, load 0.5 to 2", warm & load_ok), ("same air, any other load", warm & ~load_ok),
                        ("colder air", ~warm)):
            v = w[k]
            if len(v):
                print(f"  {name}: {len(v)} cases | highest temperature: median {np.median(np.abs(v[:, 2])):.1f}, worst "
                      f"{np.abs(v[:, 2]).max():.1f} °C off | always inside the range: {int(np.sum(v[:, 4] == 1))} of {len(v)} | "
                      f"warmed up {np.median(v[:, 5]):.1f} °C (median)")


if __name__ == "__main__":
    main(sys.argv[1])
