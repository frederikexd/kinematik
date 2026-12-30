# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""The battery airflow report: the layouts someone tried, side by side, as a PDF they can hand to a teammate.

It prints what was entered, what `pack_fan` and `pack_thermal` gave for it, and the maker's own conclusion. It draws no
conclusion itself. `project.render_pdf` turns the Markdown into the PDF."""
from __future__ import annotations

import io
import math
from dataclasses import dataclass

import numpy as np

from . import pack_fan as pf
from .pack_thermal import AirflowParams, PackLayout

CURRENT_RMS_OF_PEAK = math.sqrt(0.41 + 0.8 / math.pi)     # RMS over the peak entered, for 0.4 + max(sin, 0) (unitless)
MORE_RESISTANCE = 1.4                 # the report also shows the hottest cell at this many times the resistance (dimensionless)
CHART = "pack-airflow"
COLOURS = ("#2e9e5b", "#d9822b", "#7a4fbf", "#c0392b", "#1a8fa8", "#8a6d1f")


@dataclass
class PackRun:
    """One layout as entered, and its results. `fan` is without the opening in front of it."""
    name: str
    layout: PackLayout
    fan: pf.PackFan
    air: AirflowParams
    cell_name: str
    r_dc_mohm: float                     # resistance used for the heat, mΩ
    peak_a: float                        # the pack current peak entered, A
    stint_s: float                       # s
    hottest_c: float                     # hottest cell in the stint, °C
    opening_cm2: float = 0.0             # cm², 0 = left out
    bypass: pf.Bypass | None = None
    hottest_more_r_c: float | None = None   # hottest cell with MORE_RESISTANCE times the resistance, °C

    def airflow(self) -> pf.PackAirflow:
        """What the fans move between the cells (cfm), with the opening and the open channels."""
        return pf.pack_airflow(self.layout, self.fan.through_opening(self.opening_cm2), self.air, bypass=self.bypass)

    def average_cell_a(self) -> float:
        """Average (RMS) current of one cell, A."""
        return self.peak_a * CURRENT_RMS_OF_PEAK / max(self.layout.parallel, 1)

    def needed_pa(self, cells_cfm: float) -> tuple[float, float]:
        """(total airflow in cfm, pressure in Pa the fans must give) for `cells_cfm` between the cells."""
        pack = pf.pack_pressure_pa(cells_cfm, self.layout, self.air)
        total = cells_cfm + pf.bypass_cfm(pack, self.layout, self.bypass, self.air)
        return total, pack + pf.opening_pressure_pa(total, self.opening_cm2)


def stint_load(peak_a: float, stint_s: float) -> tuple[np.ndarray, np.ndarray]:
    """(time in s, pack current in A) of the battery cooling panel's load: 8 s pulses from 0.4 to 1.4 times `peak_a`."""
    t = np.arange(0.0, stint_s + 0.25, 0.5)
    return t, 0.4 * peak_a + peak_a * np.clip(np.sin(2 * np.pi * t / 8), 0, 1)


def resistance_note(hottest_c: float) -> str:
    """The panel's line about the cells' resistance, with the hottest cell (°C) at MORE_RESISTANCE times it."""
    return (f"If the cells' resistance is {100 * (MORE_RESISTANCE - 1):.0f} % higher than entered, the hottest cell reaches "
            f"{hottest_c:.0f} °C. Measure the resistance, or use a temperature log of your own pack in the panel below.")


def _m3min(cfm: float) -> str:
    return f"{cfm / pf.CFM_PER['m³/min']:.1f} m³/min"


def _clean(text: str) -> str:
    """Text someone typed, safe inside the report's table cells."""
    return " ".join(str(text).replace("|", "/").split())


def report_markdown(runs: list[PackRun], *, date: str, made_for: str = "", made_by: str = "", conclusion: str = "",
                    assumed: str = "") -> str:
    """The report as Markdown: results of every run (m³/min, cfm, °C), the chart, the inputs, and how it is worked out."""
    who = ". ".join(p for p in (f"For {_clean(made_for)}" if made_for.strip() else "",
                                f"By {_clean(made_by)}" if made_by.strip() else "", date) if p)
    flows = [r.airflow() for r in runs]
    out = ["# How much air reaches the cells", f"{who}. Made with KinematiK (free, open source).", "",
           "A fan's airflow on the datasheet is measured with nothing in front of it. In a battery it pushes against the "
           "cells and the openings, so it moves less. The airflow it does reach is where the fan's pressure equals the "
           "pressure the battery needs.", "", "## Results",
           "| Layout | Air between the cells | Part of the fans' free airflow | Hottest cell |", "|---|---|---|---|"]
    for r, f in zip(runs, flows, strict=True):
        free = float(r.fan.curve()[0][-1])
        out.append(f"| {_clean(r.name)} | {_m3min(f.cfm)} ({f.cfm:.0f} cfm) | {100.0 * f.cfm / free:.0f} % | "
                   f"{r.hottest_c:.0f} °C |")
    out.append("")
    if all(r.hottest_more_r_c is not None for r in runs):
        out += [f"**The temperatures depend strongly on the cells' resistance.** If it is {100 * (MORE_RESISTANCE - 1):.0f} % higher "
                "than entered, the hottest cell reaches "
                + ", ".join((f"{_clean(r.name)}: " if len(runs) > 1 else "") + f"{r.hottest_more_r_c:.0f} °C" for r in runs)
                + ". Measured resistance or a temperature log of your own pack makes this much better.", ""]
    if conclusion.strip():
        out += ["## Conclusion", *(ln.strip() for ln in conclusion.strip().splitlines()), ""]
    out += [f"![Each layout gets the airflow at its dot. Pressure of the cells and the openings together.](kinematik-fig:{CHART})",
            "", "## What was entered"]
    if assumed.strip():
        out += [f"**Assumed:** {_clean(assumed)}", ""]
    same, differs = [], []

    def row(label, value):
        shown = [value(r) for r in runs]
        if len(set(shown)) == 1:
            same.append(f"| {label} | {shown[0]} |")
        else:
            differs.append(f"| {label} | " + " | ".join(shown) + " |")
    row("Cell", lambda r: _clean(r.cell_name))
    row("Series and parallel", lambda r: f"{r.layout.series}s{r.layout.parallel}p")
    row("Cells across the air, and behind each other", lambda r: f"{r.layout.rows} x {r.layout.cols}")
    row("Cell pitch", lambda r: f"{r.layout.cell.pitch_mm:g} mm")
    row("Resistance of one cell", lambda r: f"{r.r_dc_mohm:g} mΩ")
    row("Average (RMS) current per cell", lambda r: f"{r.average_cell_a():.1f} A")
    row("Air going in", lambda r: f"{r.layout.ambient_c:g} °C")
    row("Fans, and one fan's free airflow", lambda r: f"{r.fan.count} x {r.fan.curve()[0][-1] / r.fan.count / pf.CFM_PER['m³/min']:.2f} m³/min")
    row("Smallest opening", lambda r: f"{r.opening_cm2:g} cm²" if r.opening_cm2 > 0 else "left out")
    row("Open channels", lambda r: f"{r.bypass.count} x {r.bypass.width_mm:g} mm" if r.bypass and r.bypass.count else "none")
    row("Time", lambda r: f"{r.stint_s / 60.0:.0f} min")
    if differs:
        out += ["| What differs | " + " | ".join(_clean(r.name) for r in runs) + " |", "|---" * (len(runs) + 1) + "|", *differs, ""]
    if same:
        out += ["| The same for every layout | Value |" if differs else "| What | Value |", "|---|---|", *same]
    warned = [f"- {_clean(r.name)}: {w}" for r, f in zip(runs, flows, strict=True) for w in f.warnings]
    out += ["", *(["**Warnings**", *warned, ""] if warned else []),
            "## How it is worked out",
            "- **Cells:** pressure = f · N · ½ρv². N is the cells behind each other, v the air speed between them, and f comes "
            "from Zukauskas' charts for rows of tubes.",
            "- **Opening:** pressure = ½ρ · (Q / (0.6 · A))², with Q the airflow and A the area.",
            "- **Heat:** I² · R in every cell. It goes to the air around the cell, so the air gets warmer from row to row.",
            "", "## How far to trust it",
            "A first estimate to compare layouts, from published formulas for cells in straight rows. The airflow has not been "
            "compared with a measured battery. Busbars, wires, bends and uneven flow are not in it, so expect less air and "
            "warmer cells. Check it with CFD and a measurement before the design is final. It says nothing about electrical "
            "safety.", "", "## Do it with your own values",
            "KinematiK: Show all tabs, Checks & Integration, Tractive Safety, Battery cooling (air and wax). "
            "https://github.com/frederikexd/kinematik"]
    return "\n".join(out)


def chart_png(runs: list[PackRun]) -> bytes | None:
    """The fans' pressure (Pa) and what each layout needs against the airflow (m³/min), a dot where they meet. None
    where matplotlib is not installed."""
    try:
        from matplotlib.backends.backend_agg import FigureCanvasAgg
        from matplotlib.figure import Figure
    except ImportError:
        return None
    fig = Figure(figsize=(8.0, 3.6), dpi=200)
    FigureCanvasAgg(fig)
    ax, unit = fig.add_subplot(), pf.CFM_PER["m³/min"]
    top, drawn = max(float(np.max(r.fan.curve()[1])) for r in runs), []
    for r in runs:
        q, p = r.fan.curve()
        if not any(np.array_equal(q, a) and np.array_equal(p, b) for a, b in drawn):       # the same fans once
            ax.plot(q / unit, p, color="#1f3864", lw=2.4, ls=("-", "--", ":")[len(drawn) % 3],
                    label="Fans" if not drawn else f"Fans, {r.name}")
            drawn.append((q, p))
    for k, r in enumerate(runs):
        need = [r.needed_pa(c) for c in np.linspace(0.0, float(r.fan.curve()[0][-1]), 200)]
        x, y = (np.array(v) for v in zip(*need, strict=True))
        colour, met = COLOURS[k % len(COLOURS)], r.needed_pa(r.airflow().cfm)
        ax.plot(x / unit, y, color=colour, lw=2.0, label=r.name)
        ax.plot(met[0] / unit, met[1], "o", color=colour, ms=8, zorder=5)
    ax.set(xlim=(0, 1.05 * max(float(a[-1]) for a, _ in drawn) / unit), ylim=(0, 1.05 * top),
           xlabel="Airflow (m³/min)", ylabel="Pressure (Pa)")
    ax.grid(alpha=0.25)
    ax.spines[["top", "right"]].set_visible(False)
    ax.legend(frameon=False, fontsize=9, loc="center left", bbox_to_anchor=(1.0, 0.5))
    fig.tight_layout()
    out = io.BytesIO()
    fig.savefig(out, format="png")
    return out.getvalue()


def report_pdf(runs: list[PackRun], **words) -> bytes:
    """The report as PDF bytes. `words` are `report_markdown`'s: date, made_for, made_by, conclusion, assumed."""
    return _pdf_bytes(report_markdown(runs, **words), {CHART: chart_png(runs)})


def _pdf_bytes(markdown: str, figures: dict[str, bytes | None]) -> bytes:
    """Markdown and its charts as PDF bytes; a chart that is None is left out with a note."""
    import tempfile
    from pathlib import Path

    from .project import render_pdf
    with tempfile.TemporaryDirectory() as folder:
        path = Path(folder) / "report.pdf"
        render_pdf(markdown, str(path), figures={k: v for k, v in figures.items() if v})
        return path.read_bytes()
