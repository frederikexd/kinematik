# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================
"""How much room to leave between a battery's exhaust channel and the fans above it.

The air leaves the cells through a long, narrow channel, and the fans cover only part of it. With the fans right on top,
only that part is open. A gap lets the rest of the channel out too, sideways under the fans, and costs a taller wall.
`sweep` gives the airflow, the hottest cell and the added wall weight for a row of gaps.

When the whole lid goes up, the gap also opens a way over the cells: air that takes it hardly cools them. `sweep` runs with the
tops of the cells closed off or open.

Honest scope: areas and the usual loss of a sharp-edged hole (`pack_fan.opening_pressure_pa`), and a smooth flat channel over
the cells (`pack_fan.bypass_cfm`), not CFD and not measured. Fans also lose pressure with something close in front of
them; that is not here, so a very small gap is worse than this says."""
from __future__ import annotations

import io
import math
from dataclasses import dataclass, replace

import numpy as np

from . import pack_fan as pf
from .cell_library import CELL_LIBRARY, cell_params
from .pack_report import PackRun, _clean, _m3min, stint_load
from .pack_thermal import cooling_band, default_cell_params

STEPS = (0.0, 0.0625, 0.125, 0.1875, 0.25, 0.375, 0.5, 0.625, 0.75, 1.0)          # shares of the largest gap (unitless)
MOST_OF_IT = 0.9                         # share of the airflow gained that counts as most of it (unitless)
CHART = "fan-gap"


@dataclass
class FanGap:
    """The exhaust channel under the fans, mm, and the wall a gap makes taller."""
    channel_width_mm: float
    channel_length_mm: float
    fan_mm: float = 92.0                 # side of one square fan along the channel, mm
    open_sides: int = 2                  # sides of each fan the air can come in from through the gap
    inlet_cm2: float = 0.0               # all inlet holes together, cm²; 0 = left out
    wall_length_mm: float = 0.0          # length of wall that gets taller, all around, mm
    layers: int = 1                      # layers of cells on top of each other
    wall_mm: float = 2.3                 # its thickness, mm
    wall_kg_m3: float = 2700.0           # its density: aluminium, kg/m³

    def exit_cm2(self, gap_mm: float, fans: int) -> float:
        """Open area (cm²) from the channel to `fans` fans: straight up under them, and from the rest of the channel
        through the gap beside them."""
        under = self.channel_width_mm * min(fans * self.fan_mm, self.channel_length_mm)
        rest = self.channel_width_mm * self.channel_length_mm - under
        beside = fans * self.open_sides * self.fan_mm * gap_mm
        return under / 100.0 + in_series_cm2(rest / 100.0, beside / 100.0)

    def over_the_cells(self, gap_mm: float, run: PackRun) -> pf.Bypass:
        """The space `gap_mm` (mm) high over all the cells, as open channels one cell high and `gap_mm` wide."""
        wide = run.layout.rows / self.layers * run.layout.cell.pitch_mm
        return pf.Bypass(gap_mm, wide / run.air.cell_length_mm)

    def wall_g(self, gap_mm: float) -> float:
        """Weight (g) of the extra wall."""
        return self.wall_length_mm * self.wall_mm * gap_mm * 1e-9 * self.wall_kg_m3 * 1000.0


def in_series_cm2(a: float, b: float) -> float:
    """One hole (cm²) with the pressure loss of holes `a` and `b` (cm²) one after the other."""
    return a * b / math.hypot(a, b) if a > 0 and b > 0 else 0.0


@dataclass
class GapPoint:
    """One gap (mm): the way out to the fans (cm²), air between the cells and over them (cfm), hottest cell (°C), extra
    wall (g)."""
    gap_mm: float
    exit_cm2: float
    cfm: float
    over_cfm: float
    hottest_c: float
    wall_g: float
    provenance: str = "estimate: areas and published correlations, not CFD or a measurement"


def airflow_cfm(run: PackRun, gap: FanGap, gap_mm: float, tops_open: bool = False) -> tuple[float, float]:
    """(cfm between the cells, cfm over them) where the fans' pressure equals what the air needs. The air between the cells
    also passes the way out of the channel; the air over them does not. Both pass the inlet holes."""
    way_out = gap.exit_cm2(gap_mm, run.fan.count)
    over = gap.over_the_cells(gap_mm, run) if tops_open and gap_mm > 0 else None

    def split(q: float) -> tuple[float, float]:
        """(cfm over the cells, Pa the fans have left) for `q` cfm between the cells."""
        pa = pf.pack_pressure_pa(q, run.layout, run.air) + pf.opening_pressure_pa(q, way_out)
        skips = pf.bypass_cfm(pa, run.layout, over, run.air)
        return skips, run.fan.pressure_pa(q + skips) - pa - pf.opening_pressure_pa(q + skips, gap.inlet_cm2)

    lo, hi = 0.0, float(run.fan.curve()[0][-1])
    for _ in range(50):
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if split(mid)[1] > 0 else (lo, mid)
    return lo, split(lo)[0]


def hottest_cell_c(run: PackRun, cfm: float) -> float:
    """Hottest cell (°C) in the stint with `cfm` between the cells, at the hottest end of the cooling correlations' scatter: the
    number the battery cooling panel shows."""
    if run.cell_name in CELL_LIBRARY:
        cell, _ = cell_params(run.cell_name, r_dc_ohm=run.r_dc_mohm / 1000.0, pitch_mm=run.layout.cell.pitch_mm)
    else:
        cell = replace(default_cell_params(), pitch_mm=run.layout.cell.pitch_mm)
    band = cooling_band(replace(run.layout, cell=cell), *stint_load(run.peak_a, run.stint_s),
                        airflow=replace(run.air, duct_cfm=cfm))
    return max(band[k] for k in ("peak_low_c", "peak_c", "peak_high_c"))


def sweep(run: PackRun, gap: FanGap, largest_mm: float, tops_open: bool = False) -> list[GapPoint]:
    """The run at gaps from 0 to `largest_mm` (mm), with the tops of the cells closed off or open."""
    out = []
    for mm in (largest_mm * s for s in STEPS):
        cfm, over = airflow_cfm(run, gap, mm, tops_open)
        out.append(GapPoint(mm, gap.exit_cm2(mm, run.fan.count), cfm, over, hottest_cell_c(run, cfm), gap.wall_g(mm)))
    return out


def enough_mm(points: list[GapPoint]) -> float:
    """The gap (mm) that gives 90 % of the airflow the largest gap adds, on straight lines between the points."""
    flow = [p.cfm for p in points]
    return float(np.interp(flow[0] + MOST_OF_IT * (flow[-1] - flow[0]), flow, [p.gap_mm for p in points]))


def report_markdown(run: PackRun, gap: FanGap, points: list[GapPoint], open_points: list[GapPoint] | None = None, *,
                    date: str, made_for: str = "", made_by: str = "", conclusion: str = "",
                    assumed: str = "") -> str:
    """The sweep as Markdown: the chart, every point (mm, m³/min, °C, g), the inputs and how it is worked out. `points` are
    with the tops of the cells closed off, `open_points` with them open."""
    who = ". ".join(p for p in (f"For {_clean(made_for)}" if made_for.strip() else "",
                                f"By {_clean(made_by)}" if made_by.strip() else "", date) if p)
    weigh = gap.wall_length_mm > 0
    out = ["# How big should the gap to the fans be?", f"{who}. Made with KinematiK (free, open source).", "",
           "The air leaves through the exhaust channel. Right under the fans, only the part below them is open. With a gap, "
           "air from the rest of the channel can reach the fans too." + (
               " But if the lid goes up over all the cells, air can also go over them, and that air hardly cools them."
               if open_points else ""), "",
           ("**With the tops closed off, " if open_points else "**") + f"{enough_mm(points):.0f} mm gives 90 % of the airflow that {points[-1].gap_mm:.0f} mm adds.**", "",
           f"![Airflow and hottest cell for each gap.](kinematik-fig:{CHART})", ""]
    if conclusion.strip():
        out += ["## Conclusion", *(ln.strip() for ln in conclusion.strip().splitlines()), ""]
    head = ["Gap (mm)", *(["Tops closed: between the cells", "Hottest cell", "Tops open: between the cells", "Hottest cell"]
                     if open_points else ["Air between the cells", "Hottest cell"]), *(["Extra wall"] if weigh else [])]
    out += ["## Every gap", "| " + " | ".join(head) + " |", "|---" * len(head) + "|"]
    for k, p in enumerate(points):
        both = [p, open_points[k]] if open_points else [p]
        cells = [f"{p.gap_mm:g}", *(v for q in both for v in (_m3min(q.cfm), f"{q.hottest_c:.0f} °C")),
                 *([f"{p.wall_g:.0f} g"] if weigh else [])]
        out.append("| " + " | ".join(cells) + " |")
    out += ["", "## What was entered"]
    if assumed.strip():
        out += [f"**Assumed:** {_clean(assumed)}", ""]
    rows = [("Exhaust channel", f"{gap.channel_width_mm:g} x {gap.channel_length_mm:g} mm"),
            ("Fans", f"{run.fan.count}, {gap.fan_mm:g} mm wide, air comes in from {gap.open_sides} sides"),
            ("One fan's free airflow", f"{_m3min(run.fan.curve()[0][-1] / run.fan.count)}"),
            ("Inlet holes together", f"{gap.inlet_cm2:g} cm²" if gap.inlet_cm2 > 0 else "left out"),
            ("Cells", f"{_clean(run.cell_name)}, {run.layout.series}s{run.layout.parallel}p, {run.r_dc_mohm:g} mΩ, "
                      f"{run.layout.cell.pitch_mm:g} mm apart"),
            ("Cells across the air, and behind each other", f"{run.layout.rows} x {run.layout.cols}"),
            ("Load", f"{run.average_cell_a():.1f} A (RMS) per cell for {run.stint_s / 60.0:.0f} min, {run.layout.ambient_c:g} °C air")]
    if weigh:
        rows.append(("Wall that gets taller", f"{gap.wall_length_mm:g} mm long, {gap.wall_mm:g} mm thick, {gap.wall_kg_m3:g} kg/m³"))
    out += ["| What | Value |", "|---|---|", *(f"| {a} | {b} |" for a, b in rows), "", "## How far to trust it",
            "A first estimate from areas, the usual loss of a sharp-edged hole and, over the cells, a smooth flat channel. "
            "Air over the cells is counted as not cooling them at all, which is a little too strict. Closing off the tops adds weight "
            "too, and that is not in it. It has not been compared with a measured battery. Fans lose pressure with something close in front of "
            "them, and that is not in it, so take more than the smallest gap that looks fine here. Check it with CFD or a "
            "measurement before the design is final. It says nothing about electrical safety.", "",
            "## Do it with your own values",
            "KinematiK: Show all tabs, Checks & Integration, Tractive Safety, Battery cooling (air and wax). "
            "https://github.com/frederikexd/kinematik"]
    return "\n".join(out)


def chart_png(points: list[GapPoint], open_points: list[GapPoint] | None = None) -> bytes | None:
    """Airflow (m³/min) and hottest cell (°C) against the gap (mm), with the gap of `enough_mm` marked. None where
    matplotlib is not installed."""
    try:
        from matplotlib.backends.backend_agg import FigureCanvasAgg
        from matplotlib.figure import Figure
    except ImportError:
        return None
    fig = Figure(figsize=(8.0, 3.4), dpi=200)
    FigureCanvasAgg(fig)
    x, most = [p.gap_mm for p in points], enough_mm(points)
    for k, (value, label) in enumerate(((lambda p: p.cfm / pf.CFM_PER["m³/min"], "Air between the cells (m³/min)"),
                                        (lambda p: p.hottest_c, "Hottest cell (°C)"))):
        ax = fig.add_subplot(1, 2, k + 1)
        ax.axvline(most, color="#9aa3b2", lw=1.2, ls="--")
        ax.plot(x, [value(p) for p in points], "o-", color="#1f3864", lw=2.2, ms=5, label="Tops of the cells closed off")
        if open_points:
            ax.plot(x, [value(p) for p in open_points], "o--", color="#c0392b", lw=2.2, ms=5, label="Tops open")
            ax.legend(frameon=False, fontsize=8.5)
        ax.set(xlabel="Gap (mm)", ylabel=label, xlim=(0, None))
        if k == 0:
            ax.set_ylim(0, None)
            ax.annotate(f"{most:.0f} mm: 90 % of the gain", (most, 0), (6, 8), textcoords="offset points", fontsize=9, color="#566")
        ax.grid(alpha=0.25)
        ax.spines[["top", "right"]].set_visible(False)
    fig.tight_layout()
    out = io.BytesIO()
    fig.savefig(out, format="png")
    return out.getvalue()


def report_pdf(run: PackRun, gap: FanGap, points: list[GapPoint], open_points: list[GapPoint] | None = None, **words) -> bytes:
    """The sweep (gaps in mm, cells in °C) as PDF bytes. `words` are `report_markdown`'s: date, made_for, made_by, conclusion, assumed."""
    from .pack_report import _pdf_bytes
    return _pdf_bytes(report_markdown(run, gap, points, open_points, **words), {CHART: chart_png(points, open_points)})
