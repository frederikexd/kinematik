# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
# ============================================================================

"""
Transient per-cell battery-pack thermal model — the answer to "which cell cooks
first, and where do I put the fan?"

WHY THIS MODULE EXISTS
----------------------
The EV layer (`ev_powertrain.py`) already turns a virtual lap into an ENERGY
number: net kWh per lap, regen recovered, laps-until-empty. That is the right
abstraction for sizing a pack and choosing an architecture. But it collapses the
whole pack into one scalar and the whole lap into one integral, and so it cannot
answer the question that actually melts an FSAE-EV car's day at competition:

    During the endurance run the car pulls hundreds of amps in bursts on every
    corner exit. Some lithium-ion cells sit in dead air behind a bus-bar and
    others sit in the fan's draught. WHICH cells climb toward their temperature
    limit first, and where should the cooling fan(s) go so none of them do?

That is a *transient, spatial* question. It needs:
  1. the lap's CURRENT vs TIME (not energy vs distance) — the I that drives I²R,
  2. a pack laid out as a GRID of cells with real positions,
  3. a per-cell energy balance: Joule self-heating, cell↔cell conduction, and
     cell↔coolant convection whose strength VARIES with position (the airflow
     map), so moving a fan actually changes the answer,
  4. an honest read-out of the hottest cells and when they breach a limit.

This module does exactly that and nothing it can't defend. It is the pack
analogue of `tire_thermal.py`: a lumped-capacitance network with explicit,
documented conductances, the SAME calibration/provenance contract (uncalibrated
→ every thermal output is flagged `synthesized`), and the SAME never-raise
discipline as the rest of KinematiK. It WRAPS the EV lap sim at the established
seam — it reads a `LapResult`/`EVRunResult` and never reaches into the solver.

HONEST SCOPE (the same contract as the rest of the tool)
--------------------------------------------------------
- The current trace is derived from the QSS tractive-power solution: P = F·v at
  the wheels, taken back through the drivetrain efficiency to the pack, divided
  by a pack-voltage model (nominal V with a simple OCV-vs-SOC sag). It is a
  planning-grade current history, not a measured logger trace. Flagged as such.
- Heat generation per cell is ohmic, I_cell²·R_internal, plus an optional
  entropic term (off by default — it needs cell datasheet dU/dT). R_internal
  rising with temperature is modelled with a small linear tempco. No
  electrochemical (P2D/SPM) model is claimed.
- The airflow map is a geometric coefficient field h(x,y) seeded from fan
  position(s), throw and a wake/shadow falloff. It captures "cells in the
  draught cool, cells in dead air don't" — the effect that makes fan PLACEMENT
  matter — without pretending to be CFD. A real duct map can be dropped in.
- Absolute temperatures are only trustworthy once `calibrated=True` (every node
  parameter from rig data for the actual cell + measured airflow). Until then
  the module is for RANKING layouts and finding the hot corner, which is robust
  to the absolute scale — and it says so, loudly, in every result.

Never raises. Every entry point returns a result object carrying `.warnings`
and a provenance flag, mirroring `EVRunResult` and `ThermalRun`.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from collections.abc import Sequence

import numpy as np
from ._num import vec as _vec

# These imports are type/parameter references only; the driver accepts duck-typed
# lap results so the module also loads standalone (engine-test style) without the
# package __init__ pulling in heavy optional deps.
try:  # pragma: no cover - import shape varies by load path
    from .lapsim import LapResult, LapSimParams
    from .ev_powertrain import EVParams, EVRunResult
except Exception:  # pragma: no cover
    LapResult = object        # type: ignore
    LapSimParams = object     # type: ignore
    EVParams = object         # type: ignore
    EVRunResult = object      # type: ignore


_K_CELL_CELL = 0.35   # W/K cell-to-cell conductance (bus bar + can contact + potting)
_NO_SAG = 0.0


# --------------------------------------------------------------------------- #
#  Cell electro-thermal parameters
# --------------------------------------------------------------------------- #
@dataclass
class CellParams:
    """
    One lithium-ion cell's electro-thermal lump. Defaults are REPRESENTATIVE of a
    21700 NMC cell of the kind an FSAE-EV pack is built from — chosen so the
    self-heating curve has a sensible shape and time constant, NOT measured on any
    specific cell.

    `calibrated` is the single most important field, exactly as in `tire_thermal`:
    leave it False and every temperature this model emits is flagged `synthesized`.
    Set it True ONLY when every parameter below came from datasheet/rig data for
    the actual cell — that is what turns a predicted cell temperature from a
    physically-shaped guess into a number you can quote.
    """
    # --- thermal lump ---
    mass_kg: float = 0.070              # single 21700 cell mass, kg
    cp: float = 1000.0                  # J/(kg·K), effective cell heat capacity
    # --- electrical (heat source) ---
    r_internal_ohm: float = 0.022       # DC internal resistance per cell, ohm (~22 mOhm)
    r_tempco_per_c: float = -0.0010     # fractional dR/dT; warm cell ~slightly lower R
    nominal_v: float = 3.6              # nominal cell voltage, V
    # --- geometry for convection / conduction ---
    surface_area_m2: float = 0.0042     # convective surface of one 21700 can, m²
    contact_area_m2: float = 8.0e-5     # cell↔cell side-contact area for conduction, m²
    pitch_mm: float = 22.0              # centre-to-centre spacing in the grid, mm
    # --- limits (the thing we are trying not to hit) ---
    temp_limit_c: float = 60.0          # cell temperature at which we derate/abort
    temp_warn_c: float = 50.0           # softer flag before the hard limit
    # --- optional entropic heat (needs datasheet dU/dT) ---
    enable_entropic: bool = False
    dudt_v_per_k: float = 0.0           # entropic coefficient; 0 unless calibrated
    # --- provenance ---
    calibrated: bool = False
    fitted_to: str = ""

    def r_at(self, t_c: float) -> float:
        """Internal resistance at temperature t_c (clamped positive)."""
        r = self.r_internal_ohm * (1.0 + self.r_tempco_per_c * (float(t_c) - 25.0))
        return float(max(r, 1e-4))


def default_cell_params() -> CellParams:
    """Representative, UNCALIBRATED 21700-NMC parameter set (calibrated=False)."""
    return CellParams()


# --------------------------------------------------------------------------- #
#  Pack layout: a grid of cells with positions and a series/parallel topology
# --------------------------------------------------------------------------- #
@dataclass
class PackLayout:
    """
    The pack as a physical GRID of cells. `rows × cols` cells sit on a regular
    pitch so every cell has an (x, y) position in millimetres — that position is
    what lets airflow (and therefore fan placement) matter cell-by-cell.

    Electrically the pack is `series` groups of `parallel` cells (sNpP). Pack
    current splits evenly across the `parallel` cells of a group, and the same
    series current flows through every group — so the PER-CELL current that does
    the I²R heating is pack_current / parallel. Measured (BENCHMARK.md, parallel split): that holds within 10 %
    only with stiff busbars and matched cells; with 1-3 mΩ between cells the worst cell is a median 37-63 % off
    its share, the one nearest the terminals carrying more (`suspension.parallel_split.ladder_currents` estimates it). The grid shape (rows, cols) is a
    PACKAGING choice independent of the electrical sNpP; by default we lay the
    n_cells = series*parallel cells into the grid row-major.
    """
    rows: int = 6
    cols: int = 14
    series: int = 84                    # series groups in the WHOLE pack (sets voltage)
    parallel: int = 6                   # cells per parallel group (splits pack current)
    cell: CellParams = field(default_factory=default_cell_params)
    ambient_c: float = 30.0             # cooling-air inlet temperature, °C (hot tent day)
    ambient_is_local: bool = False      # True = ignore the car-level inlet temp
    # Resistance between neighbouring cells of a parallel group (Ω), on each busbar (nickel strip, links).
    # 0 = stiff busbars: an equal split. Above 0 the cells nearest the terminals carry more
    # (`cell_current_share`), as 54 measured modules show (BENCHMARK.md, parallel split).
    r_interconnect_ohm: float = 0.0
    # `ambient_c` here is the air ENTERING the pack duct, not the air the car sits
    # in — a duct fed from behind the radiator runs hotter. It therefore inherits
    # the ledger's 'cooling_inlet' channel, which falls back to ambient when the
    # team hasn't declared the inlet as pre-heated.
    ENV_CHANNEL = "cooling_inlet"
    # The rows×cols grid is the MODULE we visualise thermally; the whole pack may
    # contain several such modules in series. `series` is the full-pack series
    # count (it sets pack voltage and therefore the current the lap demands);
    # `parallel` is how many cells share that current: pack_current / parallel each with stiff busbars, or the
    # ladder's share with `r_interconnect_ohm` set, independent of how many cells we draw in the grid.

    def __post_init__(self):
        self.rows = max(int(self.rows), 1)
        self.cols = max(int(self.cols), 1)
        self.series = max(int(self.series), 1)
        self.parallel = max(int(self.parallel), 1)

    @property
    def n_cells(self) -> int:
        return self.rows * self.cols

    def cell_current_share(self):
        """Each cell's fraction of the pack current (unitless), row-major; None for an equal split.

        Cells of a parallel group sit next to each other in the row-major order, the first nearest the terminals,
        and the group is solved as a resistive ladder (`suspension.parallel_split`) with every cell at the nominal
        resistance. Tested against measured modules: it halves the equal split's error but misses its registered
        limit (median 14 % of a cell's share), so treat the nearest cell's current as an estimate."""
        if self.r_interconnect_ohm <= 0.0:
            return None
        from .parallel_split import ladder_currents
        group = ladder_currents([self.cell.r_internal_ohm] * self.parallel, self.r_interconnect_ohm, 1.0)
        return group[np.arange(self.n_cells) % self.parallel]

    @property
    def pack_nominal_v(self) -> float:
        return self.series * self.cell.nominal_v

    def positions_mm(self) -> np.ndarray:
        """(n_cells, 2) array of cell centre positions in mm, row-major."""
        p = self.cell.pitch_mm
        xs = (np.arange(self.cols) + 0.5) * p
        ys = (np.arange(self.rows) + 0.5) * p
        gx, gy = np.meshgrid(xs, ys)            # (rows, cols)
        return np.column_stack([gx.ravel(), gy.ravel()])

    def extent_mm(self) -> tuple[float, float]:
        """(width, height) of the cell field in mm."""
        return self.cols * self.cell.pitch_mm, self.rows * self.cell.pitch_mm


def _fan_is_usable(f) -> bool:
    """True when the fan's position (mm), airflow (cfm) and throw (mm) are all finite numbers."""
    try:
        return all(math.isfinite(float(v)) for v in (f.x_mm, f.y_mm, f.cfm, f.throw_mm))
    except (TypeError, ValueError, AttributeError):
        return False


# --------------------------------------------------------------------------- #
#  Fans + airflow map: the lever the user optimises
# --------------------------------------------------------------------------- #
@dataclass
class Fan:
    """
    A cooling fan as a source of convective cooling at a position in the pack
    plane. `x_mm, y_mm` is where the fan blows onto the cell field; `cfm` sets how
    much air it moves (→ peak convection coefficient); `throw_mm` sets how far the
    draught reaches before it decays (cells beyond the throw sit in progressively
    deader air). These are the geometric knobs a team actually has: where the fan
    bolts and how big it is. In duct mode the whole `cfm` is pushed through the pack, so give the airflow the pack
    gets, not the fan's free-air rating: `pack_fan.pack_airflow` works that out from the fan's datasheet.
    """
    x_mm: float
    y_mm: float
    cfm: float = 120.0                  # airflow, cubic feet per minute
    throw_mm: float = 90.0             # 1/e decay distance of the draught, mm
    label: str = ""


@dataclass
class AirflowParams:
    """
    Turns fan geometry into a per-cell convective coefficient field h(x,y).

    Model: each cell sees baseline still-air convection `h_floor`, PLUS a
    contribution from every fan that falls off with distance from the fan axis
    (Gaussian-ish wake, 1/e at the fan's throw) and scales with fan airflow. The
    field is normalised so a representative `cfm` at the fan face gives a sensible
    forced-convection coefficient `h_peak`. This is a geometric airflow PROXY, not
    CFD — it captures the only thing that matters for placement decisions: cells
    near a fan in its throw are well-cooled, cells in dead air are not.
    """
    #  Still-air natural convection, W/(m²·K): the correlations' value for a 21 mm can at a 10 K rise in 30 °C air
    #  (Churchill-Chu horizontal 5.3, vertical 5.6), rounded. The old 8.0 was up to 78 % optimistic against them
    #  (docs/ACCUMULATOR_HARNESS_BENCHMARK_PLAN.md, C1); 5.5 is within 30 % of both from a 5 to a 40 K rise.
    h_floor: float = 5.5
    h_peak: float = 75.0               # W/(m²·K) directly in a ~120 cfm draught
    ref_cfm: float = 120.0             # cfm that produces h_peak at the fan face
    # cross-cell shadowing: a cell downstream of many cooled cells gets warmer air
    #  In duct mode with airflow each row warms the air for the rows behind it, by an energy balance on that airflow.
    #  `wake_warm_per_cell_c` is the fan-draught mode's guess, and is not used there.
    enable_wake_warming: bool = True
    wake_warm_per_cell_c: float = 0.15  # air temp rise per upstream cell it passed, °C
    calibrated: bool = False            # set True only with measured airflow map
    #  "proxy" is the geometric fan-draught field above. It missed ducted flow by up to 95 % against three tube-bank
    #  correlations (docs/ACCUMULATOR_HARNESS_BENCHMARK_PLAN.md, B1): it decays downstream, where real banks rise to
    #  a plateau. "duct" takes each row's h from the Zukauskas correlation for the duct flow (B2).
    #  The default is the benchmarked one: with no flow (no duct_cfm, no fans) it is still air at h_floor, the
    #  same as before; with fans their total airflow is pushed through the pack. "proxy" is opt-in and warns.
    mode: str = "duct"
    duct_cfm: float = 0.0               # airflow through the duct, cfm; 0 -> the sum of the fans' cfm
    cell_diameter_mm: float = 21.0      # 21700 can
    cell_length_mm: float = 70.0        # the can length, which with the across-flow width sets the duct face
    staggered: bool = False             # False: cells in line along the flow (a plain grid)
    air_k_w_mk: float = 0.02662         # air at 30 °C, 1 atm (CoolProp): conductivity, W/(m·K)
    air_nu_m2_s: float = 1.6046e-5      # kinematic viscosity, m²/s
    air_pr: float = 0.7067              # Prandtl number (unitless)
    #  Multiplies every cooling coefficient (unitless). The correlations scatter about ±15-25 % against the
    #  measurements behind them, so a result is reported with this at 0.8 and 1.2 as a band (C2).
    h_scale: float = 1.0

    def h_field(self, positions_mm: np.ndarray, fans: Sequence[Fan]) -> np.ndarray:
        """Per-cell convective coefficient h (W/m²·K) from all fans, or from the duct flow in "duct" mode.
        Never raises."""
        return self._h_field(positions_mm, fans) * self.h_scale

    def _h_field(self, positions_mm: np.ndarray, fans: Sequence[Fan]) -> np.ndarray:
        if self.mode == "duct":
            return self.duct_h_field(positions_mm, fans)
        try:
            pos = _vec(positions_mm)
            n = pos.shape[0]
            h = np.full(n, float(self.h_floor))
            for f in fans or []:
                try:
                    dx = pos[:, 0] - float(f.x_mm)
                    dy = pos[:, 1] - float(f.y_mm)
                    d = np.sqrt(dx * dx + dy * dy)
                    throw = max(float(f.throw_mm), 1e-3)
                    # Gaussian draught: 1/e at one throw length
                    shape = np.exp(-(d * d) / (throw * throw))
                    scale = max(float(f.cfm), 0.0) / max(self.ref_cfm, 1e-6)
                    h += (self.h_peak - self.h_floor) * scale * shape
                except Exception:
                    continue
            return np.clip(np.nan_to_num(h, nan=self.h_floor),  # pragma: no mutate (the clip floors a NaN the same)
                           self.h_floor, None)
        except Exception:
            return np.full(int(np.asarray(positions_mm).shape[0]), self.h_floor)


    def duct_h_field(self, positions_mm: np.ndarray, fans: Sequence[Fan] = ()) -> np.ndarray:
        """h (W/m²·K) per cell for air pushed along +x through a duct around the grid: the Zukauskas tube-bank
        correlation (Incropera Table 7.5, Zukauskas' row curve) on the maximum velocity in the gaps, each row's own h taken from
        the bank averages (row k = k x mean of k rows - (k - 1) x mean of k - 1 rows), so the first rows run cooler
        than the plateau behind them. Checked against ht's Zukauskas-Bejan, Grimison and ESDU 73031 (B2). Falls
        back to h_floor where there is no flow. Never raises."""
        try:
            pos = _vec(positions_mm)
        except (TypeError, ValueError):                       # not numbers: still air for every row given
            return np.full(len(positions_mm), float(self.h_floor))
        n = int(pos.shape[0]) if pos.ndim == 2 else 0
        try:
            xs = np.unique(np.round(pos[:, 0], 6))   # pragma: no mutate (grid positions are far coarser than 1e-6 mm)
            ys = np.unique(np.round(pos[:, 1], 6))   # pragma: no mutate (as above)
            d = self.cell_diameter_mm * 1e-3
            s_l = float(np.min(np.diff(xs))) * 1e-3 if xs.size > 1 else 2.0 * d
            s_t = float(np.min(np.diff(ys))) * 1e-3 if ys.size > 1 else 2.0 * d
            cfm = self.duct_cfm if self.duct_cfm > 0 else sum(max(float(f.cfm), 0.0) for f in (fans or []))
            face = ys.size * s_t * self.cell_length_mm * 1e-3
            #  Each of these also ends at the floor without the guard (zero flow gives zero h; a zero face or gap
            #  divides by zero into the except below), so the guard is for clarity, not behaviour.
            if cfm <= 0 or face <= 0 or s_t <= d:  # pragma: no mutate
                return np.full(n, float(self.h_floor))
            v_face = cfm * 0.000471947443 / face
            v_max = v_face * s_t / (s_t - d)
            if self.staggered:
                s_d = math.hypot(s_l, s_t / 2.0)
                if 2.0 * (s_d - d) < s_t - d:  # pragma: no mutate (at equality both gaps give the same speed)
                    v_max = v_face * s_t / (2.0 * (s_d - d))
            re = v_max * d / self.air_nu_m2_s
            means = [zukauskas_nu(re, self.air_pr, k, s_t / s_l, self.staggered) * self.air_k_w_mk / d
                     for k in range(1, xs.size + 1)]  # pragma: no mutate (an extra row's mean is never read)
            row_h = [means[0]] + [(k + 1) * means[k] - k * means[k - 1] for k in range(1, len(means))]
            col = np.searchsorted(xs, np.round(pos[:, 0], 6))   # pragma: no mutate (as above)
            return np.maximum(np.asarray(row_h)[col], self.h_floor)
        except Exception:
            return np.full(n, float(self.h_floor))


#: Heat a cubic metre of air takes up per degree, J/(m³·K): 1.1644 kg/m³ and 1007 J/(kg·K) at 30 °C, 1 atm (CoolProp).
AIR_RHO_CP_J_M3K = 1.1644 * 1007.0

#: The mean Nu of a bank of N rows over that of a deep bank (N >= 20), Re_max > 1000, N = 1..20: Zukauskas' 1972
#: curve as digitized in the open-source `ht` library (MIT). Round 1 used Incropera Table 7.6's nine points with
#: linear steps between them and missed the registered 2 % against ht by 4.35 % (B2); the per-N curve is the source.
_ROW_N = tuple(range(1, 21))
_ROW_INLINE = (0.6768, 0.8089, 0.8687, 0.9054, 0.9303, 0.9465, 0.9569, 0.9647, 0.9712, 0.9766,
               0.9811, 0.9847, 0.9877, 0.99, 0.992, 0.9937, 0.9953, 0.9969, 0.9986, 1.0)
_ROW_STAGGERED = (0.6273, 0.7689, 0.8473, 0.8942, 0.9254, 0.945, 0.957, 0.9652, 0.9716, 0.9765,
                  0.9803, 0.9834, 0.9862, 0.989, 0.9918, 0.9943, 0.9965, 0.998, 0.9986, 1.0)


def zukauskas_nu(re: float, pr: float, rows: int, st_over_sl: float = 1.0, staggered: bool = False) -> float:
    """Mean Nusselt number (unitless) of a bank of `rows` cylinders in cross-flow, Zukauskas (Incropera Table 7.5),
    Re on the maximum velocity and the diameter, the wall-Prandtl factor taken as 1 (air), times the row factor of
    Zukauskas' curve (1 from 20 rows on)."""
    if re < 100:
        c, m = (0.90 if staggered else 0.80), 0.4
    elif re < 1000:
        c, m = 0.51, 0.5                     # Incropera: treat as a single cylinder in this range
    elif re < 2e5:
        if staggered:
            c, m = (0.35 * st_over_sl ** 0.2, 0.6) if st_over_sl < 2 else (0.40, 0.6)
        else:
            c, m = 0.27, 0.63
    else:
        c, m = (0.022 if staggered else 0.021), 0.84
    nu = c * re ** m * pr ** 0.36
    corr = float(np.interp(rows, _ROW_N, _ROW_STAGGERED if staggered else _ROW_INLINE))
    return nu * corr


# --------------------------------------------------------------------------- #
#  Result container
# --------------------------------------------------------------------------- #
@dataclass
class PackThermalResult:
    """Outcome of a transient pack-thermal run over one virtual lap (or many)."""
    ok: bool
    rows: int
    cols: int
    time_s: np.ndarray                  # (n_t,) time grid, s
    temp_history_c: np.ndarray          # (n_t, n_cells) per-cell temperature, °C
    final_temp_c: np.ndarray            # (n_cells,) temperature at the end, °C
    peak_temp_c: np.ndarray             # (n_cells,) per-cell max over the run, °C
    time_to_warn_s: np.ndarray          # (n_cells,) first time cell passed temp_warn (nan if never)
    time_to_limit_s: np.ndarray         # (n_cells,) first time cell passed temp_limit (nan if never)
    pack_current_a: np.ndarray          # (n_t,) pack current trace used, A (drive +, regen -)
    hottest_cell_index: int             # row-major index of the worst cell
    hottest_cell_rc: tuple              # (row, col) of the worst cell
    hottest_peak_c: float               # peak temperature of the worst cell, °C
    any_cell_breached_limit: bool       # did ANY cell exceed temp_limit?
    breach_count: int                   # how many cells exceeded temp_limit
    synthesized: bool                   # True ⇒ outputs are physically-shaped, not measured
    provenance: str                     # one-line honesty flag
    warnings: list[str] = field(default_factory=list)
    cooling_w_per_k: np.ndarray | None = None   # (n_cells,) heat each cell gives to the air per K, W/K

    @staticmethod
    def failed(rows: int, cols: int, warnings: list[str]) -> PackThermalResult:
        n = max(rows * cols, 1)
        z1 = np.full(1, math.nan)
        zc = np.full(n, math.nan)
        return PackThermalResult(
            ok=False, rows=rows, cols=cols,
            time_s=z1.copy(), temp_history_c=np.full((1, n), math.nan),
            final_temp_c=zc.copy(), peak_temp_c=zc.copy(),
            time_to_warn_s=zc.copy(), time_to_limit_s=zc.copy(),
            pack_current_a=z1.copy(), hottest_cell_index=-1,
            hottest_cell_rc=(-1, -1), hottest_peak_c=math.nan,
            any_cell_breached_limit=False, breach_count=0,
            synthesized=True,
            provenance="run failed; no thermal field produced",
            warnings=list(warnings),
        )

    def temp_grid_c(self) -> np.ndarray:
        """Final temperatures reshaped to the (rows, cols) physical grid."""
        try:
            return self.final_temp_c.reshape(self.rows, self.cols)
        except Exception:
            return self.final_temp_c

    def peak_grid_c(self) -> np.ndarray:
        """Peak temperatures reshaped to the (rows, cols) physical grid."""
        try:
            return self.peak_temp_c.reshape(self.rows, self.cols)
        except Exception:
            return self.peak_temp_c


# --------------------------------------------------------------------------- #
#  Current trace: turn a virtual lap into pack-current-vs-time
# --------------------------------------------------------------------------- #
def pack_current_trace(lap,
                       lap_params,
                       pack_nominal_v: float,
                       inverter_motor_eff: float = 0.90,
                       regen_eff: float = 0.55,
                       regen_max_g: float = 0.35,
                       regen_enabled: bool = True,
                       sag_ohm: float = _NO_SAG,
                       warn=lambda m: None) -> tuple[np.ndarray, np.ndarray]:
    """
    Build (time_s, pack_current_a) from a QSS lap trace. This is the transient
    bridge the EV energy integral never needed: instead of accumulating one kWh
    number, we keep the full current-vs-time history that drives I²R heating.

    Physics, per distance step (matching `_energy_from_trace` in ev_powertrain so
    the current integrates back to the same energy):
      - dt = ds / v_avg              (lap sim is distance-indexed; recover time)
      - F = m·a + F_drag + F_roll; when F > 0 the motor drives, at constant speed too:
        P_wheel = F·v ; P_batt = P_wheel/eff
      - when F < 0 the motor resists: regen captures up to regen_max_g of it at regen_eff (negative I)
      - I = P_batt / V_pack          (optionally with an IR sag on V_pack)

    Returns time and current arrays of equal length (one sample per trace point).
    Never raises; non-finite points carry zero current rather than poisoning it.
    """
    p = lap_params
    g = float(getattr(p, "g", 9.81))
    mass = float(getattr(p, "mass", 280.0))
    rho = float(getattr(p, "rho", 1.225))
    cd_a = float(getattr(p, "cd_a", 1.2))
    rolling_g = float(getattr(p, "rolling_g", 0.015))
    v_min = float(getattr(p, "V_MIN", 0.5))
    eff = max(float(inverter_motor_eff), 1e-3)
    v_pack = max(float(pack_nominal_v), 1.0)

    try:
        v = _vec(lap.speed)
        d = _vec(lap.distance)
        lg = _vec(lap.long_g)
        n = v.size
        if n < 2:
            warn("Lap trace too short to build a current history.")
            return np.zeros(1), np.zeros(1)

        t = np.zeros(n)
        cur = np.zeros(n)
        for i in range(1, n):  # pragma: no mutate (i = 0 would wrap to a negative step and skip)
            ds = d[i] - d[i - 1]
            if not (np.isfinite(ds) and ds > 0):
                t[i] = t[i - 1]
                continue
            vi = max(v[i], v_min)
            v_avg = max(0.5 * (v[i] + v[i - 1]), v_min)
            dt = ds / v_avg
            t[i] = t[i - 1] + dt
            a = (lg[i] if np.isfinite(lg[i]) else 0.0) * g
            f_drag = 0.5 * rho * cd_a * vi * vi
            f_roll = rolling_g * mass * g
            f_trac = mass * a + f_drag + f_roll
            if f_trac > 0:  # pragma: no mutate (zero force draws zero either way)
                p_wheel = f_trac * vi
                p_batt = p_wheel / eff
                cur[i] = p_batt / v_pack
            elif regen_enabled:                         # regen (negative current)
                # Drag and rolling resistance are NOT recoverable — they slow the
                # car for free, so the motor only ever resists the remainder.
                # This mirrors the same correction in
                # ev_powertrain._energy_from_trace; the docstring above promises
                # these two integrate to the same energy, so they have to move
                # together. Using the bare m*a here booked phantom regen current
                # into the I^2R heating, understating pack temperature.
                f_motor = mass * (-a) - f_drag - f_roll
                f_regen = min(max(f_motor, 0.0), regen_max_g * mass * g)
                p_regen = f_regen * vi * regen_eff
                cur[i] = -(p_regen / v_pack)
        cur = np.nan_to_num(cur, nan=0.0, posinf=0.0, neginf=0.0)  # pragma: no mutate (regen can't reach -inf: inf speed gives NaN)
        return t, cur
    except Exception:
        warn("Current-trace construction failed; using zero current.")
        return np.zeros(1), np.zeros(1)


# --------------------------------------------------------------------------- #
#  The transient pack thermal solver
# --------------------------------------------------------------------------- #
class PackThermalModel:
    """
    Explicit transient lumped-capacitance network over a grid of cells.

    State: one temperature per cell. Per time step, each cell's energy balance is
        C_cell · dT/dt = Q_joule + Q_conduction(neighbours) + Q_convection(air)
    where
        Q_joule       = I_cell² · R_internal(T)   (+ optional entropic term)
        Q_conduction  = Σ k_cc · (T_neighbour − T_cell)   over 4-neighbours
        Q_convection  = h_cell · A_surface · (T_air_cell − T_cell)
    and h_cell comes from the airflow map (fan-position dependent) — which is the
    whole point: move the fan, change h_cell, change which cell cooks first.

    The integrator is forward-Euler with an automatically sub-divided step chosen
    to stay below the network's stability limit, so a coarse lap-trace dt never
    blows the solution up. Never raises.
    """

    def __init__(self,
                 layout: PackLayout | None = None,
                 fans: Sequence[Fan] | None = None,
                 airflow: AirflowParams | None = None,
                 k_cell_cell: float = _K_CELL_CELL):
        self.layout = layout or PackLayout()
        self.fans = list(fans or [])
        self.airflow = airflow or AirflowParams()
        # cell↔cell conduction conductance (W/K) along the grid; bus-bar + can
        # contact + potting. A single representative number, documented & flagged.
        self.k_cc = float(k_cell_cell)
        self.warnings: list[str] = []
        #  Set True when the explicit-Euler sub-step cap forces dt past its
        #  stability bound. Callers must treat any result carrying this flag as
        #  unusable rather than approximate — see the cap in solve().
        self._stability_violated = False

    def _warn(self, m: str):
        if m and m not in self.warnings:
            self.warnings.append(m)

    # ---- the run -------------------------------------------------------- #
    def simulate(self,
                 time_s: np.ndarray,
                 pack_current_a: np.ndarray,
                 init_temp_c: float | None = None,
                 n_laps: int = 1) -> PackThermalResult:
        """
        Integrate the pack temperature field over the supplied current history,
        optionally repeating it `n_laps` times (an endurance stint is the same lap
        current pattern back-to-back). Returns a full PackThermalResult.
        """
        lay = self.layout
        cell = lay.cell
        R, C = lay.rows, lay.cols
        n = lay.n_cells
        try:
            t_in = _vec(time_s).ravel()
            i_in = _vec(pack_current_a).ravel()
            if t_in.size < 2 or i_in.size < 2:
                return PackThermalResult.failed(
                    R, C, self.warnings + ["Current history too short to integrate."])
            m = min(t_in.size, i_in.size)
            t_in, i_in = t_in[:m], i_in[:m]
            # enforce a monotonic, finite time base
            t_in = np.nan_to_num(t_in)
            i_in = np.nan_to_num(i_in, posinf=0.0, neginf=0.0)

            n_laps = max(int(n_laps), 1)
            # stitch laps end-to-end (current pattern repeats; time accumulates)
            if n_laps > 1:  # pragma: no mutate (one lap concatenates to itself)
                ts = [t_in]
                cs = [i_in]
                for k in range(1, n_laps):
                    # each repeat starts one first-step after the previous lap ends
                    ts.append(t_in + ts[-1][-1] + (t_in[1] - t_in[0]))
                    cs.append(i_in)
                t_in = np.concatenate(ts)
                i_in = np.concatenate(cs)

            positions = lay.positions_mm()
            h_cell = self.airflow.h_field(positions, self.fans)        # (n,)
            bad = sum(not _fan_is_usable(f) for f in self.fans or [])
            if bad:
                self._warn(f"{bad} fan(s) have a position, airflow or throw that is not a number, so they cool "
                           "nothing in this run.")
            if self.fans and self.airflow.mode != "duct":
                self._warn("Fan-draught airflow map: a geometric estimate, not benchmarked. Against three "
                           "tube-bank correlations for air pushed through a pack it was off by up to 95 % and "
                           "cooled the wrong end; for a ducted pack use the duct mode.")
            if (self.airflow.mode == "duct" and (self.airflow.duct_cfm > 0 or self.fans)
                    and cell.pitch_mm < 1.25 * self.airflow.cell_diameter_mm):
                self._warn(f"Cell pitch {cell.pitch_mm:g} mm is under 1.25 x the {self.airflow.cell_diameter_mm:g} mm "
                           "can: the tube-bank correlation behind the duct mode was fitted to wider gaps, so its "
                           "cooling here is an extrapolation.")
            flow_w_k = self._duct_heat_capacity_w_k()
            ducted = flow_w_k > 0.0
            if self.airflow.enable_wake_warming and not ducted:
                air_offset = self._wake_air_offset(h_cell)             # (n,)
            else:
                air_offset = np.zeros(n)
            if not (self.airflow.calibrated and cell.calibrated):
                synthesized = True
            else:
                synthesized = False

            # per-cell capacitance C = m·cp (J/K)
            C_cell = max(cell.mass_kg * cell.cp, 1e-6)
            A_surf = max(cell.surface_area_m2, 1e-9)

            T0 = float(init_temp_c) if init_temp_c is not None else lay.ambient_c
            T = np.full(n, T0)
            T_air = lay.ambient_c + air_offset
            if ducted:
                inlet_of_row, g_cell = self._duct_rows(h_cell, A_surf, flow_w_k)

            n_t = t_in.size
            temp_hist = np.empty((n_t, n))
            temp_hist[0] = T
            peak = T.copy()
            t_warn = np.full(n, np.nan)
            t_limit = np.full(n, np.nan)

            # per-cell current = pack current / parallel strings, or the ladder's share with resistive links
            par = max(lay.parallel, 1)
            share = lay.cell_current_share()

            # forward-Euler with adaptive sub-steps for stability
            # stability needs dt < C / (Σ conductances out of a node)
            g_conv_max = float(np.max(h_cell)) * A_surf
            g_cond_node = 4.0 * self.k_cc
            g_out_max = g_conv_max + g_cond_node
            dt_stable = 0.5 * C_cell / max(g_out_max, 1e-9)  # pragma: no mutate (zero-conductance guard)

            for step in range(1, n_t):  # pragma: no mutate (step 0 wraps to a negative dt and is skipped)
                dt_macro = max(t_in[step] - t_in[step - 1], 0.0)
                I_pack = i_in[step]
                I_cell = I_pack / par if share is None else I_pack * share
                if dt_macro <= 0.0:  # pragma: no mutate (a zero step leaves T unchanged anyway)
                    temp_hist[step] = T
                    continue
                n_sub = max(int(math.ceil(dt_macro / dt_stable)), 1)
                # guard against pathological explosion of sub-steps
                if n_sub > 5000:  # pragma: no mutate (boundary)
                    #  UNSTABLE IS NOT "COARSE". The sub-step count comes from
                    #  the explicit-Euler stability limit; capping it means dt
                    #  now EXCEEDS that limit, and forward Euler past its limit
                    #  does not degrade gracefully — it oscillates and diverges.
                    #  The old wording ("results near that step are coarse")
                    #  described an accuracy penalty for what is actually a
                    #  numerical breakdown, so a user would reasonably have kept
                    #  the answer and treated it as approximate.
                    #
                    #  The cap stays (an uncapped loop can hang), but it is now
                    #  reported for what it is, and the result is marked
                    #  unusable so nothing downstream averages a diverged field.
                    n_sub = 5000
                    self._stability_violated = True
                    self._warn(
                        "UNSTABLE: this step needs more than 5000 sub-steps to "
                        "satisfy the explicit-Euler stability limit, and has "
                        "been capped there. The integrator is now running past "
                        "its stability bound, so the temperature field will "
                        "oscillate and diverge — these are not merely coarse "
                        "results, they are wrong. Shorten the macro step, "
                        "coarsen the cell grid, or use a smaller cell heat "
                        "capacity.")
                dt = dt_macro / n_sub
                for _ in range(n_sub):
                    # Joule heat per cell (W). entropic optional.
                    r = cell.r_at(float(np.mean(T)))  # mild: one R for the field
                    q = np.full(n, (I_cell * I_cell) * r)
                    if cell.enable_entropic and cell.dudt_v_per_k != 0.0:
                        # entropic heat = I·T·dU/dT (sign depends on charge dir);
                        # small, and only meaningful when calibrated.
                        q = q + I_cell * (T + 273.15) * cell.dudt_v_per_k
                    # convection to (locally warmed) air
                    if ducted:
                        #  each row's cells meet the air as the rows before it left it
                        row_t = T.reshape(R, C).mean(axis=0) - lay.ambient_c
                        q_conv = g_cell * (np.tile(lay.ambient_c + inlet_of_row @ row_t, R) - T)
                    else:
                        q_conv = h_cell * A_surf * (T_air - T)
                    # conduction across the grid
                    grid, q_cond = T.reshape(R, C), np.zeros((R, C))
                    along, across = self.k_cc * np.diff(grid), self.k_cc * np.diff(grid, axis=0)
                    q_cond[:, :-1] = along
                    q_cond[:, 1:] -= along
                    q_cond[:-1] += across
                    q_cond[1:] -= across
                    dT = (q + q_conv + q_cond.ravel()) * (dt / C_cell)
                    T = T + dT
                # record at macro step
                T = np.nan_to_num(T, nan=T0)  # pragma: no mutate (finite inputs keep T finite)
                temp_hist[step] = T
                peak = np.maximum(peak, T)
                now = t_in[step]
                newly_warn = (T >= cell.temp_warn_c) & ~np.isfinite(t_warn)  # pragma: no mutate (boundary)
                t_warn[newly_warn] = now
                newly_lim = (T >= cell.temp_limit_c) & ~np.isfinite(t_limit)
                t_limit[newly_lim] = now

            hottest = int(np.argmax(peak))
            breach_mask = peak >= cell.temp_limit_c  # pragma: no mutate (boundary)
            prov = self._provenance(synthesized)

            return PackThermalResult(
                ok=True, rows=R, cols=C,
                time_s=t_in, temp_history_c=temp_hist,
                final_temp_c=T, peak_temp_c=peak,
                time_to_warn_s=t_warn, time_to_limit_s=t_limit,
                pack_current_a=i_in,
                hottest_cell_index=hottest,
                hottest_cell_rc=(hottest // C, hottest % C),
                hottest_peak_c=float(peak[hottest]),
                any_cell_breached_limit=bool(breach_mask.any()),
                breach_count=int(breach_mask.sum()),
                synthesized=synthesized, provenance=prov,
                warnings=list(self.warnings), cooling_w_per_k=h_cell * A_surf,
            )
        except Exception as exc:
            return PackThermalResult.failed(
                R, C, self.warnings + [f"pack thermal run crashed: {exc!r}"])

    # ---- the air warming up along a duct -------------------------------- #
    def _duct_heat_capacity_w_k(self) -> float:
        """Heat the duct's air takes up per degree, W/K; 0 when this run has no duct flow or leaves it out."""
        air = self.airflow
        if air.mode != "duct" or not air.enable_wake_warming:
            return 0.0
        cfm = air.duct_cfm if air.duct_cfm > 0 else sum(max(float(f.cfm), 0.0) for f in self.fans)
        if self.layout.cell.pitch_mm <= air.cell_diameter_mm:
            return 0.0                                       # the cells touch: still air
        return cfm * 0.000471947443 * AIR_RHO_CP_J_M3K

    def _duct_rows(self, h_cell: np.ndarray, area_m2: float, flow_w_k: float) -> tuple[np.ndarray, np.ndarray]:
        """For air passing the grid's columns one after another: the matrix that turns each column's mean cell
        temperature rise into the air's rise (°C) in front of every column, and each cell's conductance (W/K) to that
        air. A column with conductance G warms the air by 1 - exp(-G / flow) of the difference, so the air never gets
        warmer than the cells it passed."""
        n_rows, n_cols = self.layout.rows, self.layout.cols
        g = (h_cell * area_m2).reshape(n_rows, n_cols)
        g_col = g.sum(axis=0)
        taken = -np.expm1(-g_col / flow_w_k)
        inlet = np.zeros((n_cols, n_cols))
        for k in range(1, n_cols):
            inlet[k] = (1.0 - taken[k - 1]) * inlet[k - 1]
            inlet[k, k - 1] = taken[k - 1]
        return inlet, (g * (taken * flow_w_k / g_col)).ravel()

    # ---- airflow wake warming (downstream cells get pre-warmed air) ----- #
    def _wake_air_offset(self, h_cell: np.ndarray) -> np.ndarray:
        """
        Cells further from the fan tend to sit downstream of cells the air already
        passed, so their cooling air is slightly warmer. Approximate this as a
        per-cell air-temperature offset that grows with how poorly-cooled (low h)
        a cell is relative to the best-cooled cell.

        Crucially this is a SECOND-ORDER correction: it must never be large enough
        to make adding a fan worse than no fan. We therefore bound the total
        offset to a few °C and tie it to the cooling deficit, so a well-cooled
        cell (high h) sees ~0 offset and a dead-air cell sees at most the cap.
        """
        try:
            h = _vec(h_cell)
            hmax = float(np.max(h)) if h.size else 1.0  # pragma: no mutate (empty -> no fan structure)
            if hmax <= self.airflow.h_floor + 1e-9:  # pragma: no mutate (tolerance)
                return np.zeros(h.size)        # no fan ⇒ no wake structure
            deficit = np.clip((hmax - h) / max(hmax, 1e-6), 0.0, 1.0)  # pragma: no mutate (guards; h_floor < h <= hmax)
            cap_c = max(float(self.airflow.wake_warm_per_cell_c), 0.0) * 6.0
            return deficit * cap_c
        except Exception:
            return np.zeros(self.layout.n_cells)

    def _provenance(self, synthesized: bool) -> str:
        if synthesized:
            return ("SYNTHESIZED: per-cell temperatures are physically-shaped "
                    "estimates from an uncalibrated lumped network + geometric "
                    "airflow proxy. Trustworthy for RANKING layouts and locating "
                    "the hot corner; absolute °C needs calibrated=True on both the "
                    "cell and the airflow map.")
        return ("CALIBRATED: cell thermal/electrical parameters and the airflow "
                "map are fitted to measured data; absolute temperatures are "
                "quotable within the fit's validity.")


# --------------------------------------------------------------------------- #
#  Driver: virtual lap → per-cell hot map (the headline entry point)
# --------------------------------------------------------------------------- #
def cooling_band(layout: PackLayout, time_s, pack_current_a, *, fans: Sequence[Fan] | None = None,
                 airflow: AirflowParams | None = None, k_cell_cell: float = _K_CELL_CELL, n_laps: int = 1,
                 spread: float = 0.2) -> dict:
    """The run at the given cooling and at (1 ± spread) x every cooling coefficient, so a reported temperature
    carries the correlations' own scatter (about ±15-25 % against measurements; C2). Returns {"result": the
    nominal PackThermalResult, "peak_c", "peak_low_c" (cooling x (1 + spread)), "peak_high_c" (x (1 - spread))},
    all °C, the peaks NaN where a run failed. Never raises."""
    from dataclasses import replace as _replace
    base = airflow or AirflowParams()
    out = {}
    for key, scale in (("result", 1.0), ("low", 1.0 + spread), ("high", 1.0 - spread)):
        air = _replace(base, h_scale=base.h_scale * scale)
        res = PackThermalModel(layout=layout, fans=fans, airflow=air, k_cell_cell=k_cell_cell).simulate(
            time_s, pack_current_a, n_laps=n_laps)
        #  A failed run carries NaN peaks; the guard only keeps an empty peak array from raising.
        peak = float(np.max(res.peak_temp_c)) if np.size(res.peak_temp_c) else float("nan")  # pragma: no mutate
        if key == "result":
            out["result"], out["peak_c"] = res, peak
        else:
            out[f"peak_{key}_c"] = peak
    return out


def simulate_pack_thermal(lap,
                          lap_params,
                          layout: PackLayout | None = None,
                          fans: Sequence[Fan] | None = None,
                          airflow: AirflowParams | None = None,
                          ev: EVParams | None = None,
                          k_cell_cell: float = _K_CELL_CELL,
                          init_temp_c: float | None = None,
                          n_laps: int | None = None) -> PackThermalResult:
    """
    The headline: take a virtual lap (a QSS `LapResult`) and predict, cell by cell,
    how hot the pack gets and WHICH cells reach their limit first under the given
    fan layout.

    Steps:
      1. derive the pack current-vs-time from the lap (pack_current_trace),
      2. integrate the per-cell transient thermal network over `n_laps` of it,
      3. return the per-cell peak/limit map + the worst cell.

    `lap` only needs `.speed`, `.distance`, `.long_g` (duck-typed), so this works
    with a real LapResult or any compatible trace. Never raises.
    """
    layout = layout or PackLayout()
    fans = list(fans or [])

    # regen / efficiency: prefer the EVParams the rest of the EV layer uses (getattr on None gives the default)
    eff = getattr(ev, "inverter_motor_eff", 0.90)
    regen_eff = getattr(ev, "regen_eff", 0.55)
    regen_max_g = getattr(ev, "regen_max_g", 0.35)
    regen_on = getattr(ev, "regen_enabled", True)

    model = PackThermalModel(layout=layout, fans=fans, airflow=airflow,
                             k_cell_cell=k_cell_cell)

    laps = n_laps
    if laps is None:
        laps = max(int(getattr(lap, "meta", {}).get("laps", 1)), 1)

    t, cur = pack_current_trace(
        lap, lap_params, pack_nominal_v=layout.pack_nominal_v,
        inverter_motor_eff=eff, regen_eff=regen_eff, regen_max_g=regen_max_g,
        regen_enabled=regen_on, warn=model._warn)

    return model.simulate(t, cur, init_temp_c=init_temp_c, n_laps=laps)


# --------------------------------------------------------------------------- #
#  Fan-placement optimisation: script candidate layouts, rank on peak temp
# --------------------------------------------------------------------------- #
@dataclass
class FanPlacementCandidate:
    """One trial fan layout and the peak cell temperature it produced."""
    fans: list
    hottest_peak_c: float
    hottest_cell_rc: tuple
    breach_count: int
    result: PackThermalResult


@dataclass
class FanPlacementStudy:
    """Ranked fan-placement candidates for one car/lap/pack."""
    candidates: list                     # sorted best→worst on hottest_peak_c
    synthesized: bool
    provenance: str
    warnings: list = field(default_factory=list)

    @property
    def best(self) -> FanPlacementCandidate | None:
        return self.candidates[0] if self.candidates else None

    def summary(self) -> str:
        if not self.candidates:
            return "No fan-placement candidates evaluated."
        lines = ["Fan-placement study (lower peak cell temp is better):"]
        for rank, c in enumerate(self.candidates, 1):
            where = ", ".join(
                f"({f.x_mm:.0f},{f.y_mm:.0f})mm" for f in c.fans) or "no fan"
            lines.append(
                f"  {rank}. peak {c.hottest_peak_c:6.1f}°C  "
                f"hot cell r{c.hottest_cell_rc[0]}c{c.hottest_cell_rc[1]}  "
                f"breaches={c.breach_count}  fans=[{where}]")
        if self.synthesized:
            lines.append("  NOTE: temperatures are SYNTHESIZED (uncalibrated); "
                         "the RANKING is the deliverable, not absolute °C.")
        return "\n".join(lines)


def optimize_fan_placement(lap,
                           lap_params,
                           candidate_fan_sets: Sequence[Sequence[Fan]],
                           layout: PackLayout | None = None,
                           airflow: AirflowParams | None = None,
                           ev: EVParams | None = None,
                           k_cell_cell: float = _K_CELL_CELL,
                           n_laps: int | None = None) -> FanPlacementStudy:
    """
    Script a set of candidate fan layouts and rank them by the peak cell
    temperature they produce on the SAME virtual lap — the "optimise cooling fan
    placement in software" workflow. Each entry of `candidate_fan_sets` is a list
    of Fans (zero, one, or several). Returns a ranked study; never raises.

    Typical use: sweep a single fan across a grid of mounting positions, or
    compare "one big fan centre" vs "two small fans at the ends".
    """
    layout = layout or PackLayout()
    #  Placement only matters to the position-dependent proxy, so the study uses it (and its results warn).
    airflow = airflow or AirflowParams(mode="proxy")
    cands: list[FanPlacementCandidate] = []
    warnings: list[str] = []
    for fan_set in candidate_fan_sets or [[]]:
        res = simulate_pack_thermal(
            lap, lap_params, layout=layout, fans=list(fan_set),
            airflow=airflow, ev=ev, k_cell_cell=k_cell_cell, n_laps=n_laps)
        for w in res.warnings:
            if w not in warnings:
                warnings.append(w)
        peak = res.hottest_peak_c if np.isfinite(res.hottest_peak_c) else math.inf
        cands.append(FanPlacementCandidate(
            fans=list(fan_set), hottest_peak_c=peak,
            hottest_cell_rc=res.hottest_cell_rc,
            breach_count=res.breach_count, result=res))
    cands.sort(key=lambda c: (c.breach_count, c.hottest_peak_c))
    # every run shares the cell and airflow calibration, so the last one speaks for all
    return FanPlacementStudy(candidates=cands, synthesized=res.synthesized,
                             provenance=res.provenance, warnings=warnings)


# --------------------------------------------------------------------------- #
#  Convenience: a grid of single-fan candidate positions
# --------------------------------------------------------------------------- #
def fan_grid_candidates(layout: PackLayout,
                        nx: int = 3, ny: int = 2,
                        cfm: float = 120.0,
                        throw_mm: float = 90.0) -> list[list[Fan]]:
    """
    Build a default sweep: a single fan placed at each node of an nx×ny grid over
    the pack face, plus a no-fan baseline. Handy first pass for
    optimize_fan_placement.
    """
    w, h = layout.extent_mm()
    sets: list[list[Fan]] = [[]]  # baseline: no fan
    for iy in range(max(ny, 1)):
        for ix in range(max(nx, 1)):
            x = (ix + 0.5) * w / max(nx, 1)
            y = (iy + 0.5) * h / max(ny, 1)
            sets.append([Fan(x_mm=x, y_mm=y, cfm=cfm, throw_mm=throw_mm,
                             label=f"fan@({x:.0f},{y:.0f})")])
    return sets
