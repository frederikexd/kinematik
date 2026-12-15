# Measured validation protocol: pack and PCB trace temperatures

Registered 2026-11-13, before any measurement. The acceptance limits below are fixed here and are scored by
`kinematik-validate` (`fsae_suspension/suspension/thermal_validation.py`). A miss is published as a miss.

Why: every benchmark so far verifies KinematiK against other tools and correlations. Cooling correlations scatter
±15-25 % against the measurements behind them, so a pack or trace temperature stays an estimate until it is compared
with a measured one. One logged test turns it into a validated figure, or shows where it is wrong.

## A. Pack or module (air-cooled cylindrical cells)

**Hardware.** A module or a representative slice of one (a few rows along the airflow and across it is enough),
in its real duct or in still air, with its real busbars.

**Instrumentation.**
- Type-K or T thermocouples bonded to the can wall (thermal epoxy or Kapton tape, mid-height), at least: the first
  row at the inlet, the last row at the outlet, and one cell in the middle. Note each as `T_<row>_<col>` in the
  module grid, counted from 0, row 0 along the inlet face's first line, columns along the flow.
- Pack current from the BMS, a shunt or a Hall sensor, at 10 Hz or faster.
- Inlet air temperature (`inlet_c`), and the airflow: duct flow in cfm from an anemometer across the inlet face, or
  "still air" with the fan off.
- If possible, a DC resistance per cell (pulse test, ΔV/ΔI at 10 A for 1 s). Otherwise the datasheet's DC value,
  where it gives one.

**Test.** Start at ambient. Run a duty cycle that is representative of an endurance lap (or a stepped constant
current) for at least 20 minutes, or until the hottest cell is within 1 K/min of steady state.

**Files.**
- `pack_log.csv`: `time_s, pack_current_a, inlet_c, T_0_0, ...`
- `pack.json`: `{"rows": 4, "cols": 6, "parallel": 6, "pitch_mm": 27, "ambient_c": 25, "cell": "Molicel INR-21700-P42A", "r_dc_ohm": 0.016, "duct_cfm": 40}`

**Command.** `kinematik-validate pack --config pack.json --log pack_log.csv --report pack_validation.md`

**Acceptance (fixed now).** For every thermocouple: at least 90 % of logged points inside the model's band at
0.8x to 1.2x cooling, and the peak rise within 15 % of the measured rise or 2 K, whichever is larger.

## B. PCB trace heating

**Hardware.** A test coupon with straight traces of several widths (e.g. 0.5, 1, 2, 4 mm) on 1 oz and, if
available, 2 oz copper, outer and inner layers, on 1.6 mm FR-4, in still air, mounted horizontally.

**Instrumentation.** A bench supply in constant-current mode; a thermocouple or an IR camera (emissivity set for
solder mask) at the middle of each trace; ambient temperature.

**Test.** For each trace, 3 to 5 currents up to the point where the rise reaches about 40 K. Wait for steady
state (under 0.2 K/min, typically 5-10 min) before reading.

**File.** `traces.csv`: `width_mm, copper_oz, external, current_a, ambient_c, measured_rise_c`

**Command.** `kinematik-validate trace --log traces.csv --report trace_validation.md`

**Acceptance (fixed now).** Every steady rise within 15 % of the measured rise or 2 K, whichever is larger.

## C. Copper resistance on a bought board (Olimex ESP32-C3-DevKit-Lipo)

Registered 2026-12-08, before the board was bought. Predictions: `fsae_suspension/benchmarks/electrical/physical/
olimex_c3_predictions.json`, made by `fsae_suspension/scripts/physical_pcb_benchmark.py` and pushed before any
measurement. The board is someone else's design, not drawn to suit KinematiK.

**Board.** Olimex ESP32-C3-DevKit-Lipo, Rev C or Rev D (the revision printed on the board decides which predictions
apply). Open hardware, CERN-OHL-S-2.0, design files from https://github.com/OLIMEX/ESP32-C3-DevKit-Lipo at commit
5d93e79. The file gives no copper thickness, so KinematiK uses its default, 1 oz (34.8 µm).

**Quantity.** DC resistance between a UEXT1 pin and an EXT1/EXT2 pin of the same net, on the eight signal nets that
connect the two headers (mostly 0.127 mm tracks, 28-40 mm long). KinematiK's value is its sheet solve between the
two pads, at 20 °C. Predicted: 57 to 138 mΩ.

**Method (4-wire).** Board unpowered, no battery or USB. An AA cell in series with a 10 Ω, ≥0.5 W resistor drives
about 0.15 A through the net, clipped to the two header pins. A multimeter with 0.1 mV resolution reads the
voltage at the solder of the same two pins, on the board side of the clips, and the voltage across the resistor.
Each reading is repeated with the cell reversed, which cancels the meter's offset. The resistor's value is
measured with the leads-shorted reading subtracted. Each net is measured three times with the probes placed again,
and the room temperature is noted to 1 °C. At 0.15 A a 0.127 mm track warms by under 1 K.

**File.** `olimex_c3_measured.csv`: `rev, uext, placement, room_c, r_ref_ohm, v_ref_fwd_mv, v_net_fwd_mv,
v_ref_rev_mv, v_net_rev_mv` (template in the same folder).

**Command.** `python fsae_suspension/scripts/physical_pcb_benchmark.py score --measured <csv>`

**Acceptance (fixed now).**
- **C1, absolute.** Measured / predicted between 0.60 and 1.15 on every net. The band is wide on purpose: the
  finished copper on an outer layer is not in the file (1 oz foil plus plating can be 45-55 µm, which alone gives
  about 0.65-0.77), and narrow tracks etch narrower than drawn. C1 only catches gross errors.
- **C2, held out (the real test).** One copper factor, the median ratio of set A (UEXT pins 3, 5, 7, 9), predicts
  every net of set B (pins 4, 6, 8, 10) within ±5 %, and the reverse. This tests the geometry, connectivity and
  solve, with the one unknown the file does not give (copper thickness) fitted on other nets.
- A net whose three placements spread more than 3 % is measured again before scoring. Every miss is published.

Expected measurement error: about ±2 % per net (meter resolution on 8-20 mV, the resistor's value, probe placement
on the pad).

## D. A thin rotor cooling in still air (planned, not yet registered)

Every stationary disc measured so far (benchmarks/rotor_standstill) is a passenger-car or truck disc, 12 to 45 mm thick,
on a lab hub. An FSAE rotor is a thin steel or iron disc, 4 to 6 mm, inside a wheel. A bicycle disc-brake rotor (160 to
203 mm, about 2 mm) is the cheapest stand-in for its shape. For a thin plate the cooling time constant is about
ρ·c·t / (2h), so the thickness, not the mass or the cut-outs, sets it, and no scale is needed.

What it would test: KinematiK's still-air convection is a textbook free-convection correlation times a factor (0.531)
that a disc on its hub sets. A rotor hanging free should cool closer to the plain correlation; the same rotor on a
bicycle wheel's hub, or inside a wheel, should sit nearer the factor. Measuring both would put a number on what the hub
and wheel take away, on an FSAE-like thickness.

Method (to be fixed with the numbers before any heating): rotor thickness from its marking or measured at the rim;
heated to about 90 °C with a hair dryer or heat gun; a kitchen probe taped to the braking band; still air; readings
every 15 s down to within 10 °C of ambient; ambient noted. Predictions are committed before the first heating, and
every run is reported.

## E. Coolant temperature over a track run

Registered per run in its own benchmark folder before the logged temperatures are sent (first:
`fsae_suspension/benchmarks/team_cooling_trace/REGISTRATION.md`).

**Files.** The power and speed trace (CSV, the team's own column names), the logged coolant temperature (CSV, time in
seconds or hh:mm:ss.fff), and `run.json`: the loop (`cooling_transient.TransientLoop` fields, core geometry included),
the window, start and ambient temperature, how the power column becomes heat, the column names, and one moment on
both clocks (`log_sync`).

**Command.** `python -m suspension.coolant_validation --config run.json --trace power.csv --log temps.csv --report
run.md --plot run.png`, or in the app: Powertrain tab, EV, the 'Score a logged cooling run' panel.

**Acceptance (fixed per registration; these are the defaults).** Peak within 3 K a hit and 6 K a partial; RMS over
the run within 3 K a hit and 5 K a partial. The report also shows how far a ±30 s shift of the clock sync moves both.

**Before the comparison goes to the team** (each step learned on the first team test):

1. Confirm the clock sync with the team in writing, one moment on both clocks, and check it against any plot of
   theirs.
2. Give the radiator-outlet column too (`log_columns.outlet_c`). The report flags labels that look swapped and a gap
   that collapses while the car moves; settle a flag with the team before scoring against either column.
3. Treat the energy balance as a pointer, not a result. Its offset is taken with the car still at the start of the
   window, never from a stretch before the pump runs.
4. Every number sent comes from this command's report, not a separate script.
5. Publish the result only after the team approves the exact text, and record it: a team's `RESULTS.md` must carry
   "Published with the team's written consent, YYYY-MM-DD." (`tests/test_team_results_consent.py` fails without it).

**After a miss: calibrate, then test blind again.** `--calibrate run_calibrated.json` (or the app's "Download the
calibrated settings") takes a heat scale and a radiator UA scale from the run's two sensors: the heat they say reached
the coolant, and the UA at which the model's radiator sheds what they say it shed. Neither is fitted to the
temperature curve. Scoring the same run with them is an in-sample check, and the report says so. The test is a
prediction for another run with the calibrated settings, registered before that run's temperatures are seen.

## Reporting

Publish the logs, the config, the report and any miss in BENCHMARK.md, with the team or lab that ran the test
credited (with their consent). A pass validates the model for that hardware class only.
