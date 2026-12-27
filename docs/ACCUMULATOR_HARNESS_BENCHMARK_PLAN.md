# Accumulator and harness benchmark plan

Registered 2026-11-13, before any reference was generated. The limits below are fixed here and are not changed after
the data; a check that misses its limit is published as a miss.

Three reference tools, none of which shares code with KinematiK:

| Tool | Version | Used for |
|---|---|---|
| ngspice | 42 | harness wire resistance and voltage drop with copper's temperature coefficient |
| PyBaMM | 26.10 | pack terminal voltage, current and state of charge along a lap; lumped pack temperature with cooling |
| liionpack | 0.3.7 | a full series-parallel pack network (modified nodal analysis), cell by cell, with interconnect resistance |

## H1. Harness wire voltage drop (ngspice)

`suspension.harness.WireRun.voltage_drop_v` on straight runs with no service loop, bends or strip allowance:
22, 18, 14, 10 and 6 AWG; 0.5, 2 and 5 m; 20, 60 and 105 °C. The reference builds each run in ngspice as a resistor
whose 20 °C value comes from the AWG definition (d = 0.127 mm × 92^((36 − n)/39)) and annealed copper at 100 % IACS
(1.7241e-8 Ω·m), with tc1 = 0.00393 /K, simulated at the run's temperature with a DC current source.

Limit: every drop within 0.1 %.

## A1. Pack along a lap (PyBaMM)

`suspension.ev_electrical_check.pack_along_lap` on the lap already used against ngspice
(`benchmarks/electrical/spice_pack_lap.json`: 520 points, 0.05 s, regen included). The reference is PyBaMM's
Thevenin equivalent-circuit model with no RC pairs, power-controlled, with the same open-circuit-voltage table,
capacity and series resistance.

Limits: terminal voltage within 0.5 % everywhere; current within 1 % (or 1 A near zero); final state of charge
within 0.001.

## A2. Pack temperature with cooling (PyBaMM)

`suspension.ev_electrical_check.pack_temperature_along` on a 30-minute, 1 s current profile (repeating
acceleration, cruise and regen blocks), heat capacity 40 kJ/K, cooling 10 W/K to 298.15 K ambient, 0.1 Ω. Reference:
PyBaMM's lumped thermal model for the same equivalent circuit (cell thermal mass = heat capacity, cell-to-jig
coefficient = cooling, jig held at ambient by a very large thermal mass, entropic heat off).

Limit: temperature within 0.2 K at every point.

## A3. Series-parallel pack network (liionpack)

The lap check takes each cell's current as the pack current divided by the number of parallel strings, and the pack
resistance as n_series × r_cell / n_parallel. The reference solves the full network of 140 series × 3 parallel cells
(4.0 V, 12.8 mΩ each) at 100 A with liionpack's modified nodal analysis.

- Ideal interconnects (1 nΩ): every cell current within 0.1 % of I / n_parallel; terminal voltage within 0.1 % of
  n_series × V_cell − I × n_series × r_cell / n_parallel.
- Realistic interconnects (0.2 mΩ between cells in a string, 0.1 mΩ busbar between strings, terminals at one end):
  every cell current within 5 % of I / n_parallel; terminal voltage within 1 % of the lumped value, which leaves the
  interconnects out.

A miss here is a limit of the lumped model, published as such, not tuned away.

## Addendum 1 (2026-11-13, registered before its reference was generated)

### A4. Per-cell pack thermal network (ngspice)

`suspension.pack_thermal.PackThermalModel.simulate` on a 4 x 6 grid with two fans, 20 minutes of 1 s mixed
current, temperature coefficient of resistance and wake warming off so the network is linear. The per-cell
convection coefficients come from KinematiK's airflow proxy and are recorded as inputs: what is checked is the
network solve (Joule heat, cell-to-cell conduction, convection to air), not the airflow proxy. Reference: the same
network in ngspice by the thermal-electrical analogy (temperature as voltage, heat as current, capacitance as
thermal mass, conductances as resistors), transient with a fine maximum step.

Limit: every cell within 0.2 K at every second.

The airflow proxy itself is not benchmarked here: that needs CFD or a measured pack, and stays flagged
"synthesized" until calibrated.

## Addendum 2 (2026-11-13, registered before any airflow reference was generated)

### B1. The airflow proxy against tube-bank correlations (ht)

Case: a ducted, in-line bank of 21700 cells (D = 21 mm, 70 mm long), 27 mm pitch both ways, 6 rows along the flow and
4 across, air at 30 °C, a fan at the middle of the inlet face pushing 20, 40 and 80 cfm through the 108 x 70 mm duct.
KinematiK: `AirflowParams().h_field` with that fan. Reference: the three tube-bank correlations in the open-source
`ht` library (Zukauskas-Bejan, Grimison, ESDU 73031), air properties from CoolProp, the row-by-row coefficient taken
from the bank averages (row k = k x mean of k rows - (k - 1) x mean of k - 1 rows).

Limits: every cell within 30 % of the three correlations' mean for its row; the ratio of mean h at 80 cfm to 20 cfm
within 15 % of the correlations'.

### B2. A correlation-based duct mode, if B1 misses

If the proxy misses, a duct mode computes each row's h from the Zukauskas in-line and staggered correlations
(Incropera's tables, with the row correction) from the duct flow. Limits: within 2 % of `ht`'s Zukauskas-Bejan
(the same correlation: an implementation check), and within the spread of the three correlations at every row and
flow (agreement with the other two is not a test of the physics, which the correlations' own scatter, about
±15-25 % against the measurements they were fitted to, bounds).

Neither B1 nor B2 replaces a measured pack: absolute temperatures stay flagged "synthesized" until calibrated.

## Addendum 3 (2026-11-13)

### C1. Still-air cooling (ht, natural convection)

Every pack in the app runs with no fan placed, so every cell is cooled by the still-air coefficient `h_floor`
(8 W/m²K before this addendum). Reference: `ht`'s natural-convection correlations for a 21 mm can in 30 °C air at a
surface rise of 5, 10, 20 and 40 K (Churchill-Chu for a horizontal cylinder; ht's default method for a 70 mm
vertical one), air properties from CoolProp at the film temperature.

Disclosure: the horizontal values were computed once (4.5 to 7.3 W/m²K) before this limit was written, so C1 is not
blind. Limit: `h_floor` within 30 % of both correlations at every rise. 8 W/m²K misses at 5 and 10 K (up to 78 %
high, i.e. optimistic cooling); the default moves to the correlation's value at a 10 K rise, rounded, and is
re-scored.

### C2. How far to trust an absolute temperature

The correlations scatter by about ±15-25 % against the measurements behind them, and none of this replaces a
measured pack. The app therefore reports the hottest cell with the cooling coefficient at 0.8x and 1.2x as a band,
and labels the fan-draught proxy as unbenchmarked wherever fans are placed.

## Addendum 4 (2026-11-13, registered before any comparison with the measurements was computed)

### D. Measured parallel modules (Stanford Energy Control Lab dataset)

Data: Piombo et al., "Full factorial design of experiments dataset for parallel-connected lithium-ion cells
imbalanced performance investigation", Data in Brief (2024), Mendeley Data doi:10.17632/zh58byr53c.1, CC BY 4.0.
54 tests of a four-cell parallel ladder (terminals on one side, position 1 nearest), Samsung INR21700-50E (NCA) and
LG INR21700-M50T (NMC) cells, unaged/aged/mixed, interconnection resistance 0, 1 and 3 mΩ, thermal chamber at 10, 25
and 40 °C, 0.75C constant-current discharge after a CC-CV charge. Per-cell branch currents from calibrated Hall
sensors, T-type thermocouples on each can, 1 s logging. Separately, each cell's HPPC test at 23 °C.

Disclosure: before writing this, the file structure, column names, the test table and a few rows at the start
(rest) and end (charge) of one test were seen. No discharge-step current or temperature was compared with anything.

The discharge step is the constant-current step at about 0.75C of the module; "at 10 s" is the mean of the samples
between 9 and 11 s into that step.

**D1. The even split KinematiK ships.** The lap check and the pack thermal model give every cell of a parallel
group pack current / parallel. Limit: every cell within 10 % of that, at 10 s and averaged over the step. Scored per
test; reported by interconnection resistance, chemistry mix and ageing. A miss is published as where the even split
stops holding.

**D2. A resistive ladder for the split.** New `suspension.parallel_split.ladder_currents`: nodal solution of the
ladder with each cell as its own resistance and the interconnection resistance between neighbouring cells on both
busbars (the dataset does not say whether one or both rails carry the resistor; both is registered as primary, the
one-rail result is shown as a disclosed sensitivity, not scored). Inputs, none fitted to the module data: each cell's
own 10 s discharge-pulse resistance from its HPPC test at the highest state of charge pulsed, scaled to the chamber
temperature with KinematiK's default temperature coefficient (-0.1 %/K); the nominal interconnection resistance;
0 mΩ as no resistance. Limit: every cell within 10 % of pack current / 4 of its measured current at 10 s, in at least
90 % of the tests. The ladder is resistive only (no state of charge or open-circuit voltage divergence), so the
later split is not scored.

**D3. Cell temperature rise (supporting, not scored as validation).** The chamber's airflow is not stated, so no
cooling coefficient can be set without fitting. KinematiK's still-air cell model (duct mode, no flow), driven by each
cell's measured current and HPPC resistance from the chamber's ambient thermocouple, is the least-cooled case and
should be conservative. Check: model peak rise not below the measured peak rise minus 1 K, for every cell. A failure
would mean the model under-predicts heating even with the least cooling it offers.

## Addendum 5 (2026-12-27T01:42Z, registered before any pressure-drop reference was generated)

The duct mode takes the airflow as an input and pushes all of it through the pack, however long or tight the pack is.
A fan's rated airflow is measured with nothing in front of it, so entering the rating makes the cells read too cool.
New `suspension/pack_fan.py`: the pressure drop of the cell bank, and the airflow where the fan's curve meets it.

### E1. Pressure drop of a cell bank (ht)

Model: Jakob's friction factor for flow across tube banks (Holman, Heat Transfer, chapter 6), in line and staggered,
on the speed in the gaps. Reference: `ht`'s `dP_Zukauskas` (Zukauskas' 1972 charts, a different correlation), air
properties from CoolProp at 30 °C.

Case: B1's bank (D = 21 mm, 70 mm long, 4 across), 6 and 20 rows along the flow, 27, 32 and 42 mm pitch both ways, in
line and staggered, at 5, 10, 20, 40 and 80 cfm: 60 points. The lowest flows are outside the range Jakob's fit is
stated for (about 5,000 to 40,000 on the gap speed) and are scored all the same, because small fans run there.

Limit: every point within 30 % of the reference. The charts are read by eye, so agreement closer than that means little.

### E2. Zukauskas' charts as the model, if E1 misses

If Jakob's form misses, the model becomes Zukauskas' charts themselves (the points digitized in `ht`, MIT). Then `ht`
is an implementation check, limit 2 %, and the miss is kept in the tests. Agreement with the same charts is not
evidence that they are right.

### E3. The operating point

The airflow must sit where the fan's pressure equals the pack's: residual under 0.1 % of the fan's highest pressure,
against an independent root finder (scipy) for each of the E1 banks with a 100 cfm, 150 Pa fan. More rows, or a
tighter pitch, must never raise the airflow.

None of this is a measured pack or a measured fan. Disclosure: before writing this, the two worked examples in the
docstring of `dP_Zukauskas` were seen; no KinematiK pressure drop existed to compare with them.

### Results (2026-12-27)

- **E1 missed.** Jakob's form is outside 30 % at 14 of the 60 points, by up to 73 %, each time with too much pressure. All
  14 are in line: every flow at 27 mm pitch, and the lowest flow at 32 and 42 mm. Kept in `e1_round1_kinematik.json` and a test.
- **E2 passes.** The model is now a table of Zukauskas' charts: within 1.7 % of `ht` at all 60 points (limit 2 %).
  Between the stored points it is within 4 % up to 2 diameters pitch and 8 % above that, at 84 further points that were
  not registered. By the rule above, this shows the table is right, not that the charts are.
- **E3 passes.** The airflow matches scipy's root for all 12 banks, the residual is under 0.1 %, and more rows or a
  tighter pitch never raise the airflow.

Not in the registration: `ht` reads its in-line chart whenever the two pitches are equal, so the staggered banks were
asked for with one pitch a millionth larger. The charts stop at 1.25 diameters (26.25 mm for a 21 mm can); below that the
pressure is extrapolated, has no benchmark, and the app says so.

## Addendum 6 (2026-12-27T20:53Z, registered before any reference below was generated)

Two things are missing from addendum 5. A fan with only two datasheet numbers gets a straight line for its curve, and
real fans often fall below it. And all of the air is sent between the cells, while in a real pack part of it takes any
open channel beside or between the blocks, so the cells read too cool.

Model: every path between the inlet and the outlet sees the same pressure, and the fan's curve is read at the sum of
their airflows. An open channel is a smooth rectangular duct as long as the bank and as high as the cells: laminar
friction for its aspect ratio (Shah and London) up to Re 2,300, Blasius above, and the same 1.5 inlet and outlet loss.

### F1. How the air splits between the cells and open channels

Reference: scipy's root finder on the same balance, with the channel's friction from an exact series solution of
laminar flow in a rectangle and from `fluids` (Colebrook, smooth) in turbulent flow. The cells' pressure drop is
addendum 5's and is not tested again here.

Case: the 12 banks of E1, each with two channels 2, 5, 10 or 20 mm wide, and the 100 cfm, 150 Pa fan: 48 points.

Limits: airflow between the cells within 3 %, airflow through the channels within 5 %, at every point. The parts must
add up to what the fan delivers, no channel must give addendum 5's answer, and a wider channel must never give the
cells more air.

### F2. A full fan curve

The airflow must match scipy's root on curves entered as points, within 0.1 %. Some fans' curves rise again before
they fall, so the pack can meet them more than once. Then the lowest airflow is given, with a warning.

None of this is a measured pack or a measured fan. The channel is smooth and does not cool the cells beside it.

### Results (2026-12-27)

- **F1 passes.** At all 48 points the airflow between the cells is within 0.5 % of the reference (limit 3 %) and the
  airflow through the channels within 1.3 % (limit 5 %). The parts add up, no channel gives addendum 5's answer, and a
  wider channel never gives the cells more air.
- **F2 passes.** The airflow matches scipy's root on two entered curves, with and without channels. A curve that meets
  the pack more than once gives the lowest airflow and a warning.

Not in the registration: the fan's pressures are now scaled with the density of the air it moves, since datasheet
curves are for 20 °C. In 35 °C air that takes about 1 cfm from the app's default pack. A channel lined with cells is
rougher than the smooth one here, so it would carry somewhat less air than this gives.
