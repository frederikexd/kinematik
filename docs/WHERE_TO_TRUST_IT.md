# Where to trust KinematiK

Which numbers to use as they are, which only to compare options, and which to check another way first. Every row
comes from a published test, misses included. The details are in [BENCHMARK.md](../BENCHMARK.md) and
[BLIND_TESTS.md](../BLIND_TESTS.md); when those change, this page changes with them.

Three kinds of evidence appear below:

- **Matches other tools:** the same answer as established solvers on the same inputs. This shows the maths is right,
  not that a real car behaves that way.
- **Tested on hardware:** compared with something measured.
- **Blind:** the prediction was published before the measurement was read.

## 1. Use as they are

| Area | Evidence |
|---|---|
| Suspension geometry: camber, toe, caster, kingpin, scrub and motion ratio through travel and steer | Matches Adams View within 0.00003°, and Simscape, Chrono and Lotus. On two measured 1:5 models (one blind): static and bump camber within 0.5°, rebound off by 0.6° and 1.1°. An independent solve of a published test bench gives the same wheel path, steer and camber |
| Link and pickup forces from a given wheel load | Matches an independent solve within 0.02 N, and the tie-rod force checks by hand ([hand check](HAND_CHECK_LINK_LOADS.md)). A team's strain-gauge test is registered and waiting |
| Board import and copper resistance | Reads boards as KiCad and Altium do. Net resistance matches SPICE, misses published |
| Frame stiffness as a model | Matches OpenSees and Ansys verification problems |

Each answer is only as good as its inputs: a force as good as the wheel load given, a frame's stiffness as good as its
joints. A built frame is softer than its model.

## 2. Use to compare options, not for absolute numbers

| Area | Evidence |
|---|---|
| Acceleration with different gearings | Blind on two cars. On one, every time 7.5 to 10.1 % slow, but the three final drives in the right order ([result](../fsae_suspension/benchmarks/published_waikato_accel/RESULTS.md)). On the other, an EV, about 35 % fast ([result](../fsae_suspension/benchmarks/published_polito_sc18_accel/RESULTS.md)). Compare setups; don't quote the time. A hindcast on FS results: acceleration 7.1 % and skidpad 4.8 % mean error |
| Underfloor and diffuser designs | A new model, fitted on one wind-tunnel body (within 20 %, 33 of 34 design pairs in the right order). Tested on others: 1 of 3 held-out points and 0 of 7 blind points within 30 %. After a fix, 4 of the 6 wind-tunnel points are within 10 %, but three of those led to the fix, and a small model car still reads 3 to 7 times high ([result](../fsae_suspension/benchmarks/underfloor_open/RESULTS.md)). Confirm any number with CFD or a tunnel |
| Wings | Blind on 52 wind-tunnel wings: 20 hits, 17 partials, 15 misses. Flat plates within 8 %. Airfoil sections read high: a median of about 4 % at 3 to 4 million Reynolds number and 10 % at about 1 million, up to about 20 % ([note](case-studies/section-slope-reynolds.md)). Free air only: a wing in ground effect fails |

## 3. Check another way before relying on the number

| Area | Evidence |
|---|---|
| Coolant temperature over a run | Blind on one team's run: two misses, the peak 11.6 K too hot (the safe side). The motor's stored heat can now be modelled, but not yet tested blind |
| Radiator from its dimensions | Two blind misses: 38 to 49 % too low on the air side of a published plain-finned core, and 1.35 to 2.7 times the measured heat on a team's bench. Louvered fins were 24 % too low to 94 % too high against 18 published heat exchangers. Use it only to rule out clear cases |
| Radiator at other air flows, from one measured or supplier-tested point | Blind on a published louvered radiator: 3 of 3 points within 10 %, at half to twice the measured air flow. Open check on 20 measured heat exchangers: within 20 % for 89 % of predictions, 39 % off at worst. Not yet tested on a car |
| Radiator at other air flows, from two points at least 1.5 times apart | Open check on the same 20: within 10 % for 99 % of predictions. Blind on one published car radiator: 6 of 6 runs within 5 %, at air speeds up to 2.2 m/s. Open check on a road car driving at 42 to 100 km/h: within 12 % from two road points, within 16 % from two wind tunnel points, mostly too high. The best way to use it, but measure the air speed through the core. Not yet tested on a Formula Student car |
| Radiator pressure drop on the air side, for CFD | Open check on 15 published louvered cores: all 190 points between 0.7 and 1.4 times the result. One plain core, 3 points, within 6 %. Fins denser than 1.4 mm are not checked. A supplier's curve is better |
| Radiator heat rejection from a rating | Against two measured radiators: worst miss 11.4 %. A fixed rating is on the unsafe side at low air speed, so use the flow-scaled rating |
| Brake rotor cooling | Blind on a pin-vented disc: within 17 % at all 16 points. On a curved-vane disc, about half the measured convection, so temperatures read high (the safe side). An FSAE rotor on track misses. Give a vented rotor its wetted area ([case study](case-studies/vented-rotor-misses.md)). The rotor design optimiser in `brakes.py` read rotors too cool until 2026-12-20; it now uses the on-car coefficient ([review](PHYSICS_REVIEW.md)) |
| Pack temperature | 56 to 83 % low out of the box against a measured pack; within 8 % once calibrated to the cell. Calibrate first |
| Cell temperature for the rest of a run, from a log of its first part | Practiced on one lab cell: the range held in 16 of 16 cases with air at 10 °C or warmer and a load 0.5 to 2 times the first part's; often wrong outside that. Blind on one race car: a partial, 41 °C measured and 38.6 °C predicted, every reading inside the range. Plan with the top of the range |
| Motor temperature for the rest of a run, from a log of its first part | Blind on one race car: a hit, 57.5 °C measured and 59.0 °C predicted. Up to 15 °C too low in the first minutes after a stop. Tested once, at 1.4 times the first part's load |
| Wide PCB traces near their current limit | PCB Doctor uses IPC-2221 where a copper plane lies under the net, and a limit for bare boards elsewhere: within 20 % of IPC-2152's 68 chart points, at most 15 % too much current. Traces typed into the ledger still use IPC-2221, which allows up to twice the chart's current on wide traces at low rises; an IPC-2152 warning flags those |
| Lap time | Matches TUM's simulator; not tested against a measured lap |

## 4. Not compared with a measurement yet

- Brake bias and lock-up, harness voltage drop, and suspension compliance: checked against other tools or published
  worked examples only.
- The third element between the rockers: matches an OpenSees model of both corners within 0.01 mm of element length and
  0.02 % of wheel rate. Its first run missed (motion ratio up to 3.6 % high, wheel rate up to 7.2 %) and led to a fix on
  2026-12-22 ([runs](../fsae_suspension/benchmarks/third_element_opensees)).
- ISO 7401 step steer and sine sweep: the yaw response matches python-control, ngspice and Octave within 0.0001°.
- Braking in a turn (four wheels, toe compliance under braking and side force): matches the single-track model at small
  steer, and the same equations solved in MuJoCo, Pinocchio and Octave within 0.01 %; no logged run yet.
- The integration ledger (bookkeeping across subsystems): total mass and centre of gravity match a published Formula SAE
  car and OpenSees ([run](../fsae_suspension/benchmarks/ledger_mass_cg)). Its pass/fail rules (space, airflow, LV power,
  torque, mount loads) compare declared numbers: SQLite, pandas and Octave give the same 4,200 verdicts on 300 random
  cars. The thresholds are KinematiK's own.

Use these to organise and compare, and check any number that matters.

## What moves a row up

A blind test on a team's own measurement, registered before the data is read. The next ones are prepared: Manchester's
strain-gauged links, a second Nottingham coolant run ([template](../fsae_suspension/benchmarks/team_cooling_trace/NEXT_RUN_TEMPLATE.md)),
and another car's acceleration runs ([template](../fsae_suspension/benchmarks/published_waikato_accel/NEXT_TEST_TEMPLATE.md)).
If you have a measurement KinematiK could predict, see [RUN_A_CHECK.md](RUN_A_CHECK.md).
