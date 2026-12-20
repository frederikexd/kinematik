# Where to trust KinematiK

A short guide for a team deciding which numbers to use as they are, which to treat as a first estimate, and which to
check another way first. It follows the evidence in [BENCHMARK.md](../BENCHMARK.md) and the README's blind-test table;
when those change, this page changes with them.

**How to read it.** *Matches other tools* means the maths agrees with established solvers on the same inputs. *Tested
on hardware* means a prediction was compared with something measured. *Blind* means the prediction was pushed before
the measurement was read. Matching other tools shows the sums are right, not that a real car behaves that way.

## Use as they are

| Area | Why |
|---|---|
| Suspension geometry: camber, toe, caster, kingpin, scrub and motion ratio through travel and steer | Within 0.00003° of Adams View on the same hardpoints, and checked against Simscape, Chrono and Lotus. Camber tested on two measured 1:5 models: static and bump within 0.5°, rebound off by 0.6° and 1.1° (the MacPherson blind; the double wishbone's registration reached GitHub with its result, so it is listed apart). An independent solve of a test bench's published points gives the same wheel path, steer and camber |
| Link and pickup forces from a given wheel load | Matches an independent solve to 0.02 N; the tie-rod force checks by hand ([HAND_CHECK_LINK_LOADS.md](HAND_CHECK_LINK_LOADS.md)). A team's strain-gauge test is registered and waiting |
| Board import and copper resistance | Reads boards as KiCad and Altium do; net resistance against SPICE, misses published |
| Frame stiffness as a model | Matches OpenSees and Ansys verification problems |

The inputs decide the answer: a force is only as good as the wheel load given, and a frame's stiffness only as good as
its joints. A built frame is softer than its model.

## Use for comparing options, not for absolute numbers

| Area | What the evidence shows |
|---|---|
| Acceleration with different gearings on one car | Blind on one car's runs: the order of three final drives right, every time 7.5 to 10.1 % slow ([result](../fsae_suspension/benchmarks/published_waikato_accel/RESULTS.md)). Blind on a second car, an EV: about 35 % fast ([result](../fsae_suspension/benchmarks/published_polito_sc18_accel/RESULTS.md)). So the absolute time can miss either way; compare setups, don't quote the time. The FS results ledger, a hindcast: acceleration 7.1 % and skidpad 4.8 % mean error |
| Underfloor and diffuser designs | Ranks designs right in 91 % of pairs against a measured body, but the downforce is 6 to 47 times too high: confirm any number with CFD or a tunnel |
| Wings | Blind on 52 wind-tunnel wings: 20 hits, 17 partials, 15 misses. Flat plates match (within 8 %); wings with airfoil sections read high, by a median of about 4 % at 3 to 4 million Reynolds number (TN 1270) and 10 % at about 1 million (TN 2445), up to about 20 %. A section-slope correction is available but was not judged better blind ([note](case-studies/section-slope-reynolds.md)). Free air only: a wing in ground effect fails |

## Check another way before relying on the number

| Area | Why |
|---|---|
| Coolant temperature over a run | Blind on one team's run: two misses, 11.6 K too hot at the peak (the safe side). The motor's held heat can now be modelled; not yet tested blind |
| Radiator heat rejection from a rating | Against two measured radiators: misses narrowly, worst 11.4 %, with a fixed rating on the unsafe side at low air speed. Use the flow-scaled rating |
| Brake rotor cooling | Blind on a pin-vented disc: within 17 % at all 16 points. On a curved-vane vented disc, about half the measured convection, so temperatures read high (the safe side); an FSAE rotor on track misses. Give a vented rotor its wetted area ([case study](case-studies/vented-rotor-misses.md)). The rotor design optimiser in `brakes.py` used a convection surrogate 1.5 to 2.7 times the on-car coefficient until 2026-12-20, reading rotors too cool; it now uses the on-car coefficient ([review](PHYSICS_REVIEW.md)) |
| Pack temperature | 56 to 83 % low out of the box against a measured pack; within 8 % once calibrated to the cell. Calibrate first |
| Wide PCB traces near their current limit | Blind against IPC-2152's worst-case chart: KinematiK's IPC-2221 equation allows more current, up to twice as much on wide traces at low rises. The IPC-2152 warning flags those traces; it is fitted to that chart, not yet validated |
| Lap time | Matches TUM's simulator, not tested against a measured lap |

## Not compared with a measurement yet

Brake bias and lock-up, harness voltage drop, and suspension compliance are checked against other tools or published
worked examples only. The third element between the rockers is checked against hand-written rotation and its own
stored energy, not yet against a team's layout or a measured car. The ISO 7401 step steer and sine sweep are checked against
independent integration and closed-form results, not yet against a logged step or sweep. The braking-in-a-turn model (four wheels, toe compliance under braking and side force) matches the linear single-track model at small steer, rigid and compliant, but has not been checked against a logged braking-in-a-turn run. The integration ledger (bookkeeping across subsystems) has no outside check at all. Use them to
organise and compare, and check any number that matters.

## What would move a row up

A blind test on a team's own measurement, registered before the data is read. The next ones are prepared:
Manchester's strain-gauged links, a second Nottingham coolant run ([template](../fsae_suspension/benchmarks/team_cooling_trace/NEXT_RUN_TEMPLATE.md)),
and another car's acceleration runs ([template](../fsae_suspension/benchmarks/published_waikato_accel/NEXT_TEST_TEMPLATE.md)).
If you have a measurement KinematiK could predict, see [RUN_A_CHECK.md](RUN_A_CHECK.md).
