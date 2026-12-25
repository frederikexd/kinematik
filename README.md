<!--
  KinematiK: Formula Student / Formula Student EV pre-validation platform
  Copyright (c) 2026 Frederik Thio. AGPL-3.0.
-->

# KinematiK

[![tests](https://github.com/frederikexd/kinematik/actions/workflows/tests.yml/badge.svg?branch=main)](https://github.com/frederikexd/kinematik/actions/workflows/tests.yml)
[![CodeQL](https://github.com/frederikexd/kinematik/actions/workflows/codeql.yml/badge.svg?branch=main)](https://github.com/frederikexd/kinematik/actions/workflows/codeql.yml)
[![security](https://github.com/frederikexd/kinematik/actions/workflows/security.yml/badge.svg?branch=main)](https://github.com/frederikexd/kinematik/actions/workflows/security.yml)
[![lint](https://github.com/frederikexd/kinematik/actions/workflows/lint.yml/badge.svg?branch=main&event=push)](https://github.com/frederikexd/kinematik/actions/workflows/lint.yml)
[![reproduce](https://github.com/frederikexd/kinematik/actions/workflows/reproduce.yml/badge.svg?branch=main&event=push)](https://github.com/frederikexd/kinematik/actions/workflows/reproduce.yml)
[![mutation](https://github.com/frederikexd/kinematik/actions/workflows/mutation.yml/badge.svg?branch=main)](https://github.com/frederikexd/kinematik/actions/workflows/mutation.yml)
[![DOI](https://zenodo.org/badge/1264704197.svg)](https://doi.org/10.5281/zenodo.23450788)

Checks a Formula Student car's design before it is built: suspension geometry and loads, harness wiring against the
ECU, and circuit boards before first power-up, so the hours on the bench and in CAD go to the parts most likely to be
wrong. It does not replace testing afterwards ([Known limitations](#known-limitations)).

**[Open the app](https://kinematik-ijzpvutb92x7n3yzo7sdqc.streamlit.app/)** · free for student teams · no install ·
open source ([AGPL-3.0](#license))

Rather send your files? **[Run a check with KinematiK](docs/RUN_A_CHECK.md)**: what to send for each check, what
comes back, and how your files are handled.

**Contents:** [What it found on real cars](#what-it-has-found-on-real-cars) · [In 30 seconds](#in-30-seconds) ·
[Screenshots](#screenshots) · [How it is tested](#how-it-is-tested) ·
[What it does, and how far it is proven](#what-it-does-and-how-far-it-is-proven) ·
[How far to trust each part](#how-far-to-trust-each-part) · [Blind tests](#blind-tests) · [Run it locally](#run-it-locally) ·
[Check a board offline](#check-a-board-offline) · [Known limitations](#known-limitations) ·
[Acknowledgments](#acknowledgments) · [Contributing](#contributing) · [License](#license)

## What it has found on real cars

- **Calvin Racing.** Checked the team's PE3 ECU tune against three harness wiring tables before power-up. Every wired
  pin matched; it flagged a fan relay whose coil was fed through another relay's output, which the team plans to move
  ([case study](docs/case-studies/calvin-harness-ecu.md)).
- **BCU Racing.** Explained why a rocker mount bulged the chassis: the mount carries a bending couple, and the 1 mm
  aluminium sheet could not take the pull. The team has since reinforced the area. This explains a known failure after
  the fact; it was not a blind prediction ([case study](docs/case-studies/bcu-rocker-mount.md)).
- **University of Nottingham Racing.** A blind prediction of coolant temperature on a logged track run, registered before the log was
  seen, missed: a peak of 28.8 °C predicted against 17.1 °C logged. The miss showed less heat reaching the coolant and
  a stronger radiator than modelled ([case study](docs/case-studies/uon-cooling-blind-miss.md)).
- **Manchester Stinger Motorsports.** Link loads predicted and registered before the team's strain-gauge testing;
  the comparison follows the test ([registration](fsae_suspension/benchmarks/team_gauged_links/REGISTRATION.md)).
- **Knights Racing Formula SAE (University of Central Florida).** Brake rotor temperatures predicted and registered
  before the team's first session on its new rotors; the comparison follows the session
  ([registration](fsae_suspension/benchmarks/team_brake_rotor/REGISTRATION.md)).
- **Cordoba Racing Team.** Checked from its core size whether a radiator with no supplier rating could reject a 32 kW
  target: probably not at the design point (about 23 to 24 kW), with the air flow through the core the largest
  uncertainty. A design check before the build, not a validation
  ([case study](docs/case-studies/cordoba-radiator-design-check.md)).

## In 30 seconds

- **What it is.** A free, open-source design checker for Formula Student cars: suspension, aero, brakes, cooling,
  accumulator, chassis, wiring and circuit boards, run before parts are made.
- **How it is tested.** Blind predictions pushed to GitHub before the measurements were read: 22 hits, 17 partials and
  25 misses so far on a 1:5 scale suspension model, 52 wind-tunnel wings and three cars' logged runs, all published;
  a brake-disc test passed and a circuit-board chart test missed. One script checks every test against the git history
  ([BLIND_TESTS.md](BLIND_TESTS.md)). Six Formula Student teams have shared data for checks or blind tests
  ([above](#what-it-has-found-on-real-cars)).
- **Where it stops.** Every test so far was scored by the author, and the suspension has not been checked against an
  instrumented car or a K&C rig ([Known limitations](#known-limitations)).

**Checking the claims?** Start with [BLIND_TESTS.md](BLIND_TESTS.md), then the full record in
[docs/EVIDENCE.md](docs/EVIDENCE.md): every benchmark, every miss and what it led to, and a check you can do by hand.

## Screenshots

Kinematic sweeps from the live hardpoints:

![Camber, bump steer, scrub and caster against wheel travel](docs/screenshots/kinematics-sweeps.png)

InverseGenesis, the inverse synthesis: state the curves, get buildable pickups:

![InverseGenesis set-up](docs/screenshots/inversegenesis.png)

Integration tools, where every subsystem's numbers meet:

![Integration tools](docs/screenshots/integration-tools.png)

## How it is tested

- **Blind, against measurements.** Predictions pushed to GitHub before the data were read, pass limits set in the same
  commit: 22 hits, 17 partials and 25 misses on a 1:5 scale suspension model, fifty-two wind-tunnel wings, a team's
  logged track run and two cars' logged acceleration runs. On a published spin-rig test of a pin-vented disc,
  registered with only its abstract seen, KinematiK's convection passed 16 of 16 points and a vented-disc model fitted
  on another disc missed all 16. Five more are registered and waiting for their data: one
  team's strain-gauge test, another's rotor temperature session, two teams' radiators and a parked-rotor cooling run
  ([table](docs/EVIDENCE.md#blind-tests-against-measured-data)).
- **Against established solvers.** Suspension angles within 0.00003° of Adams View over ±25 mm of wheel travel, and link
  forces within 0.0009 N across three corners and four load cases, with pass limits written down before the runs.
  These are solver-agreement results, not measured-car accuracy.
- **Misses are published,** including two Lotus SHARK studies, MathWorks' K&C rig and 11 of 39 metrics in a blind
  powertrain test ([what missed](docs/EVIDENCE.md#what-missed)).
- **What a miss led to.** Thirteen of 28 wings in one wind-tunnel report missed, all reading high, while its flat
  plates did not: the model gives every airfoil section a thin plate's lift slope. A correction raised the hits on the 45 wings already scored from 16
  to 26, but those results had been seen, so the next blind test was registered with both models. The corrected one
  was not better by the rule set beforehand, and that verdict stands
  ([details](fsae_suspension/benchmarks/published_naca_tn1270/RESULTS.md)).

## What it does, and how far it is proven

Each subsystem with its maturity, what it has been benchmarked against, and what it cannot do. Every number in full:
[maturity table](docs/EVIDENCE.md#what-it-does-maturity-of-each-subsystem) and
[benchmark highlights](docs/EVIDENCE.md#benchmark-highlights). Full feature list: [FEATURES.md](FEATURES.md).

- **Suspension: most benchmarked.** A 3D constraint solver for double wishbone, MacPherson, multi-link and solid
  axle: camber gain, bump steer, roll-center migration, load transfer, motion ratios, link and pickup forces. It can
  correct and synthesize geometry for part design and setup decisions within the vehicle's operating range.
  *Benchmarks:* Adams View, Simscape, Chrono and Lotus; load transfer against OpenSees, tyre forces against MFeval;
  camber blind-tested against a measured 1:5 scale model (static and jounce within 0.5°, rebound missed by up to 1.1°).
  *Cannot:* the kinematics and pickup loads assume rigid links; the Compliance tab adds link, joint and pickup
  stiffness, checked against two independent solvers but not yet against a measured K&C test. The step-steer response
  is a linear model, not checked against a car, and absolute grip depends on the tire data you load. Whole-car results use a separate rear corner once you enter one.
- **Aero: benchmarked for prevalidation.** Underfloor duct model, vortex lattice for wings, source-panel method for
  bluff bodies. Upload an STL, get a ride-height sweep. *Benchmarks:* a wing in ground effect failed twice, then came within 9 %
  of a wind tunnel above about h/c 0.3 once its section profile is given (added after the misses, so not blind); lift
  slope blind-tested against 52 wind-tunnel wings (20 hits, 17 partials, 15 misses; airfoil sections read
  high). *Cannot:* the underfloor model (new, fitted on one wind-tunnel body) compares floors, but its downforce is not
  to be quoted: tested on others it hit 1 of 3 held-out points and 0 of 7 blind ones, and after a fix it still reads 3 to 7
  times high on a small model car ([result](fsae_suspension/benchmarks/underfloor_open/RESULTS.md)). Confirm it with CFD
  or a tunnel. Neither model shows the loss of downforce right at the ground. No whole-car comparison.
- **Brakes: partly benchmarked.** Bias, lock-up, hydraulic sizing, rotor thermal and fade. *Benchmarks:* torque and
  the rotor solver against published examples and Ansys; rotor cooling taken from one measured FSAE car (fitted to it, so not an independent test); a blind
  pin-vented disc, 16 of 16 points; rotor temperature against a railway dyno, one stop just misses. *Cannot:*
  a curved-vane vented disc (Lotus Elise) read about half its measured cooling, and without the fit the FSAE car's rotor
  cooling missed on track, from 24 % low to 94 % high.
- **Cooling: partly benchmarked.** Radiator rating, heat load and coolant temperature. *Benchmarks:* the exact crossflow
  exchanger solution; a fixed radiator rating narrowly missed on two measured radiators (worst 11.4 %, limit 10 %);
  the rating scaled with air flow, added after that, was within 7.6 % on a third one held back for a blind check. Two
  teams' radiators are predicted and registered, waiting for their measurements. *Cannot:* coolant temperature on track, blind,
  missed (28.8 °C predicted, 17.1 °C logged), so do not rely on it. A fixed rating reads too good at low air speed; use
  the flow-scaled one.
- **Accumulator: partly benchmarked.** Cell sizing, pack topology, FSAE-EV rules checks, thermal model.
  *Benchmarks:* pack electrics and thermal model against PyBaMM, liionpack and ngspice. *Cannot:* out of the box, pack
  temperature reads 56 to 83 % low against a measured air-cooled pack; calibrated to the cell it matched held-out
  charge rates within 8 %, so calibrate before quoting temperatures. The even parallel-cell split misses 52 of 54
  measured modules.
- **Chassis: benchmarked against other tools.** Frame graph with triangulation and load-path audit, bracket factor of
  safety, weight and CG ledger, and suspension-derived pickup loads as inputs to chassis design. *Benchmarks:*
  whole-frame torsion and the frame solver against OpenSees and Ansys verification problems; bracket bending against
  commercial solvers; welds, bolted joints, bearing and tear-out against Shigley and AISC; pickup loads against Adams
  View and an independent static solver. *Cannot:* nothing against a measured frame (a built frame is softer: joints,
  tabs, bends). The audit and bracket checks are early screening, not a full chassis structural analysis.
- **Electrics: benchmarked.** Import a routed board (KiCad, Altium) and check current capacity, voltage drop,
  clearance and impedance; check a harness's wiring tables against the ECU tune (Performance Electronics PE3).
  *Benchmarks:* board reading against KiCad and Altium, resistance against SPICE; the harness check tested on one
  team's car ([Calvin Racing](docs/case-studies/calvin-harness-ecu.md)). *Cannot:* it reads the copper and the gaps
  from the board file, so it cannot see whether a bridge formed, a part is missing or rotated, or a signal is wrong.
  Its trace current limits are optimistic against IPC-2152 (a blind miss).
- **Powertrain: benchmarked.** Predicted event performance across motor architectures; flags configurations over
  modeled fuse limits. *Benchmarks:* FASTSim, GT-SUITE studies and a blind MathWorks model; lap time against TUM's
  simulator; engine heat within the measured range of one engine; a Formula SAE engine missed by 34 % and passes
  only since the default changed (not blind). *Cannot:* standing starts, blind against two cars, missed (one
  7.5 to 10.1 % slow with the order of three gearings right, the other about 35 % fast); lap time not compared with a
  real car.
- **Integration: early.** Every subsystem declares mass, CG, torque, heat and load into one ledger: change a number,
  see which other subsystems it moves. Bookkeeping only. *Benchmarks:* mass and centre of
  gravity against a published Formula SAE car and OpenSees; its pass/fail rules have no outside check.

Each subsystem except Integration can export a DXF, such as an upright plate, a rotor or a radiator core, that opens in
SolidWorks as a 2D sketch.

## How far to trust each part

Its parts are not equally proven. "Established tools" means agreement with Adams, ANSYS, OpenSees and similar on the
same inputs: it shows the equations are solved right, not that they describe a real car. Only measurements show that.
What each result is good for:

| Area | Use it for |
|---|---|
| Suspension kinematics | Geometry and setup decisions. The strongest part |
| Suspension loads, compliance | Static loads; compliance unmeasured |
| Tyres | Only as good as the tyre data you load; the default tyre is synthetic |
| Launch, lap time | Comparing setups, not absolute times |
| Powertrain energy | Energy, efficiency, gearing |
| Wings (vortex lattice) | Lift slope of a plan form in free air. Not absolute downforce near the ground |
| Underfloor, bodies (panel method) | Ranking designs; not downforce numbers |
| Cooling | Radiator rating, roughly; not loop temperature |
| Brake thermal | Solid and low-pumping discs |
| Brake hydraulics, pedal box | Forces and pressures |
| Frame, brackets, bolts, welds | Early screening, not full structural analysis |
| Accumulator | Electrical behaviour; calibrate before trusting cell temperatures |
| PCB traces | Treat current limits as optimistic |
| Input checks | Catching typos before they cost a run |

The evidence behind each row, against tools and against measurements:
[the full table](docs/EVIDENCE.md#how-far-to-trust-each-part-full-table). Sorted by what to use as is and what to
check first: [docs/WHERE_TO_TRUST_IT.md](docs/WHERE_TO_TRUST_IT.md).

## Blind tests

Each prediction is committed and pushed to GitHub before the measurements are read, with its pass bands set in the
same commit; the verdicts stand as registered, misses included. [BLIND_TESTS.md](BLIND_TESTS.md) lists all 24
registered tests, including those waiting for data, and `python fsae_suspension/scripts/verify_blind_tests.py` checks
each against the git history on a full clone. How the next ones are chosen: [docs/TEST_SELECTION.md](docs/TEST_SELECTION.md).
Every test so far was scored by the author. Every result, the misses and what they led to, and a check you can do by
hand: [docs/EVIDENCE.md](docs/EVIDENCE.md).

## Run it locally

To keep your car's data on your own computer, run it in private mode:

```bash
git clone https://github.com/frederikexd/kinematik.git
cd kinematik/fsae_suspension
pip install -r requirements.txt -e .
kinematik-local
```

Private mode serves the app to this computer only and keeps projects in a local file. Accounts, usage analytics, web
fonts and Streamlit's own usage statistics are off. The app also refuses every network connection and name lookup that
is not for this computer, and ignores proxy settings, so nothing you enter or upload is sent anywhere.
`tests/test_private_mode.py` runs the whole app with that guard on and checks that it never tries.

To run it the ordinary way instead, from `kinematik`: `pip install -r requirements.txt`, then
`streamlit run fsae_suspension/streamlit_app.py`.

Python 3.12 or newer. The hosted app needs no install.

To re-run the benchmarks: [docs/EVIDENCE.md](docs/EVIDENCE.md#re-run-the-benchmarks).

## Check a board offline

This command checks declared loads and current-carrying paths. It does not look for solder bridges: for a shortlist of
places to inspect, use PCB Doctor's "Before first power-up" panel in the app.

No upload, no account: the check runs on your machine and writes a report another engineer can reproduce from the
same two files (both are hashed in the report).

```bash
cd kinematik/fsae_suspension
pip install -e .
kinematik-check my_board.kicad_pcb --loads loads.csv --report report.md --json report.json
```

`loads.csv` is what the powertrain or systems side declares, one row per powered net:

```csv
net,current_a,voltage_v,owner
STATOR_PWR,25,12,powertrain
```

It checks each declared current against the fuses, traces and copper that carry it, flags declared loads that are
not on the board and board nets nobody declared, and states the evidence behind every result. Exit status is 1 on
any FAIL (or WARN with `--fail-on warning`), so it can gate a CI run. KiCad and Altium boards.

## Known limitations

- **Pre-validation, not correlation.** KinematiK checks designs before there is a car. Its comparisons test
  implementation and agreement on specified cases (above); they do not establish accuracy on a real vehicle. It is not a substitute for test data
  once a car exists: treat every number as a starting point for your own test day.
- **Not correlated with a measured car.** The suspension has not been compared with an instrumented car or a K&C rig.
  The blind tests on whole cars (a team's logged coolant run, two cars' logged acceleration runs) all missed; the other
  measured comparisons are parts: a hand-measured 1:5 scale model, wind-tunnel wings, radiators, brake discs, a pack.
  Agreement with Adams View, Simscape and Chrono supports implementation correctness for the tested cases; it does
  not establish agreement with a real car.
- **Powertrain heat and lap time.** Pack and motor heat are over-predicted by 3.5–14 % against Simscape; lap
  time has not been compared with a real car; a Formula Student engine's fuel map has no open reference, and its
  coolant heat one, which the default missed by 34 % and passes only since it was changed (not blind). Wrong inputs that still look like a believable car (a driver left out of the mass, an
  efficiency off by a dropped digit) are not caught by the entry checks.
- **Synthetic default tire.** Load your own Magic Formula coefficients for absolute grip numbers.
- **Quasi-static and lumped models.** Lap time, load transfer and the thermal models give trends, not transients.
- **Inviscid aero.** The panel method matches a sphere in potential flow (Cp minimum −1.248 against −1.250), and the
  vortex lattice lands 7 % under lifting-line theory and within 0.1 % of an independent lattice on a rectangular AR 8
  wing. Neither sees separation or stall.
  Compare designs at matched settings rather than quoting one absolute figure.
- **Brackets are screened, not simulated.** Bolt bearing, tear-out and weld throat are hand calculations, checked
  against Shigley's and AISC's published solutions but not against FEA or a test, and a fully fixed root sees more
  stress than the hand value.
- **Not peer reviewed yet.** The manuscript has had technical reviews from industry engineers, credited in its acknowledgments, and is being prepared for journal submission.
- **One author.** That is why the published numbers have scripts that re-run them (472 of the 499 claims in the paper and
  its supplement are recomputed in CI; 27 need CAD files not in the repo), and why the checks run weekly in CI.

## Acknowledgments

- Dan Jones (Chief Judge at Formula Student) reviewed the judge summary output; at his suggestion, the judge's likely
  questions and the limits of the pre-validation moved to a separate design-review notes report.
- SIT Racing (Singapore Institute of Technology) re-ran a published InverseGenesis design run (front_v11_final) from the
  public code and reported the result.
- Daivik Tulsee (UP Formula Student, University of Pretoria) checked KinematiK's load distribution and downforce targets
  against his own calculations, which agreed, and his testing of the aero solvers led to the vortex-lattice solver for
  wings, the half-resolution grid check, and lower memory use.
- Nicholas Stroobosscher (President) and Jonathan Hipple (Electrical Co-Lead), Calvin Racing (Calvin University
  Formula SAE), shared their PE3 tune and harness wiring tables, and Nicholas's feedback shaped the ECU pin check
  ([case study](docs/case-studies/calvin-harness-ecu.md)). Performance Electronics support confirmed how output names
  are read from the tune and recommended the Output Diagnostics step.
- Omar Mia (Suspension Lead), BCU Racing, shared the team's front suspension points and photos of a rocker mount that bulged the
  chassis at scrutineering, and his reading of the rocker shaped the rocker mount check
  ([case study](docs/case-studies/bcu-rocker-mount.md)).
- Echo Newbery (Cooling Lead), University of Nottingham Racing, shared a logged run's power and speed trace and radiator details, held the coolant temperatures back for a blind test, and checked the comparison
  ([case study](docs/case-studies/uon-cooling-blind-miss.md)).
- Sam Burnell (Mechanical Lead), Manchester Stinger Motorsports (University of Manchester), shared the team's suspension geometry, setup
  and damper data for link-load predictions that were registered before the team's strain-gauge testing
  ([registration](fsae_suspension/benchmarks/team_gauged_links/REGISTRATION.md)).
- Anthony Patton (Brakes Lead), Knights Racing Formula SAE (University of Central Florida), shared the team's new
  rotor, pad and IR sensor details for a rotor temperature prediction registered before the team's session
  ([registration](fsae_suspension/benchmarks/team_brake_rotor/REGISTRATION.md)).
- Ignacio Herrera Luna (Head of Powertrain), Cordoba Racing Team, shared the team's radiator and cooling design point, and his question led to the radiator design check ([case study](docs/case-studies/cordoba-radiator-design-check.md)).
- Marcos Alberto di Moisé (co-founder of Arts & Métiers Racing Team, former Head of Vehicle Dynamics at Cheetah
  Racing FSAE, and Formula Student design judge) suggested ISO 7401-style step steer and sine sweep analysis with K&C
  inputs, and his review of the compliance model led to the braking-in-a-turn model with toe compliance at each wheel.
- Jack Chester, MEng ACGI AMIMechE, Technical Manager at Procter & Chester (Measurements) Ltd (PCM), reviewed the
  measurement side of an earlier draft of the methodology paper, and his review shaped the gauged-link design module
  ([PCM Formula Student support](https://www.pcm-uk.com/about/formula-student)).
- Kyle Streuter (PFC Brakes) suggested the effusivity-based heat split between rotor and pads, the parked-rotor
  blower case and the surface-layer mass, and named vane and natural convection as the model's biggest uncertainties.

Acknowledgment records feedback received and does not imply endorsement.

## Contributing

See [CONTRIBUTING.md](CONTRIBUTING.md). Issues and pull requests welcome. Deployment and database notes are in
[DEPLOY.md](DEPLOY.md); release history is in [CHANGELOG.md](CHANGELOG.md).

## License

AGPL-3.0. Original work of Frederik Thio. © 2026

In practice: anyone may use and modify KinematiK, including commercially. A modified version offered to others,
including over a network, must publish its source under the same license. This is a summary, not legal advice; the
[license text](LICENSE) governs.
