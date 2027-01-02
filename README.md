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

**Contents:** [What it found with real teams](#what-it-has-found-with-real-teams) ·
[Predicted, waiting](#predicted-waiting-for-measurements) · [In 30 seconds](#in-30-seconds) ·
[Screenshots](#screenshots) · [How it is tested](#how-it-is-tested) · [How far to trust each part](#how-far-to-trust-each-part) ·
[Run it locally](#run-it-locally) · [Check a board offline](#check-a-board-offline) ·
[Known limitations](#known-limitations) · [Acknowledgments](#acknowledgments) · [Contributing](#contributing) ·
[License](#license)

## What it has found with real teams

- **Calvin Racing.** Checked the team's PE3 ECU tune against three harness wiring tables before power-up. Every wired
  pin matched; it flagged a fan relay whose coil was fed through another relay's output, which the team plans to move
  ([case study](docs/case-studies/calvin-harness-ecu.md)).
- **BCU Racing.** Explained why a rocker mount bulged the chassis: the mount carries a bending couple, and the 1 mm
  aluminium sheet could not take the pull. The team has since reinforced the area. This explains a known failure after
  the fact; it was not a blind prediction ([case study](docs/case-studies/bcu-rocker-mount.md)).
- **University of Nottingham Racing.** A blind prediction of coolant temperature on a logged track run, registered
  before the log was seen, missed: a peak of 28.8 °C predicted against 17.1 °C logged. The miss showed less heat
  reaching the coolant and a stronger radiator than modelled ([case
  study](docs/case-studies/uon-cooling-blind-miss.md)).
- **UMA Racing Team (Universidad de Málaga).** A blind prediction of the heat its radiator gave off on the team's own
  bench, made before the result was seen, missed: from the radiator's size alone, KinematiK predicted 1.35 to 2.7 times
  the measured heat. The miss changed the method, which now starts from measured points. A bench test, not on the car
  ([case study](docs/case-studies/uma-radiator-bench-miss.md)).
- **Cordoba Racing Team.** Checked from its core size whether a radiator with no supplier rating could reject a 32 kW
  target: probably not at the design point (about 23 to 24 kW), with the air flow through the core the largest
  uncertainty. A design check before the build, not a validation
  ([case study](docs/case-studies/cordoba-radiator-design-check.md)).

## Predicted, waiting for measurements

Registered on GitHub before the teams' results were seen. The comparison follows, hit or miss.

- **Manchester Stinger Motorsports.** Suspension link loads, to compare with the team's strain-gauge test
  ([registration](fsae_suspension/benchmarks/team_gauged_links/REGISTRATION.md)).
- **Knights Racing Formula SAE (University of Central Florida).** Brake rotor temperatures over a session on its new
  rotors ([registration](fsae_suspension/benchmarks/team_brake_rotor/REGISTRATION.md)).
- **A team not named here.** The heat its radiator gives off on the car
  ([registration](fsae_suspension/benchmarks/team_radiator_car/REGISTRATION.md)).

## In 30 seconds

- **What it is.** A free, open-source design checker for Formula Student cars: suspension, aero, brakes, cooling,
  accumulator, chassis, wiring and circuit boards, run before parts are made.
- **How it is tested.** Predictions go on GitHub before the measurements are read: 27 hits, 18 partials and 30 misses
  so far, all published. The seven student teams named above shared data for
  checks or blind tests.
- **How it was thought through.** [Handwritten notes](docs/hand-notes/README.md): 6 pages of blueprints from June 2026 and 36 pages of
  derivations, mistakes included. The page also says how KinematiK was made and how to check it.
- **Where it stops.** Every test so far was scored by the author, one of them from a comparison the team made itself, and the suspension has not been checked against an
  instrumented car or a K&C rig ([Known limitations](#known-limitations)).

**Checking the claims?** Start with [BLIND_TESTS.md](BLIND_TESTS.md), then [docs/EVIDENCE.md](docs/EVIDENCE.md): what matched,
what missed, and a check you can do by hand. [BENCHMARK.md](BENCHMARK.md) lists every benchmark.

## Screenshots

Kinematic sweeps from the live hardpoints:

![Camber, bump steer, scrub and caster against wheel travel](docs/screenshots/kinematics-sweeps.png)

InverseGenesis, the inverse synthesis: state the curves, get buildable pickups:

![InverseGenesis set-up](docs/screenshots/inversegenesis.png)

Integration tools, where every subsystem's numbers meet:

![Integration tools](docs/screenshots/integration-tools.png)

## How it is tested

- **Blind, against measurements.** The prediction and its pass limits are pushed to GitHub before the data are read:
  27 hits, 18 partials and 30 misses on a 1:5 scale suspension model, 52 wind-tunnel wings, three laboratory radiators,
  a radiator on a team's bench and four cars' logged runs.
  Three of the cars' runs missed. On the fourth, the battery was a partial and the motor a hit. Counted separately, a brake-disc test passed and a circuit-board chart test missed.
  One more, against a team's own load calculator, mostly missed; it is published once the team approves the text.
- **Against established tools.** Suspension angles within 0.00003° of Adams View and link forces within 0.0009 N. This
  shows the equations are solved right, not that they describe a real car.
- **Check it yourself.** [BLIND_TESTS.md](BLIND_TESTS.md) lists all 31 registered tests, including the ones still waiting,
  and `python fsae_suspension/scripts/verify_blind_tests.py` checks each against the git history on a full clone. Every
  test so far was scored by the author, one of them from a comparison the team made itself. You can change that: the radiator and temperature-from-a-log panels compare a
  prediction with your own measurement and give a text to share that holds only the error.

## How far to trust each part

| Part | Use it for | Best evidence so far | Not proven, or missed |
|---|---|---|---|
| **Suspension** | Geometry, setup, static loads. The strongest part | Adams View, Simscape, Chrono, Lotus; camber of a 1:5 model, blind: 2 hits, 1 miss | No real car or K&C rig yet; grip is only as good as your tire data |
| **Aero** | Comparing wings and floors | 52 wind-tunnel wings, blind: 20 hits, 17 partials, 15 misses | Downforce numbers: the underfloor model hit 0 of 7 blind points |
| **Brakes** | Forces, pressures, solid rotors | Published examples, Ansys; a pin-vented disc, blind: 16 of 16 points | A curved-vane disc read about half its cooling; an FSAE rotor on track missed until the model was fitted to it |
| **Cooling** | A radiator at other air speeds, once you've measured one point, or better, two | Published radiators, blind: 18 of 18 points within 8 % on one, 3 of 3 within 10 % on another, and 6 of 6 within 5 % on a third from two measured points; a race car's motor temperature for the second driver from the first driver's log, blind: 59.0 °C predicted, 57.5 °C logged; a narrow miss on two before that. Open check on 20 heat exchangers: from two points, within 10 % for 99 % of predictions; from one, up to 39 % off. Open check on a road car while driving: from two road points, 19 of 19 runs within 12 %; from two wind tunnel points, within 16 % | Rating a plain-finned radiator from its dimensions: a blind miss, about half the measured heat transfer (louvered fins, open checks: 24 % too low to 94 % too high on 18 measured heat exchangers). Coolant temperature on track, blind: 28.8 °C predicted, 17.1 °C logged. The first 5 minutes of a motor's temperature after a stop |
| **Accumulator** | Electrical behaviour | PyBaMM, liionpack, ngspice | Pack temperature from the specs reads 56 to 83 % low until calibrated (from the first part of a race car's log, blind: 2.4 °C low, inside its range); the current split between parallel cells missed |
| **Chassis** | Early screening | OpenSees, Ansys, Shigley, AISC | No measured frame or bracket |
| **Electrics** | Board checks, and PE3 and MoTeC M1 harness checks, before power-up | KiCad, Altium, SPICE; one team's harness (PE3) | Trace current limits are optimistic (a blind miss); assembly faults are not visible to it |
| **Powertrain** | Energy, gearing, comparing setups | FASTSim, GT-SUITE; MathWorks, blind: 28 of 39 metrics | Launch times missed on two cars; no real lap time |
| **Integration** | Seeing what a change moves | Mass and CG of a published car | Its pass/fail rules give the same verdicts in three other programs; the thresholds are its own |

The numbers behind each row: [full table](docs/EVIDENCE.md#how-far-to-trust-each-part-full-table). What to use as is and
what to check first: [docs/WHERE_TO_TRUST_IT.md](docs/WHERE_TO_TRUST_IT.md). Full feature list, with the DXF exports for
SolidWorks: [FEATURES.md](FEATURES.md).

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

- **It does not replace testing.** KinematiK checks designs before there is a car. Treat every number as a starting point
  for your own test day.
- **Not compared with a measured car's suspension** or a K&C rig. Of the blind tests on whole cars, three missed (one
  logged coolant run, two cars' acceleration runs); on a fourth car's log, the motor temperature was a hit and the
  battery a partial. The other measured comparisons are parts (a scale model, wings, radiators,
  brake discs, a pack) and official event times that were already public, so not blind
  ([ledger](docs/PREDICTION_LEDGER.md)).
- **Synthetic default tire.** Load your own Magic Formula coefficients for absolute grip numbers.
- **Simple models.** Lap time, load transfer and temperatures give trends, not transients. The aero models see no
  separation or stall. Bolts, tear-out and welds are hand calculations.
- **Wrong inputs that look believable,** such as a driver left out of the mass, are not caught.
- **Built for Formula Student cars.** Its radiator method was also tested with a MotoStudent team's bench data, but it
  has not been checked for motorcycle design as a whole.
- **One author, not peer reviewed yet.** Industry engineers have reviewed drafts of the manuscript, which is being
  prepared for journal submission. 472 of the 499 numbers in the paper and its supplement are recomputed in CI every week; the other
  27 need CAD files not in the repo.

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
- Rubén Abad Tarifa (Head of Aerodynamics & Thermal Management), UMA Racing Team (Universidad de Málaga), shared his team’s radiator
  bench test for a blind test: KinematiK made its prediction before seeing the result. The miss led to KinematiK’s method that
  starts from measured points instead of the radiator’s size ([case study](docs/case-studies/uma-radiator-bench-miss.md)).
- Mason Kramer (Thermal Systems Lead), Purdue Electric Racing, explained how his team models an air-cooled battery, including the full fan curve and air that bypasses the cells, which helped shape KinematiK's battery airflow model.
- Maximous Masih (Electronics Enclosures Lead), Purdue Electric Racing, explained how his team checks the cooling of its electronics, and introduced Mason Kramer.
- Marcos Alberto di Moisé (co-founder of Arts & Métiers Racing Team, former Head of Vehicle Dynamics at Cheetah
  Racing FSAE, and Formula Student design judge) suggested ISO 7401-style step steer and sine sweep analysis with K&C
  inputs, and his review of the compliance model led to the braking-in-a-turn model with toe compliance at each wheel.
- Jack Chester, MEng ACGI AMIMechE, Technical Director at Procter & Chester (Measurements) Ltd (PCM), reviewed the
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
