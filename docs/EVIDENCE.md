# Evidence: benchmarks, blind tests and misses

The full record behind the summary in the [README](../README.md), moved here unchanged on 2026-12-20 so the README stays short. Every blind test, with its verification against the git history: [BLIND_TESTS.md](../BLIND_TESTS.md). Full tables and limits: [BENCHMARK.md](../BENCHMARK.md), [VALIDATION.md](../VALIDATION.md).

**Contents:** [How the numbers are checked](#how-the-numbers-here-are-checked) · [Benchmark highlights](#benchmark-highlights) · [Blind tests](#blind-tests-against-measured-data) · [What missed](#what-missed) · [Check one by hand](#check-one-by-hand) · [How far to trust each part](#how-far-to-trust-each-part-full-table) · [What it does](#what-it-does-maturity-of-each-subsystem) · [Example: a team board](#example-a-team-board-checked-after-the-fact) · [Re-run the benchmarks](#re-run-the-benchmarks)

## How the numbers here are checked

1. **The same problem goes into an established tool** (Adams View, MATLAB Simscape, Ansys, Nastran, KiCad, SPICE and
   others) or a published result from one, with identical inputs.
2. **The pass limit is written down before the run** and committed with the benchmark.
3. **The result is published either way.** Misses stay in, with what caused them ([below](#what-missed)).
4. **A script re-runs it.** The commands are under [Re-run the benchmarks](#re-run-the-benchmarks).

CI runs the tests, lint, CodeQL and security scans on every push to main, re-solves the recorded design runs every
week, and holds the core files listed in `mutation_targets.toml` to a 99 % mutation score (the share of deliberately
injected code faults that the tests catch).

## Benchmark highlights

| Area | Checked against | Result |
|---|---|---|
| Suspension kinematics | Adams View 2026.1, Lotus Suspension Analysis, Applied Racing Dynamics, MathWorks' K&C rig (Simscape), Project Chrono | Camber, toe, caster and kingpin inclination within 0.00003° of Adams View at every 1 mm of wheel travel over ±25 mm; 500 random corners within 0.000025° of Chrono |
| Geometry and steering | Adams View 2026.1, MATLAB Simscape Multibody R2025b, Project Chrono 9.0.1 | Contact-patch path within 0.00012 mm, anti-dive and anti-squat within 0.0007 percentage points, Ackermann at lock within 0.0003 percentage points |
| Link loads | Adams View, Simscape Multibody, Chrono, an independent static solve | Member forces within 0.0009 N of Adams View (3 corners × 4 load cases; limit 0.5 N + 0.1 %) |
| Brackets and plate FE | Published verification problems of Ansys, MSC Nastran, Creo Simulate, Autodesk Nastran and Abaqus (above); scikit-fem, SfePy and OpenSees | Bracket root-bending stress equals each manual's theory value; the plate solver (MorphMesh) within 0.01–0.71 % of the tools' published deflections |
| Powertrain | NREL FASTSim 3.1.0, five published GT-SUITE studies, MathWorks' Formula Student model (blind: 7 cases sealed on GitHub before they ran), Argonne dyno data | FASTSim 20 of 20 within 0.04 %; GT-SUITE 41 of 44 within 5 %; blind 28 of 39 within 3 %; dyno energy 3.7 % on average |
| Electrics | KiCad 7 and 9, Altium Designer 26, SPICE (ngspice), PyBaMM, liionpack | Board reading matched KiCad and Altium on every count tested (30 of 30 on native Altium boards); precharge within 0.001 %; net resistance with copper pours 203 of 204 within 2 % |
| Fifty-six further parts | At least three outside checks each, among them official 2026 results, the 2027 SES, CoolProp, Cantera, EPANET, CalculiX, OpenSees, MuJoCo, Pinocchio, ngspice and Octave | 51 of 56 within limits set before the runs, against every reference. Seven of the 51 missed first and were corrected (tilt angle, gap between crossing tracks, CAN response time, wax hold time, pad fade, traces on a bare board, the wing near the ground). Event points miss 1 of 483 official scores and module columns one tool of four; coolant heat is given as a range because its measured engines disagree; a tire fit needs a measured point below the peak. The first underfloor model missed, 4 to 48 times too high, and has been replaced ([table](../BENCHMARK.md#three-tools-per-feature)) |
| Real cars | Official Formula Student skidpad and acceleration times (FSG 2023 to 2026, FS Czech, FS Italy), predicted from each team's public car data. Hindcasts: the results were public, but the protocol and calibration were registered first | Registered tests on FSG 2023 and 2024: skidpad 4.8 % mean error (17 of 26 within 5 %), acceleration 7.1 % (17 of 29). Autocross pace did not beat a spec-blind baseline |
| Wrong inputs | Sealed rounds of realistic input errors (pounds for kilograms, percent for fraction, typos) | 64 of 83 harmful errors caught at entry on two cars the checks were never written against, 0 false alarms on the valid inputs in those rounds |

### Blind tests against measured data

Each prediction was committed and pushed to GitHub before the measurements were read, with its pass bands set in the
same commit. The verdicts stand as registered, misses included.

**Check it yourself.** [BLIND_TESTS.md](../BLIND_TESTS.md) lists the 24 tests registered in their own folders,
including those waiting for data and those that could not be scored. Older tests whose limits were set before the
run are in [BENCHMARK.md](../BENCHMARK.md) and not yet in that list. How the next ones are chosen, so the choice can't be
steered either: [docs/TEST_SELECTION.md](../docs/TEST_SELECTION.md). Every test so far was scored by the author, one of them from a comparison the team made itself. On a full
clone, `python fsae_suspension/scripts/verify_blind_tests.py`
checks each one against the git history. It confirms that the registration commit came before the results, that
every claimed checksum matches the file as registered, and that nothing registered changed afterwards, apart from
listed amendments.

| Test | Measured data | Result |
|---|---|---|
| MacPherson camber | The same thesis's MacPherson model | 2 hits, 1 miss: rebound off by 1.11°. Preparing the test found a strut that couldn't tilt, fixed before the results were read ([details](../fsae_suspension/benchmarks/published_chalmers_macpherson/RESULTS.md)) |
| Wing lift-curve slope | Wind tunnel, five rectangular wings (Brebner and Wyatt, ARC CP-916, 1967) | 2 hits, 2 partials, 1 miss: within 4 % at aspect ratios 4 and 2.5, 14 % high at 0.5 ([details](../fsae_suspension/benchmarks/published_arc_cp916/RESULTS.md)) |
| Wing lift-curve slope, swept and unswept | Wind tunnel, nine untapered wings, aspect ratio 1.34 to 5.16, sweep 0 to 60° (Goodman and Brewer, NACA TN 1669, 1948) | 7 hits, 1 partial, 1 miss: within 4.2 % at every swept wing and at aspect ratio 5.16; 6.4 % high at 2.61 and 18.7 % at 1.34 unswept ([details](../fsae_suspension/benchmarks/published_naca_tn1669/RESULTS.md)) |
| Wing lift-curve slope, tapered and swept | Wind tunnel, three 45° swept wings of aspect ratio 2.61, taper 1.00 to 0.25 (Letko and Cowan, NACA TN 1671, 1948) | 1 hit, 2 partials: the two tapered wings 8 to 9 % high (the tunnel found taper barely changes the slope; the model has it rising); the untapered wing, seen before, within 1 % ([details](../fsae_suspension/benchmarks/published_naca_tn1671/RESULTS.md)) |
| Wing lift-curve slope, 28 plan forms | Wind tunnel, swept back and forward ±60°, aspect ratio 1.27 to 6, tapered, flat plates and a triangle (Purser and Spearman, NACA TN 2445, 1951) | 6 hits, 9 partials, 13 misses: median 9.6 % high. The three flat plates within 8 % (median -0.9 %); airfoil-section wings high, thicker ones more ([details](../fsae_suspension/benchmarks/published_naca_tn2445/RESULTS.md)) |
| Wing lift-curve slope, high aspect ratio, A/B | Wind tunnel, seven tapered NACA 44-series wings, aspect ratio 8 to 12, Reynolds number 2.9 to 4.3 million (Neely et al., NACA TN 1270, 1947) | Default model 4 hits, 3 partials (2 to 6 % high). With the section-slope correction added after TN 2445: 7 hits but 2 to 5 % low, median error 3.8 % against 3.7 %, so not judged better by the rule set beforehand ([details](../fsae_suspension/benchmarks/published_naca_tn1270/RESULTS.md)) |
| Coolant temperature on track | A team's logged run (University of Nottingham Racing) | 2 misses: peak 28.8 °C predicted against 17.1 °C logged, RMS 8.1 K against a 3 K limit ([case study](../docs/case-studies/uon-cooling-blind-miss.md)) |
| Standing-start 75 m times | A car's timed runs with three gearings (Waikato W-FS-18, Piebenga 2021 thesis) | 3 misses: 7.5 to 10.1 % slower than the measured means; the order of the gearings right ([details](../fsae_suspension/benchmarks/published_waikato_accel/RESULTS.md)) |
| Standing start, speed against time | An EV's logged run (Squadra Corse PoliTo SC18, Marongiu thesis) | 4 misses: each speed from 40 to 100 km/h reached 34 to 37 % sooner than logged; the car slipped its tyres more than the default tyre allows ([details](../fsae_suspension/benchmarks/published_polito_sc18_accel/RESULTS.md)) |
| Suspension link forces | A team's strain-gauged links (Manchester Stinger Motorsports) | Registered 2026-12-09, waiting for the team's test ([registration](../fsae_suspension/benchmarks/team_gauged_links/REGISTRATION.md)) |
| Brake rotor temperatures over a session | A team's IR rotor sensors (Knights Racing Formula SAE, UCF) | Registered 2026-12-16, waiting for the team's session ([registration](../fsae_suspension/benchmarks/team_brake_rotor/REGISTRATION.md)) |
| Brake disc convection, spinning in still air | A pin-vented disc on a spin rig, 16 points (Mingozzi et al., Cranfield 2023) | KinematiK: pass, 16 of 16 within 30 % (9 to 17 % low). A vented-disc model fitted on another disc: miss, 0 of 16 (58 to 76 % high) ([result](../fsae_suspension/benchmarks/published_cranfield_pin_disc/RESULTS.md)) |
| Radiator heat on a bench | UMA Racing Team's bench test | Miss: 1.35 to 2.7 times the measured heat, from the radiator's size alone ([case study](case-studies/uma-radiator-bench-miss.md)) |
| Radiator heat on a car | A Canadian student team's car test | Registered 2026-12-25 (UTC), waiting for the team's test ([registration](../fsae_suspension/benchmarks/team_radiator_car/REGISTRATION.md)) |
| Vented rotor cooling in still air | A used 285 mm vented rotor, warmed and logged with a probe (the author's own test) | Registered 2026-12-20, two predictions, waiting for the run ([registration](../fsae_suspension/benchmarks/home_rotor_cooling/REGISTRATION.md)) |

One more is listed apart because GitHub's push log cannot show its order: rebound and jounce camber of the 1:5 scale
double-wishbone model (Öhammar et al., Chalmers 2017), 2 hits and 1 partial (rebound off by 0.59°). The registration
was committed five minutes before the result, but both first reached GitHub in the same push. The next tests were
pushed registration first ([details](../fsae_suspension/benchmarks/published_chalmers_scale/RESULTS.md),
[BLIND_TESTS.md](../BLIND_TESTS.md)).

One more test passed but is listed apart, because the commit history cannot show its order: parked-rotor cooling
against a 434 mm disc measured in still air (Galindo-López, Cranfield 2009), 4 of 4 points within the 30 % limit. The
rules and the model's checksum were written down before the thesis was opened, but they were committed together with
the result, not pushed first ([BENCHMARK.md](../BENCHMARK.md), `benchmarks/rotor_standstill/registration_galindo.json`).

One more is listed apart because the paper's text had been read first: the still-air cooling chart of a vented Lotus
Elise disc (Tirovic et al., Cranfield 2020), predicted and pushed before the chart was viewed. It missed: about half
the measured convection at every speed with the disc's wetted area, seven times low with the default area
([result](../fsae_suspension/benchmarks/published_cranfield_fingered_hub/RESULTS.md)). A vented-disc model fitted on that
chart then missed the same paper's cross-flow chart, also pushed before it was viewed: 9 of 18 points within 30 %
([result](../fsae_suspension/benchmarks/published_cranfield_fingered_hub/RESULTS_FIG9.md),
[case study](../docs/case-studies/vented-rotor-misses.md)).

Against another team's calculation rather than a measurement: link forces from a team's own load calculator, scored
per link, mostly misses; the result is published once the team approves the text
([registration](../fsae_suspension/benchmarks/team_link_crosscheck/REGISTRATION.md)).

Full tables, limits and links to each run: [BENCHMARK.md](../BENCHMARK.md), [VALIDATION.md](../VALIDATION.md),
[powertrain](../docs/POWERTRAIN_VALIDATION.md), [electrical](../docs/ELECTRICAL_BENCHMARK.md),
[wrong inputs](../docs/GIGO_BENCHMARK_PLAN.md), [real cars](../docs/PREDICTION_LEDGER.md).

### What missed

- **Two published Lotus SHARK studies:** camber and toe pass; caster, kingpin inclination, damper ratio and one paper's +30 mm values
  miss. Chrono solves the published hardpoints exactly as KinematiK does, so those rows don't follow from the papers'
  own hardpoints ([details](../fsae_suspension/benchmarks/published_lotus/README.md)).
- **MathWorks' K&C rig:** caster, kingpin inclination and trail (and rear scrub) miss, because MathWorks estimates them from the
  steering test ([details](../fsae_suspension/benchmarks/knc_simscape/README.md)).
- **MathWorks' Formula Student model, blind:** 11 of 39 metrics outside 3 %.
- **Blind tests against measured data:** coolant temperature on track (2 misses), standing starts of two cars (7
  misses), 15 of 52 wind-tunnel wings, and rebound camber on both Chalmers scale models (a partial and a miss). A check made after the results finds that build error could explain the
  double-wishbone partial but not the MacPherson miss.
- **What a wing miss led to:** 13 of 28 wings in NACA TN 2445 missed, all reading high, while its three flat plates did
  not: the model gives every airfoil section a thin plate's lift slope. A correction raised the hits on the 45 wings
  already scored from 16 to 26, but those results had been seen, so the next blind test was registered with both models.
  The corrected one was not better by the rule set beforehand, and that verdict stands
  ([details](../fsae_suspension/benchmarks/published_naca_tn1270/RESULTS.md)).
- **Net resistance:** the first SPICE round missed its 2 % limit (four connectivity flaws, fixed); on held-out team
  boards the 2-D copper solve still reads high on 13 % of nets.
- **Bugs the benchmarks found:** the 500-corner Chrono run found a rocker-solve bug, the SPICE runs four connectivity
  flaws, the solder-bridge screen two missed custom pads. All fixed and re-run.
- **Brackets:** at a fully fixed root, 3D FEA puts the stress 12–47 % above the hand calculation, so a tab whose root
  governs still needs FEA.
- **Other misses:** the first underfloor model read 4 to 48 times a measured diffuser
  body's downforce, and its replacement hit 1 of 3 held-out and 0 of 7 blind points
  ([result](../fsae_suspension/benchmarks/underfloor_open/RESULTS.md)); pack temperature with a datasheet resistance reads 56 to 83 % low against a measured air-cooled pack; the
  even parallel-cell split misses 52 of 54 measured modules (a resistive ladder halves the error and still misses);
  vented-rotor cooling with the default area reads 57 to 66 % low against CFD; a blind test against IPC-2152's 1-oz internal chart
  missed (23 of 68 points): KinematiK's trace check allows more current than IPC-2152's worst-case board, up to twice as
  much on wide traces at low rises. PCB Doctor now has a limit for boards without a copper plane that stays within 20 % of
  the chart without being fitted to it ([results](../fsae_suspension/benchmarks/published_ipc2152_jouppi/RESULTS.md)); autocross pace from public specs did
  not beat a spec-blind baseline. Details and fixes are in [BENCHMARK.md](../BENCHMARK.md) and
  [VALIDATION.md](../VALIDATION.md).

These comparisons test implementation and agreement on specified cases. They do not establish accuracy on a real
vehicle or show that the checks catch every important design error. See [Known limitations](../README.md#known-limitations).

### Check one by hand

Ansys's own Verification Manual, problem VM16: a cantilever 10 in long and 2 in deep, 1 in thick (Ansys's default for
plane elements), with 300 lb on the free end. Bending stress 1 in from the wall:

σ = M·c / I = 6·F·a / (b·h²) = 6 × 300 lb × 9 in / (1 in × (2 in)²) = **4,050 psi**

with F the end load, a = 10 in − 1 in = 9 in the distance from that section to the load, b = 1 in the thickness
and h = 2 in the depth (I = b·h³/12, c = h/2).

| | Bending stress |
|---|---|
| Hand calculation (above) | 4,050 psi |
| Ansys Mechanical APDL, published | 4,050 psi |
| KinematiK bracket check | 4,050 psi |

The same comparison against the published results of three more commercial solvers for the bracket check, and of
three for the MorphMesh plate solver:

| Problem (source) | KinematiK feature | Tool's published result | Theory | KinematiK |
|---|---|---|---|---|
| 2D cantilever plate, root stress (Creo mvss003) | Bracket check | MSC Nastran 55,190 psi; Creo Simulate 60,121 psi | 60,000 psi | 60,000 psi |
| Thin cantilever wall, root stress (Autodesk Nastran 2.9) | Bracket check | Autodesk Nastran 20,535 psi | 21,600 psi | 21,600 psi |
| MacNeal–Harder straight cantilever, tip deflection | MorphMesh | Ansys 0.1068 in; Autodesk Nastran 0.1072 in; Abaqus 0.108 in | 0.108 in (0.1081 with shear) | 0.1072 in |

The bracket check is the beam formula, so it returns the theory value exactly; the solvers' published numbers
differ because they mesh the part. That shows the formula is implemented correctly, not that a hand calculation beats
FEA (where it doesn't, see [What missed](#what-missed)).

Run it in under a minute, from `kinematik/fsae_suspension` after the [install](../README.md#run-it-locally):

```bash
pytest tests/test_gold_standard_benchmark.py tests/test_ansys_vm16_benchmark.py
```

## How far to trust each part: full table

KinematiK is large, and its parts are not equally proven. Before relying on a result, check its row. "Established
tools" means agreement with Adams, ANSYS, OpenSees and similar on the same inputs: it shows the equations are solved
right, not that they describe a real car. Only measurements show that. A longer version, sorted by what to use as is and what to check first: [docs/WHERE_TO_TRUST_IT.md](../docs/WHERE_TO_TRUST_IT.md). Details for every row: [BENCHMARK.md](../BENCHMARK.md),
[VALIDATION.md](../VALIDATION.md), [BLIND_TESTS.md](../BLIND_TESTS.md).

| Area | Against established tools | Against measurements | Use it for |
|---|---|---|---|
| Suspension kinematics | Adams View, Lotus, Project Chrono, MathWorks' K&C rig, an independent solver: within 0.00003° | Blind, 1:5 scale models: MacPherson 2 hits, 1 miss; double wishbone 2 hits, 1 partial (listed apart). A bench test could not be scored | Geometry and setup decisions. The strongest part |
| Suspension loads, compliance | Link forces within 0.0009 N of Adams View and 0.02 N of an independent solver; compliance against two independent solvers | None yet. A team's strain-gauged links are registered, waiting | Static loads; compliance unmeasured |
| Tyres | Magic Formula against MFeval | Fits a measured bicycle tyre at three pressures | Only as good as the tyre data you load; the default tyre is synthetic |
| Launch, lap time | TUM's published lap-time simulation, OpenSees load transfer | Blind standing starts on two cars: 7 misses, 7 to 37 % off | Comparing setups, not absolute times |
| Powertrain energy | FASTSim 20 of 20 within 0.04 %; GT-SUITE studies 41 of 44 within 5 % | Argonne dyno: energy within 3.7 % on average (not blind) | Energy, efficiency, gearing |
| Wings (vortex lattice) | Tuck's exact values within 2.4 % | Blind, 52 wind-tunnel wings: 20 hits, 17 partials, 15 misses; airfoil sections read high. A wing in ground effect: fails without its section profile, within 9 % with it above about h/c 0.3 (not blind) | Lift slope of a plan form in free air. Not absolute downforce near the ground |
| Underfloor, bodies (panel method) | Sphere in potential flow | Floors: 33 of 34 pairs ranked right on the body it was fitted on; 1 of 3 held-out and 0 of 7 blind points within 30 % | Ranking designs; not downforce numbers |
| Cooling | Exact crossflow exchanger solution | Measured radiators: a fixed rating narrowly missed (11.4 %, limit 10 %); the flow-scaled one within 7.6 % on a third, blind, and 3 of 3 points on a fourth from one measured point; 6 of 6 within 5 % on a fifth from two. Open check on a road car while driving, 19 of 19 runs within 12 % from two road points and 16 % from two wind tunnel points. From dimensions alone, blind: a miss, about half. Coolant on track, blind: 2 misses (28.8 °C predicted, 17.1 °C logged). A motor on track for the second driver from the first driver's log, blind: a hit, 1.5 °C high | A radiator at other air flows from one measured point; not its rating from dimensions, and not loop temperature |
| Brake thermal | ANSYS VM110: within 1 °F of the exact solution, but missed the manual's graphical targets at one depth and on heat | Blind pin-vented disc: pass, 16 of 16. A curved-vane vented disc (Lotus Elise) read about half. An FSAE rotor on track: fails | Solid and low-pumping discs. The rotor design optimiser uses the on-car coefficient since 2026-12-20; before that it read rotors too cool ([review](../docs/PHYSICS_REVIEW.md)) |
| Brake hydraulics, pedal box | Hand calculations, Shigley, OpenSees | None | Forces and pressures |
| Frame, brackets, bolts, welds | ANSYS verification manual, OpenSees, scikit-fem, SfePy, Shigley | None | Early screening, not full structural analysis |
| Accumulator | ngspice and PyBaMM within 0.005 K | An air-cooled pack: 56 to 83 % low out of the box, within 8 % once calibrated. A race car's hottest cell for the second driver from the first driver's log, blind: a partial, 2.4 °C low. 54 parallel modules: miss | Electrical behaviour; calibrate before trusting cell temperatures |
| PCB traces | IEC and NEC tables | IPC-2152 chart, blind: miss (23 of 68 points) | PCB Doctor's limit for boards without a plane: within 20 % of all 68 points, at most 15 % too much current. Traces typed into the ledger still use IPC-2221 with the IPC-2152 warning |
| Input checks | Sealed garbage-in benchmark | 77 % of harmful errors caught on two held-out cars | Catching typos before they cost a run |

## What it does: maturity of each subsystem

| | | Maturity |
|---|---|---|
| **Suspension** | 3D constraint solver: double wishbone, MacPherson, multi-link, solid axle. Camber gain, bump steer, roll-center migration, load transfer, link loads. | **Most benchmarked.** Checked against Adams View, Simscape, Chrono and Lotus; load transfer against OpenSees, tyre forces against MFeval; camber blind-tested against a measured 1:5 scale model (static and jounce within 0.5°, rebound missed by up to 1.1°); misses published. Link, joint and pickup stiffness checked against two independent solvers, not against a measured K&C test. The step-steer response is a linear model, not checked against a car |
| **Aero** | Underfloor duct model, vortex lattice for wings, source-panel method for bluff bodies. Upload an STL, get a ride-height sweep. | **Benchmarked for prevalidation.** A wing in ground effect failed twice, then came within 9 % of a wind tunnel above about h/c 0.3 once its section profile is given (added after the misses, not blind); lift slope blind-tested against 52 wind-tunnel wings (20 hits, 17 partials, 15 misses; airfoil sections read high). The underfloor model (new, fitted on one wind-tunnel body) compares floors, but its downforce is not to be quoted: tested on others it hit 1 of 3 held-out points and 0 of 7 blind ones, and after a fix it still reads 3 to 7 times high on a small model car, so every floor result says to confirm the number with CFD or a tunnel. Neither model shows the loss of downforce right at the ground. No whole-car comparison |
| **Brakes** | Bias, lock-up, hydraulic sizing, rotor thermal and fade. | **Partly benchmarked.** Torque and the rotor solver against published examples and Ansys; rotor cooling taken from one measured FSAE car (fitted to it, so not an independent test; without the fit it missed, 24 % low to 94 % high); a blind pin-vented disc, 16 of 16 points; a curved-vane vented disc read about half its measured cooling; rotor temperature against a railway dyno, one stop just misses |
| **Cooling** | Radiator rating, heat load and coolant temperature. | **Partly benchmarked.** The exact crossflow exchanger solution. A fixed radiator rating narrowly missed on two measured radiators (worst 11.4 %, limit 10 %) and reads too good at low air speed; the rating scaled with air flow, added after that, was within 7.6 % on a third one held back for a blind check (a fixed rating would have passed there too). From one measured point, a louvered core was predicted blind at half to twice its air flow: 3 of 3 points within 10 % ([result](../fsae_suspension/benchmarks/published_michigan_louvered/RESULTS.md)). Rating a plain-finned core from its dimensions missed blind, 38 to 49 % too low on the air side ([result](../fsae_suspension/benchmarks/published_michigan_radiator/RESULTS.md)). Louvered fins, from dimensions with a published formula, were between 24 % too low and 94 % too high on the air side at 218 measured points on 18 published heat exchangers, an open check and not a blind test ([data](../fsae_suspension/benchmarks/louver_measured/README.md)). Two teams' radiators are predicted and registered, waiting for their measurements. Coolant temperature on track, blind, missed (28.8 °C predicted, 17.1 °C logged) |
| **Accumulator** | Cell sizing, pack topology, FSAE-EV rules checks, thermal model. | **Partly benchmarked.** Pack electrics and thermal model against PyBaMM, liionpack and ngspice; parallel current split against measured modules. Pack temperature out of the box reads 56 to 83 % **low** against a measured air-cooled pack (I²R with a datasheet resistance understates the heat). Calibrated to the cell (one heat test, one pack run) it matched held-out charge rates within 8 %, so calibrate before quoting temperatures |
| **Chassis** | Frame graph with triangulation and load-path audit, bracket factor of safety, weight and CG ledger. | **Benchmarked against other tools.** Whole-frame torsion and the frame solver against OpenSees and Ansys verification problems; bracket bending against commercial solvers; welds, bolted joints, bearing and tear-out against Shigley and AISC. Not against a measured frame (a built frame is softer: joints, tabs, bends) |
| **Electrics** | Import a routed board (KiCad, Altium) and check current capacity, voltage drop, clearance and impedance. Check a harness's wiring tables against the ECU setup (Performance Electronics PE3 or MoTeC M1). | **Benchmarked.** Board reading checked against KiCad and Altium, resistance against SPICE; misses published. It reads the copper and the gaps from the board file, so it cannot see whether a bridge formed, a part is missing or rotated, or a signal is wrong. Harness check tested on one team's car, a PE3; the MoTeC M1 side has not been tried on a team's car ([Calvin Racing](../docs/case-studies/calvin-harness-ecu.md)) |
| **Powertrain** | Compare predicted event performance across motor architectures and flag configurations that exceed modeled fuse limits. | **Benchmarked.** FASTSim, GT-SUITE studies and a blind MathWorks model; lap time against TUM's simulator; engine heat within the measured range of one engine; a Formula SAE engine missed by 34 % and passes only since the default changed (not blind); standing starts blind against two cars: one 7.5 to 10.1 % slow with the order of three gearings right, the other about 35 % fast; lap time not against a car |
| **Integration** | Every subsystem declares mass, CG, torque, heat and load into one ledger. Change a number, see which other subsystems it moves. | **Early.** Bookkeeping across subsystems. Mass and centre of gravity match a published Formula SAE car (four configurations) and OpenSees; the pass/fail rules give the same verdicts in SQLite, pandas and Octave, with thresholds that are KinematiK's own |

Most tabs export a DXF you can open in SolidWorks as a 2D sketch. Full list: [FEATURES.md](../FEATURES.md).

Which numbers to use as they are, which to compare with, and which to check first: [Where to trust KinematiK](../docs/WHERE_TO_TRUST_IT.md).

## Example: a team board, checked after the fact

A Formula SAE team's clutch-control board from the previous season, designed in Altium and assembled and reflowed
in-house. The team's biggest source of delay after reflow was solder bridges that a visual inspection missed. The
check was run afterwards, on the finished design, as a retrospective test of what it would have flagged before first
power-up.

- **What KinematiK did.** From the board file alone, it listed the 177 pin pairs on different nets closer than 0.35 mm,
  ranked the 22 supply-to-ground pairs first, and grouped them into a hit-list of the 15 places to inspect first.
  This is the PCB Doctor tab's "Before first power-up" panel; the board file is the team's and is not shared, but
  the same screen runs on the KiCad demo boards in `tests/test_bridge_screen.py`.
- **How the gaps were checked.** Every pair matched KiCad's import of the same file, and spot checks in Altium
  (Measure Primitives) gave the same values.
- **What it did not do.** It cannot see whether a bridge actually formed, only which different-net pad gaps fall below the
  selected screening threshold, and it does not replace inspection after reflow. Whether the listed places match where that team's bridges really
  were has not been confirmed yet.

## Re-run the benchmarks

From `kinematik/fsae_suspension`, each set takes a few minutes on a laptop.

Suspension:

```bash
pytest tests/test_adams_view_benchmark.py tests/test_lotus_benchmark.py tests/test_invariants_property.py \
       tests/test_link_load_benchmark.py tests/test_direct_acting_benchmark.py tests/test_direct_acting.py \
       tests/test_adams_geometry_benchmark.py tests/test_adams_steering_benchmark.py \
       tests/test_published_lotus_benchmark.py tests/test_random_geometry_benchmark.py
python scripts/verify_run.py manifests/rear_v11_final.recorded.genesis.json   # re-solves a final corner, about 4 min
```

Brackets and plate FE (the live FEA re-runs need `pip install scikit-fem sfepy openseespy`; without them the
recorded runs are checked):

```bash
pytest tests/test_gold_standard_benchmark.py tests/test_ansys_vm16_benchmark.py \
       tests/test_bracket_fea_benchmark.py tests/test_morphmesh_benchmark.py
```

Powertrain:

```bash
pytest tests/test_fastsim_benchmark.py tests/test_gt_suite_benchmark.py tests/test_powertrain_benchmark.py \
       tests/test_gigo_benchmark.py tests/test_gigo_round3.py tests/test_plausibility.py
```

Electrics (PCB Doctor, SPICE, impedance, heating, accumulator and harness, the parallel split against 54 measured
modules):

```bash
pytest tests/test_electrical_benchmark.py tests/test_pcb_doctor.py tests/test_ev_electrical_check.py \
       tests/test_pcb_upload_fuzz.py tests/test_accumulator_harness_benchmark.py \
       tests/test_parallel_module_benchmark.py tests/test_bridge_screen.py
```
