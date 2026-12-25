# Validation

What has been checked, how, what it found, and what has not been checked yet. Every
number here can be re-run from this repository; the derivations are in
[PHYSICS.md](PHYSICS.md) and the section numbers below point there. Every benchmark test, listed by role and
feature, is in [BENCHMARK.md](BENCHMARK.md).

## Summary

| Check | Against | Result | Re-run |
|---|---|---|---|
| Suspension kinematics | Adams View 2026.1, the paper's three corners | Camber, toe, caster, KPI and wheel-centre path within 0.00003° and 0.00003 mm at every 1 mm over ±25 mm (limits 0.005–0.01° and 0.05 mm, set before the run) | `scripts/adams_view_benchmark.py`, `tests/test_adams_view_benchmark.py` |
| Suspension kinematics | Lotus Suspension Analysis, two published corners | Camber in bump within 0.009°, toe within 0.0003°, camber in roll within 0.008° | `scripts/lotus_benchmark.py`, `tests/test_lotus_benchmark.py` |
| Suspension kinematics | Applied Racing Dynamics (ARD), front and rear corners | Static caster, KPI, scrub, motion ratio and camber change at ±20 mm agree to ARD's display precision; every larger difference traced to a definition | §32.4 |
| Suspension kinematics | Independent rigid-body solve (SciPy `fsolve`, no shared code) | Camber and toe within 1e-12° on three corners | `scripts/independent_kinematics.py` |
| Powertrain, EV and combustion | NREL FASTSim 3.1.0, identical inputs, 5 vehicles × 4 cycles | 20 of 20; worst energy difference 0.04 %; a sixth car never used before within 0.04 % | `scripts/fastsim_benchmark.py`, `tests/test_fastsim_benchmark.py` |
| Powertrain, EV and combustion | Five published GT-SUITE studies | 41 of 44 results within 5 % (misses traced to the papers' own gaps) | `scripts/gt_suite_benchmark.py`, `tests/test_gt_suite_benchmark.py` |
| Powertrain, EV | MathWorks' Simscape Formula Student model, 7 cases sealed on GitHub before they ran | 28 of 39 metrics within 3 %; energy, current, voltage, pack resistance and launch 28 of 29; pack and motor heat over-predicted 3.5–14 % | `scripts/powertrain_benchmark.py simulink-blind2`, `tests/test_powertrain_benchmark.py` |
| Powertrain, EV and combustion | Measured: Argonne National Laboratory dyno (BMW i3, Chevrolet Blazer), a Formula Student team's race telemetry | Energy 3.7 % and fuel 3.8 % on average; launch within 1 %; pack voltage sag 3.7 % | `scripts/gt_suite_benchmark.py`, `tests/test_gt_suite_benchmark.py` |
| Input checks | Sealed garbage-in benchmark, three rounds, random errors seeded by each seal's commit | At entry: 0 of 120 before the checks; 64 of 83 harmful errors on two held-out Formula Student cars (77 %, 95 % CI 67–85 %); as a second opinion beside FASTSim, every harmful error; no false alarm in any round | `scripts/gigo_benchmark.py`, `scripts/gigo_round3.py`, `tests/test_gigo_round3.py` |
| Synthesis reproducibility | Re-runs by SIT Formula Racing and Elbee Racing on their own machines | Identical to the recorded outputs: coordinates to 1e-6 mm, fits and yield to 1e-9 | `scripts/verify_run.py` |
| Published numbers | Recomputed from the manifests | 472 of 499 claims match in CI; the other 27, packaging clearances, need the ChassisV10 CAD file, which is not in the repository, and are skipped there | `scripts/paper_check.py`, weekly in CI |
| Final corners | Re-solved from the manifests | Match the recorded outputs | `scripts/verify_run.py`, weekly in CI |
| Statics and load cases | Virtual work, global equilibrium, closed-form beams | Pass | §32.1, `tests/test_load_case_physics.py` |
| Panel method | Sphere in potential flow | Cp minimum −1.248 against −1.250; mean error 0.009, largest 0.028 | `scripts/aero_closed_form.py` |
| Vortex lattice | Tuck's (1993) lifting-surface values and an independent lattice, rectangular wings of aspect ratio 1 to 8 | Lift slope within 2.4 % of Tuck, within 0.1 % of the independent lattice (see [Aero](#aero)) | `scripts/vortex_lattice_benchmark.py`, `scripts/aero_closed_form.py` |
| Vortex lattice, measured | Wind tunnel, 52 wings from five reports (ARC CP-916; NACA TN 1669, 1671, 2445 and 1270), predictions pushed before the results were read | 20 hits, 17 partials, 15 misses; airfoil sections read high, a median of 9.6 % on the 28 wings of TN 2445 | `benchmarks/published_arc_cp916/predict.py` and `benchmarks/published_naca_tn*/predict.py` |
| Cooling loop, measured | University of Nottingham Racing's radiator-inlet coolant temperature over a logged track run, predictions registered before the logged temperatures were received | 2 misses: peak 28.8 °C predicted against 17.1 °C logged (+11.6 K), RMS 8.1 K, both against a 3 K limit. About half the assumed heat reached the coolant, and the radiator shed about 1.4 times its core-geometry rating | [case study](docs/case-studies/uon-cooling-blind-miss.md), `fsae_suspension/benchmarks/team_cooling_trace/REGISTRATION.md` |
| Suspension kinematics, measured | 1:5 scale double-wishbone and MacPherson models, hand-measured (Chalmers 2017), predictions committed before the results were read; the MacPherson prediction was on GitHub first, the double-wishbone one reached GitHub in the same push as its result (listed apart, see BLIND_TESTS.md) | Static and jounce camber within 0.5° on both (4 hits); rebound 0.59° (partial) and 1.11° (miss) | `benchmarks/published_chalmers_scale/predict.py`, `benchmarks/published_chalmers_macpherson/predict.py` |
| Code | About 6,900 tests, lint, CodeQL, dependency audit, bandit | Green on every push | badges in the README |
| The tests themselves | Mutation testing of every physics module; property-based invariants on random corners | every physics module at 99% or better on its own (152 files in 142 groups, each held at 99 % or better whenever it changes; at the last full run, on 2026-10-29, 60,223 of 60,443 mutants were caught across the 83 files in 80 groups the gate held then; kinematics and statics 100%); 14 laws hold on 100 random cases each; core solvers and seven physics, model and workbook modules at 100% statement and branch coverage | `.github/workflows/mutation.yml`, `tests/test_invariants_property.py` |

## Kinematics

**Adams View.** The three corners of the paper (`front_v11_final`, `rear_v11_final`, `front_v11_joints50`) built
in Adams View 2026.1 Student Edition from command files generated from their manifests: rigid wishbones on
revolute pivots, spherical ball joints, a tie rod with a Hooke joint at the fixed rack end, and the wheel centre
driven from −25 to +25 mm in 1 mm steps. The limits were set before the runs. Largest differences over all three
corners: camber 0.000027°, toe 0.000005°, caster 0.000010°, KPI 0.000006°, wheel-centre x 0.000025 mm and y 0.000027
mm, the size of KinematiK's interpolation and Adams' solver tolerance. The models were built from the command files,
not from the Adams/Car template, and this checks the solver against the solver, not against a built car. Files,
exports and limits: [benchmarks/adams_view](fsae_suspension/benchmarks/adams_view/README.md).

**Lotus Suspension Analysis.** Hardpoints from Arevalo, Medina and Valladolid,
*Ingenius* 20 (2018) 95–106, solved in KinematiK and compared with the Lotus
curves published there. Full tables in PHYSICS.md §32.5. Largest differences:
camber in bump 0.009°, toe in bump 0.0003°, camber in roll 0.008°, camber in
steer 0.050°, roll-centre height 3.3 mm. The Lotus values are read off the
paper's figures, so they carry reading error; the roll-centre gap also depends on
a tyre radius the source does not state.

**Applied Racing Dynamics.** Two corners entered into ARD's suspension model and
compared at static and ±20 mm (PHYSICS.md §32.4). Static values agree to ARD's
display precision. Toe change, roll-centre height over travel and rear caster and
KPI over travel differ because the two tools define them differently (static
camber in the spin axis, road versus body-frame datum, heave with the tyre on the
ground); each was confirmed with an independent solve. The comparison found one
real error, scrub measured on z = 0 instead of the road plane, which was fixed.

**Independent solve.** `scripts/independent_kinematics.py` treats the upright as
one rigid body with six unknowns and shares no code with the solver.

## Reproducibility

Every synthesis run writes a manifest with SHA-256 hashes of its inputs and
outputs. SIT Formula Racing (Singapore Institute of Technology) and Jonathan
Iglesias of Elbee Racing re-ran `front_v11_final` from the published code and got
the recorded result to 1e-6 mm. The `reproduce` workflow repeats this weekly for
the front and rear corners and recomputes the published numbers from the
manifests (472 of 499; the other 27 need a CAD file that is not in the repository). This shows the result reproduces; it is not a physical test of a car.

## Testing the tests

A suite that only agrees with the code it was written against proves little, so the tests are tested too.

**Mutation testing.** `mutmut` makes 1,679 small deliberate errors in `suspension/kinematics.py` and
`suspension/loadpath.py` (a flipped sign, a swapped operator, a wrong index) and runs the kinematics, statics,
property and benchmark suites against each. All 1,679 are caught (it was 70.7% before the property tests, 74.8% before
`tests/test_mutation_gaps.py` and 93.7% before the equivalent mutants were marked). The survivors were sorted by what they change. The float conversions that about
90 of them dropped now happen in one helper, `_vec`, instead of at 45 call sites, and the solver settings (iteration
limits, tolerances) are marked not to mutate, since any setting that converges gives the same answer; the rest were
real gaps, and `tests/test_mutation_gaps.py` closes the largest groups: the pushrod-carrying wishbone's own balance and the split
of its pivot reactions, every compliance link-length shim, the default corner pinned value by value, a save-and-reload
of every field, the validation messages, the rocker rotation, the motion-ratio functions against finite differences
of the solved linkage, and the side-view centre against the solved ball-joint motion. Dead code those mutants were
pointing at (cached rocker lengths and frames nothing read, a residual that was computed and discarded) was removed.
Of the 117 that then survived, 19 were already caught: mutmut 3 keeps the result of a mutant whose function has not
changed, so tests added since did not count until those results were cleared. The rest fell in two groups. Lines whose
every mutant gives the same answer are marked `# pragma: no mutate` with the reason on the line: a `<` against `<=` on
a floating-point threshold that no real input meets exactly, a slice past the end of a fixed-length array, the sign of
a solve parameter that is never read, a residual that is a sum of zeros on a balanced solve, and one row of the
pivot-axis cross-product matrix (any two rows fix the reaction up to a multiple of the axis, which the leg split then
removes); two redundant pieces of code were deleted instead. Every other survivor was a missing check, now in
`tests/test_mutation_gaps.py`: a rocker that does not close gives no motion ratio, a failed linkage solve is marked
unconverged, each solve starts from the seed it is given, the bending arm is clipped to the leg, points are stored as
floats, the default sweep and curve ranges, a state without a pushrod point falls back to the strut, and notes add up
rather than replace each other. That removed 189 mutants and left none surviving. The score is held at a 99% floor
(`.github/workflows/mutation.yml`), and the run lists every survivor.

The same gate now holds each file to its own score, so one well-tested module cannot carry a weak one:
`mutation_targets.toml` lists the files and the tests that pin them, `scripts/mutation_gate.py` scores each file
separately against a 99% floor, and a push runs only the groups it touches (every group monthly, as parallel jobs). A
manual run with `baseline: true` measures every module in `suspension/` and `powertrain/` as its own job. The
elastokinematics and link-compliance modules have joined at 99.0% (871 of 880) and 97.0% (477 of 492); they were at
78.2% and 68.5%. `tests/test_mutation_compliance.py` closes what got through: the defaults a saved spec falls back on,
every refusal message and the edge of each "must be positive" check, pull-test stiffness checked in its own link frame,
the load-stepped solve checked as a fixed point (each pickup's deflection is its compliance times the force on the
deflected geometry), and the series sums of link, tab and joint.

Every physics module in `suspension/` and `powertrain/` is in the gate: 152 files in 142 groups on 2026-12-20, each
held at 99% or better on its own whenever its code changes. At the last full run (2026-10-29, when the gate held 83
files in 80 groups), 60,223 of the 60,443 mutants were caught (99.6%). Most of the new suites (`tests/test_mutation_*.py`, one per
group) are golden-master characterizations. `tests/_golden.py` flattens what a function returns (dataclasses, arrays,
enums, nested results) to JSON and compares it with a file recorded under `tests/golden/`, floats at a relative
1e-9 and booleans by type, so a mutant that changes any recorded number, string or flag fails. The inputs are chosen
to reach every branch, and values such as t = 0.0125 s are picked so that a changed constant in a formatted message
rounds differently. The files are re-recorded only after a change has been checked to be intended
(`KINEMATIK_GOLDEN_RECORD=1`). A golden file pins what the code does today; whether that is right is still the job of
the closed-form and property tests above.

The survivors that no test can kill were dealt with in two ways. Where the code could say the same thing without the
equivalent mutant, it was rewritten: arguments equal to the default were removed, dtype arguments go through
`functools.partial(np.asarray, dtype=float)` helpers, defaults, einsum subscripts and block sizes are module-level
constants, guards that could never fire were deleted, and a `getattr` default for an attribute that always exists
became a plain read. Where every mutant of a line gives the same answer, the line carries
`# pragma: no mutate (reason)`: a `<` against `<=` on a floating-point threshold that no input meets exactly, solver
iteration caps, tolerances, step limiters and damping, block and chunk sizes, warm-start seeds and display thresholds.
mutmut ignores the pragma on the continuation lines of a statement, so those statements were split into single
lines first. Mutants that crash the test process are counted as survivors, so the chassis suites cap the address space
and a runaway sampling grid raises `MemoryError` instead of tripping the out-of-memory killer.

**Property-based invariants.** `tests/test_invariants_property.py` draws 100 corners at random around the published
ones, with every pickup moved independently by up to 4 mm and the pushrod on the upright or either wishbone, and
random wheel loads including the halfshaft's wheel-centre force and moment. On every one: links and the upright stay
rigid and the pushrod rides its own body; moving the whole corner changes no angle, anti-geometry or swing arm;
stepping to a travel and solving straight to it agree; member forces are linear in the load and balance it on the
chassis; the pushrod force equals virtual work; an independent one-variable rocker solve gives the same spring length
and motion ratio; a compliant link carries its stretch exactly; and inboard anti-lift is anti-squat times the brake
bias. The examples are derandomized, so a failure reproduces exactly.

**Coverage.** The four core solvers, `kinematics.py`, `loadpath.py` (statics), `compliance.py` and
`elastokinematics.py`, are at 100% of statements and branches, and a CI job holds them there on every push. Reaching
that took tests of what the corner studies never exercise: degenerate geometry (parallel arms, a joint on its own pivot
axis, a horizontal kingpin, no pickup stagger), inputs that must be refused, the fall-backs (no rocker, a
non-determinate member set, a solve that runs out of iterations), joint linearisation and damping, and the required
stiffness for a budget (`tests/test_core_solver_edges.py`). Each checks an answer against a closed form or an
independent calculation, not only that the line ran. Two helpers that nothing called were removed.

Five physics modules are held at 100% the same way: the engine and cooling model (`powertrain/engine.py`), the
underfloor (`aero/underfloor.py`), the fit forecast (`fit_forecast.py`), rotor thermal (`brake_thermal.py`) and the EV
electrical check (`ev_electrical_check.py`). So is the full-car 3D model (`fullcar3d.py`), whose tests check the mesh
primitives against closed forms (box and cylinder volumes, the NACA section thickness, closed meshes) and every body
against its documented sizing law; they found six drawing bugs, also in the changelog. The EV workbook round trip
(`ev_excel_roundtrip.py`) is held there too, tested on a workbook built to the stock layout (the stock file is not in
the repository): the propulsion chain at constant speed against its closed form, the profile and block rows the
dependent sheets read, and the parameter read-back when cached values, sheets or labels are missing. Their tests check Darcy–Weisbach and Hagen–Poiseuille losses, the
Borda–Carnot expansion, the pump and system operating point, ε-NTU, energy conservation in the thermal transient,
`x = at²/2` and the load-transfer traction limit at launch, zero force from a constant-area duct, force proportional to
dynamic pressure, the radiative and convective balance solved back for the power, and the pack and fuse arithmetic by
hand. Writing them found six bugs, listed in the changelog.

Two coverage figures are reported on every push from the same test run. Everything in `suspension/` and `powertrain/`
is at 87.5% (it was 81.8% before the physics-module, full-car and EV workbook tests), held at an 87% floor. The
engineering code alone is at 89.0%, held at 88.5%: that figure leaves out the twelve modules that compute nothing about the car (sign-in and its
screens, workspaces and project history in the database, report storage and Google Drive export, usage analytics and
its cache, the anonymous visitor id, preview mode and the hosting memory guard). Those modules are still tested and
still counted in the first figure; the list is in `.github/workflows/tests.yml`, so anyone can see what was left out.
The largest gaps left in the engineering code are the briefing concept figures (`brief_visuals.py`, 0%), the binary
Altium reader (`pcb_altium_binary.py`, 17%), the process library (`process_library.py`, 18%) and the chassis mesh code
(`chassis.py`, 52%).

**Pinned reproduction.** The weekly reproduce run installs the exact versions in `requirements-reproduce.lock`, so the
published numbers are recomputed on a fixed environment, not on whatever numpy and scipy were released that week.

## Corrections the checks forced

Nine errors were found by these checks and fixed, each now pinned by a test:
lateral load-case signs, pushrod statics, scrub datum, instant-centre
construction, anti-dive sign, anti-squat path, degenerate roll centre, the tyre
model's camber scaling and curvature sign, and the damping-ratio rate (PHYSICS.md §32.3). In October 2026 three
more were fixed: EV energy at constant speed, brake rotor spin speed, and tyre gas
heating (`tests/test_energy_rotor_gas_physics.py`). In December 2026 the third element's motion ratio, which used
ball-joint travel for wheel travel (`tests/test_opensees_ledger_third_element.py`).

## Aero

The panel method matches the potential-flow sphere closely. The vortex lattice
agrees with an independent flat-plate lattice on the same grid to 0.1%, and its
lift slope is within 2.4% of Tuck's (1993) exact lifting-surface values for
rectangular wings of aspect ratio 1, 2, 4 and 8 (`scripts/vortex_lattice_benchmark.py`),
the ordinary discretisation error of a 40 x 10 lattice. The 4% gap listed here
before had two causes, both fixed in 1.7.13: the lattice stopped 2% short of each
tip, and the trailing vortices left each bound vortex straight downstream instead
of following the surface to the trailing edge. The span efficiency still reads
about 1.0 on a rectangular wing, above the roughly 0.95 expected; induced drag is
less trustworthy than lift. Both solvers are
inviscid: no separation, stall or profile drag. Compare designs with them; do not
quote absolute downforce.

**Against measured wings, blind.** Five rectangular wings from a wind tunnel (Brebner and Wyatt, ARC CP-916, 1967),
aspect ratio 4.0 to 0.5, predicted from the report's wing geometry only and pushed before any result was read. The
lift slope over-predicts, as registered: +3.9 % and +3.0 % at aspect ratio 4.0 and 2.5 (hits), +5.2 % and +8.3 % at
1.4 and 1.0 (partials), +13.8 % at 0.5 (miss). The report's own lifting-surface method over-predicts as well
([results](fsae_suspension/benchmarks/published_arc_cp916/RESULTS.md)). Four NACA reports with 47 more wings were
predicted the same way; over all 52 the count is 20 hits, 17 partials and 15 misses ([table](docs/EVIDENCE.md#blind-tests-against-measured-data)).

## Electrical: KiCad, SPICE and a field solver

[docs/ELECTRICAL_BENCHMARK.md](docs/ELECTRICAL_BENCHMARK.md) gives the cases and limits, all set before the runs.

- **KiCad 7.** The PCB Doctor reads all 14 of KiCad's demo boards exactly as KiCad's own reader does.
- **SPICE (ngspice).** Precharge and the pack along a lap match within 0.001 %.
- **Net resistance on real boards.** It missed the 2 % limit against SPICE. Four connectivity flaws, all reading
  low, were fixed. Rounds 3 and 3b used a 2-D solve of the copper as the reference, corrected once when it proved
  to read thin diagonal tracks high. On 142 held-out nets from Formula Student team boards: 87.3 % within 2 %,
  97.9 % within 5 %, worst low −3.1 % (before: 2.8 % within 2 %). Still short of 2 % on about one net in eight,
  reading high. The brown-out check adds a 1.10 margin, which covers every held-out net.
- **Nets with copper pours.** A with-pour estimate, held out on 17 team-board nets: 35 % within 2 %, 71 % within 5 %,
  never below the reference. Later rounds (custom pads, KiCad 5 fills, a grid check, empty pours) and what the
  brown-out check now does on a pour net are in `docs/ELECTRICAL_BENCHMARK.md`, section E.
- **Trace heating.** Against the 1956 NBS measurements behind IPC-2221: plain IPC-2221 read up to 8 % optimistic on
  wide traces at a 10 °C rise; KinematiK now uses IPC-2221 × 0.975 (44 of 44 points within 5 %, calibrated on them),
  and rates inner layers like outer ones (IPC-2152).
- **Microstrip impedance.** The IPC-2141 formula missed a field solver (atlc) by up to 8.3 %. Hammerstad–Jensen
  replaced it and passed 10 of 10 geometries it had never seen, within 3.4 %.
- **Altium Designer 26.11.1.** KinematiK reads Altium's own saved boards exactly as Altium counts them, after two reader
  fixes this check exposed (phantom pads, dropped padless components). Its impedance calculator, on the same
  21 cross-sections as atlc: 21 of 21 within limits, worst 4.0 %; Altium and atlc agree within 1.6 %.

## Real cars: the prediction ledger

KinematiK predicts official Formula Student skidpad and acceleration times from each team's published car data,
sealed with a code fingerprint, then scored against the organizers' timing
([docs/PREDICTION_LEDGER.md](docs/PREDICTION_LEDGER.md)). The first entry is a **hindcast** on FSG 2026: the results
were public before it was sealed. Under a fixed protocol (KinematiK defaults for tire, CG height and aero for every
car), 25 cars came out as follows. Skidpad: mean absolute error 9.7 %, predicted faster than official by 9.7 % on
average. Acceleration: mean absolute error 7.7 %, 13 of 25 within 5 %. Two acceleration misses trace to published
rpm and ratio data that contradict the official times. A blind entry, sealed before FSG 2027 runs, is next. Protocol v2 adds calibration fitted on one year and tested on the other (FSG 2025 → 2026). It cuts the skidpad
error from 9.7 % to 3.2 % (18 of 22 within 5 %). Acceleration improves only from 7.7 % to 6.8 %, and fewer cars land
within 5 %, because the factor did not carry across years. v2 is frozen for the FSG 2027 blind test. Registered before their data was seen, tests on FSG 2023 and 2024 gave the following. Skidpad: 4.8 %
(17 of 26 within 5 %). Acceleration: 7.1 % (17 of 29). The skidpad factor is stable at 1.12–1.16 across four years.
Autocross pace from public specs did **not** beat a spec-blind baseline. The same cars at other organizers (FS Czech, FS Italy;
registered first, factors from the other FSG year): skidpad 4.6 % (17 of 26 within 5 %), acceleration 9.5 %.

## Not validated yet

- **No measured car.** The suspension has not been compared with an instrumented vehicle
  or a K&C rig, and the blind tests on whole cars (one logged coolant run, two cars' standing starts) all missed. The
  other measured comparisons are parts of the problem: a hand-measured 1:5 scale suspension model,
  wind-tunnel wings, measured radiators, brake rotors, cells, packs and engines, and official event times (the ledger).
- **Tyre data.** The default tyre is a synthetic Magic Formula set, not a TTC fit.
  Load your own coefficients for real numbers.
- **Quasi-static.** Lap time, load transfer and thermal models are quasi-static or
  lumped. Transient results are trends.
- **ARD lap time.** A load-transfer-balance study in ARD's lap simulator is
  pending.
- **Vortex-lattice induced drag.** Span efficiency reads about 1.0 on a rectangular wing, above the roughly 0.95 expected.
- **Brakes, accumulator, electronics and structures** are checked against other tools and published examples, but only
  partly against measurements, and several of those missed ([BENCHMARK.md](BENCHMARK.md)). No built frame or bracket has
  been measured.
- **Powertrain, what is still open** (the checks themselves are in the summary above and in
  [docs/POWERTRAIN_VALIDATION.md](docs/POWERTRAIN_VALIDATION.md)): lap time against a real car; a Formula Student
  engine's fuel map, which has no open measured reference; ICE coolant heat, which has one, missed by 34 % with the old
  default; pack and motor heat, over-predicted
  by 3.5–14 % against Simscape; skidpad energy 5 % low (diagnosed: camber thrust, load transfer and rolling loss at
  the wheel's spin). The combustion torque curve is declared, not modelled.
- **Wrong inputs that look right.** The entry checks miss a driver left out of the mass or an efficiency off by a
  dropped digit: values that are wrong but believable. Only a measurement catches those
  ([docs/GIGO_BENCHMARK_PLAN.md](docs/GIGO_BENCHMARK_PLAN.md)).

## Peer review

A manuscript describing the inverse synthesis is being prepared for journal submission. Industry
engineers have given technical reviews of drafts; it has not been peer reviewed yet. The software is archived at Zenodo,
[doi:10.5281/zenodo.23450788](https://doi.org/10.5281/zenodo.23450788).

## Independent feedback

People outside the project have commented publicly. These are statements, not measured tests. None of them give
numbers, a version or a method, so they count as feedback, not as evidence that KinematiK matches a real car.
Quoted exactly:

- **Daivik Tulsee, aerodynamics project lead (UP Racing)**, LinkedIn comment
  ([post](https://lnkd.in/p/g4sj_JGd)): "The pre-validation logic lining up with the baseline models was genuinely
  impressive: it's rare to find a tool that speaks the same language as the hand calcs and CFD."
- **SIT Formula Racing Team**, LinkedIn comment ([post](https://lnkd.in/p/gXUpeZUa)): "We truly appreciate the
  opportunity to explore and validate your work at SIT Formula Racing. […] It's been a pleasure contributing to
  your validation efforts."
- **Cosworth Electronics**, LinkedIn comment on the mutation testing ([post](https://lnkd.in/p/gvaMw7jC)):
  "Testing the tests is the bit most people skip, so 60,000 planted bugs is a serious effort." This is a comment
  on method, not an endorsement of KinematiK's results.

The test that would make this evidence is a team's blind test (`benchmarks/team-test/`): predictions sealed
before the test day, measured, and published either way.

## How this was built

The code for KinematiK is written by one author with AI assistance. That is why every claim
above comes with a script that re-runs it: the checks, not the author, are the
evidence. If one of them is wrong, open an issue.
