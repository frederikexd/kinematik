# Features


Detail for every subsystem. The [README](../README.md) has the short version.


## Coverage

One environment. Every subsystem. The entire car.

| Subsystem | What KinematiK does |
|---|---|
| **Suspension / Dynamics** | 3D constraint solver, camber gain, bump steer, roll centre migration, load transfer, grip balance, compliance, setup optimiser, GGV, transient, upright mount-plate DXF |
| **Aerodynamics** | Downforce & ground effect, wing/diffuser sizing, aero map, virtual wind tunnel, wing-section (airfoil) DXF |
| **EV Powertrain** | Motor architecture comparison, energy budget, regen, lap time, torque vectoring, motor-flange DXF, motor efficiency map over speed × torque, tyre rolling resistance, cornering drag and toe scrub from a `.tir` file, pack voltage and resistance with charge and temperature, pack self-heating along a lap; benchmarked against NREL FASTSim, GT-SUITE, MathWorks Simscape and measured data |
| **Combustion (ICE) Powertrain** | Engine curve against the intake restrictor, gears and shift points, clutch launch and 75 m, final-drive sweep, lap time, fuel per lap and for the endurance, CO2, engine heat into the cooling loop, engine braking against the brake balance, feasibility gate, engine-option comparison, engine efficiency map with an idle-fuel floor |
| **Accumulator** | Cell sizing, pack topology, FSAE-EV rules checks, thermal model, electrical feasibility gate, segment-box DXF |
| **Brakes** | Bias & lock-up, hydraulic sizing, bolt & bracket FoS, rotor thermal, fade test, rotor optimiser + rotor DXF export, caliper-bracket DXF |
| **Chassis / Frame** | 3D model, team fit, weight & CG ledger, handover export, node-gusset DXF, **Frame Planner** (node/tube frame graph with 3D wireframe, triangulation & load-path audit with per-defect fixes, Size C→B sourcing trade study, alternative-tubing equivalency screen, panel & attachment planner for seat/harness/floor/firewall/aero panels) |
| **Cooling** | Thermal sizing, heatmap, cross-subsystem heat propagation, radiator-core DXF |
| **Electronics** | PCB copper survival, signal integrity, HV/LV checks, **PCB Doctor** (import a real routed board — KiCad `.kicad_pcb` v5–v10, Altium/Protel ASCII, or a native binary `.PcbDoc` with no export step — diagnose real failures with the guilty trace named, one-click re-trace of under-sized copper on the text formats, multi-layer Trace Prescriber), sensor/PCB-bracket DXF |
| **Data Acquisition** | Integration with car-level electrical budget, DAQ-bracket DXF |
| **Cost & BOM** | FSAE Cost event, auto-seeded from Integration ledger, CSV export |
| **Integration** | Cross-subsystem ledger, coupling graph, risk propagation, manufacturing-release gate, **Verdict Center** (per-subsystem works / look-closer / attention) |
| **Frames & Datums** | Team coordinate convention charter, live floating datums with drift watch, frame Rosetta, migration wizard with SolidWorks XYZ export, sign-convention linter, judge-ready charter export, frame tags on every DXF / handover / ledger |
| **Proof Engine** | Quantified evidence grades with staleness decay, deterministic uncertainty attribution to lap time / energy / thermal / mass, evidence actions ranked by uncertainty retired per hour, sha256-sealed pre-registered validation contracts, PASS / FAIL / DISCREPANT verdicts |
| **Input plausibility** | Every powertrain input checked where it enters against the range real vehicles of its class fall in (general and Formula Student), cross-checks against the motor and engine curves, gearing and launch speed; a warning names the likely slip ("pounds typed as kilograms?"); efficiencies above 1 and a zero mass refused. Measured by a sealed garbage-in benchmark: 77 % of harmful input errors caught at entry on unseen Formula Student cars, no false alarms |
| **Saboteur** | Mutation testing for the input deck: ten catalogued corruption classes injected into a shadow ledger, silent-killer detection, tripwire checksums picked by deterministic detectability set-cover, sha256-sealed pre-flight sheets, corruption fingerprinting that names the garbage class from the tripped pattern |
| **Phantom Car** | The margin audit: disclosed design assumptions priced in σ of the evidence-graded ledger, a sha256-sealed team design percentile, ALIGNED/STACKED/NAKED/ANTI-HEDGED verdicts with releasable envelope and exposure priced, a two-cars contradiction detector, FORM reliability index β per load case, and a nominal / coherent / phantom comparison per objective |
| **Earshot** | The test-day power audit: laps-per-config and minimum detectable effect from the two-sample power formula with the lap budget set by the pack, exact linear-drift bias per AABB/ABAB/ABBA run order with swap costs, instrument-propagated delivered bands that decide the evidence grade a test earns (SHARPENS/MOOT), sha256-sealed session sheets with DETECTED / NOT-DETECTED (miss probability priced) / VOID verdicts |
| **Fusebox** | The failure-order audit: P(fails first) per element of every declared overload chain from evidence-graded capacity bands (deterministic quadrature, napkin-checkable pairwise form), FUSED/COIN-FLIP/INVERTED/UNFUSED/BREACH-RISK verdicts against a sha256-sealed Fuse Charter, three exact fixes per rival including evidence-grade sharpening, expected overload bill in $ and days, AS-DESIGNED/SURPRISE/BREACH incident judging with the free capacity datum |
| **Stochastic Inversion** | The manufacturing-yield audit: asymmetric per-point per-axis tolerance fields (shop presets + weld-pull bias, every bound editable), Monte Carlo yield through a self-pricing sensitivity linearisation verified by full-solve subsamples, ROBUST/MARGINAL/FRAGILE/SOLVER_LIMITED verdicts, per-metric fail anatomy and variance attribution, a robust nominal nudge that re-centres the cloud (verified against the original intent), and a metrology-fed Alignment Prescription that quantises to real shim steps, re-solves the shimmed car in full, and names unreachable metrics — RESTORED/PARTIAL/UNSHIMMABLE |
| **InverseGenesis** | The stochastic inverse engine: target kinematic curves drawn inside acceptance bands, per-point legal-volume boxes plus keep-out screening through the Phantom Envelope capsule dialect (wall, not penalty), deterministic damped Gauss–Newton reverse gradients through the full nonlinear solver, a multi-start build-yield co-optimizer over the Stochastic Inversion error fields with RESILIENT/TEMPERED/KNIFE_EDGE/NO_FIT verdicts, the resilience premium priced, full-solve verification of the winning yield, and named binding constraints when the intent is jointly unsatisfiable |
| **OmniCore** | The vehicle-synthesis referee: a deterministic mission-prompt grammar with a full consumed/assumed/ignored parse receipt, a shared-subsolve lattice (shop × actuator × volume budget) run through InverseGenesis, SimulForge + the Ghost audit and MorphMesh with each engine's verdicts reused unchanged, a five-axis Pareto front (composure, laps, mass, cost, yield) with a priority-weighted knee pick, per-config dominance receipts naming the strict dominator, every veto named by the engine (or the mission budget) that issued it, and a self-healing digital twin: banded telemetry baseline, Degradation-preset defect signatures cosine-matched against measured drift (an honest "matches nothing" below threshold), deliverable-moment gain de-rate, and a printable t = s·tan θ camber shim |
| **DFMEA** | Live failure mode analysis, pre-seeded rows, RPN recompute, action tracker |
| **Registry** | Component source of truth, version history, sign-off, CAD provenance parsing |

---


---

# Recent additions


## 🔋 Powertrain, benchmarked — and wrong inputs caught where they enter

A pre-validation tool is only worth trusting if its own numbers hold up, so the EV and combustion powertrain was put
against four independent references, with the blind rounds sealed on GitHub before they ran:

- **NREL FASTSim 3.1.0, identical inputs:** 20 of 20 vehicle-cycle cases, worst energy difference 0.04 %, and a sixth
  car never used before within 0.04 %.
- **Five published GT-SUITE studies:** 41 of 44 results within 5 %.
- **MathWorks' Simscape Formula Student model, blind:** 28 of 39 metrics within 3 %; energy, current, voltage, pack
  resistance and the 75 m launch 28 of 29.
- **Measured data:** Argonne National Laboratory's dyno (energy 3.7 %, fuel 3.8 % on average, launch within 1 %) and a
  Formula Student team's race telemetry (pack voltage sag 3.7 %).

The physics behind it is new: motor efficiency over speed and torque, tyre rolling resistance, cornering drag and toe
scrub from a `.tir` file, rotating inertia, a pack whose voltage and resistance follow charge and temperature and heat
it along the lap, and an engine efficiency map with an idle-fuel floor (PHYSICS.md §25.6).

**Input plausibility** (`suspension/plausibility.py`) checks every powertrain input where it enters: against the range
real cars of its class fall in, against the motor and engine curves it must agree with, and for gearing and a launch
speed that fit the engine. A warning names the likely slip ("pounds typed as kilograms?"), and an efficiency above 1 or
a zero mass is refused. A sealed garbage-in benchmark measured it: from 0 of 120 harmful errors caught at entry before
the checks to 77 % on Formula Student cars they were never written against, with no false alarms; beside FASTSim as a
second opinion, every harmful error. What it cannot catch is named too: a value that is wrong but still believable,
such as a driver left out of the mass.

Details: `docs/POWERTRAIN_VALIDATION.md`, `docs/GIGO_BENCHMARK_PLAN.md`, VALIDATION.md.


## 🧭 Frames & Datums — one convention, whole team, zero ambiguity

Every formula team has had this exact Discord argument:

> *"should i change my model to sae coordinates? … honestly it might be a full redo cause i have a lot of measurements that are plane-specific"*
> *"I was asking how something affected packaging in x and y and someone was like: wait, what are we defining as x and y"*
> *"we won't rly know the center of gravity until the master assembly is completely put together… the chassis changes length sometimes, so relativity to the front axle changes too"*
> *"Idk if judges prefer it"*

Four distinct failures hide in that thread — no declared convention, migration priced as a full redo, origins that drift as the design converges, and nobody able to defend the choice at design judging. **Frames & Datums** (✅ Checks & Integration, shared spine — every subteam sees it) fixes all four:

- **Team convention charter.** Declare one frame — ISO 8855, SAE J670, ISO 4130, the KinematiK internal frame, a typical SolidWorks setup, or a custom frame built from direction words (+z is derived from x × y, so declaring a left-handed frame is mathematically impossible). Saving logs a Decision in the Registry so next year's cohort inherits *why*, and exports a **judge-ready one-page charter**: axis triad, rotation senses, phrasebook, and a one-line answer for the design judge.
- **Floating datum watch.** Front axle, rear axle, mid-wheelbase and CG datums resolve **live** from the vehicle parameters. When the wheelbase stretches or the CG moves, the tab reports exactly how many millimetres each datum drifted since the charter was saved — CG-relative dimensions can't silently rot, so you *can* base designs on a datum that moves, because you're told when it moved.
- **Rosetta.** One point or free vector, shown in every convention simultaneously plus plain English ("585 mm left of centreline, 310 mm above ground"). Paste the *words* into chat, not the bare numbers. Free-vector mode shows the classic sign trap live: a +Z tyre load in SAE J670 is −Z in ISO 8855.
- **Migration wizard — the "full redo" killer.** Convert the live hardpoint set or any `name,x,y,z` CSV between frames *and* datums in one pass, with a per-point audit and a **SolidWorks Curve-Through-XYZ export** so every migrated point lands back in CAD as a sketchable reference. Days of retyping becomes two minutes.
- **Sign-convention linter.** Per-defect findings with fixes: below-ground points (a Z-down import), mirror-pair asymmetry (a Y-left/Y-right flip), metres imported as millimetres, wrong-datum envelope violations.
- **Frame tags on everything leaving the platform.** Every DXF's annotation block, the handover report, and the Integration ledger banner carry the declared convention — a section opened in CAD months later still says which way x/y/z point. If no convention is declared, the handover says **UNDECLARED** out loud instead of silently omitting it.

Rotation senses are *computed* from the frame basis via the right-hand rule, never memorised — which is how the tool knows, and shows, that SAE +yaw is nose-right while ISO +yaw is nose-left, and SAE +pitch is nose-up while ISO's is nose-down. (The hardpoint editor's own header used to mislabel its x-rear/y-right/**z-up** frame as "SAE" — SAE J670 is Z-*down*. Fixed: it's ISO 4130-style, and it says so.)

All frame maths lives in `coordinate_frames.py` — pure Python, importable without Streamlit, self-tested with exact identities (`python3 coordinate_frames.py`). See `FRAMES_DATUMS_USAGE.md`.

---

## 🎯 Proof Engine — certainty as a budget, pass criteria sealed before the run

No CAE, PLM, or requirements tool answers the two questions that actually govern the week before ANSYS: *which validation is worth doing first*, and *what counts as a pass, decided before the result exists*. The Proof Engine (✅ Checks & Integration, shared spine) answers both:

- **Quantified uncertainty ledger.** Every declared number carries a ± from a five-step evidence grade — guess ±40 %, estimate ±20 %, modelled ±10 %, measured ±3 %, verified ±1 % — and the band **inflates with age** (a measurement's uncertainty doubles at its staleness half-life, capped at guess). A checkbox can never claim *measured*; only a dated claim with a source can.
- **Variance attribution.** Deterministic one-at-a-time perturbation propagates every band to the objective you pick (lap time, endurance energy, pack thermal margin, mass) and shows which inputs dominate: *"±1.9 s on lap time; 61 % of it is a CG height nobody has measured."* Reproducible by hand — same ledger in, same numbers out, always.
- **The ranked proof plan.** A catalog of evidence actions — corner scales, tilt-test CG, coast-down, dyno pull, flow bench, pack thermal log, strain-gauged mount, an ANSYS study — ranked by **uncertainty retired per hour**. Corner scales can outrank ANSYS, and the arithmetic shows exactly why. The plan exports as a pinnable one-page markdown with the frame charter stamped on it. This is value-of-information planning: the literal list of questions worth asking the expensive tools.
- **🔏 Pre-registered validation contracts.** Borrowed from experimental science and never before shipped in an engineering tool: the acceptance band and criterion are fixed and **sha256-sealed before the run**. Judging fills a result block and never touches sealed fields; edit the band afterward and the seal breaks — and a broken seal refuses judgment out loud. "FoS 1.05 is probably fine" can never be decided after seeing the result.
- **The three-way verdict.** Every contract carries a plausibility envelope (prediction ± 3σ from the ledger — computed, not chosen). PASS inside the band. FAIL outside the band but plausible — a design finding, caught before the first cut. **DISCREPANT** outside the envelope — the run and the ledger disagree about reality, so neither number is acted on until units, frame, BCs, and geometry version are audited. A failed design and a garbage run finally stop looking the same.

All of it lives in `suspension/proof_engine.py` — pure Python, headless, self-tested (`python3 -m suspension.proof_engine`), with the UI in `ui/proof_planner.py` as the first tab under the new `ui/` module pattern. See `docs/BOTTLENECKS.md` for the full prevalidation bottleneck map this feature closes.

---

## 🧨 Saboteur — mutation testing for the input deck. Which errors would you fail to notice?

The Proof Engine's DISCREPANT verdict catches the garbage run that looks *impossible*. That leaves the deadliest class untouched: **the garbage that looks fine**. A pounds-into-kg slip on one subsystem, the kilo prefix slipping on a heat load, a Z-down hardpoint sheet in a Z-up deck, one subsystem silently missing from the mass roll-up — each can move the answer by an amount that sits comfortably inside the plausibility envelope. The run comes back, the number is believable, the sealed contract says PASS, and the team acts on it. Nobody audits a result that confirms what they expected.

Software engineering solved the mirror-image problem decades ago: **mutation testing** — deliberately inject known bug classes, see which ones the test suite fails to notice, and you know exactly where its holes are. No CAE, PLM, or requirements tool has ever pointed that idea at an engineering input deck. The Saboteur (✅ Checks & Integration, shared spine) does:

- **The sabotage sweep.** Ten catalogued corruption classes — each one a documented, real failure from the bottleneck map (unit thousandfold slips, inches-into-mm, lb-into-kg, lb·ft-into-N·m, frame Z flips, dropped and double-counted roll-up terms) — are injected one at a time into a shadow copy of the uncertainty ledger. For every (corruption, target) pair the sweep asks: *would anyone notice?* On a representative FSAE-EV deck, the answer is brutal: **only ~8 % of catalogued corruptions push the result outside its own 3σ envelope.** The other 92 % would come home from ANSYS wearing a plausible face.
- **Tripwires chosen by arithmetic, not folklore.** A tripwire is a cheap checksum recorded *alongside* the run — rolled-up mass from the mesher's printout, CG height sign, torque-per-power (implied motor base speed), implied pack voltage, heat-loss fraction. The distinction that makes them work: a tripwire compares the run against **the deck**, not against reality. However uncertain the declared numbers are about the real car, a solver that consumed the declared deck must reproduce the deck's own arithmetic to a tight consistency tolerance — so the wires stay sharp precisely when the deck is most uncertain, which is when garbage is most likely. A greedy set-cover picks the fewest wires that expose the most silent corruptions; four wires typically take detection from ~8 % to **100 %** of the catalog.
- **Sealed like a contract.** The wire set, expected values, and bands are sha256-sealed before the run. A skipped tripwire is not a passed one; an edited sheet refuses to judge.
- **The garbage names itself.** When readings come back and a wire trips, the deviation pattern is matched against every predicted corruption signature (cosine similarity on band-normalised deviations — deterministic, checkable by hand). The verdict is not "something is wrong" but *"this signature matches pounds-into-kg on the accumulator mass, magnitude 1.0× predicted."* The audit that used to eat an evening starts with a named suspect. A pattern matching *nothing* in the catalog says so honestly instead of naming a false suspect.
- **Honest blind spots.** Any corruption invisible to the result *and* to every available wire is listed out loud, with the only remaining defence named (measure that input directly) — and the coverage number charges for it. A cap-shortened sheet charges its truncation victims the same way. No unearned green boards, including this tab's own.

Why no one has built it: a tool that tells you which of a solver's answers would be undetectably wrong is a tool no solver vendor will ever ship. And it costs the team **zero new data entry** — it reuses the exact uncertainty ledger the Proof Engine already maintains.

All of it lives in `suspension/saboteur.py` — pure Python, headless, self-tested (`python3 -m suspension.saboteur`), UI in `ui/saboteur.py`. See bottleneck **#12** in `docs/BOTTLENECKS.md`.

---

## 👻 Phantom Car — the margin audit. Nobody has ever added your conservatism up.

The Proof Engine prices what the team doesn't know. The Saboteur catches a deck that lies. That leaves the third failure mode — the one that makes formula cars fat and DNFs endurance anyway: **every subsystem hedges the same uncertainty separately, in secret, and nobody adds it up.** The brakes lead quietly sizes for the car "if it comes in heavy." The structures lead takes a worst-case load *and* stacks FoS 1.5 on top — margin on margin, on a number whose evidence grade was GUESS, so the bracket is defending a 4σ statistical event and the mass bill for defending that impossible car lands on the real one. Meanwhile the energy budget — the number that actually ends an endurance — consumes the *same mass* at its optimistic target value, naked. The deck now describes at least two mutually exclusive cars, everyone believes they were prudent, and the total conservatism of the design has never once been a number. Aerospace primes run staffed margin-management processes for exactly this; no CAE, PLM, or requirements tool computes it, and nothing a student team can afford even names it. The Phantom Car (✅ Checks & Integration, shared spine) does:

- **Disclosure, not new work.** Each consumer of a deck number states the design value its sizing *actually uses* — a number that already lives in its spreadsheet — plus any factor applied on top. A built-in FSAE-EV consumption map seeds the form; seeds start at nominal on purpose, so a fresh audit says NAKED where nobody has disclosed cover instead of fabricating prudence.
- **Every hedge priced in the deck's own currency.** "Assumes 250 kg" is opinion; "hedged **+2.1σ** on an *estimate*-grade mass" is arithmetic. The σ pricing every hedge is the exact evidence-graded, staleness-inflated band the Proof Engine already maintains — one ledger, third consumer, zero new physics.
- **One sealed Margin Charter.** The team declares a single design percentile for the whole car — *we design to the 95th-percentile car* — sha256-sealed like a validation contract. Every disclosure is judged against it: **ALIGNED**, **STACKED** (the excess priced as releasable envelope in the quantity's own units), **UNDER-COVERED**, **NAKED** (naming the evidence grade it's naked on), **ANTI-HEDGED** (designing to a car the ledger says doesn't exist — called out even when a fat FoS papers over it). Edit the sealed percentile afterward and the audit refuses to judge, out loud.
- **The two-cars detector.** Assumed design values more than 1σ apart on the same quantity mean the deck provably describes more than one car — brakes stopping 250 kg while the energy budget feeds 228 — and the audit names both consumers and the width of the disagreement. The contradiction the Integration ledger kills for *values*, applied for the first time to *assumptions*.
- **β — the improbability each load case defends against.** A consumer stacking worst cases on several inputs is designing to their joint worst case; β = √(Σz²) is the same first-order reliability index (FORM) professional reliability engineering uses, computed from the σ your evidence grades already imply, odds in English: *"this bracket load case is a 1-in-2,300,000 car."*
- **The three cars.** Per objective — lap time, endurance energy, thermal margin, mass — the audit evaluates the **nominal** car, the **coherent** charter-percentile car, and the **phantom**: every channel at the most adverse value any consumer assumed, the union of everyone's private fears. The gap is the design envelope currently spent defending cars the deck's own σ says are statistically impossible — reported honestly as *envelope*, never as promised savings, because releasing it is a design decision and pricing it is this tab's job. Undisclosed consumers are listed as unaudited blind spots, never absorbed into a green board.

Why no one has built it: margin stacking is invisible to every tool in the chain *by construction* — a solver sees one load case at a time and cannot know it was hedged upstream, PLM sees files, requirements tools see targets. The information needed to add margins up (the numbers, their σ, and who consumes them) has never lived in one system before. In KinematiK it already does, so the feature is a join, not a data-entry burden.

All of it lives in `suspension/phantom_car.py` — pure Python, headless, self-tested (`python3 -m suspension.phantom_car`), UI in `ui/phantom_car.py`. See bottleneck **#13** in `docs/BOTTLENECKS.md`.

---

## 🎙️ Earshot — the test-day power audit. Can the session even hear the answer?

The Proof Engine says *which* test is worth doing. The Saboteur guards the deck it feeds. The Phantom Car audits the hedges around it. Earshot asks the question every one of them skips — the one clinical trials have refused to start without for fifty years and no engineering tool has ever asked of a test day: **as planned, is the answer within earshot?**

Three ways a team's scarcest resource dies quietly, all three lived by every team:

- **The deaf A-B test.** The predicted wing gain is 0.3 s; the driver's lap-to-lap σ is 0.8 s. Detecting that at 80 % power needs **112 laps per configuration** — the arithmetic is two lines, and nobody runs it. The pack holds 40 laps. The session was dead at breakfast, and the inevitable "inconclusive" gets read as *"the wing doesn't work"* — a real gain, falsely buried, which is worse than not testing. Earshot computes laps-needed, the **minimum detectable effect** of the session actually booked ("20 laps per config can hear 0.71 s, not your 0.30 s"), and the miss probability if you run it anyway — with the lap budget derived from the pack itself (usable kWh over kWh-per-lap: the EV test plan is spent in the same currency the race is). Verdicts: **RESOLVABLE / UNDERPOWERED / SWAMPED**.
- **The confounded run order.** Tires wear, the track rubbers in, the pack sags. Run all the A laps then all the B laps — one wing swap, so it's what tired teams do — and a 0.03 s/lap tire drift plants a **0.6 s bias** in the comparison: twice the hunted effect. The ordering audit computes the exact bias a linear drift injects into AABB / ABAB / ABBA (mean lap index of A minus B, times drift — checkable on a napkin) next to the swap cost each ordering pays, declares **CONFOUNDED** when drift alone rivals the effect, and reserves burn-in laps that count for nobody, because driver learning is the steepest drift of all.
- **The measurement that teaches nothing.** A tilt test at 8° with a half-degree protractor puts ±6 % on CG height from the angle term alone — the 1/(sin θ·cos θ) partial says so, and shows why 20° works where 8° can't. Instrument propagation states the band each parameter test will *actually deliver* — and therefore the evidence grade it **EARNS**: the Proof Engine's promised MEASURED ±3 % is now earned by arithmetic, never claimed by a checkbox. A plan whose delivered band can't beat the ledger's current band is called **MOOT** before anyone loads the trailer, with the dominant error term named so the plan can be fixed instead of abandoned.
- **The sealed session sheet.** δ, σ (with σ's own evidence grade stated), α, power, run order, laps, burn-in, abort criterion, and the MDE — sha256-sealed before the trailer loads, exactly like a validation contract. A shortened session judges **VOID** instead of quietly widening its own goalposts; a **NOT-DETECTED** comes back carrying the sealed probability that a real effect hid — absence of evidence, priced, never shrugged. The sheet exports as a pinnable markdown run order (`ABBAABBA…`) with the frame charter stamped on it.

Why no one has built it: the power analysis lives in statistics packages that have never heard of a car; datalogger vendors profit from sessions run, not sessions cancelled; CAE vendors sell solver hours. The a-priori question needs the predicted effect, the driver's noise floor, the pack's lap budget, and the current uncertainty bands **in one place** — in KinematiK they already are, so Earshot is a join, not a data-entry burden: one new number (driver σ, itself measurable from ten baseline laps) buys the whole audit.

All of it lives in `suspension/earshot.py` — pure Python, headless, self-tested (`python3 -m suspension.earshot`), UI in `ui/earshot.py`. See bottleneck **#14** in `docs/BOTTLENECKS.md`.

---

## ⛓️ Fusebox — the failure-order audit. When something must break, does the car choose what?

The Proof Engine prices what you don't know. The Saboteur catches a deck that lies. The Phantom Car totals the hedges. Earshot checks the test can hear. Fusebox asks the first question about the **physical** car that none of them — and no tool in the industry — has ever asked: a big enough hit *will* break something on every load chain; **which element goes first, and did anyone choose it?**

Electrical engineering made choosing the victim a design act 150 years ago: the fuse — cheap, sacrificial, stocked in the box — is *designed* to die so nothing expensive does. Mechanical load paths on a formula car choose by accident, and worse: under the deck's own evidence-graded σ, the order isn't even determined. A MODELLED FoS 1.35 tie rod against a GUESS-grade FoS 1.8 upright is not "tie rod first" — price both capacities with the bands the Proof Engine already maintains and **the upright loses the race roughly one curb strike in four**, silently swapping a $45 rod-end afternoon for a $900, six-week, competition-ending billet part. On an EV it escalates from lead time to safety: the accumulator container and cell restraint must be *last* in every ordering — a claim believed by construction and verified by nobody. Fusebox (✅ Checks & Integration, shared spine) makes the ordering a computed, sealed, judged design object:

- **The pecking order.** Each declared overload chain (curb strike, wing/cone strike, tow yank, side load into the accumulator bay — four seeded archetypes, fully editable) gets P(fails first) per element from the first-order statistics of the minimum of independent normal capacities: mean = the element's FoS at the load *it* sees, σ = FoS × the exact evidence-graded, staleness-inflated band law the Proof Engine assigns that grade — one pedigree law, **fifth consumer**, zero new physics. Deterministic fixed-grid quadrature; for two elements it collapses to Φ((μⱼ−μᵢ)/√(σᵢ²+σⱼ²)), checkable on a napkin.
- **Verdicts against a sealed Fuse Charter.** The team designates the intended fuse per path and one confidence for the car, sha256-sealed. Each path judges **FUSED** / **COIN-FLIP** (the ordering is undetermined at the deck's own σ — the contenders are named with their odds) / **INVERTED** (a structural part is the likely victim, priced in $ and days against the intended fuse) / **UNFUSED** (no fuse-grade element exists on the chain at all) / **BREACH-RISK** — any forbidden (S3) element carrying more first-failure probability than the sealed tolerance, and this verdict outranks every other.
- **Fix arithmetic, not fix folklore.** For every rival threatening the designated fuse, three levers solved *exactly* from the pairwise formula: soften the fuse to the printed FoS (floored at 1.10 — a fuse that pops at 1.0 pops in normal driving), stiffen the rival to the printed FoS, or **sharpen the rival's evidence grade** — the lever no redesign meeting ever tables. A strain-gauged pull test on the upright can buy the same ordering certainty as three weeks of re-machining, because half the coin flip was never mechanics — it was a GUESS-grade band doing the flipping. When a rival's band grows as fast as any FoS you add, the tool says so: *no amount of metal fixes an unknown.*
- **The overload bill.** Conditional on the hit landing: Σ P(first) × cost, and the same in days of downtime, next to the bill of the intended fuse. The gap is the price of the unmanaged pecking order — an expected value, stated as conditional on the event, never a promised saving.
- **Incident judging — the free datum.** When something actually breaks, the sealed charter judges **AS-DESIGNED / SURPRISE / BREACH**, and every verdict banks the one consolation prize of a breakage: reality just measured that element's capacity — re-grade it and the whole pecking order sharpens at zero cost. An edited charter refuses to judge, out loud.

Why no one has built it: fuse coordination is a solved discipline in electrical protection and a staffed frangibility process at aerospace primes, and it exists in no tool a student team can afford — because the ordering needs every element's capacity, the σ its evidence quality implies, its cost and lead time, and the map of which elements share a path, *joined*. A solver sees one part per run by construction. In KinematiK the σ law, the costs, and the chain already live together, so Fusebox is a join plus one honest declaration per path.

All of it lives in `suspension/fusebox.py` — pure Python, headless, self-tested (`python3 -m suspension.fusebox`), UI in `ui/fusebox.py`. See bottleneck **#15** in `docs/BOTTLENECKS.md`.

---

## 👻🔩 Ghost Topology — the geometry the car actually has mid-event, and whether it's sabotaging the geometry you drew

Every kinematics solver in the industry runs the links **rigid**, exports one hand-picked static load case to FEA, and stops. Nobody closes the loop where the deflected part changes the geometry, the changed geometry changes the tyre force, and the changed force changes the deflection — because closing it the honest way means co-simulating nonlinear FEA against multibody dynamics, an enterprise licence and a workstation that melts. So a student team throws a safety factor at one static case and never sees that **the geometry the tyre operates on at the load peak is not the geometry anyone designed.** KinematiK already owns every piece of that loop as a tested standalone part — the rigid corner solver, the member load-path resolver, the quasi-static compliance coupling, the 1.5-on-yield screen, and a transient integrator producing per-corner load histories at millisecond resolution. Ghost Topology (✅ Design & Sizing) is the **join**: it walks a transient overload and, at each audited instant, solves the deformed suspension state under that instant's loads and reports the three things the siloed workflow structurally cannot see.

- **Geometry drift vs rigid intent.** Camber, toe, instant-centre, roll-centre height and contact-patch, ghost minus the rigid design value *at that instant's travel*, sampled through the event. Soft enough links don't just erode the intent — they **invert** it: a designed-negative outer wheel driven positive while it's loaded, the grip-losing sign flip that a static spreadsheet cannot show. `COMPLIANCE_INVERTED` is its own headline verdict.
- **Load-path migration.** The same wheel load reacted through the rigid geometry vs the ghost geometry lands on different force lines, so the FoS FEA screened at the static case is not the FoS the part sees mid-event. The tab shows the member-by-member share shift at the worst instant — the redistribution the export-one-case workflow throws away.
- **Transient structural margin, traced.** Every member's FoS on yield in tension and yield **and** pinned-pinned Euler buckling in compression (the honest column for a spherical-jointed two-force member — same screen as the bracket audit and the tube frame), evaluated through the whole event instead of at one hand-picked case, against the team's standing 1.5 rule. The dip a static check can't see becomes the exact load case — *which instant of which event* — to hand the FEA seat, with the pass criterion attached.

And it closes the loop the siloed tools cannot: the **tyre-force feedback**. Compliance camber and compliance steer move the tyre's operating point, which moves the lateral force, which moves the deflection. Per instant that's a scalar fixed point, and its contraction ratio is **measured**, not assumed — `loop_gain = d(feedback force)/d(applied force)`. |gain| < 1 is a contraction: the closed-loop force is the geometric-series sum, and the gain *is* the reported stability margin. |gain| ≥ 1 is `FEEDBACK_DIVERGENT` — compliance-induced instability, no quasi-static equilibrium on that branch — said out loud instead of printing a fixed point that doesn't exist.

Why no supercomputer: **time-scale separation, stated and priced.** A link's structural modes live at hundreds of Hz to kHz; the chassis dynamics live at ~1–20 Hz. Across that gap the structure tracks its load quasi-statically, so the co-simulation collapses to the already-tested compliance solve evaluated *algebraically* along the load history — a few corner solves per audited instant, cached across near-identical loads. Laptop arithmetic. The same statement prices the limit: sub-5 ms load edges (a curb-strike impact) break the separation, and those instants are **flagged per instant** as a structural-dynamics question the tool refuses to answer, rather than quietly answering anyway. A member past yield voids the elastic geometry beyond that instant instead of plotting through it. Honest scope — quasi-static, one corner at a time, no plasticity — is in the module docstring and the report footer.

All of it lives in `suspension/ghost_topology.py` — pure Python, headless, self-tested (`python3 -m suspension.ghost_topology`), UI in `ui/ghost_topology.py`. See bottleneck **#16** in `docs/BOTTLENECKS.md`.

---

## 🎲🛡️ Stochastic Inversion — the car the welder will actually build, and the shim stack that saves it

Every tool in the chain — including this repo's own kinematics tab until now — takes hardpoints as **exact** coordinates. Tolerance lives in a drawing note that nothing downstream ever simulates. On the floor the car is a random draw from a cloud around the design: hand welds pull tabs 1–2 mm and pull them *toward the bead* — a **bias**, not just a scatter — jig errors stack, rod ends carry play. So the deck describes one car, the welder builds another, and a geometry optimised to a knife-edge peak ships fragile: the season's tuning was tuning a car that was never going to exist, and the first anyone learns of it is the tyre stickers coming back wrong at a test day nobody can afford to repeat. Stochastic Inversion (✅ Design & Sizing) makes buildability a computed number and closes the metrology loop back to a shim stack:

- **The manufacturing yield.** Declare the *asymmetric* per-point, per-axis error field the shop actually holds — three presets seed it (hand-welded tabs, jig-welded, CNC/machined, plus a weld-pull bias on any axis; welded wishbone inners get the weld class, tie-rod and outboard joints get the machining class, every bound editable) — and the kinematic acceptance bands (camber, bump steer, RC height, scrub, caster). Thousands of buildable cars sweep through the forward solver and the yield is the fraction that stay in-band. Verdicts: **ROBUST / MARGINAL / FRAGILE / SOLVER_LIMITED** — that last one names a nominal sitting near a kinematic singularity, a fragility no shim fixes.
- **The linearisation that prices itself.** The honest trick is one central-difference sensitivity matrix (40 corner solves) that propagates the whole cloud in microseconds — and every linear-mode yield ships with a verification subsample of *full nonlinear solves* whose pass/fail agreement is printed next to the number. Below 98 % agreement the result demotes itself and tells you to run full mode. Never a fast answer without its price tag.
- **The anatomy of the failures.** Per-metric fail fractions name which band kills the yield, and first-order variance attribution names which tab's tolerance drives that metric — so "build a jig for the upper rear inner" comes out of arithmetic, not a meeting.
- **The robust nudge.** An asymmetric field means E[Δmetric] = J·μ ≠ 0: the *expected* as-built car is off-intent before the first cut. The nudge solves the nominal shift that re-centres the whole cloud inside the bands — aim up-wind of the weld pull — clamped to declared per-point freedom, verified by full solves judged against the **original** intent so the goalposts cannot quietly move. A centred field gets the honest sentence (no nominal shift can raise a linear yield around a centred cloud — jig the tabs or widen the bands) instead of a fabricated optimum.
- **The Alignment Prescription.** Once the chassis *is* welded: paste the CMM / caliper as-built coordinates (a >25 mm shift is refused as a units-or-frame slip — the Saboteur lesson — never shimmed), declare the adjusters the car really has (point, axis, range, shim step), and the prescription solves, quantises to the shim step, clamps to the ranges, and then **re-solves the shimmed geometry in full** — the residual printed is the one the real car will carry. A metric in the null space of the declared adjusters is named **unreachable** instead of rounded away. Verdicts: **RESTORED / PARTIAL / UNSHIMMABLE**. Alignment day becomes arithmetic instead of folklore.

Scope, honestly: independent per-point errors (a jig shifting a whole cluster together is a nominal move, not a field), links built-to-fit (manufacturing error only — Ghost Topology owns the loaded deflection), kinematic intent only. The surviving population is exactly what Ghost Topology, Phantom Envelope and ThermicPatch should receive: a distribution instead of a point.

All of it lives in `suspension/kinematik_stochastic.py` — pure Python, headless, deterministic, self-tested (`python3 -m suspension.kinematik_stochastic`), UI in `ui/kinematik_stochastic.py`. See bottleneck **#17** in `docs/BOTTLENECKS.md`.

---

## 🧬 InverseGenesis — draw the curves; the engine generates the geometry

Every kinematics tool on earth — this repo's included, until now — runs the design loop in the one direction nobody wants: guess coordinates, solve, read the curves, wince, guess again. The intent was never coordinates; it was *"~1° of camber gain, dead bump steer, a roll centre that doesn't dive"* — and engineers burn days of the season translating that into x/y/z millimetres by hand. The few inverse routines industry has make it worse in a subtler way: they optimise to the target *exactly*, which parks the answer on a sensitivity knife-edge, and every one of them assumes a perfect machinist — so the "optimal" geometry is precisely the fragile car Stochastic Inversion exists to catch, generated on purpose. And none of them knows where the headers are. InverseGenesis (🛠️ Design & Sizing) runs the loop backwards, inside the packaging reality, with the shop holding a veto:

- **Draw the intent, not the coordinates.** Target kinematic curves over wheel travel — camber, toe, roll-centre height, scrub — each station inside an acceptance band you set. The band is a design decision *and* a currency: fit residual spends it first, and only the leftover headroom absorbs weld scatter, so the fit and the buildability are priced in one unit.
- **The physics-informed boundary filter.** Candidates are never free points in space: every search step is clamped to a per-point **legal volume** box, and every geometry is screened against keep-out volumes queried through the exact Phantom Envelope capsule dialect — a carved envelope of a *neighbouring* assembly, or a declared box for "the header lives here." A coordinate that hits the curves from inside an exhaust primary is unrepresentable, not merely penalised — the filter is a wall.
- **Deterministic reverse gradients.** Each iteration builds the Jacobian of the band-weighted curve residual through the full nonlinear corner solver (central differences — the exact reverse sensitivities backpropagation would produce, computed honestly because the forward solver is fast enough to differentiate) and takes a damped Gauss–Newton step: linearise, step, clamp, reject on keep-out contact, adapt. No black-box optimiser, no population magic; the same seed gives byte-identical geometry every run, and every step is checkable arithmetic.
- **The Build-Yield Co-Optimizer.** The stage no textbook inverse routine has. Multiple deterministic starts yield a family of curve-hitting candidates, and each is charged for its manufacturing fragility against the Stochastic Inversion error field — the asymmetric per-point weld/jig tolerances the shop actually holds — through the candidate's own sensitivity matrix. A geometry that nails the target dead-centre but collapses when a welder pulls a tab 1.5 mm is verdicted **KNIFE_EDGE and rejected** in favour of the slightly-off-centre candidate the shop can hold, and the **resilience premium** — the yield the winner bought by moving off the knife edge — is printed. The engine optimises for the car that gets built, not the car on screen.
- **The linearisation, priced; the impossibility, named.** The winning yield ships with a full-nonlinear verification subsample and its pass/fail agreement, self-demoting below the honesty floor — the Stochastic Inversion doctrine, inherited whole. And when the bands, the boxes and the field are *jointly* unsatisfiable, the engine says exactly that — naming the binding band, the clamped box face, or the violated keep-out — and offers the closest legal car instead of fabricating an optimum. "Your targets and your shop disagree" is a result, not a failure.

Verdicts: **RESILIENT / TEMPERED / KNIFE_EDGE / NO_FIT**. Scope, honestly: the rigid corner solver (take the generated geometry straight to Ghost Topology), independent per-point errors, and keep-out screening of each pickup as a probe sphere — inflate it to cover the bracket, and never feed the engine this corner's own envelope, whose capsule endpoints would always violate.

All of it lives in `suspension/inverse_genesis.py` — pure Python, headless, deterministic, self-tested (`python3 -m suspension.inverse_genesis`), UI in `ui/inverse_genesis.py`. See bottleneck **#18** in `docs/BOTTLENECKS.md`.

---

## 🕸️🔩 MorphMesh — the bracket that grows itself, and the shop floor that vetoes the growth

Generative design is the industry's shiniest demo and its most reliable scrap-bin filler. The commercial tools grow a beautiful organic part against **one static load arrow** — but a transient event never loads a chassis tab from one direction; the force line *migrates* as the car takes the curb, and the sign flips as the wishbone swings from tension to compression. Then the grown part meets the floor: a hand welder cannot hold a 1.5 mm rib next to a bead, a router cannot cut what its accuracy cannot place, and the "optimal" topology gets redrawn by eye into the same rectangular tab the team would have made anyway — the optimisation run was theatre. MorphMesh (🛠️ Design & Sizing) closes both gaps at once, because both halves already live in this repo: the shifting load history comes from Ghost Topology's transient audit, and the shop's honest limits come from the same class names Stochastic Inversion declares.

- **The load fan.** The per-instant member force from a Ghost Topology transient audit — magnitude *and* the deformed link line it acts along — is condensed into ≤ N exposure-weighted load cases: every distinct direction the force sweeps through, weighted by its share of the event's load exposure, with wrap-safe angles and sign reversals kept as **opposing arrows** (a tension↔compression flip legitimately loads the tab both ways; a vector mean would cancel it away, so each sign lobe keeps its own case, and the reversal is named). A direction-static event collapses to one arrow on its own; the fan's out-of-plane share is reported, never hidden.
- **Dynamic stress-path generative topology.** A multi-case SIMP growth (density filter → smoothed Heaviside projection with β-continuation, optimality-criteria update on the *physical* volume) minimises exposure-weighted compliance against **the whole fan at once** — so the shape ribs along the migrating load paths and strips the metal no case ever stresses, instead of over-serving one hand-picked arrow. The result ships with the exposure-weighted **stress-path map** (principal direction × magnitude per cell) so a reviewer can see *why* every rib exists.
- **The manufacturing-constrained mesh — the shop's veto.** After every growth the binarised shape is **measured**, by morphological opening, against the declared fabrication limits: minimum rib = web floor + 2× positional accuracy (each cut edge lands within ±u), with a stricter rule inside the heat-affected zone by the weld anchor (a stated screening heuristic, not a welding simulation). The three shop classes carry the same names as Stochastic Inversion's presets — **hand_weld / jig_weld / cnc** — or read a declared `ToleranceField` directly, so the shop's own error cloud *is* the veto. A shape with ribs the floor can't hold is **REJECTED** — not smoothed, not warned about — and the growth re-runs at a coarser enforced feature size, up to four rounds.
- **The premium of buildability, priced.** When a rejection forces coarsening, the result prints exactly what buildability cost: the compliance given up versus the first (unbuildable) growth and the feature size gained. That one number is the argument for buying a jig — or the receipt for keeping the hand welder. When *no* shape inside the volume budget satisfies the declared shop, the verdict is **UNBUILDABLE**, said out loud, instead of a shape that will be scrap.
- **The structural screen and the deliverables.** The surviving shape is re-solved at the fan's **peak** amplitudes and screened by plane-stress von Mises against the standing 1.5-on-yield rule (the ghost/bracket doctrine); a failing screen prints the linear thickness fix and points at the FEA queue. Exports: cells CSV, a pixel-exact outline the CAD seat traces, the JSON audit summary, and a markdown report with the full rejection ledger — every round, what the opening measured, who signed.

Verdicts: **FORGEABLE / COARSENED / UNBUILDABLE / LOAD_STARVED / SOLVER_LIMITED**. Scope, honestly: a 2D plate idealisation of tabs and webs (the fan's dropped out-of-plane share is reported; a genuinely 3D fan earns a warning, not silence), a screening FoS, and a morphological length-scale audit — the shape is the *input* to the FEA queue and the CAD seat, not their replacement.

All of it lives in `suspension/morphmesh.py` — pure Python + scipy, headless, deterministic, self-tested (`python3 -m suspension.morphmesh`), UI in `ui/morphmesh.py`, demo in `demos/demo_morphmesh.py`.

---

## 🪐 OmniCore — one mission sentence in, a refereed Pareto front out, and a twin that heals the car it predicted

"AI designs you a car" is the industry's favourite demo and its least accountable one: a prompt goes into a black box, a render comes out, and nobody can say which trade-off was made, who vetoed the alternatives, or what the words in the prompt actually did. Meanwhile the honest version of the problem already lives in this repo, in three engines that quietly disagree about the same car: the geometry InverseGenesis loves for build-yield starves the actuator SimulForge sized, and the bracket MorphMesh grows to survive the shop pays a mass premium nobody priced against the battery. OmniCore (🛠️ Design & Sizing) is the referee — not a fourth oracle, a **chairperson with receipts**.

- **The mission grammar — a receipt, not a language model.** One plain-language mission sentence (*"a lightweight 4WD electric vehicle for high-frequency bumpy terrain, $15,000 budget, a ±2 mm weld-pull shop floor"*) is parsed by a **deterministic grammar**: the budget regex takes the largest money-looking number (and refuses to read `±2 mm` as money), the stated tolerance maps to the worst shop class whose declared accuracy still covers it, terrain words pick the transient manoeuvre, priority words weight the knee pick, drive words are disclosed as carried-not-varied. Same text in, same spec out, forever — and the receipt prints **every token consumed (with its meaning), every default assumed, and every word ignored**. No embedding, no temperature, no vibes: the parse is an argument you can check by reading it.
- **The shared-subsolve lattice.** The mission fans out over shop class × actuator size × structure volume budget — sharing sub-solves on purpose (one InverseGenesis run per shop, one SimulForge co-solve + Ghost transient audit per actuator, one MorphMesh growth per full triple) so a 12-configuration sweep costs engine-calls in the single digits, with the exact call ledger printed. Every engine keeps its own verdicts unchanged: OmniCore reuses RESILIENT/KNIFE_EDGE, brownout counts and authority, FORGEABLE/COARSENED/UNBUILDABLE — it never re-litigates physics it didn't run.
- **The refereed front.** Survivors land on a Pareto front over five axes — event composure (∫|roll|dt), endurance range in laps (pack energy against per-lap event draw), grown-structure mass, decision-scope cost, and Monte-Carlo build yield — with the dominance test as plain arithmetic you can check by hand. A priority-weighted **knee pick** gives the referee's one reading of the front (the front itself remains the answer), and every dominated configuration carries a **dominance receipt** naming the exact configuration that beats it on every axis at once — the receipt that settles the design meeting.
- **Every veto is named.** A dead configuration is never a blank: it says *who* killed it — `InverseGenesis: NO_FIT`, `SimulForge: 2 bus brownout(s) mid-event`, `MorphMesh: UNBUILDABLE at this shop's limits`, or `Mission budget: overshoots $15,000 by $412`. A broken engine vetoes its configurations by name instead of raising — flagged, never raised, end to end.
- **The self-healing digital twin.** A nominal co-solve declares the healthy telemetry envelope (bus V_min, sag, peak draw, response lag, event energy, delivered authority, peak roll — each with a declared "still nominal" band). The same manoeuvre is then re-run once under every catalogued Degradation preset — the Saboteur's signature idea, pointed at the running car — and the **measured** drift is cosine-matched against the predicted patterns: a match names a suspect (*"tired pack at cosine 0.94, 1.3× the predicted magnitude — a named suspect for the audit, not a certified root cause"*); a pattern matching nothing says so **honestly** instead of inventing one. The heal is arithmetic, not vibes: a **gain de-rate** from the steady-state deliverable moment at the measured sagged voltage (I = duty·V/R, M = Kt·gear·eff·I, capped — the controller stops asking for torque the electrics cannot deliver, restoring predictability, not performance), and a **3-D-printable camber shim** from t = s·tan|θ| — the Stochastic tab's Alignment Prescription arithmetic, priced as a first correction and told to verify with a re-alignment.

Scope, honestly: a **screening-fidelity** sweep (the reduced iteration budgets are printed on the result), one driveline in the transient model (a `4wd` token is disclosed, not varied), cost and mass models that price the *decision scope* (actuators + grown tabs + shop capex over a declared base vehicle), and a twin that corrects toward the declared nominal — whose own evidence grade lives in the Proof Engine ledger. The front is where full-fidelity runs should be **spent**, not a certificate that they were.

All of it lives in `suspension/omnicore.py` — pure Python + NumPy over the engines already in the repo, headless, deterministic, self-tested (`python3 -m suspension.omnicore`), UI in `ui/omnicore.py`.

---

## ⛽ Combustion (ICE) powertrain — everything the EV panels do, for an engine and a gearbox

KinematiK grew its powertrain tools on the EV side. A combustion team asks the same questions, so each EV feature now
has its combustion counterpart. A slide switch at the top of the ⚡ Powertrain tab flips the tab between the
electric panels and the combustion ones:

| EV | Combustion |
|---|---|
| Motor torque curve | Engine torque curve (dyno, GT-POWER or Ricardo WAVE export), checked against the power the intake restrictor's choked air flow can feed |
| Single reduction | Primary reduction × gear ratios × final drive, with the upshift speed out of every gear |
| Launch and 75 m | Clutch launch at a held rpm, slip to lock-up, timed upshifts with the drive cut |
| Final-drive sweep | Final-drive sweep with the whole gear set, and top speed at redline |
| Lap time | The same QSS lap solver on the best-gear envelope, engine inertia included, plus a per-shift penalty |
| Pack energy, can it finish | Fuel per lap, endurance fuel against the tank, L/100 km against the fuel limit |
| Regen and brake balance | Engine braking on the overrun and how it moves the effective brake balance |
| Motor and inverter heat | Engine heat to the coolant, into the same loop sizing |
| Electrical feasibility gate | Restrictor rule, curve against the restrictor, tank, fuel pump, injector duty, cooling, fuel limit, top gear |
| Architecture comparison | Engine-option comparison: 75 m, lap, endurance fuel, CO2 and mass |
| — | CO2 for the efficiency event, for both (litres × the fuel's factor; kWh × 0.65 for an EV) |

The torque curve, the brake thermal efficiency, the share of fuel energy reaching the coolant, the overrun torque and
the engine's inertia are declared; until a team loads its own curve a representative restricted 600 cc inline-four
shape is used and every result says so. Torque vectoring has no single-engine counterpart; the differential models
(`driveline.py`, `torque_distribution.py`) already serve both.

All of it lives in `suspension/ice_powertrain.py` — pure Python + NumPy, headless, tested
(`tests/test_ice_powertrain.py`), UI in `ui/ice_powertrain.py`. Benchmark plan: `docs/POWERTRAIN_BENCHMARK_PLAN.md`.

---


---


## The one idea

**One car, not eight tools.**

Every subsystem declares what it weighs, draws, rejects and provides into a single **Integration ledger**. That one source feeds the 3D model, the lap sim, the heatmap and the cost BOM. Declare a number once and it propagates everywhere — the eight "we're ~12 kg" estimates can't quietly sum to 18 kg over the number suspension tuned to.

And now every declared number carries a **frame tag**: the Integration ledger banner states the team's coordinate convention (or nags until one is declared), because a number without a frame is exactly the kind of unvalidated input this whole platform exists to prevent.

When any subsystem saves an interface edit, KinematiK walks the change through a coupling graph and shows — unprompted — which other subsystems' risk just moved. Bump the motor torque and you immediately see it load the upright and heat the cooling loop. Every effect carries an honest confidence tag: **measured** (a solver ran), **coupled** (a modelled physical edge), or **judgement** (engineering judgement, no backing physics). A measured edge is demoted if the data behind it is still an estimate. A green board never overstates what is known.

---


---


## Four moves to start

0. **Answer the mission briefing.** The landing screen asks five one-tap questions — *what subteam(s) are you on? what are you using KinematiK for? what's the goal? are you a visual thinker? how much FSAE experience do you have?* — plus an optional free-text box ("our rear bump steer is a mess", "pack overheats in endurance") that pulls in tools the tapped answers alone would have missed — and compiles a personal plan: exactly which tools to open, in what order, why you need each one, and why to do it here first so ANSYS / MATLAB / OptimumK only ever **validate** your design instead of debugging your inputs. Every question has a sensible default, so a complete beginner can tap through in seconds, and everything is skippable. Visual thinkers (and anyone brand new) get a live, physically accurate concept graph or 3D render under each recommended tool; newcomers also get a plain-English line per tool. Answering also picks your subteam, so you then see only your tabs plus the shared spine (Integration, Frames & Datums, Validation, Analytics, Registry, Notes, 3D Model), grouped into five simple categories (Testing, Design, Checks, Docs, Data) — never all 40 at once. Skipped or dismissed the briefing? A one-tap **🧭 Get my mission briefing** button brings it back any time.
1. **Declare your coordinate convention.** In **Checks → 🧭 Frames & Datums**, pick the team frame and master datum (30 seconds). Every DXF, handover and ledger number is stamped with it from that moment; the migration wizard converts anything you already have.
2. **Declare your interface.** In **Integration**, fill what your subteam owns (mass, CG, torque, heat, current, downforce) and untick *estimate* once a number is real. Everything downstream uses it.
3. **Watch it ripple, then clear the cut.** KinematiK walks your change through the coupling graph and flags which other subsystems' risk just moved. Before a part goes to manufacture, run the **manufacturing-release gate** — a literal go/no-go that blocks any part still resting on an estimate or an unconfirmed load.

### Get a build-ready DXF (no CAD needed to start)

Every subsystem exports the real 2-D section it takes into CAD — a wing airfoil, a mount/flange plate with bolt holes, a radiator core face — built from *your* computed numbers. In your subsystem tab, open its own **"📐 … — mesh & DXF export"** panel (it sits just below the documentation panel, mirroring the Brakes tab's inline rotor export), pick a section, and download. In SolidWorks: **File ▸ Open ▸ DXF ▸ import as 2D sketch**, extrude, then mesh in ANSYS. Units are embedded, every profile is checked to import as one clean closed contour, and the annotation block states the team's declared coordinate convention.

---
