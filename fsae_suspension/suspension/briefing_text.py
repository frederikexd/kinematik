# ============================================================================
#  KinematiK — Formula SAE suspension & vehicle dynamics toolkit
#  Created by Frederik Thio. Copyright (c) 2026 Frederik Thio.
#  Open source. Original author: Frederik Thio, creator of KinematiK.
#
#  suspension/briefing_text.py — the words of the mission briefing (the start questionnaire)
# ============================================================================
"""Text tables for the mission briefing: what each tool is for, which goals each subteam can pick, and which sentence a
note brings up. Words only, no logic and no Streamlit. streamlit_app.py imports these tables and builds the briefing;
suspension/brief_coverage.py checks that no tool is missing. Edit the text here, not in the app file."""
from __future__ import annotations

# Per-tool briefing copy. Keys are _TAB_META ids; values are 3-tuples:
#   (what you'll do there,
#    why you need it — the outcome it buys you,
#    why here instead of MATLAB / ANSYS / ADAMS / OptimumK / CFD).
# Pure static Python — the whole briefing engine is rule-based lookups.
_BRIEF_TOOLS = {
    "kinematics": (
        "Drag hardpoints live and watch camber gain, bump steer, caster, KPI "
        "and scrub re-solve instantly for any topology.",
        "Geometry decides how the car behaves before any spring or damper can "
        "help — get camber gain or bump steer wrong and no setup will save it. "
        "These are the highest-leverage decisions on the whole vehicle.",
        "ADAMS or a MATLAB script gives you one answer per run and hides sign "
        "errors in the setup. Here every edit re-solves in milliseconds, so you "
        "sweep hundreds of geometries and hand ADAMS one finalist — not use it "
        "to discover your pickup point was mistyped."),
    "roll": (
        "Roll-centre migration, lateral load transfer and grip balance, coupled "
        "to the actual geometry you just edited.",
        "Balance is what the driver actually feels. You need this to know "
        "whether your geometry makes a car that understeers, oversteers or "
        "rotates on demand — before it's welded.",
        "In a spreadsheet these live disconnected from the hardpoints, so they "
        "silently go stale. Here they update WITH the geometry — the classic "
        "'sim was fine, inputs were wrong' failure can't happen."),
    "compliance": (
        "Per-member loads and stiffness — see which arm or pushrod deflects "
        "before anything is meshed.",
        "A member that flexes quietly deletes the camber curve you designed. "
        "You need this to guarantee the geometry you chose is the geometry the "
        "tyre actually sees under load.",
        "ANSYS will happily FEA a bad concept for hours. This flags WHICH member "
        "is the problem in seconds, so your FEA run confirms the fix instead of "
        "searching for it."),
    "tire": (
        "Grip model and TTC data — the tyre forces every other number depends on.",
        "Every force on the car goes through four contact patches; if the tyre "
        "model is wrong, everything downstream is fiction. You need this to "
        "make every other number trustworthy.",
        "Feeding a lap sim un-sanity-checked tyre data is the #1 source of "
        "garbage-in. Check it here once; everything downstream inherits it."),
    "setup": (
        "Optimise springs, ARBs and balance against your real geometry and tyres.",
        "Turns a legal geometry into a fast car. You need this to arrive at "
        "competition with a credible starting setup instead of burning test "
        "days finding one.",
        "A MATLAB setup sweep needs you to re-derive the whole model first. Here "
        "the model already exists — you just turn the knobs."),
    "laptime": (
        "GGV envelope, lap simulation and track-test overlays to see decisions "
        "as lap time.",
        "Lap time is the only score that matters. You need this to rank every "
        "design choice in seconds-per-lap instead of arguing in the abstract.",
        "Instead of maintaining a separate MATLAB lap sim with hand-copied "
        "parameters, this reads the same numbers every subsystem already "
        "declared — no transcription errors between models."),
    "aero": (
        "Size wings and diffuser, build the aero map, run the virtual wind "
        "tunnel for directionally-correct loads.",
        "Aero load is free grip — if it points the right way. You need this to "
        "hit downforce targets and keep the balance shift under control before "
        "committing to moulds.",
        "A CFD case costs hours of meshing per shape. Shortlist here in seconds, "
        "then spend CFD time validating two candidates instead of exploring "
        "twenty."),
    "ev": (
        "Compare motor architectures, build the energy budget, size cooling, "
        "and see regen and mass flow through to lap time.",
        "The powertrain choice fixes the car's mass, heat and energy story for "
        "the season. You need this to pick an architecture that finishes "
        "endurance, not just launches hard.",
        "These trade studies die in disconnected spreadsheets. Here a motor swap "
        "updates weight, cooling load and lap time together — MATLAB then only "
        "verifies the winner."),
    "accum": (
        "Cell sizing, pack topology, thermal model, and FSAE-EV rules checks "
        "built in.",
        "The pack is the heaviest, most rules-scrutinised part on an EV. You "
        "need this to size one that's legal, cool enough and light enough on "
        "the first try — packs are brutal to redesign.",
        "Rules compliance isn't in ANSYS. Size a pack that already passes the "
        "rules gates, then simulate THAT — not a pack you'll redesign after "
        "scrutineering reads the rulebook to you."),
    "brakes": (
        "Bias and lock-up order, hydraulic sizing, bolt/bracket FoS, rotor "
        "thermal and fade.",
        "Brakes are both a scrutineering gate and a driver-confidence item. You "
        "need this to guarantee lock-up order, pedal effort and rotors that "
        "survive the brake test and endurance.",
        "A rotor thermal FEA is only as good as the heat input. This computes "
        "that input from YOUR car's mass, speed and bias — so ANSYS validates a "
        "rotor that's already in the right family."),
    "daq": (
        "Every sensor the team wants, with the review questions attached and "
        "the arithmetic they imply actually carried out — Nyquist, CAN bus "
        "load, rail current, card space.",
        "A sensor list grows one meeting at a time and nobody ever multiplies "
        "channels by sample rate and compares it to the bus. You need this "
        "because the frames that get dropped at competition are always the "
        "ones nobody was watching.",
        "No simulator checks whether your channel list fits your bus. A "
        "spreadsheet will happily add a column and stay green. Here an "
        "unanswered question keeps the verdict off READY and marks every "
        "budget as a floor, because an undeclared channel adds load to the "
        "real car and nothing to your estimate."),
    "pcb": (
        "Copper survival, signal integrity, HV/LV checks — import the real "
        "board (KiCad or Altium) and get the guilty component named.",
        "One undersized trace can end the car's competition. You need this to "
        "catch board-killers before fabrication, when the fix is still free.",
        "SPICE won't tell you a trace is undersized for stall current. This "
        "catches board-killers pre-fab, so the respin budget goes to features, "
        "not fixes."),
    "tractive": (
        "EV tractive-system safety gates: precharge, isolation, the checks "
        "scrutineers actually run.",
        "Fail an EV safety check and you don't run — full stop. You need this "
        "to walk into electrical tech inspection already knowing you pass.",
        "No commercial simulator encodes the FSAE EV rules. Pass the gates here "
        "before you build the loom."),
    "dfmea": (
        "Structured failure modes with cross-subsystem risk propagation.",
        "Cars rarely fail where you're looking. You need this to find the "
        "failure that crosses subsystem lines before it finds you at "
        "competition.",
        "Failure analysis in a spreadsheet can't see other subsystems. Here a "
        "cooling failure propagates its risk into powertrain automatically."),
    "teamfit": (
        "Frame planning, driver/component fit, triangulation and load-path "
        "audit with per-defect fixes.",
        "A frame with a missing triangle or a driver who can't egress is a "
        "redesign, not a tweak. You need this to lock a sound, legal, buildable "
        "structure before cutting tubes.",
        "ANSYS tells you a frame's stiffness; it doesn't tell you the frame is "
        "missing a triangle or the driver doesn't fit. Fix topology here, THEN "
        "mesh it."),
    "model3d": (
        "The whole car in 3D — your parts in the context of everyone else's.",
        "Your part lives on someone else's car. You need this to spot clashes "
        "and interfaces early, when moving a bracket is a click, not a "
        "re-machine.",
        "CAD shows geometry; this shows ownership and interfaces, so you see "
        "what your change touches before it becomes someone else's problem."),
    "integration": (
        "The single source of truth: declare your numbers once; when another "
        "subteam changes one you depend on, you see it.",
        "Most season-killing errors are two subteams holding different versions "
        "of the same number. You need this so your inputs are the team's "
        "inputs, always.",
        "This is the whole disease MATLAB/ANSYS can't cure — inputs scattered "
        "across personal spreadsheets. One connected ledger means the number "
        "you simulate is the number the team agreed on."),
    "validation": (
        "The formal handover: what's locked, what still needs a full sim, and "
        "the checklist for the ANSYS/ADAMS/MATLAB run.",
        "This is what makes 'only validate in the big tools' real. You need "
        "this to leave with a locked design and a defined test matrix for the "
        "expensive software.",
        "This is the bridge tab — it exists precisely so the expensive tools "
        "are used to CONFIRM, with a defined test matrix, not to explore."),
    "proof": (
        "Quantified uncertainty on every declared number, attributed to the "
        "objective you care about, with a ranked plan of what to prove next "
        "and sealed pass/fail contracts written before any run.",
        "Solver hours are the scarcest thing you have. You need this so the "
        "8-hour ANSYS study happens only after the 2-hour corner-scale "
        "session the arithmetic says matters more.",
        "This is value-of-information planning plus pre-registration — the "
        "acceptance band is hashed before the sim runs, so 'FoS 1.05 is "
        "probably fine' can never be decided after seeing the result."),
    "saboteur": (
        "Injects the classic input-deck corruptions — unit slips, frame "
        "flips, dropped roll-up terms — into a shadow copy of the ledger and "
        "shows which ones would come back from a sim looking plausible, then "
        "seals a short tripwire sheet that exposes them.",
        "The DISCREPANT verdict catches garbage that looks impossible; this "
        "catches the worse kind — garbage that looks fine. You need it so a "
        "pounds-into-kg slip can never come home wearing a PASS.",
        "Mutation testing for input decks: no solver vendor will ever build "
        "the tool that tells you which of their answers would be "
        "undetectably wrong. The checksums are chosen by detectability "
        "arithmetic, not folklore, and sealed before the run."),
    "phantom": (
        "Makes every subsystem disclose the design value its sizing actually "
        "uses, prices each hedge in σ of the quantity's own evidence-graded "
        "band, and judges the lot against one sha256-sealed design "
        "percentile.",
        "Every subsystem hedges the same uncertainty in secret and nobody "
        "adds it up — so the car gets fat defending statistically impossible "
        "cars while the energy budget runs naked. You need this to see the "
        "conservatism nobody has ever totalled.",
        "Margin stacking is invisible to every solver, PLM, and requirements "
        "tool by construction; the join that adds it up only exists where the "
        "numbers, their σ, and who consumes them already live together — "
        "here. β states the odds each load case defends against; the three "
        "cars price the envelope spent on ones that cannot exist."),
    "earshot": (
        "Power analysis for the test day: laps needed vs laps the pack can "
        "feed, the drift bias each run order inherits, the band an "
        "instrument will really deliver, and a sha256-sealed session sheet "
        "written before the trailer loads.",
        "A track day is the scarcest thing you have after solver hours. You "
        "need this so a 0.3 s wing is never 'tested' in a session that "
        "could only hear 0.7 s — and a real gain never gets buried as "
        "'inconclusive'.",
        "Clinical trials have refused to start without a power calculation "
        "for fifty years; no engineering tool has ever run one for a test "
        "day. A NOT-DETECTED comes back priced with the chance a real "
        "effect hid, and a test that can't beat the ledger's current band "
        "is called MOOT before anyone loads the trailer."),
    "fusebox": (
        "The failure-order audit: for every credible overload chain, the "
        "probability each element breaks FIRST — priced with your own "
        "evidence-graded \u03c3 — judged against a sha256-sealed Fuse Charter, "
        "with exact fixes including 'measure, don't machine'.",
        "A big enough hit WILL break something; the only choice you get is "
        "which part. You need this so a Tuesday curb costs a $45 tie rod "
        "from the spares box, not the six-week upright — and so nothing "
        "forbidden (accumulator, cell restraint) is ever first.",
        "Electrical engineering chose its victims 150 years ago; mechanical "
        "load paths choose by accident, and FEA sees one part at a time so "
        "the ORDERING is invisible to every tool. It only becomes computable "
        "where capacities, their \u03c3, costs and lead times live together \u2014 "
        "here."),
    "ghost": (
        "The deformed-geometry audit: walks a transient overload and "
        "solves the suspension geometry the car ACTUALLY has at each "
        "instant — compliance-shifted camber/toe, migrating load "
        "paths, transient FoS on yield and buckling, and the tyre-force "
        "feedback loop gain measured (1.0 is instability).",
        "The geometry the tyre operates on at the load peak is not the "
        "geometry you drew. You need this to catch compliance that "
        "inverts your camber intent, an FoS that only dips mid-event, "
        "and a feedback loop going unstable — none of which a static "
        "case can show.",
        "Closing the tyre–compliance loop honestly means co-simulating "
        "FEA against multibody dynamics. Time-scale separation collapses "
        "it to the compliance solve along the load history — laptop "
        "arithmetic — because the corner, load-path and transient "
        "stacks already live together here."),
    "forge": (
        "The unified mechatronic co-solver: the transient vehicle DAE "
        "extended with the active-ARB winding states and the live bus "
        "constraint — loads drive currents, currents sag the bus, sag "
        "weakens the actuator, lost authority lands back on the tyres, "
        "every millisecond both directions — then a declared electrical "
        "defect (sagging pack, corroded connector, brownout-marginal "
        "controller, dead servo) is linted against the pristine car "
        "across response, structure, first-failure order and the "
        "test-day energy budget.",
        "The simulated car with pristine electrics has roll authority "
        "the real car never had. You need this to catch a wiring defect "
        "expressing itself as a structural overload, a brownout that "
        "makes the car passive mid-corner, a pecking order re-chosen by "
        "milliohms, and an energy bill that quietly starves a test day.",
        "Vehicle-dynamics tools assume ideal actuators; electrical tools "
        "assume static loads; the wire between them exists in neither. "
        "The coupling only becomes computable where the transient "
        "solver, the compliance/margin stack, the failure-order audit "
        "and the session-budget arithmetic already live together — "
        "here."),
    "morph": (
        "The structural auto-synthesizer: condenses the shifting member "
        "force history Ghost Topology solved into a load FAN (direction "
        "\u00d7 amplitude \u00d7 exposure), grows a minimum-compliance "
        "topology against the whole fan at once, then MEASURES the "
        "finished shape against the declared fabrication limits of your "
        "own shop class \u2014 ribs the welder or the mill can't hold are "
        "REJECTED and the growth re-runs coarser, with the mass/stiffness "
        "premium of buildability printed on the result.",
        "Big-software generative design grows organic parts against a "
        "static load arrow, and the shop rejects them \u2014 a transient "
        "event never loads a tab from one direction, and a hand welder "
        "cannot hold a 1.5 mm rib next to a bead. You need this so the "
        "grown bracket answers the load history the car actually applies "
        "AND survives first contact with your own floor.",
        "Topology optimisers live in FEA suites that never met the "
        "transient solver, and manufacturability lives in a DFM checker "
        "that never met either. The loop only closes where the audited "
        "load history, the shop's declared error field, and the growth "
        "already share one corner \u2014 here, as a few hundred small "
        "plane-stress solves on a laptop."),
    "omni": (
        "The vehicle-synthesis referee: parses ONE plain-language mission "
        "prompt through a deterministic grammar (with a printed receipt of "
        "every word it consumed, assumed, or ignored), then runs "
        "InverseGenesis, SimulForge + the Ghost audit, and MorphMesh over "
        "a small lattice of shop \\u00d7 actuator \\u00d7 volume-fraction "
        "configurations and referees the survivors onto a Pareto front "
        "\\u2014 laps of energy, composure, mass, cost, build-yield \\u2014 "
        "with a priority-weighted knee pick, per-axis dominance receipts, "
        "and every veto NAMED by the engine that issued it. A self-healing "
        "digital-twin panel then matches measured telemetry drift against "
        "pre-computed defect signatures and emits a gain de-rate plus a "
        "printable shim spec.",
        "The three synthesis engines each answer their own question and "
        "quietly disagree about the car: the geometry the yield engine "
        "loves starves the actuator the electrics sized, and the bracket "
        "that survives the shop pays a mass premium nobody priced. You "
        "need one referee that runs them against the SAME mission and "
        "shows where each trade kills another \\u2014 before steel is cut, "
        "not after the car drifts out of tune.",
        "Multi-disciplinary optimisation lives in six-figure MDO suites "
        "that never met a student shop's weld-pull number, and 'AI car "
        "design' demos hide the trade-offs inside a black box. The honest "
        "referee only exists where all three engines already share one "
        "hardpoint set and one tolerance field \\u2014 here \\u2014 so the "
        "front is a few dozen screening-fidelity solves on a laptop, with "
        "receipts, not a certificate."),
    "flexgen": (
        "The compliant kinematics synthesizer: replaces a ball joint with a "
        "monolithic flexure blade solved as a pseudo-rigid-body / elastica "
        "chain \u2014 non-linear load\u2013travel in milliseconds, the "
        "strain energy the blade stores per mm of travel converted into an "
        "equivalent-spring rate so the physical coilover is downsized by "
        "exactly that amount, a Goodman fatigue + COMPUTED buckling lint on "
        "every declared corner case, and a STEP/STL blade blank with a "
        "fibre/build orientation map.",
        "A flexure has zero friction, zero slop and nothing to grease \u2014 "
        "but it is a spring, a fatigue specimen and a column all at once, "
        "and the rigid solver sees none of that. You need this so the blade "
        "that feels brilliant at ride height doesn't buckle at max corner "
        "or crack at 10\u2075 bumps.",
        "Multibody tools model the joint as ideal; FEA prices a single blade "
        "geometry in hours. The pseudo-rigid-body model is the published "
        "middle path (Howell): milliseconds per solve, exact analytic "
        "tangent stiffness, so the compliance matrix and the buckling load "
        "are computed, not chart-looked-up \u2014 and the finalist still "
        "goes to ANSYS with large deflection ON, as the tab itself insists."),
    "thermic": (
        "The flash-heat grip audit: marches a lightweight 3-node radial "
        "thermal ladder (Surface \u2192 Core \u2192 Carcass) along the same "
        "transient Ghost Topology solves, and scales the Magic-Formula "
        "peak-grip factor D by the CORE tread temperature at every "
        "instant \u2014 reporting the worst millisecond of thermal grip loss.",
        "A Pacejka force law has no temperature, so every grip number "
        "elsewhere is a single-temperature snapshot. You need this to catch "
        "the tyre sliding itself out of its thermal window mid-corner \u2014 "
        "the flash-heat spike and the newtons of lateral force it deletes "
        "that a static grip number cannot see.",
        "A full 3D FEA heat-transfer solve takes hours; the honest shortcut "
        "is an explicit 1D finite-difference ladder run along the force/slip "
        "history you already solved \u2014 laptop arithmetic \u2014 reusing the "
        "co-sim channel's thermal parameters so the two describe one tyre."),
    "stochastic": (
        "The manufacturing-yield audit: declares the ASYMMETRIC error field "
        "your shop actually welds to, sweeps thousands of buildable cars "
        "through the kinematics, and reports the yield \u2014 then re-aims the "
        "nominal up-wind of the weld pull, and turns measured as-built "
        "coordinates into a verified shim-pack Alignment Prescription.",
        "The car on the floor is never the car on screen \u2014 welds pull tabs "
        "by millimetres and every solver in the chain is blind to it. You "
        "need this so the geometry you tuned survives being built by hand, "
        "and so a mis-pulled tab becomes a shim arithmetic problem instead "
        "of a mystery at the first test day.",
        "CAD, PLM and kinematics tools all take coordinates as exact \u2014 "
        "tolerance lives in a drawing note nobody simulates. The sweep "
        "becomes laptop arithmetic here because the forward solver is fast "
        "enough to finite-difference, so the error cloud propagates through "
        "one priced sensitivity matrix instead of a cluster."),
    "genesis": (
        "The stochastic inverse engine: draw target kinematic curves inside "
        "acceptance bands, box the legal volume each hardpoint may occupy "
        "(minus keep-out volumes), and deterministic reverse gradients pull "
        "the coordinates into the curves \u2014 then a build-yield "
        "co-optimizer rejects every knife-edge optimum the declared shop "
        "field can't hold, keeping the most manufacturing-resilient "
        "geometry.",
        "Engineers spend days guessing coordinates to chase curves by hand, "
        "and every textbook inverse routine that skips the guessing assumes "
        "a perfect machinist. You need this so the intent is stated ONCE as "
        "curves, the geometry is generated inside the packaging reality, "
        "and the answer is a car your welder can actually hit \u2014 not a "
        "knife edge that only exists on screen.",
        "No black-box optimiser: each step is one central-difference "
        "Jacobian of the full nonlinear solver (the exact reverse "
        "sensitivities backprop would give, computed honestly) and a damped "
        "Gauss\u2013Newton solve clamped to the legal boxes \u2014 and each "
        "candidate's yield is the same priced linearisation Stochastic "
        "Inversion ships, verified by full-solve subsamples printed with "
        "the result."),
    "genesis_fc": (
        "The full-vehicle inverse engine: declare the track, the FSAE-EV "
        "rulebook bounds and a points objective, and it walks the whole "
        "design chain BACKWARDS \\u2014 points to battery series/parallel "
        "count, drive architecture and gear ratio, then to suspension "
        "kinematic intent, hardpoints, structural load cases and firmware "
        "constants. One consistent car per candidate: pack size sets mass, "
        "mass sets lap time AND energy AND cell current, current sets "
        "temperature, temperature decides whether Endurance finishes.",
        "The season's biggest loop is normally walked forwards once and by "
        "committee \\u2014 pick a pack in September, simulate in January, find "
        "out in April it overheats on lap 11. You need this so the winning "
        "configuration is the highest-points car that ACTUALLY FINISHES THE "
        "SEASON: the fastest-on-paper design that cooks its cells mid-"
        "endurance is rejected and named, not discovered at competition.",
        "A lap sim answers 'is THIS car fast?'; it can't answer 'which car "
        "should exist?'. This enumerates the battery/architecture/gear grid "
        "exhaustively and runs each candidate through the same QSS lap chain "
        "plus a transient per-cell pack-thermal integration \\u2014 seconds, "
        "deterministic, with the exact evaluation count printed. It hands the "
        "corner InverseGenesis its kinematic intent and the frame tools their "
        "load cases, so downstream tools validate one coherent car."),
    "frames": (
        "Declare ONE coordinate convention for the whole car (SAE J670, ISO "
        "8855, SolidWorks default…), pin a floating datum, and convert every "
        "subteam's plane-specific measurements into it automatically \\u2014 "
        "including a datum that moves as the chassis length changes.",
        "The silent killer is two subteams exchanging x/y/z that mean "
        "different things, or measurements pinned to a datum (CG, front axle) "
        "that drifts as the car evolves. You need this so a number never "
        "contradicts another number just because nobody wrote down what frame "
        "it was in \\u2014 the argument that eats a week of Discord.",
        "CAD picks a convention per part and won't reconcile them; converting "
        "hundreds of measurements by hand is the 'full redo' nobody does, so "
        "the debt compounds. Here the conversion is one declared transform, "
        "applied everywhere at once, and the datum is a live reference \\u2014 "
        "so switching conventions costs a click, not the season."),
    "phantom_env": (
        "Carve the exact 3D volume a moving corner CLAIMS across its full "
        "range of motion, then WARP it by the real compliance deflection, and "
        "ask 'does my motor mount clear the upper arm at 1.8 g?' \\u2014 an "
        "instant, attributed answer instead of a manual CAD interference "
        "check.",
        "A rigid CAD interference check sees only the no-load envelope; under "
        "load the links deflect and claim more space, and that's exactly where "
        "the packaging surprise bites. You need this so the powertrain and "
        "chassis teams design against the volume the loaded corner ACTUALLY "
        "needs, not the optimistic rigid one.",
        "CAD gives one static interference check and misses compliance "
        "entirely; a full transient MBD study to recover the deformed envelope "
        "is an afternoon. This reads the deformed geometry at every audited "
        "instant, reports clearance attributed to the governing link, load and "
        "moment, and exports the forbidden volume as a point cloud \\u2014 in "
        "the same corner frame the geometry was defined in."),
    "cost": (
        "The FSAE Cost event BOM, auto-seeded from the Integration ledger and "
        "CSV-export ready \\u2014 every line item priced as you design, not "
        "reconstructed at the deadline.",
        "Cost is a scored event AND a hard design constraint. You need this so "
        "the price of a decision is visible the moment you make it \\u2014 the "
        "late-season 'we can't afford the design we already built' panic comes "
        "from pricing last instead of continuously.",
        "Cost isn't a simulation, so it lives in nobody's solver and surfaces "
        "too late; a spreadsheet BOM drifts from the real design. Seeded from "
        "the same Integration ledger every subteam already feeds, the number "
        "here tracks the car you're actually building."),
    "weight": (
        "Weight & CG ledger and the handover export.",
        "Mass is the one parameter every subsystem fights over. You need this "
        "so the CG and weight everyone designs to is the one the car actually "
        "has.",
        "Mass properties feed every sim. One agreed ledger beats five competing "
        "estimates in five spreadsheets."),
    "docs": (
        "Design-report-ready documentation generated from the work you already "
        "did.",
        "Design judging is won on evidence. You need this to show your "
        "reasoning, not just your results.",
        "Judges don't read your MATLAB scripts. They read this."),
    "registry": (
        "The team-wide registry of declared parameters and their status.",
        "You need this so every number you rely on has a source and a status — "
        "no more designing on rumours.",
        "Your sim inputs, with provenance — so 'where did this number come "
        "from?' has an answer."),
    "notes": (
        "Lead notes — decisions and rationale, kept next to the numbers.",
        "You need this so the reasoning behind decisions survives graduation, "
        "handover and long meetings.",
        "The 'why' behind a value is what dies between meetings. Not here."),
    "analytics": (
        "Usage and progress analytics for the team.",
        "You need this to see where the team's effort is going and what's "
        "stalled — before the schedule does.",
        "Know where the team's design effort is actually going."),
}


# Plain-English gloss per tool — shown when the member says they're brand new
# to engineering, so every recommendation is understandable with zero jargon.
_BRIEF_SIMPLE = {
    "kinematics": "This is where you shape how the wheels tilt and steer as "
                  "the car bounces and leans — the skeleton of handling.",
    "roll": "This shows how hard the car leans in corners and which tyres get "
            "squashed — that decides whether the front or the back slides "
            "first.",
    "compliance": "Metal parts bend a tiny bit under load. This checks that "
                  "the bending is small enough that the wheels stay pointed "
                  "where you designed them to point.",
    "tire": "Tyres are the only things touching the road. This is where you "
            "learn how much grip they really give — every other number is "
            "built on it.",
    "setup": "Springs and anti-roll bars are the adjustment knobs of the car. "
             "This finds good starting positions for those knobs.",
    "laptime": "This turns any design choice into the answer that matters: "
               "does it make a lap faster or slower, and by how much?",
    "aero": "Wings push the car down onto the road so the tyres grip harder. It is also where the CFD the team runs gets cleaned up: the run-log tool throws out the simulations that went wrong and averages the ones left, telling you why each one was dropped. "
            "This is where you pick how big the wings are and where the push "
            "goes.",
    "ev": "This is where you choose the electric motor and check the battery "
          "energy will actually last a whole race.",
    "accum": "The battery pack is the heaviest, most rule-checked part of an "
             "electric car. This checks yours against the rules and shows where "
             "it may overheat. It doesn't replace testing the real pack.",
    "brakes": "This makes sure the car can stop hard without the rear wheels "
              "locking first (which spins the car) and without the discs "
              "overheating.",
    "daq": "Sensors send readings down a shared wire that only has so much "
           "room. This works out whether everything you want to measure "
           "actually fits, and how often each thing needs to be read.",
    "pcb": "Circuit boards carry the car's electricity. This checks the "
           "copper paths are thick enough not to burn out.",
    "tractive": "Electric race cars must pass strict safety checks before "
                "they may drive. This runs those checks in advance.",
    "dfmea": "A structured way to ask 'what could break, how bad would it "
             "be, and what do we do about it?' — before it breaks.",
    "teamfit": "This checks the frame is built from triangles (so it can't "
               "flop sideways) and that the driver and parts actually fit "
               "inside it.",
    "model3d": "A spinnable 3D picture of the whole car, with your parts "
               "highlighted, so you can see what you own and what it touches.",
    "integration": "One shared list of the team's agreed numbers. When "
                   "someone changes a number you rely on, you see it "
                   "immediately.",
    "validation": "The final checklist before the expensive software: what's "
                  "decided, what's locked, and exactly what still needs the "
                  "big simulation to confirm.",
    "proof": "Shows how sure the team really is about each number, which "
             "doubt hurts most, what test or sim to do next — and locks in "
             "what counts as a pass before anyone runs it.",
    "saboteur": "Deliberately breaks a copy of your numbers the ways teams "
                "really break them, finds the breaks nobody would notice, "
                "and gives you a short checklist that catches them.",
    "phantom": "Adds up all the safety margin every subteam quietly added on "
               "its own, shows where you're paying for it twice and where "
               "you're not covered at all, and prices the weight spent on a "
               "car that can't actually happen.",
    "earshot": "Before you spend a test day, this checks the day can even "
               "answer your question — how many laps you'd really need, "
               "what order to run them in so worn tires don't fake the "
               "result, and whether your measuring gear is precise enough "
               "to be worth the trip.",
    "fusebox": "When the car hits something hard, ONE part breaks first. "
               "This shows which part that actually is (it's a coin flip "
               "more often than you'd think), makes sure it's the cheap "
               "one you have a spare for \u2014 never the battery box \u2014 and "
               "prints exactly what to change if it isn't.",
    "ghost": "Your parts bend under load, and the bent shape changes how "
             "the tyre grips — which bends them more. This shows the "
             "geometry the car really has in a hard corner or over a "
             "curb, whether the bending flips your camber the wrong way, "
             "and whether any link gets overloaded while it happens.",
    "forge": "The car's electronics and its suspension are simulated as "
             "ONE machine: a weak battery or a corroded plug makes the "
             "active anti-roll bar slow and feeble, the car leans more, the "
             "parts get hammered harder — and this shows exactly which part "
             "would now break first and how many test laps the defect "
             "costs.",
    "thermic": "Tyres only grip in a temperature window. This shows how hot "
               "the tread gets in a hard corner, whether it overheats out of "
               "that window mid-event, and how much grip the heat quietly "
               "steals \u2014 which a normal grip number can't see.",
    "stochastic": "The welder will miss by a millimetre or two \u2014 every "
                  "team's does. This shows whether your design still works "
                  "when that happens, moves it so it does, and after the "
                  "chassis is welded tells you exactly which shims to add "
                  "to get your handling numbers back.",
    "genesis": "Instead of guessing coordinates for days, draw the handling "
               "curves you want and box where mounts are allowed to go \u2014 "
               "the tool generates the geometry for you, and it picks the "
               "version your welder can actually build, not the perfect one "
               "that falls apart when a weld pulls a tab.",
    "morph": "Instead of sketching a bracket and hoping, this GROWS the "
             "shape for you from the loads the car actually applies during "
             "a manoeuvre \u2014 and it refuses to draw anything your own "
             "shop can't build: too-thin ribs get rejected and the shape "
             "re-grows chunkier, telling you exactly what that costs.",
    "omni": "Type what car you want in one sentence \\u2014 budget, terrain, "
            "your shop's skill level \\u2014 and this runs the three design "
            "engines against each other and shows you the honest menu of "
            "cars you could build: which is cheapest, which is lightest, "
            "which one dies and WHO killed it. Later, feed it what the "
            "real car measures and it names the likely broken part and "
            "prints the fix.",
    "flexgen": "Instead of a ball joint that wears out and rattles, some "
               "suspensions use a thin metal blade that BENDS on purpose "
               "\u2014 no friction, no play, nothing to grease. This designs "
               "that blade for you and checks the two ways it can bite back: "
               "snapping sideways under cornering load (buckling) and "
               "cracking after thousands of bumps (fatigue) \u2014 then "
               "exports a file you can 3D-print or machine.",
    "cost": "Competitions score you on cost too. This builds the price list "
            "of the car and shows what each decision costs.",
    "weight": "One agreed list of how heavy everything is and where it sits — "
              "because a heavy car in the wrong places is a slow car.",
    "docs": "This turns the work you already did into the written report the "
            "judges actually read and score.",
    "registry": "A catalogue of every important number with where it came "
                "from — so nobody designs on a rumour.",
    "notes": "A place to write down WHY decisions were made, next to the "
             "numbers, so the reasons aren't forgotten in two weeks.",
    "analytics": "Shows where the team is spending its effort, so slow spots "
                 "are visible before deadlines find them.",
    "genesis_fc": "Instead of guessing a battery, motor layout and gearing and "
                  "simulating for hours to find it overheats late in the race, "
                  "you say how many points you want and it hands back the exact "
                  "pack, gearing and suspension that actually finish the whole "
                  "race — and tells you which fast-looking designs would cook "
                  "themselves.",
    "frames": "Different subteams call the same directions x, y and z by "
              "different names, so their numbers quietly disagree. This picks "
              "one shared convention for the whole car and translates "
              "everyone's measurements into it automatically.",
    "phantom_env": "A moving suspension corner sweeps through a chunk of space, "
                   "and it needs even more room once the parts flex under load. "
                   "This draws that real space so you can check nothing (like a "
                   "motor mount) gets hit when the car is working hard.",
    "cost": "Competitions score you on price too. This keeps a running BOM so "
            "you know what each design choice costs while you make it, not at "
            "the deadline.",
}


# Question 2 — what are you using KinematiK for? key -> (label, extra tab ids,
# one tailored sentence woven into the briefing).
_BRIEF_PURPOSES = [
    ("design",  "🛠️ Design something new",
     [],
     "You're designing from scratch — iterate freely here where a change costs "
     "seconds, and only commit finalists to the heavy tools."),
    ("sanity",  "🔢 Check my numbers before a big sim",
     ["integration", "validation"],
     "You're pre-validating — this is exactly what KinematiK is for. Cross-check "
     "the inputs here so the sim confirms instead of debugs."),
    ("trade",   "⚖️ Compare options / trade study",
     [],
     "You're trading options — sweep them all here in minutes, rank them, and "
     "take only the podium into MATLAB/ANSYS."),
    ("track",   "🏁 Setup & track performance",
     ["laptime"],
     "You're chasing lap time — every decision here reports back as seconds on "
     "track, using the numbers the whole team already agreed on."),
    ("review",  "📋 Design review / cost event prep",
     ["docs", "cost", "weight"],
     "You're preparing to present — pull the documentation, cost and weight "
     "story straight from the same ledger the design came from."),
    ("learn",   "🎓 Learn how the car works",
     ["model3d"],
     "You're learning — poke any number and watch the consequences ripple. No "
     "licence, no meshing, no penalty for being wrong."),
]


# Question 3 — the goal, offered per selected subteam. role -> list of
# (goal_key, pill label, tab ids that achieve it).
# Cross-cutting verification goals. These are offered to EVERY subteam (appended
# to each role's list below) because the adversarial / value-of-information tools
# — Proof Planner, Saboteur, Phantom Car, Earshot, Fusebox, Ghost Topology — are
# not owned by one subsystem; any member with a number to trust, a test day to
# spend, or a load path to survive needs them. Without these entries the six
# tools ship with full briefing copy but are unreachable from the questionnaire.
_VERIFY_GOALS = [
    ("vg_prove",  "Prove my numbers are worth simulating (plan the next test/sim)",
     ["proof", "saboteur"]),
    ("vg_margin", "Check the team isn't stacking hidden safety margin",
     ["phantom"]),
    ("vg_testday", "Make a track/test day actually answer the question",
     ["earshot"]),
    ("vg_survive", "See what breaks first & how the car deforms under overload",
     ["fusebox", "ghost", "forge"]),
    ("vg_build",  "Make the design survive being built by hand (weld tolerance)",
     ["stochastic", "morph"]),
    ("vg_referee", "Referee the subsystem trade-offs (one mission prompt \u2192 Pareto front)",
     ["omni"]),
    ("vg_oversee", "Track team progress, provenance & decision history",
     ["registry", "notes", "analytics"]),
    ("vg_frames", "Make sure every subteam's numbers share one coordinate frame",
     ["frames"]),
]


_ROLE_GOALS = {
    "suspension": [
        ("susp_geo",   "Nail the geometry (camber gain, bump steer, roll centres)",
         ["kinematics", "roll", "genesis"]),
        ("susp_synth", "Start from a whole-car points target and get suspension "
                       "intent + hardpoints",
         ["genesis_fc", "genesis", "kinematics"]),
        ("susp_flex",  "Make sure nothing flexes (member loads & stiffness)",
         ["compliance", "ghost"]),
        ("susp_flexgen", "Design a flexure blade to REPLACE a ball joint",
         ["flexgen"]),
        ("susp_setup", "Find the setup (springs, ARBs, balance)",
         ["setup", "tire", "thermic", "laptime"]),
        ("susp_verify", "Stress-test the corner under transient overload",
         ["ghost", "forge", "fusebox", "proof", "phantom_env"]),
    ],
    "aero": [
        ("aero_size", "Size wings & diffuser for target downforce/drag",
         ["aero"]),
        ("aero_map",  "Aero map & balance across the envelope",
         ["aero", "laptime"]),
        ("aero_pre",  "Shortlist shapes before CFD / wind-tunnel time",
         ["aero", "validation", "proof"]),
    ],
    "powertrain": [
        ("pt_arch",   "Pick the motor / drivetrain architecture",
         ["ev"]),
        ("pt_energy", "Energy budget, regen & lap time",
         ["ev", "laptime"]),
        ("pt_synth",  "Synthesize the whole car from a points target "
                      "(pack, architecture, gearing)",
         ["genesis_fc", "ev", "laptime"]),
        ("pt_rel",    "Reliability — failure modes & cooling load",
         ["ev", "dfmea", "fusebox"]),
    ],
    "electrics": [
        ("el_pack",  "Size the accumulator (cells, topology, rules)",
         ["accum", "tractive"]),
        ("el_pcb",   "Design or debug PCBs & wiring",
         ["pcb", "forge"]),
        ("el_safe",  "Pass the EV safety & rules gates",
         ["tractive", "dfmea", "fusebox"]),
    ],
    "cooling": [
        ("co_size", "Size radiators & flow for worst-case heat",
         ["ev"]),
        ("co_prop", "See heat & risk propagate across subsystems",
         ["ev", "dfmea"]),
    ],
    "dataacq": [
        ("dq_spec", "Spec sensors, logging & brackets",
         ["daq", "pcb"]),
        ("dq_int",  "Tie DAQ into the car electrical budget",
         ["daq", "pcb", "dfmea"]),
        ("dq_power", "Make sure a test day can hear the effect you're chasing",
         ["earshot"]),
    ],
    "brakes": [
        ("br_bias", "Get bias & lock-up order right",
         ["brakes", "tire"]),
        ("br_therm", "Rotor thermal, fade & rotor design",
         ["brakes", "thermic"]),
        ("br_hw",   "Hydraulics, bolts & bracket factors of safety",
         ["brakes", "fusebox"]),
    ],
    "chassis": [
        ("ch_frame", "Plan the frame (nodes, tubes, triangulation)",
         ["teamfit", "compliance"]),
        ("ch_fit",   "Driver & component fit",
         ["teamfit", "phantom_env"]),
        ("ch_stiff", "Stiffness & load paths",
         ["compliance", "ghost"]),
        ("ch_survive", "Which member breaks first under a big hit",
         ["fusebox", "ghost"]),
    ],
    "cost": [
        ("cs_bom",    "Build the FSAE Cost event BOM",
         ["cost"]),
        ("cs_ledger", "Weight & cost ledger across the team",
         ["cost", "weight"]),
        ("cs_margin", "Find weight spent defending impossible load cases",
         ["phantom"]),
    ],
    "everyone": [
        ("ev_all", "See the whole car and how the numbers connect",
         ["model3d", "integration"]),
    ],
}


# Append the shared verification goals to every subteam so the six adversarial /
# VoI tools are reachable no matter which subsystem the member is on. (The
# duplicate-goal-key guard in _brief_goal_options de-dups if a subteam already
# names one of these tools via its own goal.)
for _rk, _rgoals in _ROLE_GOALS.items():
    _existing = {_g[0] for _g in _rgoals}
    for _vg in _VERIFY_GOALS:
        if _vg[0] not in _existing:
            _rgoals.append(_vg)


# ========================================================================== #
#  GOAL-AWARE FEATURE COPY
#
#  For every (goal_key, tool_id) pair, a list of feature-level strings that
#  explain every meaningful capability of that tool as it applies to THIS
#  specific goal.  Each string is one complete sentence written directly to
#  the user ("You can …" / "This lets you …").
#
#  Rules for this table:
#   - Cover EVERY feature of the tool that is relevant to the goal.
#     If the tool has 8 features and 6 are useful for this goal, write 6.
#   - Be concrete and specific — name the exact control, output, or workflow.
#   - Never write a feature that doesn't exist in the tool.
#   - Pure Python dict — no network calls, no imports.
# ========================================================================== #
_BRIEF_GOAL_FEATURES = {

    # ------------------------------------------------------------------ #
    #  SUSPENSION GOALS
    # ------------------------------------------------------------------ #
    ("susp_geo", "kinematics"): [
        "Drag any hardpoint in 3D and watch camber gain, caster, KPI, toe, "
        "scrub radius and mechanical trail re-solve instantly — every change is "
        "live, not a re-run.",
        "Sweep bump travel across the full range and plot the camber-gain curve "
        "continuously; the curve updates as you drag so you can chase a target "
        "gradient in seconds.",
        "Bump-steer angle is computed for every topology and shown as a signed "
        "degree value with direction — you can zero it out interactively before "
        "it ever reaches the car.",
        "Switch topology (double wishbone, MacPherson, multi-link, trailing arm, "
        "solid axle, twist-beam) without re-entering hardpoints — compare how "
        "the same pickup arrangement behaves across architectures.",
        "Anti-dive and anti-squat percentages update live with the geometry, so "
        "you can hit a pitch-control target without separate calculation.",
        "The upright mount-plate DXF export writes your steering-axis geometry "
        "directly into a 2D sketch — when the hardpoints are locked, the DXF is "
        "build-ready.",
        "Instant Levenberg–Marquardt solver means you can stress-test "
        "manufacturing tolerance bands by nudging hardpoints ±2 mm and reading "
        "off the sensitivity of every kinematic output.",
    ],
    ("susp_geo", "roll"): [
        "Roll-centre height and lateral migration across the full bump/roll range "
        "are plotted live against the geometry you just set — not a separate "
        "calculation, the same hardpoints.",
        "Lateral load transfer is broken into geometric (jacking) and elastic "
        "(spring) components so you can see whether your roll centre is helping "
        "or hurting grip balance.",
        "Front/rear roll-centre coupling shows grip balance tendency — "
        "understeer or oversteer gradient — continuously updated as you drag "
        "hardpoints in Kinematics.",
        "The coupled view means you can't set a roll centre that conflicts with "
        "the hardpoints you already locked; both views share the same state.",
        "Lateral load transfer distribution between axles is shown as a "
        "percentage split so you can target a specific front/rear grip bias "
        "before picking springs.",
    ],

    ("susp_flex", "compliance"): [
        "Per-member axial load is solved quasi-statically for every arm, "
        "pushrod, pullrod and tie rod in your topology under the braking, "
        "cornering and bump load cases you specify.",
        "Member deflection under load is computed from cross-section and "
        "material you enter — if a pushrod deflects 1.2 mm at peak cornering, "
        "you see it here before it silently deletes your camber curve.",
        "The effective stiffness of the whole suspension corner under lateral "
        "load is compared against your target camber compliance budget — pass or "
        "flag, at a glance.",
        "You can input tube OD, wall thickness and material (steel, aluminium, "
        "titanium, CFRP) for every member; the tool computes both stress and "
        "deflection from the same geometry.",
        "Factor of safety is reported per member under each load case, so you "
        "know which arm is the constraint before sending anything to ANSYS.",
        "The compliance table exports cleanly so you can paste the member loads "
        "directly into ANSYS Mechanical as boundary conditions — no re-derivation "
        "in the solver.",
    ],

    ("susp_setup", "setup"): [
        "Spring rate sweep: vary front and rear spring rates across a defined "
        "range and plot ride frequency, roll stiffness and pitch stiffness — "
        "find the window that keeps all three in target.",
        "Anti-roll bar stiffness is tuned in isolation from springs, so you can "
        "set roll stiffness without disturbing ride frequency — the classic "
        "FSAE separation.",
        "Balance solver: given your tyre Pacejka data and geometry, the "
        "optimiser finds the spring/ARB split that minimises understeer gradient "
        "at a target lateral acceleration.",
        "Ride-height sensitivity tells you how much wheel rate changes across the "
        "expected ride-height range — important for FSAE cars that run "
        "aggressively stiff on smooth surfaces.",
        "Bump-stop engagement preview: the tool shows when bump stops engage "
        "relative to the designed travel, so you can decide whether to soften "
        "the spring or move the stop.",
        "All setup outputs feed directly into the Track Testing (laptime) tab so "
        "you can see the balance change as seconds on a simulated autocross "
        "before turning a wrench.",
    ],
    ("susp_setup", "tire"): [
        "Load the TTC Pacejka MF52 coefficients for your tyre set and validate "
        "the fit interactively — plot Fy vs slip angle and Fx vs slip ratio at "
        "every vertical load the car actually sees.",
        "Sanity-check normalised tyre sensitivity (dFy/dFz) against published "
        "FSAE benchmarks before it feeds any other calculation — garbage in "
        "prevention at source.",
        "Peak slip angle and peak lateral force are read directly from your "
        "fitted curves, not assumed — so the lap sim and setup optimiser are "
        "both working from the same real numbers.",
        "Combined slip (Fx+Fy) is shown as a friction ellipse overlay so you can "
        "see how much traction capacity is left when braking in a corner — "
        "critical for bias tuning.",
        "Temperature sensitivity flag: if your tyre data shows a strong "
        "temperature gradient in Cy, the tool tags it so you know to account for "
        "warm-up in your setup.",
    ],
    ("susp_setup", "laptime"): [
        "GGV envelope is built from your tyre, mass, CG and aero numbers — "
        "every change to setup propagates here so you see grip potential in g's "
        "before committing.",
        "Autocross and endurance track layouts can be loaded so a spring rate "
        "change returns a lap-time delta in seconds on YOUR event's layout, not "
        "a generic circuit.",
        "Track-test overlay plots simulated vs measured channel data side by "
        "side — you can isolate whether a lap-time regression is from a setup "
        "change or a driver change.",
        "Traction circle utilisation is plotted lap-segment by lap-segment, "
        "showing where the car is leaving grip on the table and what setup "
        "change would close the gap.",
        "Mass and CG sensitivity is run automatically — the tool tells you how "
        "many lap-time tenths a 1 kg ballast shift buys at your specific track.",
    ],

    # ------------------------------------------------------------------ #
    #  AERO GOALS
    # ------------------------------------------------------------------ #
    ("aero_size", "aero"): [
        "Wing sizing: enter span, chord and section profile; the tool computes "
        "Cl, Cd and downforce at your target speed from a panel-method solver "
        "checked against theory — for comparing shapes, not for final numbers.",
        "Diffuser geometry (length, angle, width) is sized against ground-effect "
        "theory with a blockage correction for the undertray — you get a "
        "predicted Cl_floor contribution before any CFD.",
        "Drag budget: frontal area and Cd are estimated from your geometry inputs "
        "and broken down by component (front wing, rear wing, undertray, body) "
        "so you can see where drag is being spent.",
        "Downforce vs drag trade slider: adjust wing angle of attack across the "
        "full stall range and watch Cl/Cd ratio update — find the efficiency "
        "peak for your lap-type (autocross vs endurance).",
        "The aero panel exports a wing-section DXF built from your computed "
        "chord and camber — ready to import directly into SolidWorks as a 2D "
        "sketch and extrude into a solid.",
        "Aero influence on ride height is shown as a downforce-vs-ride-height "
        "curve: you can read off how stiff your heave spring needs to be to "
        "maintain a target ride height at speed.",
        "Virtual wind-tunnel mode assembles the full-car aero model and runs a "
        "panel-method sweep of yaw angles from −10° to +10°, returning Cl, Cd "
        "and Cm at each — no meshing required.",
        "When the CFD comes back, the ANSYS run-log consolidation view turns the "
        "team\u2019s Fluent run sheet into one defensible Cl and Cd per operating "
        "point to size against \u2014 and because the sheet usually leaves the drag "
        "coefficient blank, it backs Cd out of the drag force and the reference "
        "area it inferred, so the L/D you are sizing to actually exists instead "
        "of being estimated a second time by hand.",
    ],
    ("aero_map", "aero"): [
        "Full aero map: Cl, Cd and pitching moment are computed at a grid of "
        "speeds (15–35 m/s) and ride heights (10–60 mm), giving you the "
        "complete operating envelope of the car.",
        "Balance shift across the speed range is computed from front/rear "
        "downforce distribution at each map point — you can see whether your "
        "wing balance is speed-stable or diverges.",
        "Yaw sweep (−10° to +10° at 5° steps) is run at your peak-cornering "
        "speed and plotted as Cl and Cm vs yaw — you can read off directional "
        "stability margin.",
        "Pitching moment coefficient is shown as a function of ride height so "
        "you know whether the car is aerodynamically stable in heave or has a "
        "snap-stall risk.",
        "The aero map exports as a CSV table so you can import it directly into "
        "any lap sim (including the integrated Track Testing tab) as a "
        "speed-dependent downforce model.",
        "Sensitivity runs (one variable at a time: ride height, angle, span) "
        "are one click each — you can build a tolerance band around the map "
        "without re-running the full grid manually.",
        "The ANSYS run-log consolidation view averages the team\u2019s Fluent runs "
        "per ride height and loads them straight into this map as the same "
        "CoeffResult objects a solver backend produces \u2014 and each point "
        "carries how many runs it came from and how far they disagreed, so a "
        "ride height that only one run survived at is labelled a single run "
        "rather than quietly plotted as a converged mean.",
    ],
    ("aero_map", "laptime"): [
        "The aero map feeds directly into the GGV builder so every speed-"
        "dependent downforce point is used, not a single fixed aero coefficient.",
        "Balance shift with speed is reflected in the lap sim's cornering model "
        "— a car that understeers at high speed shows it in the simulated "
        "corner-exit times.",
        "Lap-time sensitivity to aero level: the tool sweeps Cl from 0 to your "
        "target and plots lap time vs downforce — you can find the diminishing-"
        "returns point specific to your track.",
    ],
    ("aero_pre", "aero"): [
        "Shape shortlist: run the panel-method solver on multiple configurations "
        "(different end-plate geometries, gurney heights, diffuser angles) in "
        "minutes and rank them by Cl/Cd.",
        "Each configuration's geometry is logged so you can track which variant "
        "produced which number — no more 'which spreadsheet had the good "
        "result?' every time a number is questioned.",
        "The virtual wind tunnel gives you a directional pressure distribution "
        "along the wing surface — enough to see separation risk before committing "
        "to CFD meshing.",
        "PIV post-processing module can ingest wind-tunnel PIV images and "
        "overlay velocity vectors on the geometry — so real-tunnel data and "
        "model predictions are in the same environment.",
        "After the CFD hours are spent, the ANSYS run-log consolidation view "
        "tells you which of those runs were worth them: most first iterations "
        "are rejected, and it names why \u2014 y+ in the buffer layer, min and max "
        "surface mesh lengths typed in backwards, a stagnation pressure that "
        "says the reference velocity was wrong \u2014 so the next batch does not "
        "repeat the mistake that wasted the last one.",
    ],
    ("aero_pre", "validation"): [
        "The Validation tab produces a formal handover checklist that records "
        "which aero numbers are from panel-method estimates vs CFD vs tunnel — "
        "so the confidence level is explicit when the design is locked.",
        "Locked vs estimate tags mean your CFD run starts from a design that is "
        "already within ±15% of target, not from a blank slate.",
        "The manufacturing-release gate blocks any aero surface that still "
        "carries an unconfirmed load estimate — so nothing goes to the mould "
        "room without a sign-off.",
    ],

    # ------------------------------------------------------------------ #
    #  POWERTRAIN GOALS
    # ------------------------------------------------------------------ #
    ("pt_arch", "ev"): [
        "Motor architecture comparison table: single rear, dual rear, AWD, and "
        "torque-vectoring configurations are compared on peak power, peak torque, "
        "drivetrain mass, and efficiency at your lap-average operating point.",
        "Reduction ratio optimiser: for a chosen motor's torque-speed curve, the "
        "tool finds the gear ratio that maximises average wheel force over the "
        "expected speed range of your event.",
        "Motor-flange DXF: once an architecture is chosen, the motor interface "
        "DXF (bolt circle, register diameter, shaft spline) is generated from "
        "the motor's datasheet inputs — ready for the half-shaft designer.",
        "Drivetrain mass breakdown is fed into the Integration ledger so CG and "
        "lap-time projections update the moment an architecture is picked.",
        "Torque-vectoring mode shows yaw moment authority at each wheel load "
        "condition — you can see whether the vectoring gain justifies the "
        "complexity before committing to the hardware.",
        "Efficiency map: motor + inverter losses are plotted across the torque-"
        "speed plane so you can see where your operating points land relative to "
        "the efficiency peak — critical for endurance energy budgets.",
    ],
    ("pt_energy", "ev"): [
        "Energy budget: enter pack capacity, motor efficiency map and regen "
        "strategy; the tool integrates energy use over a simulated endurance lap "
        "count and tells you whether the pack finishes.",
        "Regen recovery is modelled lap-segment by lap-segment using the GGV "
        "deceleration profile — you see actual recovered energy, not a blanket "
        "percentage assumption.",
        "Pack SoC over the endurance race is plotted with thermal margin overlaid "
        "— you can see whether thermal runaway risk closes in before the energy "
        "does.",
        "Motor flange DXF is parameterised so an architecture change (single→dual "
        "motor) regenerates the interface geometry automatically.",
        "The energy model is connected to the Integration ledger's mass and aero "
        "numbers — a 3 kg ballast addition automatically reduces endurance range.",
    ],
    ("pt_energy", "laptime"): [
        "Lap time is computed at full-power, balanced-regen, and max-regen "
        "strategies so you can see the lap-time cost of saving energy before "
        "deciding on regen aggressiveness.",
        "Energy delta per lap is plotted against lap number so you can see "
        "exactly which lap the pack goes critical under each strategy.",
        "GGV envelope is built with your real motor torque-speed curve as the "
        "traction limit, not a peak-power assumption — so the sim reflects "
        "realistic torque limiting at speed.",
    ],
    ("pt_rel", "ev"): [
        "Thermal model: motor winding temperature rise under continuous full-"
        "power and endurance duty cycles is estimated from thermal resistance "
        "inputs — you see whether cooling is marginal before the car is built.",
        "Cooling load output is expressed as kW of heat rejection required at "
        "each operating point — this feeds the cooling sizing tab directly.",
        "DFMEA pre-seed: the EV tab generates a set of pre-seeded failure mode "
        "rows (inverter over-temperature, motor demagnetisation, half-shaft "
        "failure) that import into the DFMEA with severity and occurrence "
        "pre-filled from the operating data.",
    ],
    ("pt_rel", "dfmea"): [
        "Every failure mode has an RPN (Risk Priority Number = severity × "
        "occurrence × detection) that updates live as you change mitigation "
        "actions.",
        "Cross-subsystem propagation: a powertrain failure (e.g. inverter "
        "over-temperature) automatically propagates a risk flag to cooling and "
        "electronics without you manually hunting the coupling.",
        "Action tracker records who owns each mitigation, what the target RPN is, "
        "and what the current status is — so DFMEA is a live document, not a "
        "one-shot review.",
        "Pre-seeded rows cover the FSAE scrutineering checklist's failure "
        "categories so you're not starting from a blank template.",
    ],

    # ------------------------------------------------------------------ #
    #  ELECTRICS GOALS
    # ------------------------------------------------------------------ #
    ("el_pack", "accum"): [
        "Cell sizing: enter cell chemistry (NMC, LFP, NCA), nominal voltage, "
        "capacity, mass and DCIR; the tool computes series/parallel count to hit "
        "your target pack voltage and capacity with the minimum mass.",
        "Pack topology builder: choose series string count and parallel branches; "
        "the tool checks segment voltage against the FSAE-EV rules maximum "
        "(600 V DC) and flags any violation immediately.",
        "FSAE-EV rules gates (AIR current rating, segment voltage, insulation "
        "resistance, accumulator mass) are checked inline — not in a separate "
        "document — so every design iteration is rules-compliant.",
        "Thermal model: cell temperature rise under peak discharge and endurance "
        "duty is estimated from DCIR and thermal resistance; the tool flags when "
        "a cell exceeds its maximum operating temperature.",
        "Segment-box DXF: the mechanical envelope of each segment is drawn from "
        "the cell count and physical cell dimensions, ready to import into the "
        "chassis layout in SolidWorks.",
        "Pack mass and CG are pushed to the Integration ledger automatically "
        "when you lock a configuration, so the whole-car mass and handling "
        "balance update without a separate entry.",
        "Electrical feasibility gate checks that the BMS cell count, segment "
        "fusing and contactors are all specified before the pack is marked "
        "as design-complete.",
    ],
    ("el_pack", "tractive"): [
        "Precharge circuit check: the tool computes the RC time constant from "
        "your contactor, precharge resistor and inverter capacitance and verifies "
        "the precharge completes within the rules-specified time.",
        "Isolation resistance gate: a simulated insulation resistance check "
        "estimates whether the IMD would clear at your specified HV bus voltage — "
        "catching wiring topology errors before the first power-on.",
        "AIR sequencing is compared with the FSAE-EV required order of "
        "operations, so an order mistake shows up before the car is wired. "
        "The real test at scrutineering still decides.",
        "HV interlock loop continuity is checked across your declared connector "
        "map — any open segment is flagged with the connector reference.",
        "Tractive system activation sequence is stepped through in the UI so "
        "every team member can rehearse the correct sequence before tech "
        "inspection.",
    ],

    ("el_pcb", "pcb"): [
        "Copper survival check: import the real board — KiCad `.kicad_pcb` "
        "or Altium ASCII `.PcbDoc`, same diagnosis either way — and the tool "
        "identifies every trace, flags those undersized for their declared "
        "current per IPC-2221A, and names the guilty net.",
        "Trace prescriber: undersized traces are re-routed to the minimum "
        "passing width in one click — the fix is suggested with the IPC formula "
        "shown, not just flagged.",
        "Stall current check: motor stall current is back-propagated through "
        "the motor controller to the battery connector trace — the peak event "
        "that is most likely to destroy a board is checked, not just steady "
        "state.",
        "Signal integrity: differential pair length matching, via stub length "
        "and trace impedance are checked for CAN and high-speed data lines.",
        "HV/LV creepage and clearance are verified against the rules-specified "
        "minimum for your max bus voltage — every HV-to-LV crossing is "
        "individually flagged.",
        "DAQ-bracket DXF: the PCB outline and mounting hole pattern are exported "
        "as a DXF so the bracket designer works from the real board footprint, "
        "not a sketch.",
        "Multi-layer support: the trace checker runs on all copper layers "
        "simultaneously; inner-layer thermal via arrays are included in the "
        "current capacity calculation.",
    ],

    ("el_safe", "tractive"): [
        "Full EV safety sequence simulation: the tool steps through the FSAE-EV "
        "electrical tech inspection checklist — AIR state, IMD test, BSPD, "
        "TSAL — and shows pass/fail at each gate.",
        "BSPD (Brake System Plausibility Device) logic is verified against the "
        "rules: brake pressure above threshold AND motor current above threshold "
        "simultaneously must cut power — the logic is checked, not assumed.",
        "TSAL (Tractive System Active Light) wiring is traced from source to "
        "indicator; any gap in the declared loom map is flagged.",
        "GLV (Grounded Low Voltage) system continuity and the shutdown circuit "
        "are checked as a complete loop — open nodes are named.",
        "The inspection report exports as a signed PDF record so the scrutineer "
        "sees your pre-check evidence, not just your claims.",
    ],
    ("el_safe", "dfmea"): [
        "DFMEA pre-seeds the EV electrical failure modes (IMD failure, AIR "
        "weld, insulation fault, BSPD misfire) with FSAE-relevant severity "
        "scores.",
        "Mitigation actions are tracked per failure mode with owner, status and "
        "target RPN — so the team walks into scrutineering with a closed action "
        "list, not open items.",
        "Cross-subsystem risk: an insulation fault in the accumulator "
        "automatically propagates a risk flag to the tractive system and cooling "
        "loop, because the tool knows the coupling.",
    ],

    # ------------------------------------------------------------------ #
    #  COOLING GOALS
    # ------------------------------------------------------------------ #
    ("co_size", "ev"): [
        "Worst-case heat load: motor copper losses + iron losses + inverter "
        "switching losses are summed at the peak-power operating point and "
        "expressed as kW of required heat rejection.",
        "Radiator core sizing: enter face area, core depth and fin density; the "
        "tool computes heat rejection capacity at your design airspeed and "
        "coolant flow rate, checking whether it meets the worst-case load.",
        "Coolant flow rate and pump sizing: required volumetric flow is computed "
        "from target temperature rise; the tool flags if your declared pump "
        "curve can deliver it.",
        "Radiator-core DXF: the core face geometry (width, height, inlet/outlet "
        "nipple positions) exports as a 2D DXF from your computed dimensions "
        "— ready for the sidepod designer.",
        "PCM (Phase Change Material) buffer sizing: if your system uses a PCM "
        "thermal buffer, the tool estimates the required PCM mass to absorb the "
        "peak heat pulse during a standing start.",
        "Thermal margin at the cell: motor/inverter heat is back-propagated to "
        "the coolant loop temperature, and from there to the pack cold plate "
        "— you see cell temperature in the worst-case lap.",
    ],
    ("co_prop", "ev"): [
        "Heat propagation graph: changing the motor's peak power immediately "
        "recomputes the heat load across the entire cooling loop — radiator, "
        "pump, hoses, cold plate — in one step.",
        "Coupling graph tags every heat source (motor, inverter, pack) with its "
        "confidence level (measured / coupled / judgement) so you know which "
        "number is an estimate before sending it to a thermal FEA.",
    ],
    ("co_prop", "dfmea"): [
        "Cooling failure propagation: a failure in the cooling loop (pump "
        "failure, hose burst, radiator blockage) is propagated to motor and "
        "pack overtemperature, with the time-to-shutdown estimated from thermal "
        "mass.",
        "RPN for cooling failures is seeded from the real thermal margin numbers "
        "— a tight margin raises occurrence score automatically.",
        "Cross-subsystem risk: a cooling degradation flag ripples to the "
        "powertrain and electrics subsystems, so the DFMEA is consistent "
        "without manual entry.",
    ],

    # ------------------------------------------------------------------ #
    #  DATA ACQUISITION GOALS
    # ------------------------------------------------------------------ #
    ("dq_spec", "pcb"): [
        "Sensor budget: list every sensor (wheel speed, steering angle, "
        "suspension pot, IMU, thermocouple) with its supply voltage, current "
        "draw and connector type; the tool computes the GLV load and flags if "
        "your power supply is undersized.",
        "Wiring harness connector map: every sensor signal is routed through the "
        "declared connector matrix; the tool checks pin count and signal type "
        "(analog/CAN/SPI) against your logger's input specification.",
        "DAQ-bracket DXF: the PCB mounting hole pattern and board envelope are "
        "exported as a DXF for every logging board you declare, so the bracket "
        "designer works from the real footprint.",
        "CAN bus load calculation: the message rate and data length of every "
        "declared CAN node is summed; the tool flags if bus utilisation exceeds "
        "a safe limit for your baud rate.",
    ],
    ("dq_int", "pcb"): [
        "Electrical budget integration: DAQ current draw is added to the GLV "
        "load ledger so the total LV supply requirement is always up to date.",
        "Trace check for the logging board: any under-sized power trace on the "
        "DAQ PCB is flagged against the peak combined sensor current.",
    ],
    ("dq_int", "dfmea"): [
        "DAQ failure modes (logger power loss, CAN bus fault, sensor open "
        "circuit) are pre-seeded into the DFMEA with appropriate severity — "
        "a DAQ failure during endurance affects scoring, not safety, and "
        "the tool models that distinction.",
        "Cross-subsystem coupling: a CAN bus fault that also controls a motor "
        "controller is automatically flagged as higher severity than a "
        "pure-telemetry failure.",
    ],

    # ------------------------------------------------------------------ #
    #  BRAKES GOALS
    # ------------------------------------------------------------------ #
    ("br_bias", "brakes"): [
        "Bias bar position is swept from full-front to full-rear and lock-up "
        "order (front-first vs rear-first) is shown as a function of deceleration "
        "level — you can read off where the fronts lock first, for your tyre data.",
        "Hydraulic line pressure at each caliper is computed from your master "
        "cylinder bore, pedal ratio and bias bar position — the numbers the "
        "driver will feel are explicit.",
        "Front/rear caliper sizing: given a target bias and caliper piston area "
        "ratio, the tool solves for the master cylinder bore that achieves it "
        "at a reasonable pedal effort.",
        "FSAE brake test simulation: the tool steps through the FSAE one-pedal "
        "stop requirement at 40 km/h and confirms all four wheels lock before "
        "the car travels the maximum permitted distance.",
        "Bias sensitivity: a ±5% bias shift shows the lock-up order change — "
        "so you know the sensitivity before declaring the production bar "
        "position.",
    ],
    ("br_bias", "tire"): [
        "Lock-up threshold at each axle is computed from the tyre Pacejka data "
        "— not a friction coefficient assumption — so the bias calc uses real "
        "grip, not a guess.",
        "Combined Fx/Fy limit during brake-in-corner is shown on the friction "
        "ellipse so you can see how much lateral grip is left at your declared "
        "brake bias.",
        "Tyre load sensitivity: as the tyre lifts load under braking, the "
        "friction ellipse shrinks; the tool accounts for this in the bias calc "
        "so the front doesn't lock at light loads.",
    ],

    ("br_therm", "brakes"): [
        "Rotor temperature rise per stop is computed from kinetic energy, rotor "
        "mass, material heat capacity and convective cooling — you see peak "
        "temperature before anything is on the car.",
        "Fade threshold: the computed peak temperature is compared against the "
        "pad friction material's fade onset temperature — a margin of less than "
        "50 °C is flagged.",
        "Endurance thermal budget: rotor temperature is integrated over the "
        "full endurance lap count to show cumulative thermal load and whether "
        "the rotor returns to ambient between laps.",
        "Rotor optimiser: for a target peak temperature and braking torque, the "
        "tool sweeps rotor OD, thickness and vent geometry and returns the "
        "lightest design that stays below the fade threshold.",
        "Rotor DXF: the optimised rotor geometry (OD, ID, vent slot pattern, "
        "bolt circle) is exported as a build-ready DXF.",
        "Caliper-bracket DXF: the caliper mounting face and bolt positions are "
        "drawn from your caliper selection and rotor OD — so the bracket is "
        "dimensioned from real hardware, not a sketch.",
    ],

    ("br_hw", "brakes"): [
        "Bolt factor of safety: for every fastener in the caliper mount, the "
        "tool computes the shear load from peak braking torque and compares it "
        "against the allowable for the fastener grade you specify.",
        "Bracket stress: the caliper bracket is modelled as a cantilever; peak "
        "stress is computed from caliper weight, braking torque arm and section "
        "modulus — FoS is reported against yield.",
        "Hydraulic line sizing: hose ID is checked against the volume displaced "
        "per stroke so the pedal travel stays within the driver's comfortable "
        "range.",
        "Pedal box geometry: pedal ratio, pushrod angle and master cylinder "
        "position are checked for mechanical advantage and geometry-induced "
        "bias shift through the travel.",
        "Caliper-bracket DXF export includes the fastener hole pattern to "
        "tolerance so the bracket can go straight to waterjet.",
    ],

    # ------------------------------------------------------------------ #
    #  CHASSIS GOALS
    # ------------------------------------------------------------------ #
    ("ch_frame", "teamfit"): [
        "Frame Planner node/tube graph: add nodes and tubes interactively; the "
        "tool checks every sub-frame for missing triangulation and names the "
        "specific node pairs that are unstable.",
        "Per-defect fixes: for each triangulation failure, the tool suggests "
        "one or more alternative tube placements with their effect on tube count "
        "and mass.",
        "3D wireframe preview: the frame updates in 3D as you add nodes, so you "
        "can see the structure take shape alongside the triangulation audit.",
        "Panel attachment planner: seat, harness, floor, firewall and aero panel "
        "mounting points are declared on the node map; the tool checks each "
        "panel has a legal three-point minimum attachment.",
        "Load-path audit: the tool traces how vertical, lateral and longitudinal "
        "loads travel through the declared tube network and highlights tubes "
        "carrying no load (candidates for removal) and tubes carrying "
        "disproportionate load (candidates for upsizing).",
        "Size C→B sourcing trade: for tubes near the FoS limit, the tool "
        "queries the alternative-tubing equivalency screen and shows which "
        "larger-size tube satisfies the FSAE SES without a full FEA resubmission.",
    ],
    ("ch_frame", "compliance"): [
        "Torsional stiffness estimate: the Frame Planner exports an APDL deck "
        "for your frame topology that runs in ANSYS as a torsion test — you "
        "get a stiffness number from YOUR geometry, not a textbook estimate.",
        "Member load paths are cross-referenced between the Frame Planner and "
        "Compliance so the most-loaded tubes in the frame planner are the same "
        "ones checked for FoS in compliance.",
        "Over-constrained nodes (too many tubes meeting at a point without "
        "gussets) are flagged before the ANSYS mesh is built.",
    ],
    ("ch_fit", "teamfit"): [
        "Driver fit check: enter the driver's seated height, shoulder width and "
        "reach; the tool overlays the driver envelope on the frame wireframe and "
        "flags clearance conflicts with tubes, pedals and the roll hoop.",
        "Egress simulation: the tool checks whether the driver can exit the car "
        "within the FSAE-required 5 seconds by checking head, shoulder and hip "
        "clearance to the roll hoop and side impact tubes.",
        "Component fit: declare the engine/motor, accumulator, differential and "
        "cooling radiator as 3D bounding boxes; the Frame Planner shows where "
        "they sit relative to the frame nodes and flags any intersection.",
        "Harness attachment check: the required six-point harness anchor nodes "
        "are located on the frame; the tool verifies the belt angles are within "
        "the FSAE-specified limits.",
        "Node-gusset DXF: every gusseted node exports a 2D DXF of the gusset "
        "plate geometry sized for the tube angles at that node.",
    ],
    ("ch_stiff", "compliance"): [
        "Effective corner stiffness: the whole-car torsion is distributed to "
        "suspension corner loads; the compliance tool shows how much of the "
        "chassis torsion budget is consumed by each arm.",
        "Sensitivity to member removal: removing a tube from the load path "
        "immediately shows the stiffness loss in the compliance model — "
        "so mass-removal decisions are made with known stiffness consequences.",
        "FoS per member under the FSAE design load cases (1.5 g corner, 3 g "
        "bump) is reported for every declared structural member.",
        "Cross-section optimiser: for a target FoS and minimum stiffness, the "
        "tool suggests the lightest tube size from a standard FSAE material set.",
    ],

    # ------------------------------------------------------------------ #
    #  COST GOALS
    # ------------------------------------------------------------------ #
    ("cs_bom", "cost"): [
        "FSAE Cost event BOM format: line items are auto-seeded from the "
        "Integration ledger's declared components — you fill in the "
        "cost-event-specific fields (process, material class, fastener grade) "
        "rather than re-entering the whole part list.",
        "FSAE Cost tables are pre-loaded so unit costs are pulled from the "
        "official tables automatically; deviations (custom parts, purchased "
        "assemblies) are flagged for manual entry.",
        "CSV export matches the FSAE Cost event submission format exactly — "
        "no reformatting required.",
        "Cost event penalties (missing line items, incorrect assembly level) "
        "are checked before export so the submission is clean.",
    ],
    ("cs_ledger", "cost"): [
        "Running cost total updates every time a new component is declared in "
        "Integration — the team sees the car's price tag in real time as "
        "design decisions are made.",
        "Cost sensitivity: changing a material (aluminium to steel, billet to "
        "tube) immediately updates the line-item cost so trade-offs are priced "
        "at the moment of decision.",
        "Subsystem cost breakdown chart shows where the budget is going — "
        "suspension vs aero vs powertrain — so the team can make informed "
        "budget reallocation decisions.",
    ],
    ("cs_ledger", "weight"): [
        "Weight ledger: every component declared in Integration carries a mass; "
        "the ledger aggregates subsystem masses, CG contributions and a running "
        "whole-car total.",
        "CG sensitivity: moving a component's declared position updates the "
        "whole-car CG immediately — so packaging decisions are made with "
        "handling consequences visible.",
        "Weight & CG handover export: the ledger exports in the FSAE weigh-in "
        "format with subsystem subtotals and the car's measured CG — ready for "
        "the technical inspection table.",
        "Competing mass estimates are visible side by side — if suspension says "
        "the uprights are 1.2 kg and the BOM says 1.8 kg, the discrepancy "
        "is flagged before either number reaches a sim.",
    ],

    # ------------------------------------------------------------------ #
    #  EVERYONE / CROSS-TEAM GOALS
    # ------------------------------------------------------------------ #
    ("ev_all", "model3d"): [
        "Whole-car 3D model: every subsystem's declared geometry (suspension "
        "arms, accumulator, aero surfaces, engine/motor, radiator, frame) is "
        "assembled into a single spinnable 3D view — your part in everyone "
        "else's context.",
        "CAD library integration: uploading a STEP/STL/OBJ to the shared CAD "
        "library automatically places it on the 3D model in its slot — the "
        "dummy placeholder is replaced and the car reads as a complete "
        "assembly.",
        "Fit Forecast: before uploading a CAD file, the tool checks it against "
        "the slot envelope (will it physically fit?), flags interference with "
        "neighbours, and gives a 0–100 assembly-readiness score.",
        "Clash detection: overlapping bounding boxes are highlighted in the 3D "
        "view with the names of both parts — so packaging conflicts are visible "
        "when moving a bracket is a click, not a re-machine.",
        "Subsystem ownership colouring: each subteam's parts are coloured "
        "distinctly so you can see at a glance who owns what and where the "
        "interfaces are.",
        "DXF-to-3D pipeline: every subsystem's DXF export (wing airfoil, rotor, "
        "motor flange, segment box) feeds back into the 3D model so the 2D "
        "design sections are always reflected in the 3D context.",
    ],
    ("ev_all", "integration"): [
        "Cross-subsystem ledger: every subteam declares its interface numbers "
        "(mass, CG, torque, heat, current, downforce) in one place — no more "
        "eight competing spreadsheets with different versions of the same "
        "number.",
        "Estimate vs confirmed: every number carries a status flag; a number "
        "still marked *estimate* is shown distinctly so every downstream user "
        "knows the confidence level.",
        "Coupling graph: when any interface number changes, KinematiK walks the "
        "physical coupling graph and flags which other subsystems are affected "
        "— a motor torque increase is automatically reflected in the upright "
        "load and the cooling requirement.",
        "Verdict Center: each subsystem's integration status is summarised as "
        "works / look-closer / attention — the team lead can see the whole "
        "car's readiness on one screen.",
        "Registry provenance: every declared number links back to its source "
        "(test data, supplier spec, KinematiK calculation) so 'where did this "
        "come from?' always has an answer.",
        "Manufacturing-release gate: a formal go/no-go that blocks any part "
        "whose loads are still estimates — so nothing goes to manufacture "
        "resting on unconfirmed inputs.",
    ],

    # ------------------------------------------------------------------ #
    #  CROSS-CUTTING VERIFICATION GOALS
    #  (proof, saboteur, phantom, earshot, fusebox, ghost — wired to the
    #  shared _VERIFY_GOALS and to per-role verification goals so every
    #  member can reach them from the questionnaire.)
    # ------------------------------------------------------------------ #
    ("vg_prove", "proof"): [
        "Every ledger number carries a ± band set by its evidence grade, and "
        "the band inflates automatically as the evidence ages — so you can "
        "see which numbers are actually soft before you trust them in a sim.",
        "Validation actions are ranked by uncertainty retired per hour against "
        "the objective you pick, so a 2-hour corner-scale can visibly outrank "
        "an 8-hour ANSYS study — and the arithmetic shows exactly why.",
        "Acceptance bands are sha256-sealed before the run, and results return "
        "PASS, FAIL, or DISCREPANT — DISCREPANT meaning the run and the ledger "
        "disagree about reality, which is the failure a raw sim never flags.",
    ],
    ("vg_prove", "saboteur"): [
        "Every catalogued input-deck corruption (unit slips, frame flips, "
        "dropped roll-up terms) is injected one at a time into a shadow ledger, "
        "and the kill board shows exactly which ones would sail through a sim "
        "looking plausible.",
        "A greedy set-cover picks the fewest tripwire checksums that expose the "
        "silent corruptions — chosen by detectability arithmetic, not folklore, "
        "and sealed with every run like a contract.",
        "When a tripwire trips, the deviation pattern names the most likely "
        "corruption class, so your audit starts with a named suspect instead of "
        "a blank page.",
    ],
    ("vg_margin", "phantom"): [
        "Each subsystem discloses the design value its sizing actually uses, and "
        "every hedge is priced in σ of that quantity's own evidence-graded band "
        "— so hidden conservatism becomes a number for the first time.",
        "One sha256-sealed Margin Charter percentile judges the whole car — "
        "ALIGNED, STACKED, UNDER-COVERED, NAKED, or ANTI-HEDGED — with any "
        "excess priced as weight you can release.",
        "The two-cars detector flags quantities assumed more than 1σ apart, β "
        "states the odds each load case defends against, and the three-cars view "
        "prices the envelope spent defending statistically impossible cars.",
    ],
    ("vg_testday", "earshot"): [
        "Laps-per-config come from the two-sample power formula, the minimum "
        "detectable effect is computed for the session you actually have, and "
        "the pack itself sets the lap budget — the test plan is spent in the "
        "same kWh the race is.",
        "Run-order drift bias (AABB / ABAB / ABBA) is computed exactly for "
        "linear drift, with the swap cost each ordering pays shown next to it, "
        "so worn tyres or a cooling pack can't fake your result.",
        "Instrument arithmetic decides the evidence grade a test can EARN; a "
        "plan that can't beat the ledger's current band is called MOOT before "
        "the trailer loads, and the sealed sheet turns 'inconclusive' into a "
        "priced miss probability.",
    ],
    ("vg_survive", "fusebox"): [
        "For every credible overload chain, P(fails first) per element is solved "
        "from the minimum of independent normal capacities, with σ inherited "
        "from the Proof Engine's grade→band law — deterministic, napkin-"
        "checkable arithmetic.",
        "Verdicts against a sha256-sealed Fuse Charter — FUSED / COIN-FLIP / "
        "INVERTED / UNFUSED / BREACH-RISK — flag when a forbidden element "
        "(accumulator, cell restraint) could plausibly break first, plus the "
        "expected overload bill in dollars and days.",
        "Three exact fixes per rival — soften the fuse, stiffen the rival, or "
        "SHARPEN its evidence grade so a $45 tie rod fails before the six-week "
        "upright — and a pull test can buy the ordering three weeks of "
        "re-machining can't.",
    ],
    ("vg_survive", "ghost"): [
        "Walks a transient overload and solves the DEFORMED suspension geometry "
        "at each instant — quasi-static compliance along the load history, "
        "cached and laptop-cheap by time-scale separation.",
        "Reports geometry drift vs your rigid intent (camber, toe, roll centre, "
        "contact patch), member load-path migration, and each link's transient "
        "FoS on both yield and pinned-pinned Euler buckling against the 1.5 "
        "rule.",
        "Closes the tyre-force feedback loop with the gain MEASURED by "
        "contraction — verdicts FEEDBACK_DIVERGENT / COMPLIANCE_INVERTED / "
        "MARGIN_BREACHED / COMPLIANCE_DEGRADED / RIGID_FAITHFUL — and flags "
        "fast edges as a job for FEA rather than pretending to answer them.",
    ],
    ("susp_verify", "ghost"): [
        "Walks a curb strike or transient corner and solves the geometry the "
        "tyre ACTUALLY operates on at the load peak — catching compliance that "
        "inverts your designed camber intent, which no static case can show.",
        "Each suspension link gets a transient FoS on yield and buckling across "
        "the whole load history, so an FoS that only dips mid-event is caught "
        "instead of hiding between static snapshots.",
        "The tyre-compliance feedback gain is measured (1.0 is instability), so "
        "a corner that quietly runs away from your camber intent is named "
        "before it's welded.",
    ],
    ("susp_verify", "fusebox"): [
        "For a big lateral or curb hit, shows which suspension member breaks "
        "FIRST — often a coin flip — and whether it's the cheap tie rod you "
        "have a spare for rather than the upright.",
        "Prices each overload chain in expected dollars and lead-time days, so "
        "the failure order is a budgeting decision you make on purpose, not an "
        "accident you discover at competition.",
        "Names the exact change — soften, stiffen, or sharpen the evidence — "
        "that moves the fuse onto the part you want to sacrifice.",
    ],
    ("susp_verify", "proof"): [
        "Ranks what to prove next about the corner by uncertainty retired per "
        "hour, so a corner-scale session that de-risks your compliance numbers "
        "can outrank a full multibody run.",
        "Seals the acceptance band for each suspension number before the run, "
        "so 'FoS 1.05 is probably fine' can never be decided after seeing the "
        "result.",
    ],
    ("ch_survive", "fusebox"): [
        "For every credible frame overload, shows which tube or node yields "
        "first and whether that ordering is the one you designed — never a "
        "forbidden element.",
        "Prices the overload bill in dollars and days and gives three exact "
        "fixes, so the sacrificial member is a $-cheap, fast-to-replace one.",
    ],
    ("ch_survive", "ghost"): [
        "Solves the deformed frame-and-suspension geometry through a transient "
        "load so load-path migration under a big hit is visible before it "
        "surprises you.",
        "Reports transient FoS on yield and Euler buckling per member against "
        "the 1.5 rule, flagging fast edges as an FEA job rather than answering "
        "them cheaply.",
    ],
    ("dq_power", "earshot"): [
        "Tells you how many laps your instrument and pack can actually support "
        "for the effect you're chasing, so a sensor that's too noisy to hear a "
        "0.3 s gain is caught before the test day is spent.",
        "Computes the evidence grade a logging setup can EARN and calls a "
        "plan MOOT if it can't beat the ledger's current band — so DAQ spec is "
        "driven by what the data can prove, not by channel count.",
    ],
    ("cs_margin", "phantom"): [
        "Adds up the safety margin every subteam quietly added on its own and "
        "prices the weight spent defending load cases that can't all happen at "
        "once — weight is cost and lap time.",
        "Flags NAKED quantities where nobody added margin at all, so you cut "
        "the double-counted grams without shaving the one number that was "
        "actually exposed.",
    ],
    ("pt_rel", "fusebox"): [
        "For a powertrain overload, shows which element breaks first and "
        "guarantees it's never a forbidden one (accumulator, cell restraint), "
        "with the expected bill in dollars and days.",
        "Gives three exact fixes per failure chain, including 'sharpen the "
        "evidence grade' — a bench test can buy the right failure order faster "
        "than a redesign.",
    ],
    ("el_safe", "fusebox"): [
        "Audits the electrical/tractive overload order so a forbidden element "
        "can never be first to fail, judged against a sealed Fuse Charter "
        "before you build the loom.",
        "Prices each credible failure chain and names the cheapest fix that "
        "puts the failure order right in the model. Confirm it with a test.",
    ],
    ("aero_pre", "proof"): [
        "Ranks which aero uncertainty to retire next per hour of effort, so a "
        "quick tuft or tap-test can outrank booking CFD or tunnel time.",
        "Seals the acceptance band for each shortlisted shape before the CFD "
        "run, so a candidate can't be quietly re-graded to a pass after the "
        "result comes in.",
    ],
    ("vg_oversee", "registry"): [
        "Every declared parameter carries a source and a status, so you can "
        "see at a glance which numbers the team is designing on and which are "
        "still rumours.",
        "Provenance links each value back to its origin — test data, supplier "
        "spec, or a KinematiK calculation — so 'where did this number come "
        "from?' always has a traceable answer.",
    ],
    ("vg_oversee", "notes"): [
        "Lead Notes keeps the reasoning next to the numbers it justifies, so "
        "the 'why' behind a decision survives handover, graduation and long "
        "meetings.",
        "New notes surface as live notifications to the other leads, so a "
        "rationale isn't buried in a doc nobody reopens.",
    ],
    ("vg_oversee", "analytics"): [
        "Usage and progress analytics show where the team's design effort is "
        "actually going and what has stalled — before the schedule notices.",
        "Per-subsystem activity lets a lead spot the quiet corner that's "
        "behind while there's still time to move help onto it.",
    ],

    # --- susp_geo → InverseGenesis (the stochastic inverse engine) ---------- #
    ("susp_geo", "genesis"): [
        "Draw the camber, toe and roll-centre curves you want \u2014 with "
        "acceptance bands \u2014 and the engine generates hardpoint "
        "coordinates that land on them, instead of you guessing millimetres "
        "for days.",
        "Every candidate is clamped to a per-point legal volume and screened "
        "against keep-out boxes (headers, mounts, bodywork), so nothing it "
        "proposes needs a packaging respin.",
        "The build-yield co-optimizer prices each curve-hitting geometry "
        "against your shop's weld-error field and rejects the knife-edge "
        "optimum in favour of the coordinates a real welder can hold.",
    ],

    # --- vg_build → Stochastic (manufacturing-yield audit) ------------------ #
    # This goal names the Stochastic tool directly; cover every feature so the
    # weld-tolerance plan is complete rather than falling back to a stub.
    ("vg_build", "stochastic"): [
        "Declare the ASYMMETRIC per-point error field your shop actually holds "
        "— a separate ± band per hardpoint per axis — instead of the single "
        "symmetric tolerance a drawing note pretends to.",
        "Sweeps thousands of buildable cars through the real kinematics and "
        "reports the manufacturing yield: the fraction of as-built chassis that "
        "still land inside your acceptance bands.",
        "Set the acceptance bands yourself — the max |as-built − design| you'll "
        "still sign off on per metric (camber, toe, bump steer, roll centre) — "
        "so 'in tolerance' means what your scrutineer means by it.",
        "Ranks the first-order variance share per point, so you learn WHICH tab "
        "is spending your yield and stop tolerancing the ones that don't matter.",
        "Re-aims the nominal up-wind of the weld pull: when the error field is "
        "biased, it shifts the design target so the EXPECTED as-built car lands "
        "back on your intent instead of off it.",
        "Closes the metrology loop — feed measured as-built coordinates and it "
        "solves a verified shim-pack Alignment Prescription against the "
        "adjusters the car actually has, turning a mis-pulled tab into shim "
        "arithmetic instead of a test-day mystery.",
    ],

    # --- Thermic (flash-heat tyre grip) routed to setup & brake-thermal ----- #
    ("susp_setup", "thermic"): [
        "Marches a 3-node radial thermal ladder (Surface → Core → Carcass) "
        "along the same transient event, so you see the tyre heat up and cool "
        "through the corner instead of assuming one fixed temperature.",
        "Scales the Magic-Formula peak-grip factor D by the live CORE tread "
        "temperature at every instant, so the grip your setup relies on is the "
        "grip the hot tyre actually has — not a catalogue number.",
        "Reports the worst millisecond of thermal grip loss and the newtons of "
        "lateral force it deletes, catching a tyre that slides itself out of "
        "its window mid-corner before the setup is frozen.",
        "Lists the worst ~12 instants by force lost to heat, so you can tell "
        "whether a balance problem is geometry, springs, or simply a tyre "
        "running outside its compound window.",
    ],
    ("br_therm", "thermic"): [
        "Runs the same 3-node Surface → Core → Carcass thermal ladder used for "
        "grip, so the rotor-thermal story and the tyre-thermal story are told "
        "against one shared temperature history.",
        "Scales peak tyre grip by core temperature at every instant, showing "
        "how a brake-heat-soaked corner loses the grip your bias assumed and "
        "changes the lock-up order you tuned.",
        "Flags the worst-case flash-heat instant and the lateral force lost, so "
        "a fade problem you'd blame on the rotor can be attributed correctly to "
        "the tyre leaving its window.",
    ],

    # --- Upgrade generic fallbacks to goal-specific copy -------------------- #
    ("susp_flex", "ghost"): [
        "Solves the DEFORMED corner geometry at every instant of a transient "
        "overload, so you see how far the camber/toe/roll-centre you designed "
        "actually drifts once the links flex under load.",
        "Reports each member's transient factor of safety on BOTH yield and "
        "pinned-pinned Euler buckling against the 1.5 rule, so a slender arm "
        "that's fine statically but buckles under the peak can't hide.",
        "Measures the tyre-force feedback gain by contraction and returns a "
        "verdict — RIGID_FAITHFUL through COMPLIANCE_INVERTED — telling you "
        "whether compliance quietly rewrote the geometry you chose.",
    ],
    ("ch_stiff", "ghost"): [
        "Walks a transient overload and solves the deformed load path at each "
        "instant, exposing which members carry the hit and how the path "
        "migrates as the structure flexes — the stiffness story a static check "
        "misses.",
        "Gives each link's transient FoS on yield and Euler buckling vs the 1.5 "
        "rule, so you find the member that governs stiffness before it's welded.",
        "Flags fast edges as a job for FEA rather than pretending to answer "
        "them, so your one ANSYS run confirms the load path instead of hunting "
        "for it.",
    ],
    ("br_hw", "fusebox"): [
        "Ranks P(fails first) across every bolt, bracket and hydraulic element "
        "from their independent capacities, so you learn which piece of brake "
        "hardware is the real weak link, not which one has the scariest number.",
        "Judges the ranking against a sealed Fuse Charter — FUSED / COIN-FLIP / "
        "INVERTED / UNFUSED / BREACH-RISK — so an unintended part being first "
        "in line is called out explicitly.",
        "Offers three exact fixes per rival — soften the intended fuse, stiffen "
        "the rival, or sharpen its evidence grade with a pull test — plus the "
        "expected overload bill in dollars and days.",
    ],
    # --- gaps closed by the coverage audit (suspension.brief_coverage) ------
    #  Each entry below existed as a goal->tool route with no tailored copy, so
    #  the member was told to open a tool without being told what it does for
    #  the thing they actually asked for.
    ("susp_synth", "genesis_fc"): [
        "Declare the track, the FSAE-EV rulebook bounds and a points objective, "
        "and the engine synthesizes the whole car backwards from the points you "
        "want \u2014 the suspension intent falls out of a vehicle that already "
        "scores, instead of being guessed and justified later.",
        "It enumerates the battery series/parallel grid and drive architecture "
        "exhaustively and refines gear ratio by deterministic golden-section "
        "search, so the car handing you hardpoint intent is a searched optimum, "
        "not one engineer's starting guess.",
        "Every candidate is scored through the repo's own QSS lap chain across "
        "Acceleration, Skidpad, Autocross and Endurance, so the mass and lap "
        "time your geometry inherits come from one consistent car.",
        "Finalists get a transient per-cell pack-thermal integration of the full "
        "endurance stint; a car that cooks itself is verdicted THERMAL_DNF and "
        "rejected, so you never inherit intent from a vehicle that cannot finish.",
        "The winning car's derived kinematic intent goes straight to the corner "
        "InverseGenesis and its peak-cornering member loads to the frame tools "
        "\u2014 that handoff is exactly this goal's next step.",
    ],
    ("susp_synth", "genesis"): [
        "Takes the whole-car intent from FullCar and turns it into real "
        "hardpoints: draw the target kinematic curves inside acceptance bands "
        "and deterministic reverse gradients pull the points into place.",
        "Declare the legal volume per hardpoint plus keep-out boxes, so every "
        "coordinate it generates is physically mountable on the car FullCar just "
        "specified \u2014 never only mathematically optimal.",
        "The build-yield co-optimizer rejects knife-edge optima against the "
        "Stochastic Inversion error field and reports the resilience premium the "
        "winner bought, so the synthesized geometry survives being welded.",
    ],
    ("susp_synth", "kinematics"): [
        "This is where the synthesized hardpoints become editable: drag any "
        "point and camber gain, caster, KPI, toe, scrub radius and mechanical "
        "trail re-solve instantly, so you can sanity-check what the synthesis "
        "handed you before committing.",
        "Sweep bump travel and plot the camber-gain curve continuously to "
        "confirm the generated geometry actually tracks the curve you targeted.",
        "Bump-steer is shown as a signed degree value with direction, so a "
        "synthesis result that traded it away is visible immediately.",
        "Anti-dive and anti-squat percentages update live, letting you check the "
        "longitudinal behaviour the points target did not explicitly constrain.",
        "Switch topology without re-entering hardpoints, so you can test whether "
        "the synthesized intent survives a different linkage choice.",
        "Once the points are locked, the upright mount-plate DXF export writes "
        "the steering-axis geometry into a build-ready 2D sketch.",
    ],
    ("susp_flexgen", "flexgen"): [
        "Solves the blade as a pseudo-rigid-body / discretized-elastica chain "
        "with analytic gradient and Hessian \u2014 the tangent Hessian IS the "
        "stiffness, so the non-linear tip compliance matrix and the buckling "
        "load are computed for your blade, never chart-looked-up.",
        "Tracks the elastic strain energy the blade stores per mm of bump travel "
        "and converts it into the flexure's own wheel-rate contribution, then "
        "downsizes the physical coilover by exactly that amount \u2014 and "
        "refuses out loud when the blades alone over-spring the corner.",
        "Lints every declared corner case for first-pass yield, Goodman "
        "high-cycle fatigue and buckling against the computed critical load "
        "\u2014 and REFUSES to certify a laminate's fatigue, because no honest "
        "isotropic law exists for it.",
        "Synthesizes the lightest (length, thickness) blade that passes its own "
        "lint by deterministic grid search \u2014 reproducible by hand, no seed "
        "\u2014 and reports honest infeasibility when the box holds no answer.",
        "Exports the tapered blank as STEP and printable STL plus a fibre/build "
        "orientation map per station, labelled as guidance rather than a "
        "certified laminate schedule.",
    ],
    ("susp_verify", "forge"): [
        "Co-solves the transient vehicle DAE with the actuator winding states "
        "and live bus voltage every millisecond, so an active anti-roll bar's "
        "authority under your overload is an OUTPUT of the electrical state "
        "rather than an assumption the corner study inherited.",
        "Re-runs the same manoeuvre under a declared electrical defect \u2014 "
        "sagging pack, corroded connector, brownout-marginal controller, dead "
        "servo \u2014 and reports the roll and load-cycle amplification it causes.",
        "Re-audits the transient structural margins under that degraded load "
        "history through the Ghost Topology stack, so a wiring defect that "
        "breaches the 1.5 rule is caught as the structural load case it is.",
        "Races the branch fuse and connector against the wishbone members in "
        "Fusebox's first-failure probability, and flags when milliohms re-choose "
        "which part of your corner breaks first.",
    ],
    ("susp_verify", "phantom_env"): [
        "Sweeps the rigid linkage through its full travel to draw the no-load "
        "motion envelope \u2014 the same volume a CAD interference check sees, "
        "so you can compare like for like.",
        "Runs your transient overload event through the Ghost Topology "
        "compliance engine and reads the DEFORMED geometry at every audited "
        "instant, carving the larger volume the loaded links actually claim.",
        "Reports exactly how far the compliant envelope grows outside the rigid "
        "one \u2014 the ground a rigid CAD check silently misses on an "
        "overloaded corner.",
        "Drop a candidate point and probe radius and get clearance or violation "
        "attributed to the governing link, instant and load.",
    ],
    ("pt_synth", "genesis_fc"): [
        "Declare the track, the FSAE-EV rulebook bounds (power/voltage/segment "
        "caps, wheelbase minimum, cell-temp limit, endurance distance) and a "
        "points objective, and the engine synthesizes the whole car backwards "
        "from the points you want.",
        "It enumerates the battery series/parallel grid and the drive "
        "architecture \u2014 single+diff, twin-axle, four-motor "
        "torque-vectoring \u2014 exhaustively, refining gear ratio by "
        "deterministic golden-section search, with the exact evaluation count "
        "printed rather than a black-box metaheuristic.",
        "Each candidate is scored through the repo's own QSS lap chain across "
        "all four dynamic events, so pack mass, lap time, lap energy and cell "
        "current all come from one consistent car.",
        "Finalists get a transient per-cell pack-thermal integration of the "
        "whole endurance stint and the exact lap a pack would overheat: the "
        "fastest-on-paper car that cooks itself is verdicted THERMAL_DNF and "
        "rejected, not crowned.",
        "Exports the derived control calibration \u2014 power/current limits, "
        "regen bounds, per-wheel grip ceilings, BMS thresholds \u2014 as a C "
        "header and a Python module, honestly labelled as calibration inputs "
        "rather than firmware.",
    ],
    ("pt_synth", "ev"): [
        "The architecture the synthesis picked opens here for interrogation: "
        "motor and drivetrain comparisons couple mass, heat and lap time, so "
        "questioning one choice shows its whole-car cost immediately.",
        "The energy budget integrates regen recovery lap by lap from your actual "
        "GGV deceleration profile, so the endurance energy the synthesis assumed "
        "is checkable against your own numbers rather than a blanket percentage.",
        "Worst-case heat load is summed from motor, inverter and pack losses "
        "into a single kW rejection target \u2014 the number the synthesis's "
        "thermal verdict ultimately rested on.",
        "Radiator sizing works directly against that rejection target, closing "
        "the loop between the synthesized pack and the cooling it needs.",
    ],
    ("pt_synth", "laptime"): [
        "The GGV envelope is built from the numbers your subsystems already "
        "declared, so the lap the synthesis optimised against and the lap you "
        "simulate here are the same lap \u2014 no hand-copied parameters.",
        "Run the lap simulation on the track layout you load and read every "
        "deviation from the synthesized car as a delta in seconds.",
        "Overlay simulated laps against track-test data to see where the "
        "synthesized car and the real one disagree.",
        "Because it reads the shared ledger, the car you simulate is always the "
        "car the team agreed on rather than a private copy of it.",
    ],
    ("el_pcb", "forge"): [
        "Co-solves the transient vehicle DAE with the actuator winding states "
        "and the live bus voltage every millisecond, so your board's supply "
        "behaviour and the car's mechanical response are one solution, not two "
        "models bolted together.",
        "Runs the manoeuvre under a declared electrical defect \u2014 sagging "
        "pack, corroded connector, brownout-marginal controller, dead servo "
        "\u2014 and reports the roll and load-cycle amplification your defect "
        "causes downstream.",
        "Races the branch fuse and connector against the structural members in "
        "Fusebox's first-failure probability, and flags when milliohms re-choose "
        "the car's victim \u2014 the case where a wiring decision becomes a "
        "structural one.",
        "Re-audits the transient structural margins under the degraded load "
        "history via Ghost Topology, so a wiring defect that breaches the 1.5 "
        "rule is named as the load case it really is.",
        "Prices the defect's energy bill in Earshot's pack-budget currency and "
        "re-judges the planned A/B session, so a board fault that quietly turns "
        "a test day UNDERPOWERED is caught before the trailer loads.",
    ],
    ("vg_survive", "forge"): [
        "Co-solves the transient vehicle DAE with actuator winding states and "
        "live bus voltage every millisecond, so what survives is judged with the "
        "electrical state included rather than assumed away.",
        "Runs the same manoeuvre under a declared electrical defect and reports "
        "the roll and load-cycle amplification the defect causes \u2014 the "
        "overload case nobody writes down.",
        "Re-audits transient structural margins under that degraded load history "
        "through Ghost Topology, catching a wiring defect that breaches the 1.5 "
        "rule as a structural load case.",
        "Races the branch fuse and connector against the wishbone members in "
        "Fusebox's first-failure probability, so you learn whether the thing "
        "that breaks first is even mechanical.",
        "Prices the defect's energy bill in Earshot's pack-budget currency and "
        "re-judges the planned session against it.",
    ],
    ("vg_build", "morph"): [
        "Condenses the transient member-force history from the Ghost Topology "
        "audit into a load fan \u2014 every direction the force sweeps through, "
        "weighted by exposure, with sign reversals kept as opposing arrows.",
        "Grows a multi-case SIMP topology on your declared plate domain against "
        "the whole fan at once, ribbing along the migrating load paths and "
        "stripping metal no case ever stresses.",
        "Measures every grown shape by morphological opening against shop-class "
        "fabrication limits \u2014 hand_weld / jig_weld / cnc, the same names "
        "Stochastic Inversion uses \u2014 and REJECTS unbuildable ribs, "
        "re-running coarser rather than shipping a part your shop cannot make.",
        "Prints the premium of buildability whenever a rejection forced "
        "coarsening: the compliance given up and the feature size gained "
        "\u2014 the argument for a jig, or the receipt for the hand welder.",
        "Screens the survivor at peak fan loads against the standing "
        "1.5-on-yield rule and ships cells CSV, a pixel-exact outline for the "
        "CAD seat, a JSON summary and a design-review report.",
    ],
    ("vg_referee", "omni"): [
        "Parses one plain-language mission prompt through a deterministic "
        "grammar \u2014 budget, terrain, drive layout, shop tolerance, priority "
        "words \u2014 and prints a receipt of every token it consumed, every "
        "default it assumed and every word it ignored.",
        "Runs the shared-hardpoint lattice (shop class \u00d7 actuator size "
        "\u00d7 volume fraction) through InverseGenesis, SimulForge with the "
        "Ghost transient audit, and MorphMesh, reusing each engine's own "
        "verdicts unchanged rather than re-deciding them.",
        "Referees the survivors onto a Pareto front over laps of energy, "
        "composure, mass, cost and build-yield, and every dominated config "
        "carries a per-axis dominance receipt naming exactly who beats it "
        "and where.",
        "Names every veto by the engine that issued it \u2014 NO_FIT from the "
        "yield engine, brownout from the bus, UNBUILDABLE from the shop check, "
        "or over the mission budget \u2014 so a dead config is an argument "
        "rather than a blank.",
        "The self-healing digital twin matches measured telemetry drift against "
        "pre-computed defect signatures and emits a deliverable-moment gain "
        "de-rate plus a printable camber-shim spec, with an honest \u2018matches "
        "nothing\u2019 below threshold.",
    ],
    ("vg_frames", "frames"): [
        "Declare the car's coordinate convention once \u2014 SAE J670, ISO "
        "8855, ISO 4130 or a SolidWorks default \u2014 so every exchanged "
        "number carries an unambiguous frame instead of a silent assumption.",
        "Convert any subteam's plane-specific measurements into the shared "
        "convention with one declared transform, so switching conventions is a "
        "click rather than the 'full redo' nobody signs up for.",
        "Pin a floating datum (CG, front axle) that updates as the chassis "
        "length changes, so measurements referenced to it never rot as the car "
        "evolves.",
        "Flag numbers that arrive without a frame attached, so a contradiction "
        "between two subteams is caught at exchange time rather than at "
        "assembly.",
    ],
    ("dq_spec", "daq"): [
        "The sensor review checklist IS the schema, so an unanswered question is "
        "a tracked state rather than an empty cell that looks like progress "
        "\u2014 and completeness is computed from the table, so it cannot drift "
        "from it.",
        "Nyquist is checked per channel against declared signal bandwidth: "
        "undersampling is a hard failure because aliasing cannot be undone in "
        "post, and gross oversampling is flagged as bus spent for nothing.",
        "CAN bus load uses the real ISO 11898-1 frame layout including "
        "worst-case bit stuffing, and reports worst-case arbitration latency per "
        "message so you know which channel goes late.",
        "The coolant inlet/outlet pair is checked for whether it can actually "
        "resolve the delta-T it was bought to measure, with the heat-rejection "
        "uncertainty that follows.",
        "Findings route to the subteams that own the mount, the rail and the "
        "isolation boundary, so 'what other subteam does this affect?' is "
        "computed instead of remembered.",
        "The review documentation table is generated from the plan, so it cannot "
        "drift the way a hand-maintained one does.",
    ],
    ("dq_int", "daq"): [
        "Rail current, logger write rate and session size are summed against "
        "real capacities and reported as FLOORS whenever a channel is still "
        "unspecified \u2014 so a partially-specced DAQ gives you a lower bound, "
        "not a false total.",
        "CAN bus load is computed from the real ISO 11898-1 frame layout "
        "including worst-case bit stuffing, with worst-case arbitration latency "
        "per message, so the electrical budget is built on the real wire.",
        "The BMS UART-to-CAN bridge sizes the serial link, packs signals into "
        "frames grouped by rate and gives shutdown-relevant signals the "
        "identifiers that win arbitration \u2014 and refuses to invent a frame "
        "map before anyone has read the datasheet.",
        "Findings route automatically to the subteams owning the mount, the rail "
        "and the isolation boundary, which is exactly the cross-subsystem tie-in "
        "this goal is about.",
        "Nyquist is enforced per channel, so a channel added to fill spare bus "
        "capacity cannot quietly alias.",
    ],
    ("ch_fit", "phantom_env"): [
        "Sweeps the rigid linkage through its full travel to draw the no-load "
        "motion envelope \u2014 the volume a CAD interference check sees.",
        "Runs a transient event through the Ghost Topology compliance engine and "
        "reads the DEFORMED geometry at every audited instant, carving the "
        "larger volume the loaded links actually claim \u2014 the clearance a "
        "static fit check silently misses.",
        "Reports exactly how far the compliant envelope grows outside the rigid "
        "one, so 'it fitted in CAD' can be checked against what the loaded car "
        "does.",
        "Drop a candidate point and probe radius \u2014 a motor mount, a "
        "coolant line \u2014 and get clearance or violation attributed to the "
        "governing link, instant and load.",
        "Ships the forbidden volume as a lightweight .json/.csv point cloud in "
        "the same corner frame the geometry was defined in, ready for the "
        "packaging team's CAD.",
    ],
}


# ========================================================================== #
#  TOOL-LEVEL FEATURE FALLBACK
#
#  _BRIEF_GOAL_FEATURES above is goal-tailored copy for the (goal, tool)
#  pairs a goal *names directly*.  But a tool block can also render when no
#  goal-specific entry exists:
#    - Integration + Validation close EVERY briefing (the handover pair),
#    - a purpose can append tabs (Track adds laptime; Review adds docs /
#      cost / weight; Learn adds model3d),
#    - the optional note can pull ANY tool into the plan (see below).
#  In every one of those cases the block must still cover every feature of
#  the tool, so this table carries the complete feature list for ALL 23
#  tool ids.  _brief_tool_block falls back to it whenever no goal-specific
#  bullets exist for the active goals.
#
#  Same rules as the goal table: concrete, name the exact control/output,
#  never describe a feature that doesn't exist.  Pure Python dict.
# ========================================================================== #
_BRIEF_TOOL_FEATURES = {
    "kinematics": [
        "Drag any hardpoint in 3D and camber gain, caster, KPI, toe, scrub "
        "radius and mechanical trail re-solve instantly — every edit is live, "
        "not a re-run.",
        "Sweep bump travel and plot the camber-gain curve continuously while "
        "you drag, so you can chase a target gradient in seconds.",
        "Bump-steer is shown as a signed degree value with direction for every "
        "topology, so you can zero it interactively before it reaches the car.",
        "Switch topology (double wishbone, MacPherson, multi-link, trailing "
        "arm, solid axle, twist-beam) without re-entering hardpoints.",
        "Anti-dive and anti-squat percentages update live with the geometry.",
        "The upright mount-plate DXF export writes your steering-axis geometry "
        "into a build-ready 2D sketch once the hardpoints are locked.",
    ],
    "roll": [
        "Roll-centre height and lateral migration are plotted across the full "
        "bump/roll range against the exact hardpoints you just set — same "
        "state, never stale.",
        "Lateral load transfer is split into geometric (jacking) and elastic "
        "(spring) components so you can see whether the roll centre is helping "
        "or hurting grip.",
        "Front/rear roll-centre coupling shows the grip-balance tendency — "
        "understeer or oversteer gradient — continuously as geometry changes.",
        "Lateral load transfer distribution between axles is shown as a "
        "percentage split, so you can target a front/rear grip bias before "
        "picking springs.",
    ],
    "compliance": [
        "Per-member axial load is solved for every arm, pushrod, pullrod and "
        "tie rod under the braking, cornering and bump load cases you specify.",
        "Member deflection is computed from the cross-section and material you "
        "enter — a pushrod that flexes 1.2 mm at peak cornering shows up here "
        "before it silently deletes your camber curve.",
        "Corner stiffness under lateral load is checked against your camber-"
        "compliance budget — pass or flag, at a glance.",
        "Factor of safety is reported per member per load case, so you know "
        "which arm is the constraint before opening ANSYS.",
        "Member loads export cleanly for pasting into ANSYS Mechanical as "
        "boundary conditions.",
    ],
    "tire": [
        "Load your TTC Pacejka MF52 coefficients and validate the fit — plot "
        "Fy vs slip angle and Fx vs slip ratio at the vertical loads the car "
        "actually sees.",
        "Normalised tyre sensitivity (dFy/dFz) is sanity-checked against "
        "published FSAE benchmarks before it feeds anything else.",
        "Peak slip angle and peak lateral force come straight off your fitted "
        "curves, so the lap sim and setup optimiser work from real numbers.",
        "Combined slip is shown as a friction-ellipse overlay — how much "
        "traction is left when braking in a corner.",
        "A temperature-sensitivity flag warns when your data shows a strong "
        "warm-up gradient that setup work must account for.",
    ],
    "setup": [
        "Spring-rate sweep: vary front and rear rates and plot ride frequency, "
        "roll stiffness and pitch stiffness to find the window that keeps all "
        "three on target.",
        "Anti-roll bar stiffness is tuned in isolation from springs, so roll "
        "stiffness moves without disturbing ride frequency.",
        "The balance solver finds the spring/ARB split that minimises "
        "understeer gradient at a target lateral acceleration, using your real "
        "tyre data and geometry.",
        "Ride-height sensitivity shows how much wheel rate changes across the "
        "expected ride-height range.",
        "Bump-stop engagement preview shows when the stops engage relative to "
        "designed travel.",
        "Every setup output feeds Track Testing directly, so a balance change "
        "reads as seconds on a simulated autocross.",
    ],
    "laptime": [
        "The GGV envelope is built from the numbers your subsystems already "
        "declared — no hand-copied parameters, no transcription errors.",
        "Run the lap simulation on the track layout you load and read every "
        "design change as a delta in seconds.",
        "Overlay simulated laps against track-test data to see where the model "
        "and the car disagree.",
        "Because it reads the shared ledger, the car you simulate is always "
        "the car the team agreed on.",
    ],
    "aero": [
        "Size wings and diffuser against target downforce and drag, with the "
        "Cl/Cd ratio plotted continuously as you adjust angle and chord.",
        "The panel-method virtual wind tunnel returns directionally-correct "
        "loads in seconds, so you shortlist shapes before spending CFD hours.",
        "Build the aero map and watch the balance shift across the speed and "
        "ride-height envelope.",
        "The wing airfoil DXF export feeds straight into the 3D model, so the "
        "2D section you designed is reflected in the full-car context.",
        "Upload the ANSYS run log the team fills in after each Fluent run and "
        "every row is screened against explicit physics and mesh-quality "
        "criteria — y+ judged against that row\u2019s own turbulence model, peak "
        "gauge pressure checked against the reference conditions, each row\u2019s "
        "implied reference area cross-checked against its neighbours\u2019 — then "
        "only the runs that survive are averaged, with a written reason "
        "attached to every exclusion.",
    ],
    "ev": [
        "Compare motor / drivetrain architectures with mass, heat and lap time "
        "coupled — a motor swap updates weight, cooling load and lap delta "
        "together.",
        "The energy budget integrates regen recovery lap by lap from your "
        "actual GGV deceleration profile, not a blanket percentage.",
        "Worst-case heat load is summed from motor, inverter and pack losses "
        "into a single kW rejection target for cooling sizing.",
        "Radiator sizing works directly against that rejection target, so the "
        "cooling system is sized for the car you actually specced.",
    ],
    "accum": [
        "Size cells and pack topology against energy, voltage and mass targets "
        "in one place.",
        "The pack thermal model shows whether the accumulator survives "
        "endurance heat before anything is built.",
        "FSAE-EV rules checks are built into the sizing flow, so the pack you "
        "design already passes the gates scrutineers will apply.",
        "Segment layout and configuration are worked out alongside the "
        "electrical numbers, not after them.",
    ],
    "brakes": [
        "The bias sweep shows lock-up order as a function of deceleration, so "
        "you can read off where the fronts lock first, for your tyre data. "
        "Confirm it on the car.",
        "Hydraulic sizing covers master cylinders, calipers and pedal effort "
        "in the same model as the bias.",
        "The rotor thermal model integrates temperature over a full endurance "
        "lap count — cumulative heat exposure, not just peak stop temperature.",
        "Bolt and bracket factors of safety are computed for the mounting "
        "hardware under the same load cases.",
    ],
    "daq": [
        "The sensor review checklist is the schema, so an unanswered question "
        "is a tracked state rather than an empty cell that looks like "
        "progress — and completeness is computed from the table, so it cannot "
        "drift from it.",
        "CAN bus load uses the real ISO 11898-1 frame layout including "
        "worst-case bit stuffing, not a round number, and reports worst-case "
        "arbitration latency per message so you know which channel goes late.",
        "Nyquist is checked per channel against declared signal bandwidth: "
        "undersampling is a hard failure because aliasing cannot be undone in "
        "post, and gross oversampling is flagged as bus spent for nothing.",
        "The BMS UART-to-CAN bridge sizes the serial link, packs signals into "
        "frames grouped by rate, gives shutdown-relevant signals the "
        "identifiers that win arbitration — and refuses to invent a frame map "
        "before anyone has read the datasheet.",
        "Rail current, logger write rate and session size are summed against "
        "real capacities, and reported as floors whenever a channel is still "
        "unspecified.",
        "The coolant inlet/outlet pair is checked for whether it can resolve "
        "the delta-T it was bought to measure, with the heat-rejection "
        "uncertainty that follows from it.",
        "Findings route to the subteams that own the mount, the rail and the "
        "isolation boundary, so 'what other subteam does this affect?' is "
        "computed instead of remembered.",
        "The review documentation table is generated from the plan, so it "
        "cannot drift the way a hand-maintained one does.",
    ],
    "pcb": [
        "Import the real routed board — KiCad or Altium — and get the guilty "
        "trace and net named: the cause, not just the symptom.",
        "Copper survival is checked against stall current, catching an "
        "undersized trace before fabrication when the fix is still free.",
        "HV/LV checks and signal-integrity screening run on the same imported "
        "board.",
        "One-click re-trace replaces undersized copper immediately.",
    ],
    "tractive": [
        "Steps through the exact FSAE-EV electrical inspection checklist, so "
        "you rehearse tech inspection before the scrutineers see the car.",
        "Precharge and isolation checks are encoded as gates — pass them here "
        "before you build the loom.",
    ],
    "dfmea": [
        "Failure modes are captured in a structured DFMEA rather than a "
        "spreadsheet nobody re-opens.",
        "Risk propagates across subsystem lines automatically — a cooling "
        "failure pushes its risk into powertrain without anyone remembering "
        "to copy it.",
        "The cross-subsystem view finds the failure that crosses ownership "
        "boundaries before it finds you at competition.",
    ],
    "teamfit": [
        "Frame Planner names the specific node pairs missing triangulation and "
        "suggests alternative tube placements, so no sub-frame leaves with a "
        "mechanism.",
        "The driver envelope is overlaid on the wireframe and checked against "
        "the 5-second egress requirement, with clearances to the roll hoop and "
        "side tubes.",
        "The load-path audit shows how forces actually travel through the "
        "structure, with per-defect fixes.",
        "Component fit is checked in the same view, so packaging problems "
        "surface while moving a bracket is still a click.",
    ],
    "model3d": [
        "The whole car in 3D with subsystem-ownership colouring — see whose "
        "part is whose and where the interfaces are.",
        "Uploading a STEP/STL/OBJ to the shared CAD library auto-places it in "
        "its slot on the car, replacing the dummy placeholder.",
        "Clash detection highlights overlapping parts with both names, so "
        "packaging conflicts are visible early.",
        "Fit Forecast checks a CAD file against its slot envelope, flags "
        "interference with neighbours, and scores assembly-readiness 0–100 "
        "before anyone opens SolidWorks.",
        "Every subsystem's DXF export feeds back into the 3D model, keeping "
        "2D design sections reflected in the 3D context.",
    ],
    "integration": [
        "Every subteam declares its interface numbers (mass, CG, torque, heat, "
        "current, downforce) once, in one ledger — no competing spreadsheet "
        "versions.",
        "Every number carries an estimate-vs-confirmed status flag, so "
        "downstream users always know the confidence level.",
        "When an interface number changes, the coupling graph flags which "
        "other subsystems are affected — a torque increase surfaces in upright "
        "load and cooling requirement automatically.",
        "The Verdict Center summarises each subsystem as works / look-closer / "
        "attention on one screen.",
        "Every declared value links back to its source, so 'where did this "
        "come from?' always has an answer.",
        "The manufacturing-release gate blocks any part whose loads are still "
        "estimates.",
    ],
    "validation": [
        "The formal handover checklist records what is locked and what still "
        "needs a full-fidelity run.",
        "You leave with a defined test matrix for ANSYS / ADAMS / MATLAB — the "
        "expensive tools confirm a design you already trust instead of "
        "exploring for you.",
        "Pass criteria and sign-off responsibility are captured alongside each "
        "open item, so nothing rides on 'we'll remember'.",
    ],
    "proof": [
        "Every ledger number carries a ± band from its evidence grade, and "
        "the band inflates as the evidence ages.",
        "Validation actions are ranked by uncertainty retired per hour on "
        "the objective you pick — corner scales can outrank ANSYS, and the "
        "arithmetic shows why.",
        "Acceptance bands are sealed (sha256) before the run; results come "
        "back PASS, FAIL, or DISCREPANT — and DISCREPANT means the run and "
        "the ledger disagree about reality.",
    ],
    "saboteur": [
        "Every catalogued corruption class is injected one at a time; the "
        "kill board shows exactly which would sail through unnoticed.",
        "A greedy set-cover picks the fewest tripwire checksums that expose "
        "the silent ones — recorded with every run, sealed like a contract.",
        "When a wire trips, the deviation pattern names the most likely "
        "corruption class, so the audit starts with a suspect.",
    ],
    "phantom": [
        "Each consumer discloses the value its sizing actually uses; every "
        "hedge is priced in σ of that quantity's own evidence-graded band.",
        "One sealed Margin Charter percentile judges the lot — ALIGNED, "
        "STACKED, UNDER-COVERED, NAKED, or ANTI-HEDGED — with the excess "
        "priced as releasable envelope.",
        "The two-cars detector flags quantities assumed >1σ apart, β states "
        "the odds each load case defends against, and the three-cars view "
        "prices the envelope spent on impossible cars.",
    ],
    "earshot": [
        "Laps-per-config from the two-sample power formula, MDE for the "
        "session you actually have, and the pack itself sets the lap budget "
        "— the test plan is spent in the same kWh the race is.",
        "AABB / ABAB / ABBA drift bias computed exactly for linear drift, "
        "with the swap cost each ordering pays shown next to it.",
        "Instrument arithmetic decides the evidence grade a test EARNS; a "
        "plan that can't beat the ledger's current band is MOOT, and the "
        "sealed sheet turns 'inconclusive' into a priced miss probability.",
    ],
    "fusebox": [
        "P(fails first) per element from the minimum of independent normal "
        "capacities \u2014 \u03c3 from the Proof Engine's grade\u2192band law, fifth "
        "consumer \u2014 deterministic quadrature with a napkin-checkable "
        "pairwise form.",
        "Verdicts vs a sealed Fuse Charter: FUSED / COIN-FLIP / INVERTED / "
        "UNFUSED / BREACH-RISK (an S3 element that can plausibly be first "
        "outranks everything), plus the expected overload bill in $ and "
        "days.",
        "Three exact fixes per rival \u2014 soften the fuse (floored), stiffen "
        "the rival, or SHARPEN its evidence grade: a pull test can buy the "
        "ordering three weeks of re-machining can't. Incidents judge "
        "AS-DESIGNED / SURPRISE / BREACH, and every break banks a free "
        "capacity datum.",
    ],
    "ghost": [
        "Walks a transient overload and solves the DEFORMED suspension "
        "geometry at each instant — quasi-static compliance along the "
        "load history, cached, laptop-cheap by time-scale separation.",
        "Reports geometry drift vs rigid intent (camber/toe/RC/contact "
        "patch), member load-path migration, and each link’s transient "
        "FoS on yield AND pinned-pinned Euler buckling vs the 1.5 rule.",
        "Closes the tyre-force feedback loop with the gain MEASURED by "
        "contraction: verdicts FEEDBACK_DIVERGENT / COMPLIANCE_INVERTED "
        "/ MARGIN_BREACHED / COMPLIANCE_DEGRADED / RIGID_FAITHFUL, and "
        "fast edges flagged as a job for FEA, not answered.",
    ],
    "cost": [
        "The FSAE Cost event BOM is auto-seeded from the Integration ledger, "
        "so it tracks the design instead of chasing it.",
        "CSV export is ready for the cost event submission.",
        "The price of a decision is visible when you make it, not at the "
        "deadline.",
    ],
    "weight": [
        "One weight & CG ledger the whole team designs to — the mass "
        "properties every sim inherits.",
        "The handover export packages the agreed numbers for downstream tools "
        "and next year's team.",
    ],
    "docs": [
        "Design-report-ready documentation is generated from work you already "
        "did in the other tabs — evidence, not re-typing.",
        "Structured templates cover design intent, assumptions, calculation "
        "summary, validation & test plan, interfaces, manufacturing, risks, "
        "changes and handover.",
        "Design judging is won on reasoning; this is where yours is captured "
        "in a form judges actually read.",
    ],
    "notes": [
        "Lead notes keep decisions and their rationale next to the numbers "
        "they justify, so the 'why' survives handover and graduation.",
        "New notes from other leads surface as live notifications, so a "
        "decision posted at midnight isn't discovered a week later.",
    ],
    "registry": [
        "The team-wide registry of declared parameters, each with a source and "
        "a status — no more designing on rumours.",
        "'Where did this number come from?' always has an answer, because "
        "provenance is attached to the value itself.",
    ],
    "analytics": [
        "Usage and progress analytics show where the team's design effort is "
        "actually going.",
        "Stalled areas surface before the schedule does.",
    ],
    "genesis": [
        "Draw target kinematic curves inside acceptance bands and let "
        "deterministic reverse gradients generate the hardpoints \u2014 the "
        "curves are the anchor; the points get pulled into place.",
        "Declare the legal volume per hardpoint plus keep-out boxes, so every "
        "generated coordinate is physically mountable, never just "
        "mathematically optimal.",
        "The build-yield co-optimizer rejects knife-edge optima against the "
        "Stochastic Inversion error field and reports the resilience premium "
        "the winner bought.",
    ],
    "genesis_fc": [
        "Declare the track, the FSAE-EV rulebook bounds (power/voltage/segment "
        "caps, wheelbase minimum, cell-temp limit, endurance distance) and a "
        "points objective; the engine synthesizes the whole car backwards from "
        "the points you want.",
        "Enumerates the battery series/parallel grid and drive architecture "
        "(single+diff, twin-axle, four-motor torque-vectoring) exhaustively, "
        "refining the gear ratio by deterministic golden-section search \\u2014 "
        "no black-box metaheuristic, and the exact evaluation count is printed.",
        "Scores each candidate through the repo's own QSS lap chain across "
        "Acceleration, Skidpad, Autocross and Endurance, so pack mass, lap "
        "time, lap energy and cell current all come from one consistent car.",
        "Runs a transient per-cell pack-thermal integration of the whole "
        "endurance stint on the finalists and computes the exact lap a pack "
        "would overheat \\u2014 the fastest-on-paper car that cooks itself is "
        "verdicted THERMAL_DNF and rejected, not crowned.",
        "Hands the winning car's derived kinematic intent straight to the "
        "corner InverseGenesis, and its peak-cornering member loads to the "
        "frame tools, so the suspension and structure you develop next belong "
        "to the same coherent vehicle.",
        "Exports the derived control calibration (power/current limits, regen "
        "bounds, per-wheel grip ceilings, BMS thresholds) as a C header and a "
        "Python module, and the hardpoints as a coordinate table \\u2014 "
        "calibration and CAD inputs, honestly labelled, not firmware or STEP.",
    ],
    "frames": [
        "Declare the car's coordinate convention once (SAE J670, ISO 8855, "
        "ISO 4130 or a SolidWorks default) so every exchanged number carries "
        "an unambiguous frame instead of a silent assumption.",
        "Convert any subteam's plane-specific measurements into the shared "
        "convention with one declared transform, so switching conventions is a "
        "click rather than the 'full redo' nobody signs up for.",
        "Pin a floating datum (CG, front axle) that updates as the chassis "
        "length changes, so measurements referenced to it never rot as the car "
        "evolves.",
        "Flag numbers that arrive without a frame attached, so a contradiction "
        "between two subteams is caught at exchange time, not at assembly.",
    ],
    "phantom_env": [
        "Sweeps the rigid linkage through its full travel to draw the no-load "
        "motion envelope \\u2014 the volume a CAD interference check sees.",
        "Runs a transient event through the Ghost Topology compliance engine "
        "and reads the DEFORMED geometry at every audited instant, carving the "
        "larger volume the loaded links actually claim.",
        "Reports exactly how far the compliant envelope grows outside the rigid "
        "one \\u2014 the ground a rigid CAD check silently misses.",
        "Drop a candidate point and probe radius (a motor mount, a coolant "
        "line) and get clearance or violation attributed to the governing "
        "link, instant and load.",
        "Ships the forbidden volume as a lightweight .json/.csv point cloud in "
        "the same corner frame the geometry was defined in, ready for the "
        "packaging team's CAD.",
    ],
    "cost": [
        "Builds the FSAE Cost event BOM auto-seeded from the Integration "
        "ledger, so the priced list is the car every subteam is actually "
        "feeding, not a separate spreadsheet that drifts.",
        "Shows the price of a design decision at the moment you make it, so "
        "cost is a live constraint rather than a deadline surprise.",
        "Exports competition-ready CSV so the Cost event submission is a "
        "download, not a week of reconstruction.",
    ],
    "stochastic": [
        "Declare the asymmetric per-point weld-error field your shop actually "
        "holds, then sweep thousands of buildable cars and read the "
        "manufacturing yield against acceptance bands you set.",
        "Rank the variance share per hardpoint to see which tab is spending "
        "your yield, and let it re-aim the nominal up-wind of a biased pull.",
        "Feed measured as-built coordinates to solve a verified shim-pack "
        "Alignment Prescription against the adjusters the car actually has.",
    ],
    "thermic": [
        "Marches a 3-node Surface → Core → Carcass thermal ladder along the "
        "transient event and scales peak tyre grip by live core temperature, so "
        "grip reflects the hot tyre rather than a fixed catalogue number.",
        "Reports the worst millisecond of thermal grip loss and the lateral "
        "force it deletes, catching a tyre sliding out of its window mid-corner.",
        "Lists the worst instants by force lost to heat, separating a real "
        "balance problem from a tyre simply running outside its compound window.",
    ],
    "forge": [
        "Co-solves the transient vehicle DAE with the actuator winding "
        "states and the live bus voltage every millisecond — the active "
        "anti-roll bar's authority is an OUTPUT of the electrical state, "
        "never an assumption.",
        "Runs the same manoeuvre under a declared electrical defect "
        "(sagging pack, corroded connector, brownout-marginal controller, "
        "dead servo) and reports the roll and load-cycle amplification the "
        "defect causes.",
        "Re-audits the transient structural margins under the degraded "
        "load history via the Ghost Topology stack, so a wiring defect "
        "that breaches the 1.5 rule is caught as the structural load case "
        "it really is.",
        "Races the branch fuse and connector against the wishbone members "
        "in Fusebox's first-failure probability, and flags when milliohms "
        "re-choose the car's victim.",
        "Prices the defect's energy bill in Earshot's own pack-budget "
        "currency and re-judges the planned A/B session — a defect that "
        "quietly turns a test day UNDERPOWERED is named before the "
        "trailer loads.",
    ],
    "morph": [
        "Condenses the transient member-force history from the Ghost "
        "Topology audit into a load fan \u2014 every distinct direction the "
        "force sweeps through, weighted by exposure, sign reversals kept "
        "as opposing arrows.",
        "Grows a multi-case SIMP topology on the declared plate domain "
        "against the whole fan at once, ribbing along the migrating load "
        "paths and stripping the metal no case ever stresses.",
        "Measures every grown shape by morphological opening against the "
        "shop-class fabrication limits (hand_weld / jig_weld / cnc, the "
        "same names Stochastic Inversion presets carry) \u2014 unbuildable "
        "ribs are REJECTED and the growth re-runs coarser.",
        "Prints the premium of buildability when a rejection forced "
        "coarsening: the compliance given up and the feature size gained "
        "\u2014 the argument for a jig, or the receipt for the hand welder.",
        "Screens the survivor at peak fan loads against the standing "
        "1.5-on-yield rule and ships cells CSV, a pixel-exact outline for "
        "the CAD seat, JSON summary, and a design-review report.",
    ],
    "omni": [
        "Parses one plain-language mission prompt through a deterministic "
        "grammar \\u2014 budget, terrain, drive layout, shop tolerance, "
        "priority words \\u2014 and prints a receipt of every token it "
        "consumed, every default it assumed, and every word it ignored.",
        "Runs the shared-hardpoint lattice \\u2014 shop class \\u00d7 "
        "actuator size \\u00d7 volume fraction \\u2014 through "
        "InverseGenesis, SimulForge with the Ghost transient audit, and "
        "MorphMesh, reusing each engine's own verdicts unchanged.",
        "Referees the survivors onto a Pareto front over laps of energy, "
        "composure, mass, cost and build-yield; every dominated config "
        "carries a per-axis dominance receipt naming exactly who beats it "
        "and where.",
        "Names every veto by the engine that issued it \\u2014 NO_FIT from "
        "the yield engine, brownout from the bus, UNBUILDABLE from the "
        "shop check, or over the mission budget \\u2014 so a dead config "
        "is an argument, not a blank.",
        "Self-healing digital twin: matches measured telemetry drift "
        "against pre-computed defect signatures (cosine match, honest "
        "\\u2018matches nothing\\u2019 below threshold) and emits a "
        "deliverable-moment gain de-rate plus a printable camber-shim "
        "spec.",
    ],
    "flexgen": [
        "Solves the flexure blade as a pseudo-rigid-body / discretized-"
        "elastica chain with analytic gradient and Hessian \u2014 the "
        "tangent Hessian IS the stiffness, so the non-linear compliance "
        "matrix at the tip and the buckling load are computed, never "
        "chart-looked-up.",
        "Tracks the elastic strain energy the blade stores per mm of bump "
        "travel and converts it into the flexure's own wheel-rate "
        "contribution \u2014 the equivalent spring \u2014 then downsizes "
        "the physical coilover by exactly that amount (and refuses out loud "
        "when the blades alone over-spring the corner).",
        "Lints every declared corner case for first-pass yield, Goodman "
        "high-cycle fatigue (alternating bending from \u00b1travel, mean "
        "from the axial load) and buckling against the computed critical "
        "load \u2014 and REFUSES to certify a laminate's fatigue, because "
        "no honest isotropic law exists.",
        "Synthesizes the lightest (length, thickness) blade that passes its "
        "own lint by deterministic grid search \u2014 reproducible by hand, "
        "no seed \u2014 and reports honest infeasibility when the box holds "
        "no answer.",
        "Exports the tapered blade blank as STEP (faceted planar B-rep, mm "
        "units, opens as a solid in FreeCAD/SolidWorks) and printable STL, "
        "plus a fibre/build ORIENTATION map per station \u2014 labeled "
        "guidance, not a certified laminate schedule.",
    ],
}


# ========================================================================== #
#  FREETEXT NOTE → PER-TOOL CONTEXTUAL HOOK
#
#  Light keyword matching on the user's optional note to inject one sentence
#  of contextual advice into the relevant tool block.  Kept deliberately
#  simple (no NLP) — a few clear keywords cover the cases that actually
#  appear in the FSAE context.  Returns a short string or "" when no hook
#  fires for that tool.
# ========================================================================== #
_FREETEXT_KEYWORDS: list[tuple[list[str], str, str]] = [
    # (keywords, tool_id_or_"any", advice sentence)
    # --- suspension-specific ---
    (["bump steer", "bumpsteer", "toe change"],
     "kinematics",
     "Your note mentions bump steer — that is one of the most sensitive outputs "
     "in this tool: the signed bump-steer angle is shown for every mm of bump "
     "travel and can be zeroed interactively by moving the outer tie-rod "
     "pickup."),
    (["camber", "camber gain", "camber curve"],
     "kinematics",
     "Your note mentions camber — the continuous camber-gain curve updates live "
     "as you drag hardpoints, so you can chase a gradient target in real time "
     "without re-running anything."),
    (["roll centre", "roll center", "rc migration", "jacking"],
     "roll",
     "Your note mentions roll centres — the migration plot shows the RC path "
     "through the full bump range, and the lateral load transfer split "
     "between jacking and spring forces is broken out separately."),
    (["flex", "flex", "deflect", "stiff", "member load"],
     "compliance",
     "Your note mentions flex or stiffness — start with the Compliance tab "
     "before ANSYS: it will identify which specific member is the stiffness "
     "constraint so your FEA run confirms the fix, not hunts for the problem."),
    # --- aero ---
    (["cfd", "wind tunnel", "tunnel", "shortlist"],
     "aero",
     "Your note mentions CFD or tunnel time — use the panel-method solver here "
     "to rank configurations first; that way you commit CFD time to two or "
     "three finalists instead of a blank exploration."),
    (["drag", "cd", "efficiency", "cl/cd"],
     "aero",
     "Your note mentions drag or efficiency — the Cl/Cd ratio is plotted "
     "continuously as you adjust angle and chord, so you can find the "
     "efficiency peak before committing to a mould."),
    # --- brakes ---
    (["lock", "lock up", "lock-up", "bias", "rear lock"],
     "brakes",
     "Your note mentions lock-up — the bias sweep shows lock-up order as a "
     "function of deceleration level; you can read off where the fronts lock "
     "first, for your tyre data. Confirm it on the car."),
    (["overheat", "rotor", "thermal", "fade", "temperature"],
     "brakes",
     "Your note mentions rotor heat or fade — the rotor thermal model "
     "integrates temperature over a full endurance lap count, so you can see "
     "cumulative heat exposure, not just peak stop temperature."),
    (["overhe", "heat", "cooling", "radiator", "thermal"],
     "ev",
     "Your note mentions heat or cooling — the worst-case heat load is summed "
     "from motor, inverter and pack losses and expressed as a single kW "
     "rejection target, which the cooling sizing module then works against."),
    # --- EV / electrics ---
    (["energy", "endurance", "range", "pack", "battery"],
     "ev",
     "Your note mentions energy or endurance range — the energy model "
     "integrates regen recovery lap by lap from the actual GGV deceleration "
     "profile, so regen benefit is computed from your real car geometry, "
     "not a blanket percentage."),
    (["scrut", "scrutineer", "inspection", "rules", "fsae-ev", "safety"],
     "tractive",
     "Your note mentions scrutineering or rules gates — the tractive safety "
     "tab steps through the exact FSAE-EV electrical inspection checklist "
     "so you can rehearse it before the scrutineers see the car."),
    (["pcb", "board", "trace", "wiring", "harness", "burn"],
     "pcb",
     "Your note mentions PCB or wiring — the PCB Doctor imports the real "
     "board (KiCad or Altium) and names the guilty trace and net, not just "
     "the symptom; one-click re-trace replaces undersized copper "
     "immediately, in the file's own format."),
    # --- chassis ---
    (["triangl", "triangle", "frame", "node", "tube"],
     "teamfit",
     "Your note mentions the frame or triangulation — Frame Planner names the "
     "specific node pairs that are missing triangulation and suggests "
     "alternative tube placements, so no sub-frame ever leaves with a "
     "mechanism."),
    (["egress", "driver fit", "driver", "seat", "cockpit"],
     "teamfit",
     "Your note mentions driver fit or egress — the tool overlays the driver "
     "envelope on the wireframe and checks the 5-second egress requirement "
     "against clearances to the roll hoop and side tubes."),
    # --- integration / general ---
    (["number", "mismatch", "spreadsheet", "version", "wrong input", "stale"],
     "integration",
     "Your note mentions stale or mismatched numbers — the Integration ledger "
     "keeps one version of every interface value and tags any number still "
     "marked *estimate* so every downstream user knows the confidence level."),
    (["lap time", "laptime", "lap delta", "faster", "seconds"],
     "laptime",
     "Your note mentions lap time — every design change here returns a delta "
     "in seconds on the track layout you load, so you are always ranking "
     "decisions by the score that matters."),
    (["autocross", "endurance", "skidpad", "accel event", "acceleration event",
      "track day", "testing day", "test day"],
     "laptime",
     "Your note mentions a track event — load that event's layout here and "
     "every design decision is scored in seconds on the course that actually "
     "gets driven."),
    # --- suspension geometry vocabulary ---
    (["caster", "kpi", "kingpin", "scrub radius", "mechanical trail",
      "toe ", " toe", "ackermann", "hardpoint", "pickup point", "geometry",
      "anti-dive", "anti dive", "anti-squat", "anti squat"],
     "kinematics",
     "Your note touches steering-axis / hardpoint geometry — every one of "
     "those values (caster, KPI, scrub, trail, toe, anti-dive/squat) re-solves "
     "live as you drag hardpoints, so you can converge on targets "
     "interactively."),
    (["load transfer", "weight transfer", "grip balance", "balance shift"],
     "roll",
     "Your note mentions load transfer or balance — the transfer split "
     "(geometric vs elastic, front vs rear) is plotted live against your "
     "geometry so you can target a grip bias deliberately."),
    (["pushrod", "pullrod", "a-arm", "a arm", "wishbone", "tie rod",
      "tierod", "buckl"],
     "compliance",
     "Your note names a suspension member — Compliance solves that member's "
     "load, deflection and factor of safety under your load cases, so you "
     "know if it's the weak link before FEA."),
    # --- tyres ---
    (["tyre", "tire", "ttc", "pacejka", "slip angle", "slip ratio",
      "contact patch", "grip", "friction ellipse", "mf52"],
     "tire",
     "Your note mentions tyres or grip — validate the TTC / Pacejka fit here "
     "first: every downstream number (setup, lap time, brake bias) inherits "
     "whatever the tyre model says."),
    # --- setup ---
    (["spring", "arb", "anti-roll bar", "anti roll bar", "damper",
      "ride frequency", "ride height", "understeer", "oversteer",
      "setup", "bump stop"],
     "setup",
     "Your note mentions setup hardware or balance — the Setup Optimiser "
     "sweeps springs and ARBs against your real geometry and tyres, and the "
     "balance solver can chase an understeer-gradient target directly."),
    # --- aero vocabulary ---
    (["wing", "diffuser", "downforce", "undertray", "endplate", "airfoil",
      "aero map", "aero balance"],
     "aero",
     "Your note mentions aero hardware — size it here against downforce/drag "
     "targets and watch the balance shift across the envelope before any "
     "mould or CFD case is committed."),
    # --- powertrain vocabulary ---
    (["motor", "inverter", "regen", "torque", "drivetrain", "sprocket",
      "gear ratio", "final drive"],
     "ev",
     "Your note mentions the powertrain — architecture comparisons here "
     "couple mass, heat and lap time, so a motor or ratio change shows its "
     "whole-car consequence immediately."),
    # --- accumulator (pack/battery notes light BOTH ev and accum) ---
    (["pack", "battery", "accumulator", "cell", "segment", "busbar",
      "fuse", "soc", "state of charge"],
     "accum",
     "Your note mentions the accumulator — cell sizing, pack topology, the "
     "pack thermal model and the FSAE-EV rules checks all live here, so the "
     "pack you size is legal and cool enough on the first try."),
    # --- tractive / rules vocabulary ---
    (["precharge", "imd", "insulation", "isolation", "shutdown circuit",
      "tsal", "hv ", " hv", "tech inspection"],
     "tractive",
     "Your note mentions HV safety hardware — the tractive gates encode the "
     "exact checks scrutineers run (precharge, isolation and friends), so "
     "you can pass them here before the loom exists."),
    # --- DFMEA / reliability ---
    (["fail", "failure", "fmea", "dfmea", "reliab", "risk", "break",
      "broke"],
     "dfmea",
     "Your note mentions failures or risk — capture the failure mode in the "
     "DFMEA and it propagates its risk across subsystem lines automatically, "
     "so the cross-boundary failure is found before competition finds it."),
    # --- 3D model / packaging ---
    (["clash", "packaging", "clearance", "envelope", "interfer", "cad",
      "step file", "solidworks", "assembly", "3d model", "fit forecast"],
     "model3d",
     "Your note mentions packaging or CAD — the 3D model shows your part in "
     "everyone else's context with clash detection, and Fit Forecast scores "
     "a CAD file's assembly-readiness 0–100 before anyone opens SolidWorks."),
    # --- validation / big-tool vocabulary ---
    (["ansys", "adams", "matlab", "fea", "cfd run", "validate", "sign-off",
      "signoff", "sign off", "test plan", "test matrix"],
     "validation",
     "Your note mentions the full-fidelity tools — the Validation tab is "
     "where that run is scoped: what's locked, what still needs simulation, "
     "pass criteria and who signs it off."),
    # --- cost ---
    (["cost", "budget", "bom", "price", "cheap", "expensive", "sponsor",
      "money"],
     "cost",
     "Your note mentions cost — the Cost event BOM is auto-seeded from the "
     "Integration ledger, so the price of a decision is visible when you "
     "make it, not at the submission deadline."),
    # --- weight / CG ---
    (["weight", "mass", " cg", "cg ", "centre of gravity",
      "center of gravity", "too heavy", "lightweight", "lighter"],
     "weight",
     "Your note mentions mass or CG — the Weight & Handover ledger is the one "
     "agreed source of mass properties, so the CG everyone designs to is the "
     "one the car actually has."),
    # --- docs / design event ---
    (["design report", "design event", "report", "document", "judg",
      "presentation", "deliverable"],
     "docs",
     "Your note mentions reporting or design judging — the Documentation tab "
     "turns the work you already did into design-report-ready evidence, with "
     "templates for intent, assumptions, calculations, risks and handover."),
    # --- notes / decisions ---
    (["decision", "rationale", "handover", "why we", "meeting",
      "knowledge transfer"],
     "notes",
     "Your note mentions decisions or handover — Lead Notes keeps the "
     "reasoning next to the numbers it justifies, and new notes surface as "
     "live notifications to the other leads."),
    # --- registry / provenance ---
    (["parameter", "provenance", "source of", "where did", "declared",
      "trust the number"],
     "registry",
     "Your note mentions parameter provenance — the Registry attaches a "
     "source and a status to every declared value, so no one designs on "
     "rumours."),
    # --- analytics / progress ---
    (["progress", "stalled", "deadline", "behind schedule", "tracking",
      "who is working"],
     "analytics",
     "Your note mentions progress or schedule — Analytics shows where the "
     "team's design effort is actually going and what has stalled, before "
     "the schedule notices."),
    # --- integration vocabulary ---
    (["interface", "ledger", "single source", "conflict", "disagree",
      "two versions", "out of date", "out-of-date"],
     "integration",
     "Your note mentions interfaces or conflicting values — the Integration "
     "ledger holds one version of every cross-subsystem number, and its "
     "coupling graph flags everyone a change affects."),
    # --- brakes vocabulary ---
    (["pedal", "master cylinder", "caliper", "brake", "rotor", "disc"],
     "brakes",
     "Your note mentions brake hardware — hydraulic sizing, pedal effort, "
     "bias, lock-up order and rotor thermal all live in the same model here, "
     "so a caliper or master-cylinder change shows its full consequence."),
    (["ansys", "fluent", "run log", "run sheet", "which runs", "bad runs",
      "average the runs", "consolidate", "cfd results", "y+", "yplus",
      "mesh quality", "converged"],
     "aero",
     "Your note mentions CFD runs \u2014 the Aerodynamics tab\u2019s ANSYS run-log "
     "consolidation screens the team\u2019s Fluent run sheet row by row (y+ against "
     "each row\u2019s own turbulence model, stagnation Cp against the reference "
     "conditions, reference area against its neighbours\u2019), averages only what "
     "survives, and gives a written reason for every run it drops."),
    # --- coverage-audit additions: every remaining tool gets a note route ----
    #  Without these, a member who types the exact problem a tool solves is
    #  never handed that tool. Keywords are the words a member actually uses.
    (["daq", "sensor", "logger", "logging", "telemetry", "can bus", "canbus", "dbc",
      "sample rate", "aliasing", "nyquist"],
     "daq",
     "Your note mentions data acquisition \u2014 the DAQ planner checks Nyquist "
     "per channel against declared bandwidth (undersampling is a hard failure), "
     "computes real ISO 11898-1 CAN bus load with bit stuffing, and sums rail "
     "current and logger write rate against real capacities."),
    (["frame convention", "coordinate", "datum", "origin", "sae j670",
      "iso 8855", "axis convention", "sign convention"],
     "frames",
     "Your note mentions coordinates or datums \u2014 declare the car's "
     "convention once here and every exchanged number carries an unambiguous "
     "frame, with numbers that arrive without one flagged at exchange time "
     "instead of at assembly."),
    (["clearance", "packaging", "interference", "envelope", "rubs", "fouls",
      "hits the", "collision"],
     "phantom_env",
     "Your note mentions clearance or packaging \u2014 Phantom Envelope carves "
     "the volume the LOADED links claim, not just the rigid sweep a CAD check "
     "sees, and attributes any violation to the governing link, instant and "
     "load."),
    (["test day", "test plan", "session", "ab test", "a/b", "run plan",
      "how many runs"],
     "earshot",
     "Your note mentions a test session \u2014 Earshot works out whether the "
     "day can actually hear the effect you are chasing, and prices the run plan "
     "against the pack energy budget before the trailer loads."),
    (["flexure", "blade", "ball joint", "rod end", "monoball", "compliant joint"],
     "flexgen",
     "Your note mentions a joint or flexure \u2014 FlexGen solves the blade as "
     "a discretized elastica, converts its stored strain energy into a wheel "
     "rate and downsizes the coilover by exactly that amount, then lints yield, "
     "Goodman fatigue and buckling."),
    (["actuator", "active", "bus voltage", "brownout", "servo", "connector",
      "corroded", "voltage sag"],
     "forge",
     "Your note mentions actuators or bus behaviour \u2014 SimulForge co-solves "
     "the vehicle DAE with the winding states and live bus voltage, so actuator "
     "authority is an output of the electrical state rather than an assumption."),
    (["breaks first", "weak link", "fails first", "overload", "fuse order",
      "what breaks"],
     "fusebox",
     "Your note mentions what breaks first \u2014 Fusebox ranks P(fails first) "
     "across every member from independent capacities and judges the ranking "
     "against a sealed Fuse Charter, so an unintended part being first in line "
     "is called out explicitly."),
    (["target curve", "reverse", "inverse", "generate hardpoints",
      "from the curve", "synthesi"],
     "genesis",
     "Your note mentions working backwards from a target \u2014 InverseGenesis "
     "takes drawn kinematic curves inside acceptance bands and generates the "
     "hardpoints by deterministic reverse gradients, inside declared legal "
     "volumes and keep-outs."),
    (["points target", "whole car", "from scratch", "concept car",
      "competition points", "whole-car"],
     "genesis_fc",
     "Your note mentions a whole-car or points target \u2014 FullCar "
     "synthesizes the entire vehicle backwards from the points you want, scores "
     "every candidate through the QSS lap chain, and rejects any car that "
     "overheats its pack mid-endurance."),
    (["load path", "deform", "transient load", "member force", "how it bends"],
     "ghost",
     "Your note mentions load paths or deformation \u2014 Ghost Topology audits "
     "the transient member-force history and reads the deformed geometry at "
     "every audited instant, so the load path you get is the one under load."),
    (["bracket", "plate", "topology", "lighten", "material removal",
      "generative"],
     "morph",
     "Your note mentions lightening a part \u2014 MorphMesh grows a multi-case "
     "SIMP topology against the whole load fan at once and REJECTS ribs your "
     "declared shop class cannot build, printing the compliance premium that "
     "buildability cost."),
    (["trade off", "trade-off", "compare everything", "pareto", "which config",
      "mission"],
     "omni",
     "Your note mentions trading options \u2014 OmniCore takes one plain-language "
     "mission prompt and referees the whole lattice onto a Pareto front, with a "
     "per-axis dominance receipt for every config it kills."),
    (["safety factor", "margin", "conservative", "over-engineered",
      "overdesigned", "just in case"],
     "phantom",
     "Your note mentions margin \u2014 Phantom Car finds the weight the team is "
     "spending defending load cases that never happen, so hidden stacked "
     "conservatism becomes a number you can argue with."),
    (["worth simulating", "before i run", "which test", "what should i test",
      "plan the sim", "value of information"],
     "proof",
     "Your note mentions planning a test or sim \u2014 Proof Planner ranks what "
     "to run by how much it would actually change your decision, so the "
     "expensive run answers a live question."),
    (["trust", "assumption", "what if i'm wrong", "sensitive to",
      "fragile", "break my model"],
     "saboteur",
     "Your note questions an assumption \u2014 Saboteur attacks your own model "
     "to find which input the conclusion actually hangs on, before a reviewer "
     "or the car finds it for you."),
    (["tolerance", "weld", "build error", "manufacturing variation", "jig",
      "as-built", "yield"],
     "stochastic",
     "Your note mentions build tolerance \u2014 Stochastic Inversion propagates "
     "the shop's real error field through the geometry, so you pick a design "
     "that survives being built by hand rather than one that is only optimal on "
     "paper."),
    (["tyre temp", "tire temp", "rotor temp", "heat soak", "thermal",
      "overheat", "fade"],
     "thermic",
     "Your note mentions heat \u2014 ThermicPatch carries the thermal state "
     "through the manoeuvre so grip and fade are computed from the temperature "
     "the part actually reaches, not a steady-state guess."),
]
