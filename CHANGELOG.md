# Changelog


## Unreleased

**Link loads: cornering now includes the tire's aligning moment, so tie rod forces go up.** A tire's side force acts a little
behind the middle of its contact patch. The Link loads panel left that out of Table 2, which made the tie rod force in corners
too low. It now has a tire trail input, 24 mm by default, from one published paper on a 16 x 7.5-10 tire. It is the least certain
number in a corner, so use your own tire data if you have it. Table 1 and the braking rows don't change, and 0 gives the old
numbers.

**Six screens now use the suspension you drew.** GhostTopology, KinematiK Stochastic, MorphMesh, OmniCore, Phantom Envelope and
SimulForge, and the express lane, ignored the points from the Kinematics tab and always ran on the default corner. The six
screens did show "default FSAE front corner", but nothing said why. If you had changed your geometry, their results will change.

**The combustion Publish button works.** It said "Published." but nothing reached the Integration ledger. Now the engine's
torque, power and coolant heat are saved with the project, and it says so when they are not.

**Fewer errors disappear.** The transient model, the lap simulations, the g-g-V envelope, the pack temperatures, the fit forecast,
the PCB report, the throttle bench log and the 3D car now name what they could not read, instead of quietly using a default or
leaving it out. A project, team rules or process library file that cannot be read is copied before anything is saved over it.
A test keeps the number of silent errors from growing.

**Ready for newer Streamlit versions.** All buttons, tables and charts use the new width setting instead of one Streamlit is
about to remove, so an update can't break them. KinematiK now needs Streamlit 1.51 or newer.

**Cleaner code: the app file is a third of its size and can't grow back.** `streamlit_app.py` went from about 35,900 to 11,800
lines. Every big tab now has its own file in `ui/`, with one file per tool, and the words of the mission briefing are in
`suspension/briefing_text.py`. Very long functions were split into named steps, from 60 functions over 200 lines to 36. A test
now fails when the app file or the number of long functions grows. Nothing changes in the app: every screen that moved was
compared before and after.

**Brake heat split: the pad contact area is now the recommended choice.** The optional heat split between rotor and pads can use two
rotor areas. It now starts with the pad contact area for both, because heat crosses only where they touch. That puts 64 to 90 % of
the heat into a 220 mm rotor with three typical pads, instead of 96 to 99 % with the full swept ring. It reads cooler, and the
panel says so. The default stays a fixed 90 %, and none of this has been checked against a measurement.

**Blind test on a team's bench: a miss, and what came from it.** From the radiator's size alone, KinematiK predicted 1.35 to 2.7 times
the heat UMA Racing Team measured. It is why the app now starts from measured points and calls a rating from size a rough one
([case study](docs/case-studies/uma-radiator-bench-miss.md)).

**New: check a prediction on your own measurement, and share only how close it was.** In the radiator-from-points panel you can enter a
point the prediction did not get, and in the temperature-from-a-log panel the rest of your log is compared by itself. Both
give a short text to copy with the error only, no temperatures, currents, flows or sizes. Nothing is sent by itself. Every
registered test so far was scored by the author, so results from others are welcome, also when it was off.

**The temperature-from-a-log tool now also does motors, after a blind hit.** From the first driver's part of a race car's log it
predicted the motor's highest temperature for the second driver: 59.0 °C, and 57.5 °C was measured. A straight line gave
76.8 °C. It was up to 15 °C too low in the first minutes after the stop, so the app now warns when the log has a gap
(`benchmarks/afa_motor_temperature`).

**New: the rest of a run's battery temperature from its first part.** Upload a log with time, pack current and one cell temperature,
and the app learns how fast that cell heats up and cools, then predicts it for the rest of the run or a harder second
driver. No cell data, layout or airflow needed (`suspension/cell_temp_log.py`, Battery cooling tab). In practice on lab drives of one
cell its range held with air at 10 °C or warmer and a similar load, and it warns outside that. First blind test, on a race
car's endurance log: a partial. The hottest cell reached 41 °C, 38.6 °C was predicted, and every reading was inside the range
(`benchmarks/afa_battery_temperature`).

**Battery temperatures now show what the cells' resistance does to them.** The battery cooling panel and its PDF report also give
the hottest cell with 40 % more resistance. That input is often a guess, and it can move the temperature by more than a few degrees.

**New: a radiator's pressure drop for your CFD.** From the core's size, plain or louvered, a new panel in the Powertrain tab gives the
pressure drop, the two numbers for a porous zone, and the most air the car's speed can push through (`suspension/radiator_air.py`).
In an open check, all 190 measured points on 15 published louvered cores are between 0.7 and 1.4 times the result, the range it
reports. A supplier's measured curve is better if you have one.

**The two-point radiator method checked on a car while driving.** An open check, not a blind test, against a published study of a
Ford Falcon on a road at 42 to 100 km/h. From two road points, 17 of 19 runs were within 10 % and the worst 11 % off. From two wind
tunnel points, 15 of 19 and 15 %. It was mostly too high; uneven air explains only a small part of that. The report now
says so (`benchmarks/falcon_road`).

**First blind test of the two-point radiator method: a hit.** From a published car radiator's heat at two measured air speeds,
KinematiK predicted it at two others: 6 of 6 runs within 5 %, all inside the range it reports. One radiator in a laboratory, with
air up to 2.2 m/s, not a car on track (`benchmarks/published_taler_radiator`).

## 1.10.0 (2026-12-30)

**New: one spur gear stage** (`suspension/spur_gear.py`, from Python only for now). For a motor torque and speed it gives the
bending stress at the root of both gears' teeth, the contact stress between them, the life of the ball bearings and the
fatigue safety of a shaft that bends and turns. The bending factor is calculated from the tooth shape instead of read from
a chart. Compared with Shigley's worked examples: contact stress within 0.5 %, bending stress within 5 %, bearing life and
shaft safety the same. A separate 2D finite element check of one design gave 2 % more bending stress in the pinion and
13 % more in the gear. Oil, heat, scuffing, noise, profile shift and shaft deflection are not included.

**New: one planetary stage** in the same file (`PlanetaryStage`, `planetary_stresses`): sun driven, ring held, carrier as the output.
It checks that the planets fit at equal angles without touching, and gives the ratio, the torques on ring and carrier, the
stresses at sun, planets and ring, the load on each planet pin and the planets' speed. How unevenly the planets share the load
is an input (1.2 by default, an estimate). Bending of the ring's teeth is not calculated. Bearing life now also covers rollers.

**Battery cooling: your own pack shape and openings, and warmer cells at the air's outlet.**

- New in the battery cooling panel: **cells side by side across the air** (it used to assume a roughly square pack) and the
  **smallest opening** all the air has to pass, such as the inlet holes together (`PackFan.through_opening`).
- **Corrected, run it again if you used it:** the air now warms up as it passes the cells, by an energy balance on the airflow. Before,
  the air rose by 0.9 °C at most, so the last cells of a long pack came out too cool, by 7 to 13 °C in one 648-cell example.
- **Corrected:** the airflow now uses the diameter and length of the cell you choose. It always used a 21 x 70 mm cell before.
- The panel now runs for the stint you enter instead of 6 minutes, because a large pack is still heating up by then.

- New: **a report of the layouts you tried.** Save each one under a name in the panel, write your own conclusion, and download a PDF
  with the results, the inputs and the pressure chart side by side (`suspension/pack_report.py`).

- New: **how much room to leave between the exhaust channel and the fans.** A sweep of the gap gives the airflow, the hottest cell and
  the weight of the taller wall, and the gap that already gives 90 % of the gain. When the whole lid goes up, it also shows how much
  air skips the cells by going over them (`suspension/fan_gap.py`).

These are estimates. The new parts match separate calculations of the same formulas, not a measured pack.

**Corrected: a radiator's heat at higher air speeds.** The heat from the core geometry treated the air between the fins as laminar at any
speed, which read too low once the flow turns turbulent (above a Reynolds number of about 1,000). It now blends in the standard
turbulent correlation (`suspension/radiator_geometry.py`). On a published measured fin surface, 12 of 12 points are within 20 %,
against 3 of 12 before. This is an open check, not a blind test. Low air speeds are unchanged; run it again if yours are higher.

**Two blind tests on car radiators from a 1975 wind tunnel paper: one miss, one hit.** Rating a plain-finned core from its dimensions
missed: about half the measured heat transfer. Predicting a louvered core at other air flows from one measured point hit: 3 of 3 points,
all within 10 %. So measure your radiator once and scale from there; treat a rating from its dimensions as rough
(`benchmarks/published_michigan_radiator`, `benchmarks/published_michigan_louvered`).

**New: measure your radiator once, and get its heat at other air speeds.** A new panel in the Powertrain tab takes one measured point
and predicts the heat from half to twice that air flow, and at other temperatures (`suspension/radiator_from_point.py`). This is the
method that hit its blind test. **Add a second point if you can:** on 20 measured heat exchangers, two points gave the UA within 10 % for
99 % of the predictions, one point only for 55 % (89 % within 20 %, 39 % off at worst). Each result comes with its range and a verdict
against the heat you need. It warns when your two temperature sensors are too far apart to trust.

**New: the radiator check now tells you what to do.** Say whether air can go around the radiator and how sure you are of the air flow, or
give several air speed readings. It then answers "probably enough", "too close to call: measure first", "probably too small" or "not
enough air", with the range and what to find out next (`suspension/radiator_decision.py`). An estimate this uncertain should not look
like one exact number.

**New: louvered fins in the radiator check.** It treated every fin as plain. Choose "Louvered" and give the louver's pitch, length and
angle, and it uses a published formula made from 91 measured heat exchangers (Chang and Wang, 1997). In open checks
against 218 measured points on 18 published heat exchangers it was between 24 % too low and 94 % too high on the air side: close for a
1975 car radiator, much too high for widely spaced fins in slow air. The verdict below uses that range (`benchmarks/louver_measured`).

**The radiator check from dimensions now says it is rough.** It missed its blind test, so don't choose a radiator from it. Its numbers
are unchanged, and the most heat the air can carry still holds.

**Wording that promised too much.** The app no longer says "safe", "validated" or "guarantees" where the result is an estimate or a check
against theory: brake bias, wing sizing, battery pack, AIR sequence, fuse order and InverseGenesis' worst case. The README counts now
include the two radiator tests, the miss as well as the hit.

**New: choose your competition.** The sidebar now asks for it: Formula SAE, Formula Student (Germany) or Formula Student UK. The
checks and points follow that 2027 rulebook, and results name it (`suspension/rulebook.py`). Formula SAE stays the default, so
nothing changes until you choose. The choice is saved with your project, and Express follows the competition you name in your
request. What differs from Formula SAE:

| | Formula Student (Germany) | Formula Student UK |
|---|---|---|
| Belt mounts | 13 kN for shoulder and lap, 6.5 kN for anti-submarine | the same |
| Frame tubes | no smallest diameter; 119 mm² instead of 114 mm² for size B; full impact structure around high-voltage parts | the same |
| Battery mounts | the whole pack at 40 g, shared by its attachments, at least two | the same |
| Precharge | 95 % instead of 90 % | the same |
| Current from the battery | at most 500 A | at most 500 A |
| A power violation | only over a 500 ms average; it costs the fastest run | the same, for power and voltage |
| Status light | TSAL: red flashes while high voltage is on | the same |
| Wing push | 200 N on 225 cm² with at most 10 mm; 50 N anywhere with at most 25 mm | the same, a lower force may be used |
| Points for acceleration, skidpad, autocross, endurance | 50, 50, 100, 250, on the squared gap | 70 (plus 5 in the run-off), 75, 100, 250 |
| Fuel | no limit | 26 L/100 km |

Taken from the Formula Student Rules 2027, version 1.1, and the UK 2027 Supplementary Rules, version 1.0. Other events (the Czech
Republic, Austria, Australasia, Japan...) build on one of these and add their own rules, which KinematiK does not know. Points for
driving without a driver are not included, and the module structure check at 40 g still follows Formula SAE's spreadsheet only.

**Every part that had fewer than three outside checks now has them**: 22 parts, from welds and bolts to the CAN bus and OmniCore
([table](BENCHMARK.md#three-tools-per-feature)). Five were wrong and are corrected. **Run these again if you used them:**

- **CAN bus plan.** It could say that a message can't get through in time when it can. Response times now follow Davis et al.
  (2007), and on a busy bus they are shorter than before.
- **Phase-change cooling.** The hold time was 14 to 28 % short in the test cases, and with good air cooling it could say the wax
  never melts when it does. Cell and wax are now solved together, and the wax mass for a hold time follows from that.
- **Pad fade from measurements.** With points on the floor of the fade curve, the slope came out at about half and the onset
  too low.

- **PCB traces on a board without a copper plane.** The limit allowed 31 to 46 % too much current. PCB Doctor now looks for a
  plane under the net and, if there is none, uses a limit for bare boards. In its findings this matters from about 10 A on
  1 oz copper: below that its melting rule already asked for more width. The trace calculator asks whether there is a plane, and
  no longer says that inner layers need twice the width.
- **Wings near the ground.** The vortex lattice read a flat plate's lift 2.4 % high at half a chord above the road, and
  downforce a little low. It now uses the air's speed at each vortex. Against the measured Southampton wing the difference goes
  from 9 to 7 % at h/c 0.67.

Also new: the cooling tab shows how much the coolant heat differs between measured engines, 12 to 30 % of the fuel's energy, with
the radiator margin at the high end, and the tire fit warns when too few slip angles were measured below the peak.

**The parts that came with the 2027 rules, each checked against at least three outside sources** (official 2026 results, the
2027 SES, OpenSees, CalculiX, MuJoCo, PyNite and others; limits set before the run, [table](BENCHMARK.md#three-tools-per-feature)).
Points agree within 0.055 points with 463 official scores from Michigan and Germany, and with 19 of 20 from the UK. The run
found two mistakes in the new checks below, both corrected before this version: the spacing check missed a low voltage track that
crosses a high-voltage one on another layer, and the tilt angle read up to 3.1 degrees low when the front and rear track differ.

**Checked against the final Formula SAE Rules 2027 (version 1.0) and the 2027 SES. Some results change, so run these again if you
used them:**

- **Belt mounts.** The harness table gave only the belt tension at 20 g, about 2.6 to 5.3 kN. The rules ask that every mount
  carries at least 15 kN (30 kN where two belts share one point: F.7.9.1, T.2.4.3). The table shows both, and the bracket check
  gets the larger.
- **Battery mounts.** The bolt check started from 20 g on the cells' mass. It now uses F.10.5: 40 g on a quarter of the whole
  pack per mount with at least eight at the corners, or 15 kN per mount with four to ten of them by weight.
- **Frame tubes.** A tube was accepted on stiffness, strength and wall. F.3.4.1 sets four minimums (moment of inertia, area,
  outside diameter, wall) and all must hold: 28.6 x 2.0 mm on a hoop or 30 x 1.2 mm on a side impact member passed before and
  don't. Tubes a little lighter than KinematiK's own Size A, B or C were refused and can pass. Size D (bent upper side impact
  tube) and the shoulder harness bracing are new.
- **Points.** `lapsim.event_points` and `laptime.event_points_estimate` now use the rulebook's formulas, and give the same
  answer. Before, one was a straight line between the times and the other used the autocross limits for every event.
- **Coolant.** Formula SAE allows plain water without additives (T.5.4). Cooling sizing started from 50/50 glycol; it now starts
  from water, and glycol is marked as not allowed. The heat worked out from a coolant's temperature rise in the sensor planner
  goes up by 17 %.
- **Wing mounts.** The inspection push is about 200 N at any point (IN.6.2), so one mount can get all of it. It was divided
  over the mounts, and the limits shown were those of another series.
- **PCB Doctor.** Between the tractive system and low voltage it now asks for the rules' spacing (EV.7.5.7), also between
  layers: at 300 V, 10 mm on a bare board or 2 mm under coating, instead of 1.25 mm. Between two high-voltage nets it still uses
  IPC-2221.
- **Status light.** Formula SAE's light (EV.6.1.7) stays green without a fault and flashes red on a BMS or IMD fault. KinematiK
  only had Formula Student's, which flashes red whenever high voltage is on. You can choose now.
- **New: a basic rules check for the whole car**, in the Integration view: wheelbase, track ratio, wheel travel, steering free
  play and the tilt test.

The energy, power and voltage limits were already right; only their label changed from the draft to version 1.0. Not covered
yet: the brackets, inserts and tear-out of the battery's mounts, and air holes in the battery box. None of this replaces the
rulebook, the SES or an inspector.

**New: does a battery module's own structure hold at 40 g?** Formula SAE Rules 2027, F.10.3, ask that a module's structure,
without its cells and without the container, keeps the cells from being crushed at 40 g lengthwise and sideways and 20 g up and
down. The Accumulator view now has a panel for it (`suspension/module_crush.py`): enter the module's mass, its material, how the
modules stand in the pack, and the plates or box that run the module's whole length. It gives the load, what the structure
carries, whether it is crushed or buckles, and how long it may be. The loads and strengths are those of the 2027 SES's own column
math: the same in 12 cases filled into the SES (steel tube, v1.2). The SES counts both ends of a plate as held rigidly, so a
second, cautious factor shows what happens if they can rotate, down to a quarter of it. In the panel's example, two loose 6 mm FR4
plates of 300 mm pass at 2.3 and drop to 0.58. It has not been compared with a measured module, it does not replace the SES,
and joints, attachments and the container are not covered.

## 1.9.0 (2026-12-27)

**New: full fan curves and open channels in the battery airflow.** The battery cooling panel now takes a fan's whole curve as
points, in the units of the datasheet, instead of only its rated airflow and highest pressure. It also takes open channels beside
or between the cell blocks: air goes around the cells through them, so the cells get less. With the panel's default pack and
example fan, two 10 mm channels take the cells from 57 to 50 cfm. The fan's pressure is corrected for warm air, about
1 cfm less in 35 °C air. Checked against an independent solution, not a measured pack
([plan, addendum 6](docs/ACCUMULATOR_HARNESS_BENCHMARK_PLAN.md)). A chart (`ui/pack_fan_chart.py`) shows where the fan's curve
meets the pack's, with the channels open and closed off, and the airflow between and around the cells now stands in large
numbers instead of a note. The hottest-cell temperature now says that it is before the wax takes any heat.

**The battery cooling panel is easier to find and starts from a realistic current.** "PCM cooling buffer" in Tractive Safety is
now "Battery cooling (air and wax)". It started at 300 A for three cells in parallel, which put the hottest cell near 450 °C
before anything was entered; it now starts at 60 A (57 °C with the other defaults). The current field also says what
its pulse looks like. No calculation changed: the same inputs give the same results.

**New: the airflow a battery pack really gets from its fan.** A fan's rated airflow is measured with nothing in front of it,
and the duct mode pushed whatever it was given through the pack, so entering the rating made the cells read too cool. The
battery cooling panel can now start from the fan's datasheet (rated airflow and highest static pressure) and works out what
gets through the cells: with the panel's default pack, 57 of a 100 cfm, 150 Pa fan's 100 cfm. **If you entered a fan's
rating as the duct airflow, run it again.** Measured airflow stays the default and gives the same results as before. The
pressure drop comes from published tube-bank charts, not a measured pack: a first version missed its registered limit and
is kept in the tests ([plan, addendum 5](docs/ACCUMULATOR_HARNESS_BENCHMARK_PLAN.md)).

**Fix: the fade test and the rotor optimiser gave the rotor too little heat.** The heat series took the pads' 10 % off, and
the rotor model took it off again, so the rotor got 81 % of the friction heat at its corner instead of 90 % and a tenth
went nowhere. Rotors and pads read too cool, the unsafe side: 586 °C instead of 639 °C at the rotor after ten stops from
100 km/h on a 300 kg car with the default rotor. The series now carries all the friction heat and the model splits it
once. **Run rotor choices made with the fade test or the optimiser again.** The single stop, the endurance equilibrium, the
session prediction and every published brake benchmark took the split once and do not change.

**Three brake heat options in the app.** The Rotor thermal view has panels (`ui/brake_options.py`) for the heat split from
the rotor's and pads' materials, a surface layer for short stops, and a parked rotor's cool-down with or without a blower.
They stay off unless switched on, and none has been checked against a measurement. The split shows both areas that can go
into the formula, because they give very different answers: 96 to 99 % into a 220 mm rotor with the full swept ring, 64 to
90 % with the pad contact area for both.

**A new underfloor model.** The first one let the exit set the flow whatever the diffuser lost, let no air in at the sides,
and grew without bound near the ground: 784 N at 20 m/s on the app's default floor, 5,500 N at 10 mm. `solve_open_floor`
limits the suction by the diffuser's recovery and the base pressure, lets air in along open sides, and stops rising below
the ride height where a real floor peaks: 336 N on the same floor. Two constants are fitted on one wind-tunnel body.
Predictions for other bodies were committed before scoring: 1 of 3 held-out and 0 of 7 blind points within 30 %. A change
made after that, with no constant altered, brings the body without side plates within 8 %; a small model car still reads
3 to 7 times high. It is for comparing floors, and says so with every result (`benchmarks/underfloor_open`). Numbers from
earlier versions are not comparable. `solve`, `solve_parametric` and `sweep` take `open_sides` in place of `discharge`.

**The last ten parts short of three outside checks.** Lap time, the tyre formula, brake pressure, brake bias, stopping
energy, PIV, pressure taps, wire voltage drop and the grip-limited launch are within limits committed before the runs. The
underfloor model misses against three wind-tunnel bodies, 4 to 48 times too high, so it stays a tool for ranking only. No
code changed (`benchmarks/three_tools`).

**Seventeen features now checked against at least three tools each.** Air viscosity, restrictor and throttle flow, large
flexure deflection, quarter-car response, ISO 7401 yaw response, throttle return, tube buckling, the third element, the
ledger's mass and CG, coolant pipes, radiator effectiveness, cornering load transfer, the balance bar, frame stiffness,
compliance steer, precharge and braking in a turn. Limits were committed before the runs; all are within them, so no
code changed for them. They show the equations are solved correctly, not that a real car behaves that way
(`benchmarks/three_tools`).

**ISO 7401 step steer: the ramp now ends on time.** `iso7401.step_steer` ended the steering ramp when the summed steer
reached its target, so rounding could hold it for one step too long, and a ramp that is not a whole number of steps ran
to the end of the step. Yaw rate was up to 0.04 % of its steady value off in the cases tried. Found by an existing test
that passed on some machines and failed on another; it now agrees with an independent integration within 1e-9 rad/s.

**Third element: travel is now the wheel's, not the ball joint's.** The solver moves the lower ball joint, and
`third_element.py` took that as wheel travel. Its heave motion ratio read 0.55 to 3.6 % high and its wheel rate 1.1 to
7.2 %, most on steeply angled arms. Found by a new benchmark against an OpenSees model of both corners, which missed on
its first run (kept) and passes after the fix. The corner's own motion ratio was not affected.

**The same mix-up in three reported numbers.** The damper travel in the actuation summary, and the bump-steer range and
camber gain in the robustness checks, were taken over ball-joint travel and quoted as wheel travel: about 0.6 % high on
the default corner, 4 % on steep arms. They now use `SuspensionKinematics.solve_at_wheel_travel`. The solver itself, the
curves plotted against travel and the rocker search still step the lower ball joint, as PHYSICS.md section 1 states, so
no benchmark, registered prediction or recorded design changes.

**The integration ledger's mass and centre of gravity have an outside check.** They match the 2002 Texas A&M Formula SAE
car in four published configurations, and 25 random cars weighed on OpenSees corner scales, level and tilted.

**The CAN check in the app.** The Data Acquisition tab has a panel (`ui/can_check.py`) that takes .dbc files with C
headers, or a zip of a repository, and shows each finding with the lines it came from; the report downloads as text. A
zip is opened in memory, a folder that every file sits in is dropped from the paths, and files over 5 MB or past 50 MB
of source in total are left out and named. `suspension/can_check.py` still runs on its own, with only Python installed.

**A CAN definition check: a team's .dbc files against the CAN IDs its firmware defines.** `python -m
suspension.can_check FOLDER` reads every `.dbc` and the team-written C headers and sources in a folder (vendor
Drivers, CMSIS and Middlewares folders skipped) and reports eight kinds of disagreement: a firmware ID with no DBC
message, a DBC message whose `M<digits>_` name does not match its ID, one ID with different names in two DBC files, a
signal past the end of its frame or on another signal's bits (Intel and Motorola byte order, multiplexing handled), an
extended/standard mix-up, a firmware ID range the DBC does not cover, firmware projects that disagree, and a declared
[min|max] the signal's bits cannot reach. It compares definitions only: what the C code actually packs and sends, and
the bus itself, are not checked.

**Two changes to the CAN check after its first real run, not re-scored on it.** The run on a team's public
repository read two message periods (`BMS_CAN_IDS_PERIOD_MS`) as IDs, so `CAN_ID` is now matched as a whole word.
A hand review of the same run found a 1-bit flag marked signed, which decodes as 0 or -1; no rule caught it, so R9
now reports 1-bit signed signals.

**Two places where the code disagreed with the physics it states, found by working the derivations out by
hand.** The throttle's open area (`throttle_dynamics.throttle_flow_area`) is now the bore less the plate's
projection, A (1 - cos theta), as its docstring says; the code computed sin^2(theta), which opened 1.9x the area at
30 deg and 1.7x at 45 deg (full throttle is unchanged). The rotor thermal network (`brakes.RotorThermalModel`) sent
`fric_to_rotor` (92 %) of the braking heat into the ring and dropped the rest; the pad's share now goes into the
caliper node, so the network conserves the braking energy and the caliper and fluid no longer read cool, the
unsafe side for a fluid-boil check. Neither model is used by a registered blind test: the Knights rotor
registration uses `brake_session`, and the Waikato launch runs at full throttle.

**Cornering grip now includes load transfer everywhere.** Working each physics area out by hand found two
places that read optimistic. The GGV's lateral limit (`ggv.py`, also used by `laptime.py`) added both axles'
grip; a steady car is limited by the first axle to saturate, as `VehicleDynamics.max_lateral_g` already was. The
gap was 0.05 % on the default car and 2.9 to 3.5 % on an unbalanced one (stiff rear bar). The lap sim's corner
speed (`lapsim.py`) put each tyre at a quarter of the load, leaving load transfer out: 4.4 to 5.5 % more grip
than the car's own limit, about 2 to 3 % too fast through corners. It now takes `max_lateral_g` with the
downforce added (`LapSimParams.aero_balance_front`, default 0.45). Lap times get slower: the default car's skidpad
goes from 4.909 to 5.067 s. The registered FSG lap-time test is rerun and recorded as a rerun, the registered
numbers unchanged: autocross mean error 6.87 to 6.90 % (2023), 8.10 to 7.81 % (2024), 12.58 to 12.51 % (2025), 9.98 to
9.94 % (2026). PHYSICS.md sections 3 to 5 corrected to match the code.

**A shorter README.** It opens with a 30-second summary; the benchmark tables, blind-test table, misses, hand check, full trust table, maturity table, team-board example and re-run commands moved unchanged to `docs/EVIDENCE.md`.

**The rotor optimiser no longer reads rotors too cool; the tilt-test planner uses the height above the axles.**
The physics review (`docs/PHYSICS_REVIEW.md`) found the rotor design optimiser (`brakes.py`) taking its convection from
an analytic surrogate that gave 1.5 to 2.7 times KinematiK's measured on-car coefficient at 10 to 30 m/s, so it
predicted rotors too cool. `OnCarRotorConvection`, the on-car coefficient from `brake_thermal.h_rotating_disc`, is now
the default; the surrogate stays as an explicit backend, its constant spin gain written as a constant. Rotor sizes the
optimiser returns will be heavier. `earshot.resolve_tilt_cg` now takes the loaded wheel radius and its uncertainty: the
test measures the CG's height above the axles, so the old angle term was about four times too large (pessimistic) and
the radius term was missing. The review also passed over all 33 sections of PHYSICS.md: five document fixes, no other
code errors. Brakes mutation score 99.2 %.

**How far to trust each part, how tests are chosen, and a note on a correction that lost.** The README now opens
its evidence with a table: one row per area, what it was checked against (established tools, measurements, blind
tests), and what to use it for. The misses are in it: the diffuser body, the wing in ground effect, the coolant run,
the standing starts. [docs/TEST_SELECTION.md](docs/TEST_SELECTION.md) registers how tests are chosen, not only what they
predict: a queue of reports is committed before any is screened, worked through in order, every item scored or screened
out. The first queue is seven NACA and NASA reports on wings near the ground. Also: `BLIND_TESTS.md` no longer says it
lists every registered test, because older ones are still only in BENCHMARK.md. And
[docs/case-studies/section-slope-reynolds.md](docs/case-studies/section-slope-reynolds.md) explains why the
section-slope correction over-corrected at higher Reynolds number, with the section slope each TN 1270 wing implies.

**GitHub's push log checked, and one test moved apart.** `verify_blind_tests.py --github` now reads GitHub's own
record of when each commit reached the repository (a clock no author can set) and flags any test whose registration
and results arrived in the same push. Of the 12 registrations still in the log, 11 arrived first or are still waiting
for data. The exception is the Chalmers 1:5 double-wishbone camber test (2 hits, 1 partial): its registration was
committed five minutes before the result, but both first reached GitHub in one push. It is now listed apart, and the
headline tally drops to 22 hits, 17 partials and 25 misses. A bug that stopped `--github` from matching any push was
fixed earlier tonight.

**Every blind test, checkable in one command.** `fsae_suspension/benchmarks/blind_tests.json` lists all 22
registered tests: scored, waiting for data, not scorable, withheld and listed apart. `scripts/verify_blind_tests.py`
checks each against the git history and writes [BLIND_TESTS.md](BLIND_TESTS.md). It checks three things: the
registration commit is an ancestor of the results commit; every sha256 the registration claims matches the file as
registered; and nothing registered changed later except listed amendments. All 22 pass. The two disclosed exceptions
are the Galindo test, whose registration and result share one commit (already listed apart), and a lint-only edit to
the IPC-2152 script two minutes after registration (predictions unchanged). Checksums of team files held privately are
counted but can only be checked with those files. `--github` adds GitHub's own push times as an independent clock.

**Blind A/B test of the section-slope correction (NACA TN 1270).** Seven tapered NACA 44-series wings of aspect
ratio 8 to 12, both models registered before the report was opened. Default model: 4 hits, 3 partials, 2 to 6 % high.
With section slope 0.100 per degree: 7 hits, 2 to 5 % low. The rule fixed beforehand needed more hits and a smaller
median error; the median error was 3.8 % against 3.7 %, so the correction is not judged better here. The measurements
sit between the two: at 2.9 to 4.3 million Reynolds number the section loss is about half what the default assumes
(TN 2445 ran at 0.6 to 1.25 million). The correction stays off by default (`benchmarks/published_naca_tn1270`).

**Section lift-curve slope for the vortex lattice.** The lattice lifts at the thin-airfoil 2 pi per radian; real
sections at tunnel and FSAE Reynolds numbers lift less, which is why airfoil-section wings read high in the NACA TN 2445
blind test while its flat plates matched. `spec.extra["section_lift_slope_per_deg"]` now takes the section slope and
carries it to the wing with Helmbold's relation from the lattice's own aspect ratio and half-chord sweep
(`suspension/aero/section_slope.py`). Off unless given; 0.100 per degree is offered as the default for airfoil sections
when no section data exist. Hindcast on the 45 wings already scored (not blind): 16 hits and 15 misses become 26 hits
and 4 misses; two TN 1669 wings go from hits to 5 to 6 % low (`benchmarks/section_slope_hindcast`). Mutation score
99.1 %.

**Blind test: 28 wings (NACA TN 2445).** Lift-curve slopes of 28 plan forms (swept back and forward to 60°, aspect
ratio 1.27 to 6, tapered, flat plates and a triangle) registered before any result was read: 6 hits, 9 partials, 13
misses, median 9.6 % high. The three flat plates, which match the model's thin-plate assumption, came out -7.8 %,
+2.3 % and -0.9 %; wings with airfoil sections read high, thicker sections more (NACA 0015 median +13 %). The report
gives no table, so the slopes were read off its scanned charts by `digitize.py`, every calibration and hand-picked
point recorded (`benchmarks/published_naca_tn2445`). A section lift-slope factor would fix most of it in hindsight; it
needs its own registration on unseen data.

**Braking in a turn with toe compliance (ISO 7975 style).** The step steer panel lumps each axle into one tyre and
folds compliance steer into an effective cornering stiffness, so it cannot show rear toe-out under braking, the
difference between the loaded outer wheel and the unloaded inner one, or compliance near the grip limit.
`suspension/brake_in_turn.py` is a four-wheel car with MF5.2 tyres at each
wheel, quasi-static load transfer, tyre relaxation and a friction ellipse. Each wheel toes with its own braking force
and outboard side force, front and rear, and that toe goes straight into the wheel's slip angle, with no effective
cornering stiffness anywhere. The car settles in a turn and then brakes with the steer held; the panel under Roll &
Load Transfer compares it rigid and compliant (yaw rate, path curvature and tail-out slip before and after braking).
At small steer it reproduces the single-track yaw gain to 1e-4, rigid and with front compliance steer; on the reference
car, 0.5 deg/kN of rear toe-out under braking tightens the turn. Not yet checked against a logged run. Mutation score
100 %.

**Blind registration: a vented rotor cooling in still air.** A used 285 mm vented rotor, warmed and left to cool
standing upright, with two predictions of its half time registered before it was heated
(`benchmarks/home_rotor_cooling`, `scripts/home_rotor_cooling.py`): KinematiK as it is, and one that radiates only
from the outer surfaces. At these temperatures radiation carries about two thirds of the heat, so the run checks the
whole standstill heat loss. Pass: half time within 30 %.

**Rotor wetted area from a ruler.** KinematiK's default cooling area (the friction annulus times 2.4) suits a solid
FSAE rotor; on a vented 288 mm car disc it credited about a third of the measured wetted area. `suspension/rotor_area.py`
works out a solid or vented rotor's wetted area from its dimensions, split into the outer surfaces (which radiate to
the room) and the vane channels, and gives the cooling-area factor that reproduces it. In the Brakes panel, under the
sliders, it warns when the factor in use credits too little surface; the factor slider now reaches 10. Mutation
score in its group.

**A vented-disc convection model, registered before its test.** `suspension/vented_disc.py` takes a vented disc's
outer surfaces and vane channels apart: a spinning disc in a cross flow for the first, duct convection on the vanes'
tip speed for the second, with one constant fitted on a published still-air chart (Tirovic et al., Cranfield 2020,
Figure 7), where KinematiK read half the measured convection. Its prediction of the same disc in a cross flow
(Figure 9) was registered before the chart was viewed, and missed: 9 of 18 points within 30 %, half the measurement
when the disc spins with the air, because it does not credit the cross flow through the channels
(`RESULTS_FIG9.md`, `docs/case-studies/vented-rotor-misses.md`). It is not a default: KinematiK's brake model is
unchanged.

**Blind test: three tapered swept wings (NACA TN 1671).** Registered before the report was opened: 1 hit, 2
partials. The two tapered wings read 8 to 9 % high: the tunnel found the lift slope almost unchanged by taper, where
KinematiK's vortex lattice has it rising (`benchmarks/published_naca_tn1671/RESULTS.md`).

**Blind test: lift-curve slope of nine swept and unswept wings (NACA TN 1669).** Registered before the report's
results were read: 7 hits, 1 partial, 1 miss. KinematiK's vortex lattice is within 4.2 % at every swept wing and at
aspect ratio 5.16, and reads high on unswept wings of low aspect ratio (6.4 % at 2.61, 18.7 % at 1.34), as in the
ARC CP-916 test (`benchmarks/published_naca_tn1669/RESULTS.md`).

**Blind test on a second disc: KinematiK passes, the vented-disc model misses.** A pin-vented anti-coning disc on a
spin rig (Mingozzi et al., Cranfield 2023), registered before the paper was opened: KinematiK's existing convection
is within 30 % at all 16 measured points (9 to 17 % low); the vented-disc model, fitted on a curved-vane disc, is 58
to 76 % high at all 16 (`benchmarks/published_cranfield_pin_disc/RESULTS.md`). Its documentation now says not to use
it for another disc design. The Brakes panel's area helper says how far KinematiK read low on each disc.

**Vented-disc model, version 2: the cross flow drives the channels too.** After version 1 missed the Cranfield
cross-flow chart, `suspension/vented_disc.py` puts the air speed through the vane channels as the vanes' tip speed and
a fitted multiple of the cross flow, combined in quadrature. Both constants are fitted on the two Cranfield charts
already seen (27 points, within 11 %), which cannot validate them. Its first test on another disc, a pin-vented disc
from a second Cranfield paper, is registered before that paper is opened
(`benchmarks/published_cranfield_pin_disc/REGISTRATION.md`). Still not a default. Mutation score 99.6 %.

## 1.8.1 (2026-12-19)

**Datum check on hardpoint import.** A point table can mix height or lateral datums: chassis pickups measured from
the frame floor, no contact patch so the lowest hardpoint becomes the ground, or y measured from the wheel instead of
the centreline. Each point then looks plausible and the kinematics come out quietly wrong. `suspension/datum_check.py`
checks the imported corner against three numbers a team knows without CAD: the wheel centre height against the loaded
tire radius (or the 180-290 mm Formula Student range when the radius is not given), the lowest chassis pickup against
the ground and the ride height, and the contact patch against half the track. Where a stated number pins it down, it
gives the z or y shift that makes the set agree, and one tick applies it before the points reach the editor
(`ui/datum_check.py`, in both importers). The range and the 10 mm tolerance are assumptions, and the panel says so.
Mutation score 100 %.

**Step steer and sine sweep panel.** Under Roll & Load Transfer, enter your own car (speed, mass, CG position, yaw
inertia, axle cornering stiffness, relaxation length, compliance steer, step size and ramp) and get the ISO 7401-style
step response and sine sweep, rigid vs. compliant, with response time, peak time, overshoot, gain, phase and resonance
in one table (`ui/iso7401.py`). The defaults are the reference car, so the published comparison reproduces as it
stands. A button takes the compliance steer from the front corner (uniform tubes, static load). Mutation score of
`suspension/iso7401.py` 100 %.

**ISO 7401 step steer and sine sweep, with and without compliance steer.** `suspension/iso7401.py` runs the
single-track car with tyre relaxation through an ISO 7401 ramp-step steer and a sine sweep and reports response time,
peak time and overshoot together with the 1 Hz gain and phase lag and any resonance, plus the understeer gradient and
yaw gain. `compliance_steer` turns a `CompliantCorner` into front compliance steer (rad per N of axle side force) and
`compare` runs the same car rigid and compliant, so compliance toe now reaches balance and yaw response. The step is an
exact matrix exponential and is checked against an independent ODE integration; the metrics against the closed-form
second-order step; the steady state against the textbook understeer gradient; mutation score 99.8 %. For about 0.1°
per kN of compliance steer the main effect is on balance and yaw gain; response time and overshoot barely move. Not
covered yet: rear compliance steer, roll and load transfer, nonlinear tyres.

**Third element: a heave spring between the rockers.** A team adding its first aero package asked for it.
`suspension/third_element.py` takes the right corner's pushrod and rocker and a point on the rocker, mirrors it to
the left, and gives the element's length over heave and roll, its heave motion ratio (element mm per wheel mm) and the
wheel rate an element rate adds per wheel (0.5·k·MR²). Roll adds no rate at static, since the ends are mirror images;
the second-order stroke in roll is reported. Tests check the length against a hand-written rocker rotation and the
rate against the curvature of the element's stored energy; mutation score 100 %. A panel under Kinematics draws it
(`ui/third_element.py`). Not covered yet: a separate heave rocker or shuttle, an asymmetric car, preload and bump-stop
gaps.

**Private mode: run it on your own computer, with nothing sent anywhere.** `kinematik-local` (from
`kinematik/fsae_suspension` after `pip install -r requirements.txt -e .`) serves the app to this computer only, with
accounts, usage analytics, web fonts and Streamlit's usage statistics off. The app process refuses every connection and
name lookup that is not for this computer, so a code path that would reach the internet fails instead of sending
anything, and downloaded charts carry plotly.js inline. Proxy settings are cleared too: the test suite's own proxy, on
this computer, first carried a request straight past the guard. `tests/test_private_mode.py` runs the whole app with
the guard on and checks that it tries to reach nothing (`suspension/private_mode.py`).

**Acceleration results say how far to trust them.** The combustion launch panel and the acceleration check under
Validation now offer the FSAE staging (0.30 m, rule D.9.2.3) and state the blind-test evidence beside the time: it
missed both ways on two cars, so compare setups rather than quote the time. Nothing in the model is tuned to those
tests (`tests/test_ui_ice_launch.py`).

**A second acceleration blind test missed, the other way.** The SC18's logged run (PoliTo thesis): KinematiK reaches
40 to 100 km/h 34 to 37 % sooner than the car did, where the W-FS-18 test ran 7.5 to 10.1 % slow. The absolute
standing-start time is not reliable from a car's published limits alone; the guide says to compare setups instead.

**Where to trust it.** `docs/WHERE_TO_TRUST_IT.md` sorts each area by its evidence: numbers to use as they are,
numbers for comparing options, numbers to check another way first, and areas not yet compared with a measurement. Linked
from the README. `benchmarks/published_waikato_accel/NEXT_TEST_TEMPLATE.md` fixes how the next acceleration test is
registered: from rest and staged, both scored.

**Standing starts: a staged start, and a launch held at the redline.** `ice_powertrain.simulate_launch` and the EV's
`laptime.acceleration_time` take `staged_m`: Formula SAE stages the car 0.30 m behind the line and starts timing at the line (FSAE Rules 2024, D.9.2.3),
so an official 75 m time includes that roll. It defaults to 0, so existing results, the prediction ledger's included,
are unchanged; using it in the ledger is a new protocol version, registered before an event. A launch rpm above
the engine's redline, which made no torque and left the car standing, is now held at the redline with a warning.
Both were found while preparing the W-FS-18 blind test (`benchmarks/published_waikato_accel`), which missed and is
not re-scored.

**Coolant model: the motor and inverter can hold heat, after the Nottingham blind miss.** `TransientLoop` takes an
optional thermal mass for the parts that make the heat and a conductance to the coolant
(`parts_thermal_mass_j_k`, `parts_to_coolant_w_per_k`). Their loss heats them first and reaches the coolant with a lag,
as in a potted motor, which the team named as the likely reason the blind prediction ran too hot. Off unless both are
given; with a tight conductance it reduces to the one-mass loop. Nothing is tuned to that run, whose data were deleted
after the test, so it is not re-scored; the radiator rating is unchanged until independent data show why it read low.
`docs/COOLANT_PARTS_MASS.md` says what to enter for the two fields and how to check them (time constant = mass /
conductance); tests hold the model to a general ODE solver step by step and over a whole run, and to that time
constant. `benchmarks/team_cooling_trace/NEXT_RUN_TEMPLATE.md` fixes how the next blind run is registered: with and
without the parts' mass, both scored, inputs never from the logged temperatures.

**A second opinion on trace heating from IPC-2152, after the blind miss.** `electronics.ipc2152_baseline_rise_c`
is IPC-2152's worst-case board (no copper planes, 0.070 in polyimide, still air), I = 0.0730 ΔT^0.5355 A^0.5526, fitted
to the chart KinematiK missed, so it is a calibration and not yet validated. The trace checks still use IPC-2221 and
now flag where IPC-2152's baseline disagrees: the integration ledger warns when a trace passes the temperature ceiling
by IPC-2221 but not on that board (`trace-heating-ipc2152`), and PCB Doctor adds a note when a net meets its rise
budget by IPC-2221 but not by IPC-2152, with the width that would. Nothing that passed before now fails.

**A blind test against IPC-2152 missed.** Predictions for the 1-oz internal-conductor chart printed in Jouppi,
*The Value of IPC-2152* (APEX 2010), were pushed before the chart was read (`benchmarks/published_ipc2152_jouppi`).
23 of 68 points fall in the registered band. KinematiK's trace equation (IPC-2221's form) allows more current than the
chart at 65 of 68 points, and the gap grows with cross-section: 28 to 105 % at 700 sq mil. The chart is IPC-2152's
worst-case board (polyimide, no copper planes, still air). The model is unchanged; any fix comes separately.

**Check a tie-rod force by hand, and in code.** `suspension/statics_check.py` holds a corner's link forces to two
sums that need no solver. The kingpin sum: ball joints carry no moment, so about the line through them every wishbone
force drops out (a pushrod on a wishbone too) and the tie-rod force is the moment of the wheel loads about that line
divided by the tie rod's lever (`tie_rod_from_kingpin_N`, `check_tie_rod`). The force balance: the link forces on the
upright plus the wheel load sum to zero (`force_balance_residual_N`), which shows at once when a set of forces belongs
to another wheel or another load. Both work on KinematiK's results (`self_check`) and on a team's. Tests work a corner
by hand and hold the solver to the kingpin sum at bump, ride height and rebound on seven loads (`tests/test_statics_check.py`).
`docs/HAND_CHECK_LINK_LOADS.md` walks through the sum on the default corner, step by step.

**Check your own link forces in the app.** A panel under Link loads (Compliance tab, `ui/link_check.py`) takes the six
link forces from a team's own load calculator, in N or lbf, with the wheel load and the corner's travel and steer, and
runs both sums through `statics_check.check_link_forces`: whether the forces balance that wheel load, and whether the
tie rod reacts the moment about the kingpin, with KinematiK's forces beside them. Where the pushrod rides on a
wishbone away from its ball joint, the wishbone's legs also bend, so the force balance is not judged there and the
panel says so; the tie-rod check still holds. Nothing typed into it is stored or sent. Tests in
`tests/test_link_check.py`.

**README: every blind test against measured data in one table.** The coolant run on Nottingham's car (two misses) and
Manchester's registered strain-gauge test join the scale-model and wing tests; the parked-rotor pass is listed apart,
because its registration was committed together with its result.


## 1.8.0 (2026-12-16)

**Radiator design check from core size.** `suspension/radiator_check.py` answers whether a radiator with no datasheet rating can reject a target heat at a design point: from the core's height, width and thickness, tube rows, fin pitch, coolant flow and inlet temperature, air flow and temperature. It reports the UA the target needs, the UA and heat from the core geometry with plain fins (`radiator_geometry.ua_from_geometry`, crossflow effectiveness-NTU from `cooling.radiator_heat_w`), the same times a model factor (default 1.4, what Nottingham's plain-finned radiator shed over its geometry rating), the factor still missing, and the most heat the air can carry at full and half flow. What the core size does not give is assumed, stated and editable: the clear gap between tubes (swept over 6, 8 and 10 mm unless known), the tube's inner height (1.4 mm) and wall (0.3 mm); the tube rows are treated as one deep tube. Inputs that cannot make a radiator (walls that fill the core's thickness, a core too short for two tubes) are refused, not rated. A design check, not a validation. In the app: Powertrain tab, EV, the 'Radiator design check' panel, with the air as a flow or as a speed through the core, and inputs saved to and loaded from the same JSON the command line reads; `python -m suspension.radiator_check --config radiator.json`; tests rebuild it from the geometry and crossflow models on a made-up radiator (`tests/test_radiator_check.py`).

**Rotor temperature over a logged session, as an IR sensor reads it.** `suspension/brake_session.py` takes a team's logged time, speed and front brake pressure and returns each rotor's temperature over the session: the brakes carry the deceleration the speed trace shows while the pressure is above its brake-on level (fixed by rule from the trace: idle plus 10 % of its range), less drag, rolling resistance and an assumed engine-braking share, split by the brake bias; one lumped mass per rotor with specific heat rising with temperature (4130-like steel by default), cooled by the on-car convection line and radiation. `sensor_reading_c` converts a true surface temperature into what an 8 to 14 µm IR sensor calibrated for one emissivity reads: a 0.99-calibrated sensor on a 0.5-emissivity rotor at 350 °C reads about 123 °C low. `score` grades peak, RMS and cool-down time constant against limits fixed in the module, each above the sensor's ±24 °C accuracy. Written for a blind comparison: everything but the logged trace is fixed beforehand. Tests check the stop energy against ½mv², the heating against energy over heat capacity, the parked cooling rate, and the sensor conversion against the band integral (`tests/test_brake_session.py`).

**Same problem, confirmed, before a blind lock.** A link-load registration locked the front-right corner while the team's calculator solved the front-left: both sets of forces balanced their own wheel's loads exactly, and the comparison missed on every link for a reason no model could fix. It stays a miss. From now on every registration states what is predicted, where on the car, in which convention and at which condition, and records the team's dated confirmation in its own words before the lock. `suspension/registration_scope.py` refuses a registration without them (`python -m suspension.registration_scope registration.json`); the message to send the team is in `docs/registration-checklist.md`. Registrations locked before this step are left as they were.

**Brake thermal options: heat split from the materials, a parked rotor under a blower, a surface-layer mass.** `brake_thermal.heat_partition_rotor` splits the friction heat between rotor and pads from each surface's effusivity sqrt(k·ρ·c) and area (with `effusivity`), as an option for `heat_to_rotor` instead of the fixed 0.90. `h_parked_blower` gives a parked rotor's convection under a blower, from the air speed over it or the blower's mass flow and flow area: forced convection with no pumping term, since the rotor is not spinning, and never below still air. `surface_layer_mass_kg` gives the mass of a surface layer for short stops, where the surface heats faster than the bulk; its thickness is a modelling choice to fix before comparing with data. `LARGEST_UNCERTAINTIES` names the two weakest parts of the model, vane convection and a parked rotor's natural convection. None of these is a default, so every published brake result is unchanged; each has to earn its place on data the model has not seen.

**Fix: link forces away from ride height now follow the rotated rocker.** `loadpath.solve_member_forces` took the pushrod's line of action toward the rocker's pushrod point as it sits at ride height, at every wheel travel. Once the wheel moves, the rocker turns and that point moves with it (about 7 mm at 12 mm of bump on one team's front corner), so the pushrod force and the legs of the wishbone it rides on were off: on that corner 4 % on the pushrod and up to 16 % on the smallest wishbone leg. The lower links and the tie rod were unaffected, and so was everything at ride height, which is where every registered prediction and benchmark so far was solved; none changes. `SuspensionKinematics.actuation_inner_at(state)` gives the rotated point, and both load-path models use it. Found by re-solving a deflected, steered corner with an independent six-member equilibrium while preparing a cross-check against a team's load calculator, before any of the team's forces were seen. New tests hold the solver to that independent equilibrium in bump and rebound (`tests/test_load_case_physics.py`).

**Import OptimumK suspension exports as OptimumK writes them.** The hardpoint import now reads OptimumK's own layout (`suspension/optimumk_export.py`): each block's Left and Right X/Y/Z columns side by side, OptimumK's point names (CHAS_LowFor, UPRI_UppPnt, NSMA_PPAttPnt, ...), the length unit from the User Options block, the wheel centre and contact patch from the Wheels block (half track, offsets, tyre diameter), the rocker axis from its second point, and the pushrod's body from the Attachment table, which the app applies with the points. Corners are tagged from the sheet title and the side, so a front export offers FL and FR. Points KinematiK does not model (a U-bar) are listed, not guessed. Before, such a file read the right-hand X column as point names and mapped nothing. Tests on a made-up corner check that link forces from the import equal those from the same geometry typed in (`tests/test_optimumk_export.py`).

**Calibrate a cooling model from one logged run, then test it blind on another.** `python -m suspension.coolant_validation ... --calibrate run_calibrated.json` (or the app's 'Download the calibrated settings') takes two scales from the run's radiator inlet and outlet sensors, neither fitted to the temperature curve: a heat scale (the heat the sensors say reached the coolant over the model's) and a radiator UA scale (the UA at which the model's radiator, at the logged temperatures, sheds what the sensors say it shed; new `TransientLoop.ua_scale`, default 1). Scoring the run the settings came from is labelled an in-sample check, not a test, in the report, the summary and the app; the test is a prediction for another run, registered first.

**Score a logged coolant run, from the command line or the app.** `python -m suspension.coolant_validation --config run.json --trace power.csv --log temps.csv --report run.md --plot run.png` runs `cooling_transient` over the window, compares every logged sample with the prediction, grades the peak and RMS hit, partial or miss against the registered limits, shows how far a shift of the clock sync moves them, and draws the comparison. Power can be heat into the coolant or battery power with motor and inverter efficiencies. In the app: Powertrain tab, EV, the 'Score a logged cooling run' panel. With a radiator-outlet column too (`log_columns.outlet_c`), it flags sensor labels that look swapped (the inlet cooling relative to the outlet as the car runs) and an inlet-outlet gap that collapses while the car moves, and adds an energy balance kept apart from the score: the heat the radiator shed, the heat that reached the coolant, and the model's radiator at the logged temperatures. The sensors' offset is taken with the car still at the start of the window, never from before the pump runs, and no balance is drawn from sensors that may be swapped. A team's `RESULTS.md` must record the team's written consent (`tests/test_team_results_consent.py`); the protocol (`docs/MEASURED_VALIDATION_PROTOCOL.md` §E) lists the steps before a comparison goes to a team.

**A radiator's UA from its core geometry.** `suspension/radiator_geometry.py` rates a radiator with no datasheet: flat water channels with plain (unlouvered) fins between them, the fin rows stacked in each gap or one behind the other. The UA is the air film, the channel wall and the water film in series; both films use the mean Nusselt number for simultaneously developing laminar flow (Stephan's form, with the fully developed limit of the passage's aspect ratio from Shah & London), so a short fin row is rated as a flat plate and a long one as a duct; turbulent water uses Gnielinski. Properties follow the temperature. `cooling_transient.TransientLoop(core=...)` uses it at each moment's flows and temperatures in place of a rated UA. Textbook correlations, not fitted to any radiator, and written before any team's logged temperatures were received. Tests against the correlations' textbook limits in `tests/test_radiator_geometry.py`.

**Coolant temperature over a run.** `suspension/cooling_transient.py` adds a lumped transient model of a liquid cooling loop: one thermal mass (coolant plus wetted metal) heated by a power trace and cooled by the radiator, rated by effectiveness-NTU with the UA scaled to the moment's air and coolant flows (`cooling.radiator_heat_w`, `cooling.ua_at_flow`). Air through the core follows vehicle speed (a ratio, with a fan minimum). Each step is solved exactly, so the result does not depend on the sample rate and the heat in, minus the heat out, equals the thermal mass times the temperature change. It leaves out loop transport delay, temperature differences inside the motor and inverter, and housing losses. Written before any team's logged temperatures were received, for a blind comparison against a team's track data. `python -m suspension.cooling_transient TRACE.csv LOOP.json`; tests against the closed-form solution of its own equation in `tests/test_cooling_transient.py`.

**Wire list check for harness tool exports.** The wiring table harness.design exports (the 'All' sheet: ID, gauge, From and To with their contacts, Twisted With, net, length) is checked for a wire whose gauge lies outside its contact's rated range (read from the drawing PDF's parts list, such as 'Crimp, Female, 24–20 AWG'), a wire with no length, two connectors sharing one name, a differential pair (CAN H/L, _HI/_LO, +/-; supplies excluded) with neither wire marked twisted, and a gauge change across mated connectors (two connectors with the same cavities whose named nets match cavity by cavity). On harness.design's public 'Car Harness' demo it reports all five: an 8 AWG wire on a size-16 contact rated 24–20 AWG, a wire of length 0, two connectors named 'Injector 1', CAN H and CAN L not marked twisted, and that 8 AWG wire continuing a 22 AWG one across the bulkhead. In the app under Electronics (PCB) → Wire list check; `python -m suspension.harness_export WIRES.xlsx [DRAWING.pdf]`; tests on a synthetic export in `tests/test_harness_export.py`.

**Harness audit: connector pins and bulkhead positions claimed twice.** Wiring tables kept as one row per ECU pin (pin, designation, function, the sensor connector pin such as '1 - DTM6', a bulkhead position, and branch rows under a spliced supply) are now read, and every connector pin or bulkhead position that circuits from two different ECU pins claim is reported. Branches of one supply are one net and never collide. A collision is either one pin carrying two signals or two connectors sharing a name, which a text or Excel export cannot tell apart, so it is reported as a check. On a published MoTeC M130 harness table it found four bulkhead positions each given to an injector's drive and its +12 V feed, and sensor connector pins given to both a signal and a supply or return. `python -m suspension.harness_audit TABLE [MORE ...]`; also run by the MoTeC M1 pin check, where the pin list is now optional; tests in `tests/test_harness_audit.py`.

**ECU pin check for MoTeC M1 ECUs.** The ECU pin check now also takes a MoTeC M1 package's Wiring Summary (M1 Tune: Help » Package Wiring, saved or copied as text, CSV, Excel or HTML) and compares each pin's name with every ECU pin the wiring tables reference ('ECU A12', 'ECU_A.12', 'M150 C07'). It reports a pin the package uses that no table wires, a wired pin the summary has nothing on (supplies, grounds, CAN and Ethernet excepted), and a pin whose name and wiring rows share no word; the relay-chain check runs on the tables as before. It also reads the example pinouts in MoTeC's package datasheets (PDF or text; `--section` or a dropdown picks one when there are several), and flags two pins carrying the same name: on the M150 Coyote V8 example in MoTeC's M1 GPR Package datasheet (part 23072), D07 and D13 (knock inputs 1 and 2) are both named 'Knock Sensor 1'. The summary and datasheet are MoTeC's own record of the pins, so no pinout is transcribed, and package files are not read. The datasheet reader was checked pin by pin against that datasheet; the Wiring Summary reader is written from the M1 Tune manual and not yet tested on a real Wiring Summary. In the app under Electronics (PCB) → ECU pin check; `python -m suspension.ecu_pins_m1 [--section TITLE] SUMMARY TABLE [MORE ...]`; tests in `tests/test_ecu_pins_m1.py`.

**Fix: the MacPherson strut could not tilt.** The MacPherson template held the strut on a line of fixed direction in the car, so it could slide but not swivel about its top mount, and the knuckle twisted instead. Camber and toe over travel came out far too large, and what follows from the knuckle's motion (anti-dive, anti-squat, roll centre) changes with the fix: on the Chalmers 2017 corner, +9.5° of camber at 100 mm of droop instead of +1.4°. The strut axis is now fixed in the knuckle and passes through the top mount (`ThroughLine` in `suspension/topology.py`); it matches an independent rigid-knuckle solve to 1e-6° (`tests/test_topology.py`). Found while setting up a blind prediction, before any measured value was read (`benchmarks/published_chalmers_macpherson`). Double wishbone and every other template are unchanged.

**Rocker mount loads show which way the mount is pushed.** The Rocker mount loads over travel table (Edit suspension geometry → Pushrod & rocker, and the Kinematics report) now gives the force the rocker puts on its mount as x, y and z components (x rearward, y outboard, z up), next to its size. Packaging a mount needs the direction: the same few kN loads a bracket very differently pressed into a panel than along it. Existing columns and values are unchanged; a new test rebuilds the vector from the pushrod and spring forces along their own lines.

**Feature reports: tables named, and nothing carried between workspaces.** The Link loads panel now names each of its four tables (Table 1 and Table 2, front and rear corner) for the feature report. Before, the front and rear tables had the same shape and merged into one, and a table from an earlier run with other links shown stayed in the report beside the current one. Captured feature results are also dropped when you switch workspace: they lived in the session, so a report made in one workspace could carry another workspace's tables under its name.


## 1.7.14 (2026-12-09)

**Link loads: the force in every link per kN and per g, for strain-gauge predictions.** A new panel at the bottom of the Compliance tab gives, for the front and rear corners entered in the app, the axial force in each link (N, + tension) per 1 kN of vertical, lateral and braking load at the tyre (brakes on the upright, or inboard brakes and drive at the wheel centre) and per kg of downforce, then at steady cornering and braking g from the car's mass, CG, weight split, brake bias and roll stiffness (spring and anti-roll bar rates, air springs at their sag point, or a front share). Outer and inner wheel, absolute and as the change from static. Static camber and toe can be built in by turning the wheel about the ball joints. It checks that the reactions balance the tyre load and that the lateral transfer adds up to m·a·h, shows ride frequencies, exports a CSV and a JSON record, and prints the record's sha256 to publish before a test. Reproduces the registered team prediction (benchmarks/team_gauged_links) exactly. `suspension/link_loads.py`, tests in `tests/test_link_loads.py`.

**Fix: the inner wheel's cornering force pointed the wrong way.** `compliance.corner_wheel_load(..., outer=False)` pushed the inner tyre inboard, as if the car were turning the other way; it now points toward the turn centre, outboard on the inner wheel. The Compliance tab only uses the outer wheel, so no number shown in the app changes.


## 1.7.13 (2026-12-09)

**Radiator rating checked against two measured car radiators: a narrow miss.** With UA set at 3 m/s of air, the heat rejected at 2 and 4 m/s is within 11.4 % (registered limit 10 %; 3 of 16 points over). A fixed UA over-predicts heat rejection at lower air flow, the unsafe side, so enter the UA for the air and coolant flow you will run (`benchmarks/radiator_measured`). New: give the flows the UA was rated at (`radiator_ua_air_flow_kg_s`, `radiator_ua_coolant_flow_kg_s`) and it is scaled to the operating flows with textbook exponents; on the same radiators (a hindcast) the air-speed error drops to 5.1 %, while a coolant-flow change still reads up to 15 % low on one core. Then scored blind on a radiator it never saw, a manufacturer's wind-tunnel curve (Rosa et al. 2009): within 7.6 % from 1 to 10 kg/m²s of air (registered limit 10 %).

**The tyre fit checked on measured data it never saw.** On a bicycle tyre measured at Politecnico di Milano (Dell'Orto et al. 2023, CC BY 4.0), fitted at the lightest and heaviest loads, the middle load is predicted within 2.3 to 4.6 % of its peak at 300, 400 and 500 kPa (registered limit 10 %). Not an FSAE slick: it checks the fitter, not FSAE grip (`benchmarks/tyre_bicycle`).

**A parked rotor cooled far too fast: fixed from a measurement.** Four stationary brake discs measured in still air (Topouris et al. 2020, CC BY) shed 3.0 to 5.3 W/m²K by convection. KinematiK used 33 W/m²K for a stopped rotor on the car (the Auburn line, measured from 4.5 m/s, taken to 0) and a 12 W/m²K floor on a dyno: 2 to 11 times too much cooling, so rotor temperatures after a stop, such as the endurance driver change, read low. Registered before the paper was read in full; the textbook correlation also missed (+21 to +97 %), and one factor fitted on the solid disc predicted two of the three other discs within 30 % (the radial-vane disc 31 to 36 % low). That calibrated still-air value is now used at standstill, blended linearly to the Auburn line at 4.5 m/s, and replaces the dyno floor. Speeds from 4.5 m/s up are unchanged. Every run is kept, misses included (`benchmarks/rotor_standstill`). Then checked blind on a second, independent source (Galindo-López 2009, a 434 mm disc standing still): 4 of 4 within 30 %, reading 19 to 24 % low. The emissivity default (0.55) is kept, since the convection was separated with it; the unmeasured 0 to 4.5 m/s blend moves a driver-change rotor temperature by about ±10 °C.

**Rocker mount loads over travel.** The Pushrod & rocker tab now shows the pushrod, spring and pivot forces, the bending couple on the rocker pivot and the load on the worse rocker bearing at droop, static and bump, plus how far the pushrod and spring lines sit out of the rocker plane. You set the wheel load and the bearing spacing. At static height it equals the existing rocker bearing check exactly. Quasi-static, rigid links.

**Pack temperature checked against a measured air-cooled pack: reads low.** On 24 LFP cells charged at 1 to 5 It with 30 g/s of air (Saw et al. 2016), the lumped cell model reads 56 to 83 % below the measured rise and misses the one rate that passes 40 °C. I²R with the datasheet resistance gives a quarter to a half of the heat a calorimeter measured. Recorded as a miss. Calibrated the way the model prescribes (the heat law fitted to a calorimeter at two charge rates, cooling to one pack run), it predicts the held-out rate's heat within 2 % and the held-out temperature rises within 8 %, and calls the 40 °C limit right at every rate.

**The underfloor model ranks floor designs in the measured order.** On Southampton's diffuser body it orders 31 of 34 design pairs as the wind tunnel does (registered limit 90 %, set after the absolute-value misses), while its downforce stays 6 to 47 times too high. Every floor result now says so: use it to compare floors, and confirm the downforce with CFD or a tunnel.

**The underfloor model checked against a measured diffuser body: a large miss.** On Southampton's wind-tunnel bluff body with 5 and 10° diffusers it predicts 6 to 47 times the measured downforce, because it takes the diffuser exit at freestream speed. Two registered rebuilds also failed: letting air in through the open sides still read 4 to 12 times high, and fitting the diffuser effectiveness on the 5° diffuser predicted the 10° one 17 to 53 % low with the wrong trend with ride height. A one-dimensional floor model does not capture this flow. Use it to compare floor shapes only.

**Frame torsion on a whole frame, checked against OpenSees.** A 64-tube FSAE-style space frame gives the same torsional rate, bending deflection and mount stiffness in frame_fe and in an independent OpenSeesPy model, within 0.00001 %.

**Rotor cooling on the car now comes from an FSAE measurement, not a textbook correlation.** On Auburn's on-track cooling runs (SAE 2006-01-1974), the rotating-disc and cross-flow correlation read up to 94 % high above 13 m/s, so rotor temperatures on track came out low. On the car the default is now the coefficient measured there, h = 33.0 + 0.74·v W/m²K plus KinematiK's radiation; fitted on three of Auburn's speeds, that line predicts the other three within 25 %. Rotor temperatures at speed now read higher. The correlation is still used when a cross-flow is given (a dyno, a measured duct speed). New `fit_convection_line` fits the same line to your own cooling runs for the calibrated path.

**Engine heat to coolant: the default is now 22 % of fuel energy, from 28 %.** 28 % read 34 % high on a measured Honda F4i and above the mean of the measured car-engine heat balance already on file. 22 % is that heat balance's mean (36 points); on the F4i it reads 5.6 % high. Radiators sized with the default now come out about a fifth smaller. Set it higher if you want margin.

**Rotor convection: vented rotors can be given their wetted area, and the through-thickness model takes the wheel radius and the air speed.** `wetted_area_m2` (from CAD) replaces the annulus-times-factor estimate; on the ventilated disc it brings the heat loss from 57-66 % low to within 18 % of CFD. `TwoNodeParams` now carries `wheel_radius_mm` (the rotor spins at v / R; it was always 228 mm) and `crossflow_ms` (0 on a dyno). Rotor temperature on the railway dyno with these and convection on: stop 2 still misses the paper's model, by 0.09 °C over the 3 °C limit.

**Rotor convection compared with dynamometer CFD: the coefficient holds, a vented disc's area does not.** Against STAR-CCM+ CFD of a 366 mm ventilated disc on a brake dyno (Chandrasekar, Chalmers 2026), the convection coefficient scales with speed within 13 % from 30 to 280 km/h and is within 10 % of the CFD mean at 500 °C. Total heat loss reads 57 to 66 % low, because the default area factor (2.4, for a solid FSAE rotor) is far below this vented disc's 5.8; the registered limit was 30 %, so this fails. The area factor's documentation now says to set it for a vented rotor. `h_rotating_disc` takes `crossflow_ms` for the air speed across the disc when it is not the car's (0 on a dyno, or a measured duct speed).

**Engine heat to coolant checked on an FSAE engine: 34 % high.** On a Honda F4i (Korczak, Illinois 2009), the coolant carried 20.6 kW at wide-open throttle against KinematiK's 27.7 kW (28 % of the measured fuel power), outside the 30 % registered before any FSAE source was read. With the car-engine measurement already on file (full-load mean 20 %), both sources put the default on the high side, so radiators come out sized with margin. The default is unchanged.

**Rotor temperature compared with a measured dynamometer stop: one pass, one miss.** On a full-scale railway brake dynamometer with thermocouples 1 mm under the friction face (Yevtushenko et al., 2022), the through-thickness rotor model reads 3.7 °C and 5.6 °C above the two measured maxima, against a registered 5 °C limit, so the second stop fails. The solver matches the exact solution of the same slab within 0.01 °C. The gap is the geometry: KinematiK treats the disc as a solid slab, so on a long stop it reads a few degrees high (conservative). Nothing was changed to make it pass.

**Vortex lattice: two errors found by a published benchmark, both fixed.** Against Tuck's (1993) exact lift slopes for rectangular wings, the lattice read 8 % high at aspect ratio 1 and 4 % high at 2. The trailing vortices left each bound vortex straight downstream, cutting through a pitched or cambered surface and passing just past the control points behind; they now follow the surface to the trailing edge before running downstream. The lattice also stopped 2 % short of each tip while lift was divided by the whole area, the 4 % gap to an independent lattice listed as open; its rows now run tip to tip, with only the tip sections sliced inboard. Lift slope is now within 2.4 % of Tuck at aspect ratio 1 to 8, the same as a textbook lattice on the same grid. Rear wings, which are steeply cambered and pitched, are where this mattered most.

**Engine heat to coolant compared with a measured heat balance.** The declared 28 % of fuel energy to the coolant lies inside a published measurement of a water-cooled SI engine (17.5 to 29.2 %), on the high side: 38 % above its full-load mean and 18 % above its half-load mean, so cooling is sized with margin. The engine measured is a 1.7 L car engine on CNG; no open measurement of an FSAE engine was found.

**Absolute downforce within 8-9 % of a wind tunnel, with section thickness.** A new 2D lifting panel method (Hess-Smith, with the road as a mirror image; checked against the exact Joukowski aerofoil within 0.9 %) gives the ratio of a thick section's lift to its camber line's at each ride height. Given the wing's section (`CaseSpec.extra["section_profile"]`), the vortex lattice applies it. On Zerihan & Zhang's wind-tunnel wing, with endplates and section, it now reads 7.7 % and 8.8 % low at the two published points where ground effect is mild, inside the 10 % limit. Near the road it overshoots the measured peak (1.95 against 1.72), where the real flow separates; there, compare designs only.

**Vortex lattice: endplates, and absolute downforce measured against a wind tunnel.** Wings can now carry endplates (`CaseSpec.extra["endplates"]`: flat vertical lifting surfaces at the tips, gridded along the wing's tip camber line so the solution converges with their panel count). Large lattices are also solved in blocks, so memory stays bounded. Against Zerihan & Zhang's wind-tunnel wing in ground effect, the endplates move the result from 21-24 % low to 14-18 % low where ground effect is mild, and from 37 % to 31 % low at the measured peak. The remaining gap is most likely the section thickness and viscosity a thin-surface inviscid model leaves out. The advice stands: compare designs with it; do not quote its absolute downforce.

**Bracket net section: bolts side by side read low, found against Shigley.** The net section lost one hole diameter whatever the layout, so two or three bolts across the width read 12 to 24 % low in net tension. Brackets have a new input, `holes_in_section`; with several bolts and the default of one, the result says to set it. Bearing and hole tear-out matched Shigley and AISC 360 first time.

**Torque distribution: steady limits near the axle-capacity cliff read up to 0.1 % slow, found against a global search.** The split chosen in the first pass set the steering the second pass worked with, which could leave no feasible split although another split held through both passes was feasible. That search is now made before an instant is declared infeasible; every steady limit agrees with a SciPy global search. For an instant no split can make feasible, the reported overshoot is now flagged as an upper bound, and `exact_overshoot=True` finds the least overshoot exactly. The gearbox chain (against TUM's lap time simulation) and the balance bar (against OpenSees) were benchmarked too and needed nothing.

**Bracket welds: a tab welded on both sides read half its bending stress, found against Shigley.** The weld check treated the whole weld length as one line in bending. Split over two parallel lines (a tab welded along both sides, as the docs suggested entering it), the bending stress is twice that (Shigley Table 9-2). Brackets have a new input, `weld_lines`; with the default of one line under a bending load, the result now says to set 2 if the weld is on both sides. Direct throat shear was already right.

**Brake torque checked against a published worked example.** Clamp force and torque match a published disk-brake example (Shigley's method) within 0.003 %.

**Radiator rated by effectiveness-NTU.** Loop sizing judged the radiator by UA × (coolant − air temperature), which ignores how much heat the air flow can carry. Give it the air mass flow through the core (`air_mass_flow_kg_s`) and it now also rates the radiator by effectiveness-NTU, with both outlet temperatures, and fails the loop when the radiator cannot reject the load. The crossflow effectiveness is the exact series; the textbook closed-form approximation, tried first, read up to 3 % of the heat low against an exact solution. Without an air flow the loop is screened as before.

**Tyre model: MF6.1/6.2 and .tir files, checked against MFeval.** KinematiK evaluated every tyre with the MF5.2 equations, so an MF6.1 or 6.2 .tir (the format most current TTC fits come in) was 5 to 14 % off as soon as camber was involved. MF6.1/6.2 lateral force is now implemented (camber stiffness, PKY4 to PKY7, PEY5, inflation pressure), with a reader for .tir files (`tiremodel.load_tir`); the Tire tab now accepts a .tir upload next to the fitted JSON, and the version and scaling factors travel with the coefficients into every result. Against MFeval 4.3.1 on the six .tir files that ship with it, MF5.2, 6.1 and 6.2, every point is within 4e-7 N. The built-in default tyre is unchanged.

**Load transfer: a lifted inner wheel no longer creates load.** When an axle's inner wheel would go below zero, it was clipped at zero while the outer wheel kept gaining, so that axle carried more than its weight and the extra load counted as grip. A global search of the setup optimiser found it: it raised the CG to lift the inner front wheel and scored 0.07 g more. A lifted axle now carries exactly its weight on the outer wheel, and the roll moment it can no longer react goes to the other axle; the load-transfer output says which axles have lifted. Only setups that lift a wheel at the limit change. With this fixed, the setup optimiser's coarse search lands within 0.0006 g of the global optimum.

**Halfshaft fatigue: notched shafts were sized up to 2.4 % thin, found against Shigley.** The Goodman screen applied the fatigue notch factor (a spline root's 1.3 to 1.5) to the alternating stress only; Shigley's shaft equation (Eq. 7-8) applies it to the mean stress too. It now does by default (kf_mean; set it to 1 for the nominal-mean approach), and matches Eq. 7-8 exactly. A reversing 356/−201 N·m duty at Kf 1.3 now needs 26.3 mm, not 26.1; at Kf 1.5, 27.6 mm, not 27.4. Unnotched shafts are unchanged.

**Load transfer benchmarked against OpenSees.** Steady lateral load transfer (wheel loads and roll angle) now runs against an OpenSeesPy solve of the same roll-centre model on four cars, including an 80 mm front/rear roll-centre split: within 0.002 N. Nothing needed fixing.

**Lap time: braking zones started one step early, found by a benchmark against TUM's lap simulation.** The braking pass took each 1 m step's cornering load from the station after it, so the last step of every straight braked as if it were already in the corner, with almost no grip left for braking. The car reached corner speed one station early, and the benchmark lap read 0.75 % slow. Fixed, the lap is within 0.02 % of an independent integration and 0.14 % of TUM's published lap time simulation. Lap times come down slightly on every track with braking zones.

**Bolted joints: the unthreaded shank now counts, found by a published benchmark.** Against Shigley's worked M14 joint, the bolt read 13 % too soft: it was taken as its threaded stress area over the whole grip. For a partly threaded bolt that under-reads the joint constant, so the bolt's share of the external load (and its fatigue load) came out low. The bolt check has a new input, the unthreaded shank inside the grip (0, the old behaviour, means threaded through), and the bolt stiffness now matches Shigley's to 4 figures.

**Brake rotor through-thickness model: an error found by a published benchmark, fixed.** Against Ansys VM110 (a slab heated by convection on one face), the surface read 79 °F hot. The surface and centre nodes are half cells, and their conduction term lacked the factor 2 this needs, so the model created heat and doubled the surface-to-core gradient. The thermal-crack screen therefore read twice the real thermal stress: a stop it called elevated or high risk may now read lower. Rotor peak temperatures come down too (one FSAE endurance duty cycle: 891 °C to 717 °C, still over the grey-iron limit; gradient 42.5 °C to 21.4 °C). Fixed, the model is within 1 °F and 0.3 % of the exact solution of VM110. It still fails the limits registered against the manual's own targets (by 11.6 °F at one depth and 2.7 % on heat), which the manual calls graphical estimates; BENCHMARK.md gives both.

**Frame solver benchmarked against Ansys.** The 3D frame solver behind frame torsion and pickup stiffness now runs two of Ansys Mechanical APDL's published verification problems: VM18 (a curved bar in bending and torsion) within 0.044 %, and VM217 (a portal frame) within 0.007 % of the textbook targets, closer than Mechanical APDL's own published values.

**Rear corner: whole-car results no longer reuse the front corner.** The geometry editor has a Rear corner tab. Ticked, the rear axle gets its own pickup points, camber and toe (a copy of the front to start from), and the roll centre, camber gain, motion ratio and anti-squat of the rear axle come from them in load transfer, the setup optimiser, lap time, GGV, the braking lap and the Compliance tab's rear axle. Unticked, the rear reuses the front as before, and the editor says so. Saved projects carry the rear corner; older ones load with none.

**Compliance: the loaded pose now holds the damper length, and is benchmarked.** The compliant solve reacted the vertical load through the spring or damper but then pinned the lower ball joint at its unloaded height, so the upright could not heave as the links gave. A new benchmark against an independent solve and OpenSeesPy, both checked first against Ansys VM4, caught it: camber and contact-patch shift were 10 to 50 % off in three of four load cases, while toe matched. The loaded pose now holds the spring or damper at its unloaded length; toe and camber agree with the independent solve to 4e-7° and with OpenSees to 0.0027° (2.3 % at most). Corners without a spring still hold the ball joint height. The README and the app no longer say compliance cannot be modelled: the main kinematics and pickup loads assume rigid links, and the Compliance tab adds link, joint and pickup stiffness.

**Pickup points: front and rear no longer read as the front and rear suspension.** Feedback: it was hard to tell the front and rear suspension apart while setting up pickup points. "Front inner" and "rear inner" name the two chassis pickups of a wishbone, not the axle. They now read "forward chassis pickup" and "rearward chassis pickup", and the table says it is one corner (the example is the front-right), how to check the rear suspension, and that the whole-car results use this one corner for both axles.

## 1.7.12 (2026-11-23)

**ECU pin check: Performance Electronics' own check, added.** Performance Electronics confirmed that which function a digital output switches can be read from the tune only where the team has named it under Engine > Setup Digital Names, and that a name does not prove the relay is physically wired to that output. The pre-power-up checklist (on screen, in the text report and in the PDF) now ends with their recommended step: name every digital output, then switch each one from the Output Diagnostics window and confirm the relay wired to it clicks.

**Feature report: no more "&amp;" in verdicts.** Warning chips written as HTML reached the feature report with their entities raw, so a Kinematics report read "Pushrod &amp; rocker". Captured chip text is now unescaped.

## 1.7.11 (2026-11-22)

**Fixes from a real team geometry.** Unticking "Pushrod-actuated" right after editing a rocker point crashed the app (TypeError in the hardpoint editor): both callbacks fire in one rerun, the checkbox's first, and the point edit then found the rocker point switched off. A stale edit to a switched-off point is now ignored. The hardpoint importer read "Front" and "Rear" in names like "Upper Rear Inner" or "LCA rear pivot" as the front or rear axle, so a single-corner sheet was split in two and the rear pivots were left out of the corner offered for import. After an arm name (upper, lower, UCA, LCA, wishbone), front and rear now name the pivot; "Front Upper Outer" and "Rear Left Lower Outer" still tag the axle and corner.

## 1.7.10 (2026-11-22)

**ECU pin check reads harness-tool exports.** Wiring tables exported from harness design tools name the ECU connector by its size and the relays in words; the check now reads both. 'ECU 34-Pin.M06' is MAIN-6 and 'ECU 26-Pin.C14' is COMM-14, next to the existing 'ECU_MAIN.6' and 'Pin M-6'. A part's own connector pin, as in 'Coil #2.COIL1.2', is no longer read as a claim that the wire goes to Coil #1. Relays named 'Radiator Fan Relay #5.86' are followed like 'K5 - Fan.86', so a fan relay whose coil is fed from the injector relay's output is flagged in either style. A row that names the same pin twice is listed once. In a workbook, the relay check now reads From and To from each sheet's own header, so per-connector and per-splice sheets with other columns are not read as connections. Found on a second team harness, where the check had read 2 of 17 ECU pins.

## 1.7.9 (2026-11-22)

**Preview: the example car, not your car.** The five-minute preview still opens every tab, but on the example car only: every file upload and download is shown disabled, with a lock on its label and the reason on hover ("Uploading your own files needs a free account"). The preview offer, banner, one-minute warning and sign-up screen now say the same thing: seeing the checks is free and needs no account; running them on your own car (uploads, reports, saving) needs a free account. A second preview from a private window therefore only adds time with the example car. Signed-in users never see a lock; the lock is read per session.

## 1.7.8 (2026-11-21)

**ECU pin check: relay chains.** From a wiring table's From/To columns, the check now builds the nets and flags a relay coil fed from a relay that is itself switched by another relay (a fan relay K5 fed from the injector relay K2, which the main relay K1 switches): K5 can only switch while K2 is on. A coil fed from the main relay is ordinary design and is not flagged. Found by hand on a team's power harness, then made a check.

**Leftover names.** A named channel on an unwired pin now asks whether it is a missing wire or an unused name left over from a base tune, which is what the first one turned out to be.

## 1.7.7 (2026-11-21)

**ECU pin check: the feature report explains its tables.** The feature report does not capture on-screen captions, so the pin table's heading now says what "matches" means (the wiring table uses the pinout's name for the pin), and the checklist's heading says why it is there (which function an output switches is not readable from the tune). Also: `pin_rows` and `confirm_list` state their units (unitless).

## 1.7.6 (2026-11-21)

**ECU pin check: shorter heading.** The files table on screen is headed "Files checked"; the version and SHA-256 labels stay in the downloaded .txt and PDF reports.

**No stray 3-D chart in feature reports.** The harness 3-D loom on the Electronics (PCB) tab is drawn on request ("Show the 3-D loom"). Tab bodies render on every run, so the always-on view reached feature PDFs as "[figure not exported: (untitled chart) — 121 series]" whether or not anyone had looked at it. PDFs also leave out any chart that has no title, no labelled axes and no picture, since it tells a reader nothing; a named chart that cannot be drawn keeps its stand-in line.

## 1.7.5 (2026-11-21)

**ECU pin check: every wired pin, and what to confirm by eye.** The report (screen, .txt, PDF) lists every pin the wiring tables wire with the PE3-84XX pinout's function, what the tables say is on it, and the result (matches, matches tune name, mismatch, check, nothing to compare), so a team sees all of its pins checked, not only the problems. Which function an output switches is not readable from the tune, so each wired digital output gets a line to confirm in PE3Monitor (Tuning > Digital Outputs) before first power-up: a relay wired to an output nobody assigned, the fuel pump that never primed, is caught by looking there.

## 1.7.4 (2026-11-21)

**ECU pin check, the other direction.** An output the wiring tables drive that the tune has never named (a pump relay wired to DO10 while DO10 still carries its default name) is now flagged as a check: confirm in PE3Monitor that a function is assigned to it. This is the case where the pump function was never assigned to any output. Only names can be read, so it is a prompt, not proof the assignment is missing.

**Locating the output assignment.** `python -m suspension.ecu_pins --diff A.ped B.ped` lists every byte that differs between two saves of one tune (the save date excluded). Two copies that differ in one setting, such as the pump moved from one output to another, show where PE3 stores the assignment, which no published document describes.

## 1.7.3 (2026-11-21)

**ECU pin check scope, readable.** The scope note is one plain sentence (only the channel names were read, not the settings behind them; a match means names and wiring agree, not that the outputs behave correctly), and the checked files and their SHA-256 hashes are a table under "Files checked" instead of a run-on line. The feature report carries both: the scope under checks & verdicts, the files table under charts & tables.

## 1.7.2 (2026-11-21)

**ECU pin check report as PDF, and its scope in the feature report.** The ECU pin check panel downloads its report as a PDF next to the .txt, with the same findings, input hashes, version and caveat. The panel now states the check's scope (names only, not the output settings behind them) and the input hashes as a warning, so the Electronics (PCB) feature report carries them next to the findings instead of green ticks alone.

**Screen confirmations are no longer reported as checks.** "Saved — it's in this feature's report now." and the PCB tab's "Board footprint locked in" (shown for the default 80 × 60 mm before anyone entered a board) reached feature reports as ticked checks. Neither is a finding, and the capture layer now skips both.

## 1.7.1 (2026-11-21)

**ECU pin check in the app.** The Electronics (PCB) tab has an ECU pin check panel: upload a PE3 `.ped` tune and one or more wiring tables (.xlsx or .csv), see each finding, and download the report. Uploads are read in memory for the check and are not saved to the project. The report now starts with the KinematiK version and the SHA-256 of every input file, so it states exactly which files it ran on.

## 1.7.0 (2026-11-21)

**ECU pin check for PE3 tunes.** `python -m suspension.ecu_pins TUNE.ped WIRING.xlsx [MORE.csv ...]` reads the channel names a PE3 `.ped` tune stores ("Fan" on Digital Output #1, "MPH" on Digital Input #2), maps each to its pin with Performance Electronics' published PE3-84XX pinout, finds every ECU pin the wiring tables reference (`ECU_MAIN.6`, `Pin M-6`), and reports a named channel whose pin no table wires, a table that puts the wrong output, coil or injector number on a pin, a pin the ECU does not have, and a name that shares no word with the table rows for its pin. Only the names are read: the settings behind them (thresholds, priming, input modes) are binary fields it does not decode, so a match shows consistent naming and wiring, not behaviour. Tested on synthetic tunes laid out like PE3Monitor V5.7 files (`tests/test_ecu_pins.py`).

**Judge summary ends at section 5.** The questions a judge is likely to ask (with the team's answers) and what the pre-validation does not cover are now a separate design-review notes report, with its own Markdown and PDF downloads, following Dan Jones's review over several drafts, which also shaped the target cascade, the iteration history and the team-stated weighting.

**Checked against commercial FE tools' published results.** Bracket FoS root bending is checked against the published verification results of four commercial tools (Ansys, MSC Nastran, Creo Simulate, Autodesk Inventor Nastran) and MorphMesh against three (Ansys, Autodesk Inventor Nastran, Abaqus), on Ansys VM16, Creo mvss003, Nastran problems 2.9 and 2.34, Ansys VM184 and Abaqus benchmark 2.3.5 (MacNeal & Harder's straight cantilever). Every limit was registered before the run.

**Bracket and MorphMesh benchmarks, three tools each.** Bracket FoS root bending is checked against three independent 3D finite-element models (scikit-fem, SfePy, OpenSees): within 0.02 % (width average) and 2.2 % (peak) away from the root in all three; at a fully fixed root all three put the stress above the hand value, so a root-critical tab still needs FEA, and the benchmark says so. MorphMesh's plane-stress kernel is checked against beam theory (axial, Timoshenko deflection, bending stress, converging with the mesh) and against the same strip in scikit-fem, SfePy and OpenSees. Limits for every run were registered before it.

**Your own load cases.** The link screen takes the team's own contact-patch load cases (one per line: name, Fx, Fy, Fz, Mz, in N and N·m, KinematiK's corner frame), so the link forces, factors of safety and the pickup-loads CSV can be compared case for case with another tool's, such as an Adams Car load set. A line that does not parse is named and the case is not silently dropped; blank keeps the five generic cases.

**Pickup loads for a chassis model.** The InverseGenesis link screen downloads as a CSV: every load case and link, the inboard and outboard pickup in KinematiK's corner frame, the axial force, and the force each link puts on the chassis at its inboard pickup, so a chassis model or optimiser can read the loads directly. Pushrod and damper loads stay in the report's spring and damper section.

**Judge summary: every target traced.** 'Where the targets came from' now has a row for every declared target, not only the three the tool derives: the team's one-line statement of the requirement it follows from (a box per target in the panel, saved with the reasons), or 'Team to state' with what usually sets that kind of target, so a judge sees which targets are traced one level up the V and which are not.

**Writing is not a design change.** Editing the team name, a judge-summary reason or answer, or the 'Why did you run this?' note no longer appears as an input edit in 'How the design got here' or in the rationale prompt's 'I changed…'.

**Bring-up sheet: where to look, by symptom.** After a team's first sheet: the same close pairs grouped by what the bench shows. A rail that reads shorted lists the places on that rail, tightest gap first; a part or signal that misbehaves lists its neighbouring pins, which the rail checks can't catch. Exposed pads are found (four times the median pad on a part of five or more pads) and named as the two nets to measure, not as pins to probe. A bridge across an inductor's own terminals now ranks last (it only bypasses the part) and stays out of the symptom view. The hit-list says what it ranks: the damage a bridge would do, then the gap, not how likely a bridge is.

**Judge summary: one level up the V.** After feedback from an FS design judge: the summary now shows where each target came from (design lateral acceleration from the tyre's friction, camber gain from the tyre's optimum camber and the body roll, the anti-dive floor from the ride frequency and jounce budget, each marked when it rests on a tool default), how the trade-offs were weighted (in the team's words, or 'Team to state'), and how the design got here (every run of the session and every input edit). A second level up: where the car-level requirements behind those targets came from (the tyre, ride frequency and design accelerations, from the team's top-level objectives), in the team's words or 'Team to state'.

**MathWorks' quarter-car K&C rig (Simscape Vehicle Templates), with MathWorks' own metric definitions.**
- Everything the rig measures directly passes on both corners. Caster, KPI and trail fail on both, scrub on the rear: they are MathWorks' estimates from the steering test. KinematiK reproduces the steering test itself to 2e-7° of toe and 4e-5 mm, and MathWorks' formulas applied to KinematiK's motion give back the rig's caster, hub offsets and trail. MathWorks' trail formula appears to add the hub offset where the geometry subtracts it. The fails are kept. Runs 1 and 2 were not of these corners (the rig reloads its own corner on load); disclosed in the README.
- Camber in steer has two definitions in use: KinematiK and Lotus print the front-view projection, MathWorks' rig measures the ISO 8855 inclination; 0.06° apart at 12° of steer. New `camber_inclination(camber, toe)` gives the inclination. Making it the default was tried and reverted: it broke the Lotus steer-camber match (0.05° → 0.77°) and the recorded designs built on the projection.

**Benchmarks on geometry nobody chose, and on another tool's definitions.**
- 500 random corners against Project Chrono: every measure within 0.000025° and 0.00013 mm.
- Fixed, found by that benchmark: the rocker solve failed where a sweep crossed the static rocker angle (a ~1e-17 rad seed made MINPACK's relative finite-difference step noise), so some valid corners showed as unsolvable in the damper-length and motion-ratio sweeps. No wrong number was ever printed; a failed solve returned "not solved" or NaN.
- Two published Lotus SHARK studies: camber and toe pass; caster, KPI, damper ratio and one paper's +30 mm values fail, kept as fails. Chrono solves the published hardpoints as KinematiK does, so the misses are rows where the papers' tables don't follow from their own hardpoints.

**Geometry and steering benchmarks: MATLAB Simscape Multibody as a third tool.**
- `kk_bench_simscape(root, 'geometry')` builds both corners in Simscape Multibody (KinematicsSolver) and writes the contact-patch path, scrub, trail and damper length over ±25 mm and toe and camber over ±30 mm of rack. R2025b passes every limit set before the run: paths and lengths within 3e-5 mm, toe and camber within 2e-6°, lock and Ackermann as Chrono.

**Where the link loads go: brackets, upright, hub bearings, fatigue.**
- A new InverseGenesis section screens the parts the links load, on the same load cases: the upright's joint loads per case (checked for equilibrium with the tyre load; the FEA load set), its arms as cantilevers, the hub bearings (ISO 76 static), the pickup brackets at each link's worst force, link-weld fatigue (IIW FAT, slope 3, at a declared design life) and rod-end shank fatigue (VDI 2230).
- Where a part is not declared it shows what the part needs (section modulus, bearing C0) instead of a factor. The tool's example bracket is labelled as such.
- The judge summary gets a "Where the link loads go" table; every part not declared or below its factor becomes a judge question; section 7 narrows to what the screen still leaves to FEA and logged loads.

**Mechanical trail is where the kingpin axis meets the road.**
- The review's steering-effort section took trail as tyre radius × tan(caster), which holds only when the kingpin axis passes through the wheel centre in side view. It now uses the corner's own kingpin axis on the road plane (the value the search bounds already used, and the one Adams View and Project Chrono now benchmark). On front_v11_final: 12.67 mm, not 14.57; the ratio the torque target needs falls from 8.79 to 8.37.

**Judge summary: the design argued the way the Design Event scores it.**
- A new "Judge summary" panel under the InverseGenesis review builds a separate document structured to the FS design judging score sheet (area B: specifications, use of design tools and analysis, load cases and load path, safety), plus "why this design, and from what alternatives".
- For each decision (camber, roll centre, bump steer, anti-dive, steering, ride, loads, safety) it prints the target, the result and the evidence from the analysis, and the team's own reason, alternatives and trade-off. A reason the team has not written prints as "Team to state" with the question a judge will ask; the tool never writes one.
- Every red or amber check, self-graded range, thin margin and default input becomes a question a judge will ask, with a space for the team's answer. Answers follow their question when the numbers change.
- The reasons save to and load from a .json file. Markdown and PDF downloads, with the camber, toe and roll-centre curves drawn against their target bands.
- The panel adds nothing to the feature report, which stays the appendix.
- Judge summary, second pass: a section 7 on what the pre-validation does not cover (whole car, tyre model, bracket/upright/chassis strength and flexibility, fatigue, any check not evaluated); the load path stated; where the design's own load cases differ from the generic screening cases, both are named; benchmark claims quoted from BENCHMARK.md; thin margins carry their units; factors of safety at full precision.
- `test_perf`: the disabled-timer bound is now a ratio to a same-runner baseline, so a loaded CI runner no longer fails it.

**InverseGenesis feature report: only what was designed.**
- A manifest that is loaded but not run reports nothing. Before, its recorded verdict was printed above tables computed from the form's seed geometry.
- The example link (4799 N, 485 mm) and the example bracket are left out of the report until they are replaced with the team's own values. The bracket check is in the design review, as not available until then.
- Every table has a heading, and tables are told apart by it. Before, a table was known by its shape, so a 15-row motion-ratio table replaced the 15-row kinematics table.
- What was recorded for one run is dropped when another run, or the seed, is being reported, and when a declaration the analysis reads changes: a warning that had been cleared stayed in the report.
- The seed geometry is flagged as such; the steering table names the declared tyre aligning moment.

**InverseGenesis on the hosted app.**
- ⏩ Load the recorded result: a manifest's recorded result in seconds. Every recorded candidate is placed at its recorded coordinates and its curves, fits and solved properties are recomputed with this build and checked against the record; build yields are the recorded ones, and the result says they were not re-sampled (`GenesisManifest.replay()`).
- On the hosted app the form opens as a quick search: 1 start (the seed geometry) and N = 500 sampled builds, seconds instead of 20 minutes or more. Each random start after the first is drawn until it clears every declared wall, which was the cost: 2 starts took 220 s on front_v11_final, 1 start 5 s with the same winner. A result below 6 starts or N = 2000 says what it left out and how precise its yield is.
- Fixed: 🧬 Generate crashed after a run (the RC-height field shadowed the report module).
- Fixed: a loaded or generated result could leave the feature report empty ("Nothing captured yet"). Capture waited for a tab-open signal that can be missing on the hosted app; a result the user made in the tab now counts as that signal, and a capture pause left set by an interrupted run is cleared before any tab renders.
- The manifest panel no longer says a run takes a few minutes: the published ones take 20 minutes or more.

**A manifest is reviewed with the car it declared.**
- Loading or running a manifest sets section 5 to the car it declares (mass, CG, wheelbase, track, brake bias, link tube and material, steering torque target), and the review takes the manifest's own bounds as its ranges (anti-dive, KPI, scrub, caster). On front_v11_final the review read the default car and a generic range: anti-dive 68.9 % passed the search's bound and 57.8 % failed the review, for one geometry.
- What a manifest declares that section 5 cannot hold (per-link tubes, the steering rack) is listed in the report, with which way it moves the numbers.
- Anti-dive in the analysis is the kinematic core's virtual-work form, the one the search uses; the side-view-IC tangent form is kept as `anti_dive_svic_pct` for the paper's Table 12, 1 point higher.
- The replay caveat appears once in the report.
- The kinematics table labels anti-dive as the contact-patch path (virtual work) form and lists the side-view-IC tangent form beside it, so tan × L/h × bias of the table's own row reproduces a number in the table.
- "Red is a prompt" names only the checks still on generic ranges, not those the manifest set.
- InverseGenesis starts its report afresh on every render: a line an earlier run drew and this one does not (after an input change, or an app update in a live session) no longer stays in the report.

**The report answers a design judge's first questions.**
- Inputs table: every section-5 input the review reads, with its source (manifest, entered, or the tool's default), and a count of the defaults the ride, roll-stiffness, loaded-camber and steering numbers rest on.
- A bound the manifest set itself is flagged when the delivered value is outside the generic range for that check (front_v11_final: anti-dive 68.9 % inside its own 63.6–70, outside 0–50), with a request for the reason.
- Result caveats: a build yield priced against a shop preset is not a measurement; a search that returned one candidate compared it with nothing; a winner that did not move was verified, not generated.
- Wheel envelope: the line states the distance to the rim and tire and the gap required (3.49 mm, 3 mm required), where it printed only the 0.49 mm margin; a small gap with no running clearance declared is a warning.
- Links are screened with their own tubes when the manifest sizes them individually (strength, stretch and compliance): front_v11_final's weakest link is 3.47, not 2.16 with one thin tube for all.
- A motion ratio that falls in bump is a warning and a review row. The steering table shows the effort from trail alone beside the total with the declared aligning moments. The compliance section names the case that takes the toe band. The rocker axis is labelled a unit vector.

- Second reading as a judge: every result table is named, the hardpoints with their frame and units; a bound prints as "63.6 … 70" or "≥ 2", where the report cut the old label off before the number; the steering table gives the declared rack's own ratio and the steering-wheel torque at it; the report says the manifest's own load cases and pickup flexibility are why its link factor and compliance steer differ from the review's; the scope of the analysis is stated; one candidate is no longer described as "the most buildable".
- The build stamp in report headers covers streamlit_app.py and every source file under ui/, suspension/ and powertrain/. It hashed streamlit_app.py alone and did not change across six updates to the other two.

- Third reading as a judge: each review row names the tool's defaults it rests on (static clearance and the wheelbase margin were green from default axle stations and ground plane); bounded properties with little margin are named, since the build yield prices the curves only (caster 0.006° from its bound); ride frequencies say the tyre is not in series.
- The report no longer cuts text: table cells up to 400 characters (was 60, which halved every "why it matters"), findings up to 1000 (was 400, and a longer one was dropped without a trace), 16 columns (was 12). In the PDF a column is never narrower than its longest word, so no number is split across lines, and the review's status is printed in words (FAIL, WATCH, PASS, N/A) beside the icon, which the PDF font cannot draw.

**Design review.**
- A value outside its range is red. Amber now means inside the range but within 10 % of a limit.
- Bump steer limit 0.002 deg/mm (was 0.01), so it agrees with the 0.1 deg toe-change limit over ±25 mm: one curve could pass one and fail the other.
- New checks: wheel-rate spread over travel (25 %) and the bracket factor of safety.


## 1.6.0 (2026-11-15)

**Link loads benchmarked against three multibody solvers.**
- Member forces (wishbone legs, tie rod, pushrod) on front_v11_final, rear_v11_final and front_v11_joints50 under four load cases, against limits registered before any run (0.5 N + 0.1 %).
- Adams View 2026.1: within 8.8e-4 N. MATLAB Simscape Multibody R2025b and Project Chrono 9.0.1: within 4.6e-7 N. An independent displacement-method solve: within 0.017 N.
- Lotus: no licence; the Arevalo et al. (2018) member forces were checked and do not balance their own geometry, so they are not used. MotionSolve and ARD are registered, not run.

**Direct-acting dampers.**
- InverseGenesis and InverseGenesis-FullCar let each corner use a rocker assembly or a direct-acting damper (on the lower or upper wishbone or the upright).
- The motion ratio comes from the damper's own length change, and the damper force enters the member-force solve; both checked against virtual work on all three mounting bodies.
- Benchmarked on two corners: damper length over ±25 mm and member forces agree with Adams View (9.2e-5 mm, 1.0e-3 N), MATLAB Simscape Multibody and Project Chrono, against limits set before the runs.

**Electrics: loads typed once.**
- Each subsystem's peak current, voltage and power draw are entered in the electrics module (PCB Doctor, "Subsystem loads") and written straight into the integration ledger.
- Power is filled as V × I when left blank.
- Every power net matched to that subsystem takes the declared current and voltage.
- No more typing them in the Integration tab first.

**PCB Doctor: large pours and recommended vias.**
- *Large pours:* a "Solve large pours (much slower)" switch solves planes up to 3 million cells. It says before it starts that it takes minutes per pour.
- *Recommended vias:* where a via is the bottleneck, the Doctor proposes stitching vias of the net's own size beside the existing one, joined on every layer and clear of other copper.
  - None is written unless the engineer ticks it.
  - Picked vias are verified like every other fix.
  - KiCad files only; on Altium they are a recommendation to place by hand.

**Electrical: sheet-solve net resistance, pour grid check, empty pours.**
- Net resistance is refined by a 2-D sheet solve between the worst pad pair. Held out on 100 new KiCad 9 nets: 92 of 92 refined nets within 2 %.
- The brown-out bound is the larger of the 1-D bound and the sheet-solve value, so it only gets stricter.
- The pour estimate checks its own grid and marks each result converged or not.
- A pour KiCad filled and left empty is no longer counted as copper or as a connection.
- Published as found: the pour estimate read low on 6 of 50 held-out nets before these fixes.

**Brown-out check on pour nets (correction).** It called the tracked-pads figure conservative; it was not, since a
load fed through the pour was never checked. It now solves the pour and says when a pour was too large to check.

**More untrusted inputs.** Track paths, GPS, cone maps, speed traces, `.tir` files, tire coefficients, tire test
data, spring bench logs, part meshes and uploaded JSON now refuse `nan`/`inf` values instead of returning `nan`
results.

**Untrusted inputs.** Fuzzing the upload parsers with damaged files found and fixed:
- Board files: three crashes; `inf`/`nan` track widths accepted.
- Aero map CSV, run log, dyno CSV, STEP tube import, manifests: `nan`/`inf` accepted into the model, or a raw traceback instead of a message.
- Zip uploads: no limit on unpacked size (decompression bomb).

**Project hygiene.** GitHub Actions pinned by commit, read-only tokens, job timeouts, Dependabot, OpenSSF Scorecard,
pre-commit. One release number (1.5.0) across packaging, citation and changelog. README clone command and Python
version corrected.

**Electrical benchmark: native Altium, KiCad 9, pours round 3.**
- Six boards designed in Altium: 30 of 30 counts equal Altium Designer 26.11.1.
- Four KiCad 8/9 team boards read exactly as KiCad 9.0.3 reads them.
- Held-out net resistance on those boards: 70 of 95 within 2 %, all within 10 %. Short pad-to-pad nets miss.
- The pour estimate now reads KiCad custom pads and KiCad 5 pour strokes. Held out on 19 converged nets: 19 of 19 within 2 %.
- The KiCad 9 export kit is fixed for KiCad 9's API.

**Prediction ledger: KinematiK against real cars.** KinematiK now predicts official Formula Student skidpad and
75 m acceleration times from each team's own published car data (formulastudent.de team pages). It seals the
predictions with a SHA-256 fingerprint of the code that made them, then scores them against the organizers' timing.
Every input is labelled published, rule or assumed. Unknowns use KinematiK's own defaults, the same for every car,
never tuned to results. A record says whether it is **blind** (sealed before the event) or a **hindcast** (results
already public). First entries, both hindcasts:
- FSG 2026, 25 cars. Skidpad: mean absolute error 9.7 %, bias −9.7 % (optimistic), rank correlation 0.45.
  Acceleration: mean absolute error 7.7 %, median 5.0 %, 13 of 25 within 5 %. Two misses trace to published rpm and
  ratio data that contradict the official times.
- TU Delft DUT12 at FSG 2012, the case in Doyle et al. (2019), SAE 2019-01-0163. Predicted 3.267 s against an
  official 3.454 s (−5.4 %); the paper's simulator gave 3.494 s with the team's own parameter estimates.

The blind entry for FSG 2027 is the next step. `suspension/ledger.py`, `scripts/ledger.py`, `benchmarks/ledger/`,
`docs/PREDICTION_LEDGER.md`, `tests/test_ledger.py` (100 % statement and branch coverage of the ledger).

**Prediction ledger protocol v2.** It keeps v1's physics and adds five fixed rules, fitted on one competition and
tested on another:
- shared time factors, with skidpad grouped by tire compound;
- published values that contradict themselves set aside;
- the published compound and metric tire sizes used;
- a team's previous-year record, shrunk halfway, on skidpad;
- the skidpad path radius set from the car's own track.

Aero is not used, because teams' aero entries proved unreliable. FSG 2025 was added: 21 cars with official results.
- Skidpad, fit on 2025 and predict 2026: mean absolute error 9.7 % → 3.2 %, 18 of 22 within 5 %. The reverse
  direction: 8.7 % → 4.2 %.
- Acceleration does not carry across years. The factor was 1.106 from 2025 and 1.037 from 2026. The forward error
  is 7.7 % → 6.8 %, but 6 of 25 cars are within 5 %, against 13 under v1.

A challenger is registered but not adopted: acceleration calibrated to the fastest quarter of the field. Forward, it
gives 18 of 25 within 5 % (mean error 4.5 %); reverse, it is unchanged at 7 of 18. It was proposed after the 2026
test had been seen, so v2 keeps the median.
`benchmarks/ledger/protocol-v2/CALIBRATION.json` (v2) and `CALIBRATION_challenger.json` are both frozen, fitted on
both years, for the blind FSG 2027 test, which decides between them.

**Registered tests on unseen data.** `protocol-v2/REGISTRATION.md` fixed the calibrations, tests and decision rule
before any of this data was downloaded. FSG 2023 and 2024 were added: 38 cars, with specs from the team pages and
official skidpad, acceleration and autocross results. Autocross results were added for 2025 and 2026 too.
- Frozen v2 on 2023 and 2024: skidpad 4.8 % mean error (17 of 26 within 5 %), acceleration 7.1 % (17 of 29).
- The registered challenger lost (7.7 %, 14 of 29), so v2 stands.
- The skidpad factor fitted on each year alone stays within 1.121–1.157 over four years. It maps to effective grip:
  the model holds 1.69 g, and the official times imply 1.3 g as driven.
- Autocross relative pace from public specs does not beat a spec-blind baseline (rank correlation −0.59 to 0.72).
  This is reported as a negative result.

`suspension/ledger_pace.py`, `scripts/ledger_v2.py registered`, `tests/test_ledger_pace.py` (100 % statement and
branch coverage).

**Blind test on a team's own car.** `scripts/team_test.py` takes a team's car and two or more setups. It seals the
predictions for skidpad, acceleration, a test-course lap and lateral limit, plus every A vs B difference, before
the test day. After the test it scores the absolute error and whether each predicted change had the right
direction and size, with measured ties within the team's stated noise left out. With the car's hardpoints, it also predicts
camber and toe against wheel travel and scores them in degrees against a tolerance set before the test. That is
a garage measurement with an angle gauge, with no rig needed. Private tire and hardpoint files are recorded by
hash only. `team_test.py tolerance` sets the camber and toe pass band before the test. It moves every
hardpoint at random by the stated measuring error, then combines the result with the angle gauge's accuracy.
`benchmarks/team-test/RC_LINKAGE.md` runs the suspension test on a physical RC or home-built corner, without a
team. VALIDATION.md gains an "Independent feedback" section quoting public comments exactly, marked as statements,
not tests. How-to in `benchmarks/team-test/README.md`; `suspension/team_test.py`, `tests/test_team_test.py`
(100 % statement and branch coverage).
`suspension/ledger_v2.py`, `scripts/ledger_v2.py`, `tests/test_ledger_v2.py` (100 % statement and branch coverage).



**Same cars, other organizers.** Registered before any prediction was computed: the ledger now predicts FS Czech
2025/2026 and FS Italy 2025/2026 from the same teams' FSG car data, with calibration fitted on the other FSG year.
Skidpad 4.6 % mean error, 17 of 26 within 5 % (FS Czech 3.6 % and 4.8 %); acceleration 9.5 %, 13 of 26. FS Italy
runs faster than FSG on both events (3–4 cars). `scripts/ledger_v2.py other-events`, `benchmarks/ledger/other-events/`.

**Reproduce it yourself.** The `reproduce` workflow gains a ledger job. It checks every sealed record and frozen
calibration (`ledger_v2.py verify-all`), re-runs the registered tests, and fails if any published number changes.
It is byte-identical on the locked versions. `notebooks/reproduce.ipynb` runs the powertrain and suspension
benchmarks and the ledger checks in Google Colab, with nothing to install.

**Break it.** `CHALLENGE.md` is a standing challenge. Confirmed breaks, wrong results or claims that don't
reproduce are credited by name, along with independent reproductions, successful or not. New issue template:
"I reproduced it / I couldn't".


**Electrical benchmark: KiCad, SPICE and a field solver.** The limits were set before the runs
(`docs/ELECTRICAL_BENCHMARK_PLAN.md`; results in `docs/ELECTRICAL_BENCHMARK.md`).
- KiCad 7: the PCB Doctor reads all 14 KiCad demo boards exactly as KiCad does.
- ngspice: precharge and the pack along a lap match within 0.001 %.
- Net resistance on real boards against SPICE missed the 2 % limit and read low by up to 98.5 %. Four flaws were
  fixed:
  - the 10 mΩ component-body bridge now applies only to two-terminal parts;
  - a surface pad now joins a via on its own layer;
  - a track ending on a via no longer bypasses the barrel resistance;
  - a pad now catches only copper that overlaps its real outline, not a circle of half its longest side.
  The result is 72.5 % of nets within 2 % and 91.8 % within 10 %, still short of the limit.
- Round 3, net resistance against a 2-D solve of the copper. Before, KinematiK read a median 10.7 % high. Fixed on
  KiCad's demo boards only:
  - track on pads, via rings and wider track no longer counts as track;
  - an exact grounded solve replaces numpy's pseudo-inverse, which lost up to 25 % on long nets;
  - arc chords are no longer welded shut;
  - same-numbered pads are separate copper.
  Then it was checked once on 395 held-out nets from team boards: 87.8 % within 2 %, 98.2 % within 5 %, median
  −0.4 %, worst −11.2 % / +18.0 %. The brown-out check now uses 1.15 × the resistance.
  `benchmarks/electrical/nets_round3.json`.
- Pads with copper offset from the drill are read, and vias without a drill take the net-class or board default.
- The 2-D reference was corrected (it read thin diagonal tracks up to 8 % high). Against it, on 142 held-out team
  nets: 87.3 % within 2 %, 97.9 % within 5 %, worst low −3.1 %. Fixes: near-pad track ends no longer short arcs; a
  pad is touched across the track's whole width. Brown-out margin 1.10.
- Altium Designer 26.11.1: the binary reader read phantom pads and dropped padless components (both fixed); counts
  now equal Altium's. Altium's impedance calculator: 21 of 21 within limits.
- Trace heating checked against NBS Report 4283 (1956): ampacity is now IPC-2221 × 0.975, and inner layers are rated
  like outer layers (IPC-2152).
- `suspension/pcb_pour.py`: a with-pour resistance estimate (informational; conservative on held-out boards).
- The reference script writes atlc's BMP itself (no Pillow import).
- atlc field solver: the IPC-2141 microstrip formula missed by up to 8.3 %. It is replaced by Hammerstad–Jensen
  (what KiCad's calculator uses), which passed 10 of 10 unseen geometries within 3.4 %.
`scripts/electrical_reference.py`, `benchmarks/electrical/`, `tests/test_electrical_benchmark.py`.

## 1.5.0 (2026-11-06)

**A first visit that tells you what to do.** The car's inputs moved out of the sidebar into the tabs that use them;
the sidebar now carries your mission briefing (unlocked by picking your subteam, one step at a time, with a PDF
download) and shows what each of your edits did to the car, with undo; and a 💬 Guide answers "where is…" and "what
is…" questions from KinematiK's own docs. Details below.

**The car's inputs now live in the tabs that use them.** New users could not tell what the sidebar wanted: three
look-alike "⚙️" sections, a jargon banner, and nothing saying what was required. The inputs moved to where they are
used: ✏️ Edit suspension geometry at the top of 📐 Kinematics; 🔩 Springs & anti-roll bars in Roll & Load Transfer and
Setup Optimiser; 🚗 Car basics (mass, CG height, weight split) in Roll & Load Transfer, Setup Optimiser, Brakes, Track
Testing and Weight & Handover. Each section's title shows its current values. There is still one stored value per
input: every copy is drawn from it and writes back to it, so a change in one tab shows in all of them on the same run,
and the shown units follow the units switch. The sidebar keeps the units and a read-only "Your car" card with the
current values and which tab edits each. The geometry editor is a table (point, x, y, z) with tabs for pickup points,
static camber & toe, pushrod & rocker, and import; plain names replace jargon ("Suspension type", "Starting
geometry", "Set roll stiffness from: my spring rates (recommended) / a roll stiffness I type in"), and inputs carry
short help. If the solve fails, the geometry editor appears with the error so a bad point can still be fixed. "Apply
to sidebar" in Setup Optimiser is now "Apply to the car". No values, defaults or results change. `streamlit_app.py`.

**The mission briefing lives in the sidebar, unlocked by your subteam.** Picking a subteam now goes straight into
the tools; the landing page no longer stops for the briefing questions. Until a subteam is picked, the sidebar shows
one banner: "🔒 Click your subsystem to get a mission briefing, so you know what you need." Once picked, the banner
gives way to the questions (what you're here for, your goal, your level, anything specific) and **⚡ Build my
mission**. With a briefing, the sidebar adds **⬇ Download full briefing (PDF)** (the same document as the page's
briefing, made once per briefing) and **Change my answers**. The page's 🧭 panel lost its corner "Get my mission
briefing" button (the sidebar does that now), and its "Retake the questionnaire" is now "Change my answers".

**Your mission briefing, one step at a time, in the sidebar.** The "N of 7 inputs are yours" checklist confused
people, so the sidebar now carries the mission briefing instead, kept small: the goal, a progress bar, the current
tool with one plain line on why and where it is (📍 path), the next two tools by name and "+ N more". **✓ Done, next**
moves on and **↶** goes back; progress resets when the briefing is rebuilt. Without a briefing it shows one line and
a **🧭 Get my mission** button. The full briefing stays in the page's 🧭 panel. "Recent changes · what they did"
now appears only after the first edit (an empty box only confused people). The checklist code is removed from
`suspension/ripple.py`.

**The sidebar shows what your edits did, with undo.** The "Your car" card only repeated numbers that live in the
tabs. The sidebar now answers two questions instead:
- *Are these results about my car?* "2 of 7 inputs are yours" with a progress bar, the next input still on its example
  value and where to set it, and a "✓ Our CG height is the same" button for when the example value is right.
- *What did my last edit do?* Every edit becomes an entry: what changed (e.g. "Front spring 35.0 → 45.0 N/mm") and
  how the roll gradient, front share of load transfer and front roll center moved, with a plain note ("▲ toward
  understeer"). Slider drags merge into one entry. **↶** undoes an entry: only the inputs it changed go back, so later
  edits stay. If an edit makes the solve fail, the panel still shows, so its undo can take the bad edit back.
The bookkeeping is in `suspension/ripple.py` (pure Python, 100% statement and branch coverage in
`tests/test_ripple.py`). The 💬 Guide bubble also sits higher, clear of Streamlit Community Cloud's "Manage app"
button, and knows "how do I undo a change?".

**Fixed: switching the starting geometry back did not restore the points.** `apply_preset` copied the hardpoint
dictionary but not the point lists inside it, so "Example, lower roll center" or "Example, more anti-dive" rewrote
the stored pickup points, and choosing "Example front corner" again kept them. Each point is now copied first.

**💬 KinematiK Guide: ask a question, get an answer.** A chat bubble (bottom right, on every page from the first)
opens a small chat. Ask where something is ("where do I change the mass?"), what a term means ("what is bump
steer?"), what a tab is for, or what to open first, and it answers in chat style, with the live car values filled in,
where to find the tab, and follow-up questions to tap. It is not an AI and says so when asked: `suspension/helpdesk.py`
matches the question against a fixed knowledge base (a hand-written FAQ plus entries made from the mission briefing's
own per-tab copy and role goals) with rarity-weighted keywords, FSAE synonyms (RC, ARB, KPI, British spellings) and
typo tolerance, and returns the prewritten answer. When nothing fits, or two answers fit equally, it offers the
closest questions instead of guessing. Nothing you type leaves the page. `tests/test_helpdesk.py` (100% statement
and branch coverage) checks 29 real phrasings, the honesty answer, the no-guess behavior, and that every tab and
follow-up it points to exists in the app.

**Fixed: Reset and Import did not update the point inputs.** Both dropped the inputs' stored values and reran, but the
browser sent the old values straight back, so the boxes kept showing (and re-applying) the old points. The inputs are
now drawn from the stored points on every run. Checked in a real browser: an edited point returns to the example on
Reset, and an imported file replaces an edited point (metric and US units).

**One preview per browser.** The five-minute preview used to be once per browser session, so a reload started a new
one. Its start time is now kept in the browser (a `kinematik_preview` cookie and the same value in local storage), and
every new session from that browser picks the same clock back up: a reload or a new tab continues the one five minutes,
and once they are over the sign-up screen stays. If only the cookie is cleared, local storage puts it back and the page
reloads once. Only clearing the site's cookies and stored data, or a private window, gives a new preview. No IP address
or fingerprint is used, so teammates on one network each keep their own. A cookie that is garbled or in the future
counts as a spent preview. `suspension/preview.py`, `suspension/auth_ui.py`, `tests/test_preview.py`, PRIVACY.md.

**Fixed: the preview restarted on every refresh.** The script that writes the preview's start to the browser ran in a
zero-height `st.iframe`, which current Streamlit refuses (`StreamlitInvalidHeightError`); the error was swallowed, so
nothing was written and a refresh, a new tab or an expired preview offered a fresh one. It now runs at 1 px (with
`components.html` where `st.iframe` is missing), and a failure is logged. Checked in a real browser: a refresh and a
new tab continue the same clock, an expired preview stays expired, clearing only the cookies does not reset it, and
only clearing the cookies and the site's stored data offers a new preview. The tests' stand-in for Streamlit now
enforces its height rule, so the old bug fails them.


## 1.4.0 (2026-11-05)

**The powertrain is benchmarked against four independent references.** The EV and combustion logic was checked
against NREL FASTSim 3.1.0 with identical inputs (20 of 20 vehicle-cycle cases, worst energy difference 0.04 %, and a
sixth car never used before within 0.04 %), five published GT-SUITE studies (41 of 44 results within 5 %), MathWorks'
Simscape Formula Student model in seven cases sealed on GitHub before they ran (28 of 39 metrics within 3 %; energy,
current, voltage, pack resistance and the 75 m launch 28 of 29), and measured data from Argonne National Laboratory's
dyno and a Formula Student team's race telemetry (energy 3.7 % and fuel 3.8 % on average, launch within 1 %, pack
voltage sag 3.7 %). `docs/POWERTRAIN_VALIDATION.md`, `docs/FASTSIM_BENCHMARK.md`, `docs/GT_SUITE_BENCHMARK.md` and
`docs/POWERTRAIN_BENCHMARK_PLAN.md` hold the results, the protocol and every miss; the scripts and their tests rerun
each number.

**Powertrain physics.** `ev_electrical_check.traction_power_w` takes a motor efficiency map over speed and torque
(`MotorEfficiencyMap`), tire rolling resistance under load and speed, cornering drag and toe scrub (`TireLosses`, read
from a Magic Formula `.tir` file) and downforce on the tires. `pack_along_lap` follows the open-circuit voltage down
with the state of charge, takes a resistance table over charge and temperature, and heats the pack by I²R;
`pack_temperature_along` gives the pack temperature along a lap. `laptime.Powertrain.rot_mass_factor` counts rotating
inertia in acceleration and braking. `ice_powertrain.PowerEfficiencyMap` reads an engine efficiency map with an
idle-fuel floor, and `fuel_for_lap` takes an auxiliary load. Fitness-for-use bars (the error a design decision can
carry) are reported beside the 3 % research bar, with an under-predicted current flagged as unsafe.

**Wrong inputs are caught where they enter.** `suspension/plausibility.py` compares every powertrain input with the
range real vehicles of its class fall in (a general class and a Formula Student class), and cross-checks inputs that
must agree: the declared motor torque and top speed and the engine's redline against their curves, the gearing
against a plausible top-gear speed, the launch speed against the redline. A value outside its range raises a
`PlausibilityWarning` naming the likely slip ("pounds typed as kilograms?"). A sealed garbage-in benchmark
(`docs/GIGO_BENCHMARK_PLAN.md`), its random errors seeded by each seal's commit, measured it in three rounds: at
entry 0 of 120 harmful errors before the checks, 65 of 119 with them, and 64 of 83 on two Formula Student cars the
checks were never written against (77 %, 95 % CI 67–85 %); as a second opinion beside FASTSim, every harmful error;
no false alarm in any round.

**Behaviour changes:**
- a drive, gearbox or brake thermal efficiency above 1 (usually typed in percent) and a vehicle mass of zero or less
  are refused with a `ValueError`; they used to give a wrong answer silently;
- a `PlausibilityWarning` is an error in the test suite (`pyproject.toml`), so a valid car that trips a check fails
  CI; the four tests that feed textbook numbers on purpose carry a mark saying so;
- the `core-coverage` job runs the pack and plausibility tests, which hold `ev_electrical_check.py` at 100 %.

**Not validated yet:** lap time against a real car; a Formula Student engine's fuel map and coolant heat (no open
measured reference); pack and motor heat, over-predicted by 3.5–14 % against Simscape (the safe side for cooling);
skidpad energy, 5 % low (diagnosed: camber thrust, load transfer and rolling loss at the wheel's spin). Inputs that
are wrong but still look like a believable car (a driver left out of the mass, an efficiency off by a dropped digit)
are not caught at entry. The primary-reduction, gearing and launch-speed checks were added after the last sealed round
and are not yet measured by one.


## 1.3.0 (2026-10-29)

**CI runs the same on any machine.** Fixes found when the new suites first ran on GitHub's runners:
- `contact_patch.QuarterCar.is_stable()` decided an undamped corner from rounding noise (its poles sit on the
  imaginary axis, at +-1e-15 depending on the CPU's LAPACK) and could call it stable; a pole now counts as decaying
  only when it is clearly left of the axis, so an undamped corner is reported as not stable on every machine;
- the panel solver prints a pressure drag that rounds to zero as `+0.000` (it printed `-0.000` on some CPUs), and a
  straight-back load arrow in `morphmesh` reads +180 deg rather than either sign of the branch cut;
- golden files are compared at a relative 1e-7 in the suites whose results come from iterative solves, and at 1e-6
  for the panel method (part of its solve runs in float32); every other suite keeps 1e-9;
- tests no longer depend on pytest before 9.2 (no `pytest.approx` on nested data) or on `lxml` being installed
  (openpyxl writes an empty cell as `<v />` without it);
- the mutation gate fails a group outright when mutmut cannot start (its clean run of the tests failed) instead of
  scoring it 0%, and three groups that were just under 99% on Python 3.12 had equivalent mutants removed.

**Every physics module held at a 99% mutation floor.** `mutation_targets.toml` now lists 80 groups covering 83 files
in `suspension/` and `powertrain/`, and the shared floor is 99.0% per file (it was 90%); 60,223 of 60,443 mutants are
caught (99.6%). 81 `tests/test_mutation_*.py` suites pin them, most as golden-master characterizations:
`tests/_golden.py` records a function's full output to `tests/golden/*.json` and compares at a relative 1e-9, with
booleans compared by type (`KINEMATIK_GOLDEN_RECORD=1` re-records). Equivalent mutants were removed by rewriting where
the code could say the same thing without them (default-equal arguments dropped, `partial(np.asarray, dtype=float)`
helpers instead of dtype arguments, module-level constants for defaults and einsum subscripts, guards that could never
fire deleted, single-line statements where a pragma had to apply) and otherwise marked
`# pragma: no mutate (reason)` on the line: float boundaries no input meets exactly, solver caps and tolerances, block
sizes and warm-start seeds. Results are unchanged; the existing suites pass as before. Smaller changes made on the way:
- `chassis.py`: the STEP and mesh loading shared by `load_chassis` and `load_part_mesh` is one helper, `_load_scene`;
  the static envelope check no longer tests `min_clear < 0` on an unsigned distance;
- `morphmesh.py`: `load_fan_from_audit` drops the empty-history checks that the peak test already covers and merges
  cases through one `big` pick; `_PlateFE` reads a material's density with a steel default for unknown materials;
- `simulforge.py`: an empty run's telemetry is built by one `_empty_telemetry()`; the response lag is the first
  maximum of the cross-correlation (as before) computed with `argmax`; the actuator force is applied without a
  zero-moment branch (a zero moment adds exactly zero);
- the chassis tests cap the address space, since mutmut counts a mutant that is killed by the out-of-memory killer as
  a survivor.

**Five physics modules at 100% coverage, and the bugs that turned up.** `powertrain/engine.py`,
`suspension/aero/underfloor.py`, `suspension/fit_forecast.py`, `suspension/brake_thermal.py` and
`suspension/ev_electrical_check.py` are now at 100% of statements and branches, held by a second step in the
`core-coverage` job. The five new test files check closed forms (Darcy–Weisbach, Haaland against Colebrook,
Borda–Carnot, ε-NTU, the pump operating point, `x = at²/2`, the traction limit with load transfer, the convective and
radiative balance) rather than only running the lines. Fixed along the way:
- The endurance equilibrium used the rotating-disc correlation while the duct-gain calculator used a calibrated set's
  fitted `h0 + h1·v`, so the gain it asked for did not give the target temperature. Both now use `convection_h`. The
  uncalibrated example rotor's equilibrium moves from 302 °C to 350 °C; the calculator now returns a gain of 1.00 for
  that temperature.
- The equilibrium's Newton solve started from the convective estimate and could stop far from the answer at high power
  (at 1e15 W the balance was off by a factor of 2e14). It now starts from the lower of the convective and radiative
  bounds.
- `engine.py` read the subsystem masses from the integration ledger under the wrong key and fell back to 230 kg; a car
  declaring 95 kg now gets 95 kg.
- The EV fuse warning printed the fuse limit twice instead of the lap's peak power against it.
- The EV check found the speed-vs-time sheet only by its exact name; it now uses the same alias and content lookup as
  the other sheets.
- With no single-cell current given, the EV check fell back to capacity over parallel count (5 A) instead of the fuse
  rating over parallel count.
- The underfloor header claimed the force saturates at low ride height; it does not (784 N at 40 mm, 1.9 kN at 20 mm,
  17 kN at 5 mm), and the model has no ground-effect stall, so read results below about 20 mm as an upper bound.
Removed two conditions that could never be false (`underfloor` aft recovery, `fit_forecast` deductions).

**Per-file mutation gate; elastokinematics and compliance join at 99.0% and 97.0%.** `mutation_targets.toml` lists the
files held to a mutation floor and the tests that pin each one; `scripts/mutation_gate.py` scores every file on its own
against 90% (the core group holds itself at 99%), and `.github/workflows/mutation.yml` runs only the groups a push
touches, every group monthly as parallel jobs, and (on a manual run with `baseline: true`) every module in
`suspension/` and `powertrain/` as its own report-only job. `suspension/elastokinematics.py` went from 78.2% to 99.0%
and `suspension/compliance.py` from 68.5% to 97.0%, with `tests/test_mutation_compliance.py` (24 tests) and these code
changes:
- the float conversions go through `kinematics._vec`;
- `solve_elastokinematic` reads loadpath's pickup forces directly: the fallback that rebuilt them from the axial force
  could not run, since loadpath reports a force on every pickup; an unused axis and the unused `_PICK_MEMBER` map were
  removed;
- `CompliantCorner.solve` no longer keeps a `length_deltas` copy nothing read; `_member_length` takes the outboard point
  from the state by its own field name instead of through an identity map;
- `damping_summary` no longer runs a compliance solve whose result it did not use (a joint's loss per cycle depends on
  amplitude and frequency only); its arguments are unchanged.
The mutmut working copy now includes `data/`, which the chassis-model test reads.

**Mutation testing at 100%.** All 1,679 deliberate errors in the kinematics and statics are caught; the floor is raised
from 92% to 99%. Of the 117 survivors left at 93.7%, 19 were stale results (mutmut 3 keeps a result while the function is
unchanged, so newer tests had not been counted). Lines whose every mutant is equivalent carry `# pragma: no mutate` with
the reason: floating-point thresholds where `<` and `<=` differ only on exact equality, slices past the end of a
9-entry or 6-row array, the unused sign in the instant-centre solves, the balance residual (a sum of zeros), one row of
the pivot-axis cross-product matrix, and the two multi-line solver calls, which now use a `start`/`end` block because a
trailing pragma covers only a statement's first line. The redundant `if self._has_rocker` around `_pushrod_outer_at` and
the restated `pushrod_attach="lower"` default were removed. `_solve_rocker_angle` takes its seed explicitly. Eight new
tests in `tests/test_mutation_gaps.py` cover the rest: a rocker that does not close, an unconverged solve, the seed
passed to each solve, the bending arm clipped at both ends of the leg, float storage, the default ranges, the strut
fallback for a state without a pushrod point, and notes that add up.

**Mutation testing at 93.7%.** The full run catches 1,751 of 1,868 deliberate errors (it was 70.7%, then 74.8%); the
floor is raised from 70% to 92%. The survivors were sorted by what they change. The float conversions about 90 of them
dropped now go through one helper (`_vec`) instead of 45 call sites, the solver settings are marked not to mutate (any
converging setting gives the same answer), and the new `tests/test_mutation_gaps.py` (58 tests, added to the mutation
selection) closes the real gaps, each by an independent calculation:
- the wishbone that carries the pushrod: the corner balances with every chassis reaction, the wishbone balances on
  its own with the ball-joint force the upright implies, and the pivot reactions are split for the least force
  across the legs (sign errors in that solve used to pass), for a pushrod on the lower and a pullrod on the upper arm;
- every compliance link-length shim lengthens that link and only that link; a chassis-tab shift keeps the unloaded
  length;
- the default corner pinned field by field, with its documented outputs;
- every hardpoint field through a save and reload, including an unknown key first;
- the validation messages; the rocker's right-hand rotation; spring length, motion ratio (and its cache) and the
  motion-ratio curve against finite differences of the solved linkage; the direct-acting proxy;
- the side-view centre against finite differences of the solved ball joints, at static and in bump, with the pivot
  axes square and angled in plan, and with one arm square and the other staggered; the anti-geometry at a given state
  and with its default biases;
- a corner drawn in metres solves the same as in millimetres, so no "is this zero" threshold is tied to a unit;
- the sweep and the motion-ratio curve warm-start each step from the previous solution, as their docstrings say;
- the exact notes the force solver attaches, and the flag for a near-singular linkage.
Removed code nothing read (cached rocker arm and spring lengths, a wishbone frame and kingpin axis, a tie-rod side
flag, a discarded force sum) and the `getattr` fallbacks for attributes that always exist (`WheelLoad` fields,
`_has_rocker`); `spring_length_at` now always places the pushrod from the solved joints; the two-force solve now
uses the same `_applied_moment` as the wishbone solve. Corrected `_side_view_swing_arm`'s docstring, which said the
default geometry's velocity and hand constructions differ (1908.6 against 2050.4 mm): with pivot axes that have no
lateral component they are the same line, both 1908.6 mm; they part only when the axes are angled in plan.

**The exported EV workbook is corrected, not just refilled.** `power_draw.audit_workbook()` pins thirteen defects in
the stock power-draw workbook to their cells; the round trip used to hand every one of them back. By default
(`correct_workbook=True`) the exported file now:
- adds `KX_RoadLoad`, a live road-load model on the profile rows (`a = dv/dt`, `F = m a + ½ρCdA v² + Crr m g`,
  `P = MAX(F v, 0)/η`, `I = P/V`, with mass, CdA, Crr, air density, efficiency and pack voltage as editable cells);
- points the ElecPropulsion current and power blocks at it, in all fifteen gear columns (pack current does not depend
  on the gear), replacing `V · PF · RPM / 1000` and the power formula that multiplied by efficiency and applied
  `√3 · PF` to the DC bus;
- divides wheel speed by the ratio cell instead of multiplying, so gear 7 turns the motor 7× the wheel, not 1/7;
- pulls block ranges that ran one row long back to their blocks (the RPM statistics, the EMF range), relabels
  "Min Power (W)" as kW and "Joule Heat (kW)" as W, sets date-formatted gear cells to General;
- writes pack resistance as `S · R_cell / P`, drops the stray fuse factor from ThermalLoad's max joule heat, turns
  "Sum of Joule Heat" into the energy `Σ P dt` in kWh, and gives BearingBlowOut `TAN(RADIANS(…))` and the pitch
  radius instead of the diameter;
- rewrites the EMF columns, which multiplied volts × kW × ohms, as the pack's terminal voltage under load,
  `V_pack − I · R_pack` with the road-load current: of the two voltages they could have meant, it is the only one the
  workbook holds the inputs for (a motor back-EMF needs a V/rpm constant the file does not have), and it uses the same
  pack voltage and resistance cells they already referenced;
- lists every change with its before, after and reason on a `KX_Corrections` sheet.
On a workbook in the stock layout, `audit_workbook` goes from thirteen findings to none. A second export does not
correct twice, cells it cannot recognise are left alone and said so, and `correct_workbook=False` keeps the old
behaviour. The audit's own checks now tell a corrected cell from a defective one (a divided ratio, `$B$16/2`,
`SUMPRODUCT`), and its reader checks test behaviour instead of asserting it. The formula evaluator no longer treats
text that quotes a formula as one.

**EV pack current from the road load, in the gear the workbook selects.** The workbook round trip reported pack
current from the workbook's own `V · PF · RPM / 1000`, which has no load or acceleration in it (a launch and a cruise
at the same speed read the same, and almost any lap "blew" a 50 A fuse), and it used the first gear column although
ThermalLoad, EMFs and BearingBlowOut select gear 7. It now uses the same road load as the Electrical Feasibility
Check, `I = max(m a + ½ρCdA v² + Crr m g, 0) · v / (η V_pack)` with `a = dv/dt` and that check's mass, CdA, Crr and
drivetrain efficiency, and reads the gear from `ROUND(1/ThermalLoad!B2, 0)` (stored with the workbook parameters, with
a stated fallback to gear 1 when there is no selector). The ratio cells hold 1/N, so the motor turns N times the
wheel; the verdict now also checks motor speed, torque and power against the declared limits in that gear. The
workbook's formula is kept as `workbook_current_a` and in the summary block for comparison. Both electrical checks
now credit no draw while coasting or braking: the feasibility check used to keep drag and rolling power on the pack
through every braking zone.

**The EV workbook round trip at 100% coverage, and six bugs in what it reports.** `suspension/ev_excel_roundtrip.py`
was at 51%; the new `tests/test_ev_excel_roundtrip.py` (37 tests) builds a workbook to the stock layout (live gear
formulas in three stacked blocks, dependent sheets that read them by absolute row, a CHOOSECOLS array formula, a pack
sheet read by label) and checks the propulsion chain at constant speed against its closed form, the rows written and
left alone, the rebuilt blocks of a flattened file, and the read-back paths. Fixed:
- The minimum-feasible-pack advisor showed nameplate energy in its "Energy (usable)" row, beside the current pack's
  usable energy, overstating the minimum by 1/0.92. It now reports the usable energy the lap draws, and sizes the
  nameplate capacity from it.
- With no series count in the pack sheet, the advisor sized a 504 V pack as one cell in series; the count is now
  derived from the pack and cell voltages.
- The integration ledger received "Current Across a Single Cell" as the pack's peak current, low by the parallel
  count. It now takes the propulsion sheet's pack current, or the cell current times the parallel strings.
- Stored workbook parameters read uncached `=1/7` gear ratios as 1:1 (the defect already fixed for the workbook path,
  still present in the database path); they are now read from the formula, and a zero ratio is reported.
- The pack heat map spread the modelled peak over an invented ±15% "gradient across the stack", printing cell
  temperatures above the modelled peak. Every cell carries the same current in this model, so the grid now shows the
  one modelled peak and says that a spread needs measured cell temperatures.
- A speed profile with title rows above its data was written over those rows when its extent came from the populated
  rows; it now starts at the first data row.
The workbook path and the database path now share one evaluation of the propulsion chain, so they cannot disagree,
and the comment that called the rectangle-rule energy sum trapezoidal is corrected.

**The full-car 3D model at 100% coverage, and six drawing bugs.** `suspension/fullcar3d.py` was at 7%; the new
`tests/test_fullcar3d.py` (69 tests) checks the mesh primitives against closed forms (a box's volume, a cylinder's
radius and polygon volume, the NACA thickness of the wing section, closed watertight meshes), every body against its
documented sizing law, the CG marker against a hand-weighted mean, the heat map against the ledger checks, and the
helpers that read a figure back. It joins the 100% step of the `core-coverage` job. Fixed:
- Every cylinder (tires, rims, brake discs, the motor, roll hoops, frame tubes) was triangulated with two different
  diagonals per side quad, so half of each quad was drawn twice and a sliver along every edge was left open. The
  meshes are now closed.
- The spring-rate ride-height cue was backwards: a softer spring lowered the wheels and the ground, so the body ended
  up higher above the ground. Now the frame, driver, wings, pods, motor, accumulator, logger and the inboard pickups
  drop by the static sag, and the wheels and ground stay at z = 0.
- Hiding or moving a suspension member ("Upright", "Tie rod", …) reached only the first corner, because the legend
  name is set once; it now reaches all four.
- A ledger passed in its `as_dict()` form was read at the wrong level, so every subsystem fell back to its nominal
  body. Dict ledgers are now converted first.
- The live influence read-out said the accumulator is "not drawn" when nothing is declared (a placeholder box is
  drawn), still called the frame a monocoque, and said "no power/envelope" when a powertrain envelope was declared.
- The CAD reconcile check listed an axis as changed when it was inside the tolerance it had just passed (it measured
  5% of the stand-in instead of the larger of the two sizes).
An unknown heat-map metric now falls back to the heat map with its own label, a comment that claimed the renderer
reads `part_anchor()` (it does not; the rear wing is drawn 122 mm further back) is corrected, and defensive branches
that could not run were removed.

**Two coverage figures.** The test job now reports coverage twice from one run: everything in `suspension/` and
`powertrain/` (87.5% with the full-car and EV workbook tests, floor raised from 81% to 87%), and the engineering code
alone (89.0%, floor 88.5%), which leaves
out the twelve account, cloud, telemetry and hosting modules listed in `.github/workflows/tests.yml`. Nothing is hidden
from the first figure.

**The core solvers at 100% coverage.** `kinematics.py`, `loadpath.py`, `compliance.py` and `elastokinematics.py` are
now at 100% of statements and branches, held by a new `core-coverage` CI job. The new `tests/test_core_solver_edges.py`
(47 tests) checks the edges against closed forms or independent calculations: parallel equal arms put the front-view
centre at infinity, unstaggered pickups give an infinite side-view swing arm, a non-determinate member set is flagged
and solved by least squares, the direct-acting motion-ratio proxy, joint linearisation and damping energy, rear and
inboard-drive corner loads, frame-twist toe against a re-solved tie-rod sensitivity, a coupled frame flexibility equal
to the point stiffnesses, the required stiffness for a budget, and every input the solvers must refuse. Removed
`SuspensionKinematics._tro_local_static`, which nothing called.

**Testing the tests.** Four additions aimed at the question of whether the tests would notice a wrong answer.
`tests/test_invariants_property.py` checks 14 laws of the kinematics and statics with `hypothesis` on randomly
perturbed corners (100 derandomized geometries and loads each, with the pushrod on the upright, the lower or the upper
wishbone): rigid links, a pushrod that rides its own body, no dependence on where the corner sits or the path taken,
statics linear in the load, chassis forces that balance the wheel load including the halfshaft's wheel-centre force
and moment, virtual work, an independent rocker solve for the spring length and motion ratio, compliance stretch
carried exactly, side-view geometry, and inboard anti-lift equal to anti-squat times the brake bias. Mutation testing
(`mutmut`, `.github/workflows/mutation.yml`, monthly) deliberately breaks `suspension/kinematics.py` and
`suspension/loadpath.py` and requires the suites to catch it: 70.7% of 2,355 mutants caught (it was 60.6% before the
property tests), held at a 70% floor. Coverage of `suspension/` and `powertrain/` (81.8%) is reported on every push
with an 81% floor. The weekly reproduce run now installs the exact versions in `requirements-reproduce.lock`, so a new
numpy or scipy cannot move a published number without a commit. The README shows the three suspension benchmarks and
how to re-run them. Removed `kinematics._rotation_from_to`, which nothing called.

**Preview mode: five minutes without an account.** With accounts on (`KINEMATIK_ENABLE_LOGIN`), the sign-in screen
now offers "👀 Preview KinematiK": the full app for five minutes, a countdown in the sidebar and a banner with a
"Create free account" button, a toast at one minute left, then the "Like what you see?" screen with Create account
preselected. The preview's project store is in memory, held in the visitor's own session (`suspension/preview.py`),
so a preview never reads or writes a workspace, the shared legacy project row or another visitor's preview. One
preview per browser session; invited visitors go straight to sign-up. Tests in `tests/test_preview.py`.


## 1.2.0 (2026-10-22)

The combustion powertrain (beta), the EV / ICE switch and the Adams View benchmark. Also since 1.1.0: EV energy
at constant speed, brake rotor spin speed and tyre gas heating fixed (`tests/test_energy_rotor_gas_physics.py`);
`networkx` added for the vortex-lattice mesher; tracked caches and telemetry removed from the repository. Every
result in the paper and supplement is unchanged: they cite v1.1.0, and the claim check passes on this release.

**EV / ICE slide switch.** The ⚡ Powertrain tab (was EV Powertrain) opens with a switch: left shows the electric
panels, right shows the combustion panel in their place instead of an expander above them. The CAD import stays on
both sides. Skipping the EV body in ICE mode is safe: no code outside the tab reads a variable it defines.

**Combustion (ICE) powertrain at parity with the EV side.** New `suspension/ice_powertrain.py` and the ⛽ panel at the
top of the powertrain tab (`ui/ice_powertrain.py`): the engine curve against the intake restrictor's choked air flow
(20.0 mm gasoline, 19.0 mm E85), gear ratios and shift points, a clutch launch with timed shifts over 75 m, a
final-drive sweep, the QSS lap on the best-gear envelope with engine inertia and a per-shift penalty, fuel per lap and
for the endurance against the tank and the fuel limit, CO2 for the efficiency event (and for an EV's kWh), engine
heat into the cooling loop, engine braking against the brake balance, an ICE feasibility gate and an engine-option
comparison. The torque curve is declared; until a team loads one, a representative restricted 600 cc inline-four
shape is used and flagged. Choked flow delegates to `throttle_dynamics.compressible_mass_flow`, registered in
`physics_owners.py`. 27 tests (`tests/test_ice_powertrain.py`), PHYSICS.md §25.5, FEATURES.md, BENCHMARK.md and
`docs/POWERTRAIN_BENCHMARK_PLAN.md` (the EV and ICE cases to run against GT-SUITE, Simulink, OptimumLap and PyBaMM).

**Adams View benchmark and a benchmark index.** The paper's three corners solved in Adams View 2026.1 agree with
KinematiK at every 1 mm over ±25 mm of wheel-centre travel: largest differences 0.000027° and 0.000027 mm against
limits of 0.005–0.01° and 0.05 mm set before the runs. The command files (generated from the manifests), the Adams
exports and the comparison are in `benchmarks/adams_view/`, `scripts/adams_view_benchmark.py` and
`tests/test_adams_view_benchmark.py`. New `BENCHMARK.md` lists every benchmark test by role and feature, and says
which features have none. The claim check gains 24 claims for the benchmark (499 in all), and 22 quotes are brought in
line with the current text (American spelling, two doubled words, and four reworded sentences); no value changed.

## 1.1.0 and earlier

**Load cases corrected; the final corners re-run.** Two load-case inconsistencies the paper disclosed are fixed in
code rather than in text. (1) The cornering cases carried a declared 50 N*m aligning moment at the lateral-force peak,
where the pneumatic trail has collapsed; `genesis_repro.vehicle_load_cases` now gives each case the tire's own moment,
`tire_aligning_moment_Nmm` (cosine-law pneumatic trail, brush t0 at 83 kPa and a 180 mm patch, at the slip that
carries the case's lateral force): -7.5 N*m front and -8.4 N*m rear at 1.5 g, -18.7 N*m front combined, -18.3 N*m
rear combined traction. A number passed as `aligning_torque_Nm` still declares a fixed moment. (2) The rear traction
and braking shock cases applied the longitudinal force at the contact patch, as for outboard drive and brakes;
`robustness.shock_cases` now takes `inboard_drive` and `inboard_brakes` (default True for the rear) and applies it at
the wheel centre (`Fx_wc`), and rear braking unloads the rear wheels. `front_v11_final` (2d35663ecd27, was
2e7072ce2268), `rear_v11_final` (1d2b4a0a7fca, was 8818c4b890d1) and `front_v11_joints50` (3678a72d786b, was
b6399630caba) were re-run on the corrected cases: each returns the same winner (every pickup within 0.0 mm), with
the same grade and yield. The rear link factor rises from 2.24 to 4.63 (lower-front leg -3.8 kN instead of -7.8 kN;
2.89 on 5/8 x 0.035 in legs throughout), bearings unchanged at 2.08; front cornering compliance toe becomes -0.012 deg
(was +0.034) on the final front and -0.018 deg (was +0.062) on the front to build; braking toe, the front link
factors and bearings are unchanged. `front_v11_from_85mm` (41c4fcdd9766, was 3bcacea5c507) and `front_v11_from_delivered` (1d9bb6277536, was
3079657a19c5), which carry every input of the final front, were re-run on the same cases and record the same
results (RESILIENT at 113 mm; NO_FIT at 1.26); only their cornering compliance toe moves. The replaced records are in
`manifests/superseded`; the node brief is rehashed (4f1c95fff3ab) and `scripts/paper_claims.py` quotes the current paper and supplement.

**The roll gradient is derived, not declared.** `target_derivation.roll_gradient_for_friction` gives the softest roll
gradient at which the ride frequency still holds the 1.06 g combined case inside the jounce budget at a stated tire
friction: with the springs at 2.6/3.0 Hz and the final corners' anti-geometry, the rear binds at 0.788 deg/g at mu 1.82
(the car tire's published belt friction), the front at 0.868, so the declared 0.78 deg/g is that limit rounded down.
`springs_only_roll_gradient` shows the springs alone give 1.36 deg/g, so the bars are needed for travel as well as
balance. Paper section 2 now opens with the chain from requirement to number for every target, citing the travel rule
(FS T2.5.1) and the hairpin rule (FSAE, 9 m outside diameter).

**A ceiling on Ackermann for the front to build.** `scripts/front_with_joints.py` now declares Ackermann at lock
between 75 and 100% (it had a floor only). The re-search reaches every wall in 260 evaluations and returns
`front_v11_joints50` (inputs b6399630caba), RESILIENT at 99.35%: 85.3% Ackermann at lock (was 143.8%), 115.6 deg of
wheel at the hairpin (was 120.0), wheel clearance +0.71 mm (was +0.45), braking toe 0.249 deg at 50 kN/mm per end
unchanged. The price is a quicker ratio, 4.88:1 against 5.28:1: 8.3 N*m at the hand and a 21.5 mm trail limit, so its
alternative upright moves the spindle 2.5 mm forward (`review_checks.ALT_BUILD_MM`, every wall held, +0.15 mm
clearance). The earlier record (7d226fcc1090) is in `manifests/superseded`; the node brief is rehashed (2699ec59d2cb).

**An independent forward solver.** `scripts/independent_kinematics.py` solves the corner as one rigid upright (six
unknowns, SciPy fsolve), sharing no code with `suspension/kinematics.py`; on the three final corners camber and toe
agree to 1e-12 deg over +/-25 mm and roll-centre heights to 0.6 mm. `scripts/export_points.py` writes each corner's
points and curves so an outside team with OptimumKinematics or another package can check them.

**A manifest re-run reports its result where it was started.** In the browser studio, ▶ Run this manifest now shows
the grade, build yield and fit right under the button, with the recorded grade beside it, whether the re-run matches
the record and what the start search did; the full results panel stays at the bottom of the tab
(`ui/inverse_genesis._manifest_run_summary`, `tests/test_manifest_run_summary.py`).

**The brake result against grip.** `review_checks.brake_grip()` gives the closed form at constant friction: the
balanced bias b = w_f + mu h/L, where a/g = mu; the 60 -> 73% gain is the same 24% at mu 1.55 and 13 to 24% (balanced
bias) across road mu 1.09 to 1.43. Tests: `tests/test_review_items.py`.

**What it changes on the car.** `review_checks.car_gains()` sets the delivered ChassisV10 front against the front to
build on the same rack, tire, load cases, actuation and 50 kN/mm link ends: braking limit 1.27 to 1.57 g (31.0 to
25.0 m from 100 km/h), toe-out per wheel in a 1.5 g stop 0.80 to 0.249 deg (brake imbalance held inside the toe band
20% to 64%), 137 to 120 deg of wheel at the hairpin, Ackermann force loss 2.8 to 0.8% at 1.5 g. Paper section 3.4.

**Every front check repeated on the front to build.** `scripts/review_checks.py` gains `front_to_build()`: Table 4's
rows, the anti-dive friction threshold, the steering margin, full lock, the alternative upright, the hairpin
Ackermann cost and the half-scale model predictions (`half_scale()`, defined at full scale with a declared model
tolerance) for front_v11_final and front_v11_joints50. On the front to build the 2.0 mm alternative upright would
break the wheel clearance, so its alternative is 0.5 mm; its 144% Ackermann at lock costs 0.8% (1.5 g) to 1.4%
(1.0 g) of front lateral force at the hairpin. The half-scale predictions printed earlier came from an earlier front
and are replaced. The node brief names `front_to_build` (front_v11_joints50).

**The final front re-searched with its joints declared.** `scripts/front_with_joints.py` declares every input of
front_v11_final with 50 kN/mm at every link end in both compliance cases and the start search. From
front_v11_final, which then breaks only the braking-toe wall, the pattern search reaches every wall in 811
evaluations (pickups moved 0.5 to 33 mm) and InverseGenesis returns `front_v11_joints50`, RESILIENT at 99.75%:
toe 0.249 deg in the 1.5 g stop and 0.056 deg in the corner at 50 kN/mm per end. The node brief carries it as the
front to build unless a pulled test tab and joint measure above 494 kN/mm per end.

**Three checks the walls do not make.** `suspension/compliance_margin.py` puts the joints, tabs and upright arms at
both ends of every link in series along it (one stiffness per end) and finds the end stiffness each compliance wall
needs, for any manifest. On the final front the cornering toe wall holds above 30 kN/mm per end; the braking toe
wall, met with rigid joints, holds only above about 494 kN/mm (0.43 deg at 50 kN/mm), almost all from the
lower-front leg; the node brief now requires pull tests and a re-search with the measured stiffness.
`steering_margin.lock_check()` evaluates the steering at full lock (moment arms about the steering axis, weight
jacking by virtual work): 8.3 N*m at the hairpin. `scripts/yield_full_check.py` re-solves sampled builds: 2000 of
2000 pass at jig tolerance on both final corners; at hand weld the full solves give 78.0% front and 93.2% rear
against 80.5% and 94.0% to first order. The 59.7% and 93.3% quoted earlier were those of front_v11_hairpin_walls
and rear_v11_walls. `scripts/review_checks.py` gathers the three.

**A start that breaks a wall is searched from, for any corner.** `GenesisManifest.start_search` declares the
pattern search (`genesis_seed.SeedSearch`) as part of a manifest: `run()` first moves the declared hardpoints until
every wall holds, then runs InverseGenesis from there, and `verify()` checks that a re-run repeats the start
search's evaluation count, wall result and moves. It enters the inputs hash only when declared, so every earlier
manifest keeps its hash. `GenesisManifest.restarted()` copies a manifest's targets, boxes, walls, tolerance and
search settings onto another start. `GenesisManifest.search_start()` gives the hardpoints the search itself started from, which
every candidate's `shift_vec` is measured from. `genesis_seed.walls_broken()` names the walls a start breaks. In the browser
studio, Inverse Genesis offers the start search (on by default) whenever the start breaks a wall, records it in the
manifest and reports its moves; before, such a run ended NO_FIT. Keep-outs, spacings and bolt access now enter the
pattern search's cost by depth (`SeedSearch.graded_keepouts`, default on), so it can walk out of them; the
published searches were made with the earlier flat penalty and declare `graded_keepouts: false`. The two searches
from a failing start (`front_v11_from_85mm`, `front_v11_from_delivered`) are re-recorded with the start search
declared, so a re-run repeats both stages; their earlier records are in `manifests/superseded`.

**The steering margin for any front manifest.** `suspension/steering_margin.py` takes the loads, effort limit and
ratio from a manifest's own `SteerEffort` and geometry: `margin()` gives the hand torque, the trail limit and the
mechanical trail each tire needs at an assumed trail; `offset_check()` re-evaluates every wall and band with the
spindle moved along x; `offset_for_trail()` finds the offset for a trail. `scripts/steering_margin.py` keeps only this
car's declarations.

**Re-run checks say what they compare.** `GenesisManifest.verify` is not a byte comparison: coordinates must agree to
1e-6 mm and fits and yields to 1e-9. Its docstring and the app's re-run message now say so.

**The steering-effort margin and a pre-verified alternative upright.** `scripts/steering_margin.py` states the
final front's margin on the 10 N*m effort wall at each tire level (declared set; R25B shape at road friction 1.43
and 1.55; the car tire's belt friction) at the brush-theory trail and at a 25.4 mm (1 in) trail, and re-evaluates
the final front with the spindle 2.0 mm forward of the kingpin axis (mechanical trail 12.7 to 10.7 mm; caster, kingpin and every
pickup unchanged): every wall and band holds and a 25.4 mm trail stays under 10 N*m on the declared set and at road
friction 1.43. The 3.1 mm offset the R25B shape at 1.55 would need breaks the wheel-clearance wall, and the script
reports it. The node brief carries the alternative upright.

**The search from a failing start.** `scripts/design_from_delivered.py` declares every input of the final
front with a different start (the delivered front, or the 85 mm-base ChassisV11 candidate) and runs the two
recorded stages: `genesis_seed` until every wall holds, then InverseGenesis. From the 85 mm candidate, which fails
the link and braking-toe walls, it reaches a front that meets every wall, RESILIENT at 100%
(`front_v11_from_85mm`); from the delivered front it stalls at 1.30 times the band and InverseGenesis returns
NO_FIT (`front_v11_from_delivered`): the search is local. `SeedSearch.walls_only` stops the first stage as soon
as the walls hold, wherever the curves are. The lock solve is shared between the lock, swing and misalignment
properties (the same numbers, computed once).

**A damper-length wall and a braking compliance wall.** The actuation synthesis
can now be told which damper it is placing (`ActuationTargets.damper_extended_mm`
with `stroke_mm`): the spring may not top out before full droop and must stay
inside the usable stroke at full bump. Left unset, targets and residuals are as
before. InverseGenesis gains `compliance_toe_braking_deg`, the elastokinematic
toe under a second declared load case (`SolvedPropertyBounds.elasto_braking`),
written to a manifest only when declared so earlier hashes stand.
`robustness.overtravel_check(..., damper_extended_mm=)` counts the damper's
margin to top-out at full droop instead of treating the whole stroke as usable.
`scripts/final_corners_v3.py` declares the final corners with both walls (an
Öhlins TTX25 MkII FSAE, 200 mm / 57 mm; front braking toe within ±0.25 deg,
reached by moving the lower-front pickup along its own pivot axis, which leaves
every kinematic curve unchanged). The ride-frequency default is now the derived
2.6 Hz front set-up.

**Solved-property bounds are enforced inside the InverseGenesis search.** An
inverse solver is indifferent to any property it is not told about: the four
curve channels (camber, toe, roll-centre height, scrub) never carried
anti-squat, anti-dive, roll-centre migration rate, caster or kingpin
inclination, so the engine would happily return a corner that hit every drawn
curve at -5 deg of caster or -102% anti-squat. Those properties could be
computed afterwards and the field screened, but a screen can only report that
nothing it happened to produce survived; it cannot steer the search.

`PropertyBound` and `SolvedPropertyBounds` now put them on the same wall as
the keep-out volumes. A declared range is evaluated on every trial geometry
and a step that leaves it is refused, raising lambda and retrying, exactly as
a keep-out violation is refused — a constraint, not a penalty. Anti-dive and
anti-squat need a vehicle to be meaningful, so the CG height, wheelbase and
brake/drive bias are declared alongside the bounds and travel into the
manifest with them.

Three honesty properties are preserved rather than assumed, and are pinned by
tests. The wall is absolute in both directions, so it refuses a step out of
the band and does not walk in from outside it: with bounds declared the
multi-start draws property-feasible starts (deterministically, from the same
seed) and, when it cannot find any, the result says the bound is unreachable
*from this legal volume* rather than unreachable full stop. A non-finite
property — a side-view instant centre at infinity — counts as a violation,
not as a free pass. And declaring no bounds is bit-for-bit the previous
behaviour: nothing is computed, nothing is enforced, and the solver pays
nothing, so every existing run reproduces exactly.

Only the properties actually bounded are evaluated, which is what keeps this
affordable inside the loop; the report gains a delivered-vs-bound-vs-margin
table for the winner and counts property refusals separately from keep-out
refusals, because "a pickup sits inside the exhaust" and "this corner would
deliver -51% anti-squat" are different facts about the design.

New: `suspension/inverse_genesis.py` (`PropertyBound`, `SolvedPropertyBounds`,
`properties_of`, `SOLVED_PROPERTIES`, `LegalVolume.properties`,
`LegalVolume.property_violations`, `Candidate.property_rejections`,
`Candidate.properties`, `GenesisResult.property_bounds`) and
`tests/test_inverse_genesis_property_bounds.py`.


## What changed in this build (`0.33.0-dual-eda`).

**PCB Doctor reads three formats.** KiCad `.kicad_pcb` (v5–v10), Altium/Protel
ASCII, and native binary `.PcbDoc` with no export step — which matters because
Altium saves binary by default, so it is the file a member actually has. One
`PcbBoard` model behind all three, so every check, the viewer, the fix engine
and the report stay written once. Binary is read-only on purpose.

**Seven silent wrong-answer bugs fixed**, none of which raised an error and none
findable without real files: Altium net IDs numbering from 0 in some exports and
1 in others; KiCad 10 dropping numeric net IDs, so v10 boards parsed as zero
segments and read as empty files; teardrops faking pours and suppressing real
copper-open findings; pads inheriting the wrong copper side; endpoints 11 µm
apart splitting a routed net into islands; tracks landing on a via's annulus
rather than its centre; and a `raise warning '%s'` printing "feature pcb**s**".

**Copper-open false alarms 8.0% → 1.3%** across fifteen real boards, in measured
steps with no board regressing: endpoint welding at 50 µm, mid-trace pad
attachment, and via-annulus attachment using the via's own radius from the file
rather than a tuned tolerance.

**Undeclared currents report MISSING** instead of being assigned a default and
failed against it. A working commercial board previously came back 12 FAIL /
10 WARN, none of it actionable.

**Per-team analytics.** Events carry a `workspace_id`, with back-fill for events
emitted before the workspace resolves. New views: `v_workspace_weekly`,
`v_workspace_adoption`, `v_feature_traction`.

**Three database fixes**, one of them a cross-workspace access hole — see
Database setup above, and run them in the order given.

**UI.** Dual-format upload identified by content rather than extension;
`diagnose()` and `board_svg()` cached on a fingerprint (≈10 s of dead UI per
click on the largest board, now 0.7 ms); viewer suppressed above 6000 segments
because the largest real board emits 6.6 MB of inline SVG; upload ceiling 24 →
64 MB after a real 27 MB board was rejected; an unreadable file no longer hides
the Trace Prescriber. Architecture Synthesis Pareto chart now plots the same
deduplicated rows as its own table — it was drawing the raw front, so three
table rows became six markers with every label doubled and clipped.

---

## What changed in this build (`0.32.0-omnicore`)

**🪐 OmniCore — new tab (Design & Sizing)**
- New `suspension/omnicore.py`: the vehicle-synthesis referee. `parse_mission` is a deterministic grammar over the mission sentence — budget regex taking the largest money-looking number (a `±2 mm` tolerance is not money), stated tolerance → the worst shop class whose declared accuracy still covers it (`±2 mm` → hand_weld, with `weld…pull` context read as systematic tab pull), terrain words → the transient manoeuvre, priority words → knee weights, drive words disclosed as carried-not-varied — with a full receipt of every token consumed (and what it meant), every default assumed, and every word ignored; same text in, same spec out, forever. `run_omnicore` fans the mission over shop × actuator × volume-fraction sharing sub-solves on purpose (one InverseGenesis per shop with the mission's weld pull in that shop's `ToleranceField`; one SimulForge co-solve + Ghost transient audit per actuator; one MorphMesh growth per triple, at printed screening fidelity), reuses every engine's own verdicts unchanged (KNIFE_EDGE and authority become flags; NO_FIT, brownouts, UNBUILDABLE and the mission budget become **named vetoes**), assembles the five-axis scorecard (∫|roll|dt composure, pack-vs-event-draw laps, structure mass, decision-scope cost, Monte-Carlo build yield), and referees it: hand-checkable `pareto_mask`, priority-weighted `knee_pick` over the feasible set, and `dominance_receipts` naming the exact configuration that beats every dominated one on all axes at once. Engine failures veto by name — flagged, never raised — and the engine-call ledger is printed. The self-healing twin: `twin_baseline` declares the banded healthy telemetry envelope (V_min, sag, peak draw, lag, event energy, authority, peak roll), `defect_signatures` re-runs the manoeuvre once per Degradation preset (the Saboteur's signature idea pointed at the running car), `diagnose` band-normalises measured drift and cosine-matches it (≥ 0.75 names a suspect with magnitude, below it says "matches nothing" honestly; inside-band drift names nobody), and `heal_plan` is closed-form arithmetic: gain de-rate from the deliverable moment at the measured sagged bus (I = duty·V/R, M = Kt·gear·eff·I capped, gains scaled so the peak nominal command fits — predictability, not performance, and a hardware de-rate is called out as unfixable by gains), plus a printable camber shim t = s·tan|θ| pointing at the Stochastic tab's verified Alignment Prescription. Markdown reports for both halves. Pure Python + NumPy over the engines already in the repo, headless, deterministic, self-tested (`python3 -m suspension.omnicore`).
- New `ui/omnicore.py` under the `ui/` strangulation pattern: the mission text box with the flagship prompt as placeholder, the parse receipt (consumed / assumed / ignored) shown before anything runs, sweep knobs (compare shops, tab count, events per lap, base cost, bands), live progress through the lattice, the front figure (cost × composure, marker size = mass, colour = laps, Pareto ring, knee star, vetoed configs greyed with their veto on hover), the full scorecard table, named vetoes and flags per configuration, dominance receipts, the engine-call ledger, JSON + markdown downloads, and the twin panel: build baseline + signatures, type the measured channels, get the banded verdicts, the named suspect (or the honest miss), and the heal plan with new gains and the shim spec. Reads the live hardpoints when the Kinematics tab has set them — one geometry, every engine, one referee, on purpose.
- Registered in the lazy public-API facade (`suspension/__init__.py`): `omnicore` submodule plus `MissionSpec`, `parse_mission`, `OmniKnobs`, `OmniResult`, `run_omnicore`, `render_omni_md`, `twin_baseline`, `defect_signatures`, `twin_diagnose`, `heal_plan`, `render_twin_md` — the lazy-init sync test stays green.
- Wired into the shell (tab meta, the Design & Sizing category next to MorphMesh, the suspension / electrics / chassis role tabs, both description maps, the new `vg_referee` verify-goal, the feature bullets, and the render container) following the strangulation pattern; a broken tab is isolated in `try/except` and can never take the studio down.
- `tests/test_omnicore.py`: 28 tests pinning the grammar (flagship prompt field-by-field, determinism, the receipt accounting for every word class, an empty prompt disclosing every default, tolerance-is-not-money, `$15k`, the accuracy → shop-class boundaries, unknown words landing in `ignored`), the Pareto arithmetic on hand cases (strict domination, trade-offs keeping both, ties surviving, axis senses respected), the knee actually listening to mission priorities, dominance receipts naming the dominator and staying silent on a clean front, the twin (a 0.8×-scaled copy of a signature matched at cosine ≈ 1 with the magnitude read back, inside-band drift naming nobody, orthogonal drift matching nothing honestly, the NOMINAL/WATCH/DEGRADED band ladder), the heal algebra against its closed forms (t = s·tan|θ| both signs, the gain de-rate from first principles, the screening caution always printed), the flagged-not-raised doctrine with every engine broken on purpose (vetoes by name, no exception, an empty front warned not thrown), and one coarse end-to-end sweep with rendered reports.

*(Previous build `0.31.0-morphmesh` below.)*

## What changed in this build (`0.31.0-morphmesh`)

**🕸️🔩 MorphMesh — new tab (Design & Sizing)**
- New `suspension/morphmesh.py`: the structural auto-synthesizer. `load_fan_from_audit` reads the per-instant member force straight off a Ghost Topology transient audit — magnitude *and* the deformed link line it acts along — and compresses it into ≤ N exposure-weighted `LoadCase` arrows on the chassis tab: exposure-weighted best-fit bracket plane (dropped out-of-plane share reported, never hidden), wrap-safe angles (the fan is rotated so the exposure-weighted mean direction sits at 0°, so a fan hugging the ±180° branch cut cannot read as a 360° span), and sign-partitioned grouping so a tension↔compression flip keeps its own opposing arrow with the reversal named — a direction-static event collapses to one case on its own. `FabricationLimits` derives the shop's veto from the same class names Stochastic Inversion presets carry (hand_weld / jig_weld / cnc: minimum rib = web floor + 2× positional accuracy, a stricter stated-heuristic rule inside the HAZ band) or reads a declared `ToleranceField`'s own half-span as the accuracy. `PlateDomain` declares the sheet (chassis-tab and pivot-bracket presets: anchors, load bore, keep-in boss ring — a boss thinner than the minimum rib is grown and the finding named). `morph_component` runs the enforce → grow → binarise → **measure** → accept-or-reject-and-coarsen loop: a multi-case SIMP growth (Q4 plane-stress elements derived by quadrature, density filter → smoothed-Heaviside projection with β-continuation, OC update bisected on the *physical* volume, one factorisation shared by all cases per solve) minimises exposure-weighted compliance against the whole fan at once; the binarised shape is then measured by morphological opening (edge-replicated padding so an anchor-flush weld foot is never falsely eaten) against the declared limits, and a shape with ribs the floor can't hold is **REJECTED** and re-grown coarser, up to four rounds, with the **premium of buildability** (compliance given up, feature size gained) printed when coarsening was forced. The survivor is re-solved at peak fan amplitudes and screened by von Mises against the standing 1.5-on-yield rule (a failing screen prints the linear thickness fix), and ships with the exposure-weighted stress-path map, mass, cells CSV, a pixel-exact outline for the CAD seat, JSON summary, and a markdown report carrying the full rejection ledger. Verdicts FORGEABLE / COARSENED / UNBUILDABLE / LOAD_STARVED / SOLVER_LIMITED — flagged, never raised. Pure Python + scipy, headless, deterministic, self-tested (`python3 -m suspension.morphmesh`).
- New `ui/morphmesh.py` under the `ui/` strangulation pattern: event / corner / member selectors, plate-domain presets with editable dimensions and mesh size, the shop-veto editor seeded from the shop class with every number a knob, growth-budget controls, verdict banner with the per-verdict blurb, metrics (mass, worst FoS with its governing case, shop rejections, FE solves), the premium-of-buildability callout, the grown-shape figure (density field, pixel-exact outline, stress-path whiskers, anchors + HAZ band, the load fan drawn at the bore), the fan table, the shop's rejection ledger, findings, and four downloads (cells CSV, outline CSV, JSON, report). Builds the `GhostCorner` exactly as the Phantom Envelope tab does and reads the live hardpoints when the Kinematics tab has set them — one geometry, another consumer, on purpose.
- New `demo_morphmesh.py`: the end-to-end story — a curb strike audited, the fan condensed, the tab grown for the hand shop (a real round-1 rejection and the printed premium), the same tab re-grown for a CNC shop with the compliance delta named, and the deliverables.
- Registered in the lazy public-API facade (`suspension/__init__.py`): `morphmesh` submodule plus `LoadCase`, `LoadFan`, `load_fan_from_audit`, `FabricationLimits`, `PlateDomain`, `fabrication_audit`, `MorphRound`, `MorphResult`, `morph_component`, `morph_from_audit`, `render_morph_md` — the lazy-init sync test stays green.
- Wired into the shell (tab meta, the Design & Sizing category next to InverseGenesis, the suspension and chassis role tabs, both description maps, the vg_build verify-goal next to Stochastic Inversion, the feature bullets, and the render container) following the strangulation pattern; a broken tab is isolated in `try/except` and can never take the studio down.
- `tests/test_morphmesh.py`: 20 tests pinning the Q4 element (symmetry, exactly three rigid-body modes, stiffer-deflects-less), the fabrication audit as a measurement (thick passes / thin fails, the edge-flush weld foot not falsely eaten, the HAZ disk stricter and localised, bosses protected), the shop-class arithmetic and the ToleranceField-declared accuracy, the fan's fidelity to the deformed link line, the wrap fix, the sign reversal keeping its own named arrow, out-of-plane and starved audits flagged not raised, the forgeable growth respecting bores, the reject-and-coarsen contract and its priced premium, UNBUILDABLE naming the binding constraint, the structural screen pricing the thickness fix, a multi-case shape serving both arrows, the end-to-end join, and export round-trips.

*(Previous build `0.29.0-genesis` below.)*

## What changed in this build (`0.29.0-genesis`)

**🧬 InverseGenesis — new tab (Design & Sizing)**
- New `suspension/inverse_genesis.py`: the stochastic inverse engine. `GenesisTargets`/`TargetCurve` state the intent as curves over travel with per-station acceptance bands (zero bands refused out loud — they ask for a probability-zero car); `curves_of` samples every channel from one dense warm-started sweep, failing whole geometries the solver can't follow. `LegalVolume` is the physics-informed boundary filter: per-point boxes (clamped coordinates named), plus keep-out volumes speaking the Phantom Envelope `clearances(points, probe)` dialect — carved envelopes of neighbouring assemblies or the new `KeepOutBox` (exact signed AABB distance) — enforced as a wall: a violating step is rejected, never penalised. `genesis_solve` is the deterministic reverse-gradient core: damped Gauss–Newton on the band-weighted residual, each iteration one central-difference Jacobian through the full nonlinear corner solver, λ-adapted, clamped, keep-out-screened. `inverse_genesis` runs multi-start (deterministic, seeded, deduped by basin) and the build-yield co-optimizer: every curve-hitting candidate priced for yield against a Stochastic Inversion `ToleranceField` through its own sensitivity matrix, with the candidate's fit residual spending band headroom before scatter — knife-edge optima rejected, the resilience premium printed, the winning yield verified by full nonlinear solves with the pass/fail agreement (self-demoting below the floor). Jointly unsatisfiable declarations return the binding band/box/keep-out by name and the closest legal car, never a fabricated optimum. Verdicts RESILIENT / TEMPERED / KNIFE_EDGE / NO_FIT. Pure Python, headless, deterministic, self-tested (`python3 -m suspension.inverse_genesis`).
- New `ui/inverse_genesis.py` under the `ui/` strangulation pattern: per-channel curve editors seeded from the live nominal's own curves (the sheet solves before the first edit) with band floors, movable-point and freedom controls, a keep-out box editor with probe radius and clearance, Stochastic Inversion shop presets for the field, verdict banner with resilience-premium metric, winner shift table, per-channel nominal/generated/band overlay charts, the candidate family table ("what a point of yield costs in fit"), markdown handover, and an apply button that writes the generated `Hardpoints` back to the live session — one geometry, another consumer *and the first producer*, on purpose.
- Registered in the lazy public-API facade (`suspension/__init__.py`): `inverse_genesis` submodule plus `TargetCurve`, `GenesisTargets`, `KeepOutBox`, `LegalVolume`, `GenesisThresholds`, `Candidate`, `GenesisResult`, `curves_of`, `genesis_solve`, `build_yield`, `inverse_genesis_run`, `render_genesis_md` — the lazy-init sync test stays green.
- Wired into the shell (tab meta, the Design & Sizing category next to Stochastic Inversion, the suspension role tabs, both description maps, the susp_geo goal routing with feature bullets, and the render container) following the strangulation pattern; a broken tab is isolated in `try/except` and can never take the studio down.
- `tests/test_inverse_genesis.py`: 24 tests pinning the forward map against the direct solver, intent validation (zero band, duplicate channel, unknown channel refused), box clamps named, `KeepOutBox` signed distance inside/outside/probed, the keep-out wall (a walled-off truth position still returns a violation-free geometry), hidden-geometry recovery, determinism of the solve and byte-identical reports, no-shift on an already-satisfied nominal, yield bounds, the winner never out-yielded by another hit, the fit-residual/headroom coupling (a worse fit can only cost yield), the CNC-out-yields-hand-weld control case, verification pricing, the named unsatisfiable verdict, and the honest fit-only degradation when no field is declared.
- `docs/BOTTLENECKS.md` gains bottleneck **#18 — the design loop that only runs forward**, the first inverse engine to give the packaging reality a wall and the shop a veto.

*(Previous build `0.28.0-stochastic` below.)*

## What changed in this build (`0.28.0-stochastic`)

**🎲🛡️ Stochastic Inversion — new tab (Design & Sizing)**
- New `suspension/kinematik_stochastic.py`: the manufacturing-yield audit and the metrology feedback loop. Asymmetric per-point, per-axis tolerance fields (`ToleranceSpec` lo/hi bounds, uniform or truncated-normal, closed-form mean/variance; shop presets hand-weld / jig-weld / CNC with a directional weld-pull bias applied to the welded wishbone inners only — tie-rod inner and all outboard joints are machining-class, a physics distinction, not a convenience). One central-difference sensitivity matrix (40 corner solves, refused if the nominal itself won't solve) propagates thousands of sampled cars in microseconds, and every linear-mode yield is **priced live** by a full-nonlinear verification subsample whose pass/fail agreement prints with the result — below 98 % it demotes itself with a warning. Verdicts ROBUST / MARGINAL / FRAGILE / SOLVER_LIMITED (perturbed geometries that fail to solve mean the nominal sits near a kinematic singularity). Per-metric fail fractions, expected bias E[Δ] = J·μ, p05/p95 spreads, first-order variance attribution naming the tab that drives each metric. `robust_nudge` solves the band-weighted least-squares nominal shift that re-centres an asymmetric cloud, clamps to declared per-point freedom (clamps named), honestly refuses a centred field, and verifies with full solves judged against the **original** design intent via an explicit target — so the re-centred nominal cannot quietly move the goalposts. `alignment_prescription` takes pasted as-built coordinates (a >25 mm shift is refused as a units/frame slip and never shimmed), the real adjusters (point, axis, range, shim step), solves at the as-built geometry, quantises and clamps the moves, then **re-solves the shimmed car in full** so the printed residual is the one the car will carry; metrics outside the adjusters' reach are named unreachable. RESTORED / PARTIAL / UNSHIMMABLE. Pure Python, headless, deterministic (seeded), self-tested (`python3 -m suspension.kinematik_stochastic`).
- New `ui/kinematik_stochastic.py` under the `ui/` strangulation pattern: shop-preset + weld-pull error-field editor with every per-point bound editable, acceptance-band and engine controls, verdict banner with per-verdict blurb, four metrics (yield, verification agreement, worst metric, solver failures), and four sub-tabs — per-metric spread, variance attribution, the robust nudge with freedom and verification controls plus a markdown handover, and the Alignment Prescription with a CSV as-built parser, adjuster editor, verified shim table and download.
- Registered in the lazy public-API facade (`suspension/__init__.py`): `kinematik_stochastic` submodule plus `ToleranceSpec`, `ToleranceField`, `YieldSpec`, `StochasticThresholds`, `StochasticResult`, `Sensitivity`, `sensitivity`, `stochastic_sweep`, `RobustNudge`, `robust_nudge`, `Adjuster`, `Prescription`, `alignment_prescription`, `render_stochastic_md`, `render_prescription_md` — guarded by the existing lazy-init and public-API export tests, still green.
- Wired into the shell (tab meta, the Design & Sizing category, the suspension role tabs, both description maps, the verify-goal list, and the render container) following the strangulation pattern; a broken tab is isolated in `try/except` and can never take the studio down.
- `tests/test_kinematik_stochastic.py`: 28 tests pinning the field moments and bounds, sampler determinism, preset physics (tie-rod inner is machining-class), the Jacobian against direct solves and the bump-steer↔tie-rod coupling, byte-identical reports across runs, yield monotonicity in field size, the linearisation's printed price and its agreement with full mode, attribution normalisation, every verdict boundary, the centred-field refusal, the nudge's bias re-centring and the goalpost fix (verified-vs-original ≈ predicted), freedom clamps named, the prescription restoring an injected 1.4 mm weld error to RESTORED, shim quantisation and clamping, an unreachable metric named, the metres-as-mm refusal, and adjuster axis normalisation.
- `docs/BOTTLENECKS.md` gains bottleneck **#17 — the car nobody welds**, the first audit to treat hardpoints as the distribution the shop actually delivers and to close the metrology loop back to a shim stack.

*(Previous build `0.27.0-ghost` below.)*

## What changed in this build (`0.27.0-ghost`)

**👻🔩 Ghost Topology — new tab (Design & Sizing)**
- New `suspension/ghost_topology.py`: the deformed-geometry audit — the join that closes the tyre-compliance loop the siloed rigid-kinematics → static-FEA workflow leaves open. Walks a transient overload and solves the ghost topology at each audited instant: geometry drift vs rigid intent at that instant's travel (camber, toe, instant-centre, roll-centre height, contact patch), member load-path migration (same wheel load through rigid vs ghost geometry, share shift summing to zero), transient FoS per member on yield **and** pinned-pinned Euler buckling (the honest column for a spherical-jointed two-force member), and the tyre-force feedback loop gain **measured** by contraction — |g| < 1 gives the geometric-series closed-loop force with the gain reported as the stability margin, |g| ≥ 1 is flagged divergent with open-loop values, no fabricated fixed point. Verdicts worst-first: FEEDBACK_DIVERGENT / COMPLIANCE_INVERTED / MARGIN_BREACHED / COMPLIANCE_DEGRADED / RIGID_FAITHFUL. The zero-FEA trick is time-scale separation, stated and priced: the quasi-static compliance solve evaluated algebraically along the load history, 25 N-quantized solve cache, a few solves per event. It prices its own limits — sub-5 ms load edges flagged per instant as a structural-dynamics question it refuses to answer, a member past yield voiding the elastic geometry beyond that instant. The body→corner sign mapping is applied once, documented, and a failed transient is refused rather than audited as zeros. Pure Python, headless, deterministic, self-tested (`python3 -m suspension.ghost_topology`).
- New `ui/ghost_topology.py` under the `ui/` strangulation pattern (physics stays in `suspension/`, this only orchestrates and draws): manoeuvre picker (step steer / snap oversteer / brake→throttle / curb strike), corner picker with the sign-mapping help, audited-instants slider, link tube / material / yield and chassis-tab-stiffness editor, tyre-sensitivity overrides, the verdict banner with per-verdict blurb, four metrics (worst FoS, peak Δcamber, Δtoe, loop gain with the margin-to-instability delta), the findings list, and four sub-tabs (geometry vs intent, transient margins vs the 1.5/1.0 lines, load-path shift at the worst instant, the instant table) plus a markdown handover export. Reads the live hardpoints when the Kinematics tab has set them.
- Registered in the lazy public-API facade (`suspension/__init__.py`): `ghost_topology` submodule plus `GhostCorner`, `ghost_audit`, `ghost_audit_transient`, `MemberSection`, `TireSensitivity`, `GhostThresholds`, `GhostAudit`, `GhostInstant`, `render_ghost_md`, `uniform_sections` — guarded by the existing lazy-init and public-API export tests, still green.
- Wired into the shell (tab meta, the Design & Sizing category, the render container) following the strangulation pattern; a broken tab is isolated in `try/except` and can never take the studio down.
- `tests/test_ghost_topology.py`: 24 tests pinning the closed forms (Euler Pcr, yield FoS, buckling-governed compression), the roll-centre construction, the feedback sign paths, the fixed-point self-consistency and the measured-divergence flag, stiffness monotonicity, load-path bookkeeping, the travel baseline and its clamp, every verdict boundary (stock corner RIGID_FAITHFUL, soft corner MARGIN_BREACHED at the load peak, very-soft corner COMPLIANCE_INVERTED outranking margin), the solve cache with per-instant timestamps, the fast-edge quasi-static flag, the transient sign mapping, failed-transient refusal, and the markdown report.
- `docs/BOTTLENECKS.md` gains bottleneck **#16 — the rigid lie under load**, the first audit to close the tyre-compliance feedback loop.

*(Previous build `0.26.0-fusebox` below.)*

## What changed in this build (`0.26.0-fusebox`)

**⛓️ Fusebox — new shared-spine tab (Checks & Integration)**
- New `suspension/fusebox.py`: the failure-order audit. Overload chains as ordered element lists (FoS at the element's own load share, evidence grade + staleness pricing σ via the exact Proof Engine band law — one pedigree law, fifth consumer), first-failure probabilities from deterministic fixed-grid quadrature of the minimum of independent normals with the pairwise closed-form printed for napkin checks, verdicts FUSED / COIN-FLIP / INVERTED / UNFUSED / BREACH-RISK against a sha256-sealed Fuse Charter (one confidence, one forbidden-first tolerance, designations per path), three exact fix levers per rival (soften-the-fuse floored at FoS 1.10, stiffen-the-rival, sharpen-the-grade — with honest infeasibility messages when z·r ≥ 1 means no metal can fix an unknown), the probability-weighted overload bill in $ and days, incident judging (AS-DESIGNED / SURPRISE / BREACH, every break banking the free capacity datum; a tampered charter refuses to judge), four seeded FSAE-EV archetypes whose grades tell the true story, and a pinnable markdown Fuse Map. Pure stdlib, deterministic end to end, self-tested (`python3 -m suspension.fusebox`).
- New `ui/fusebox.py` under the `ui/` strangulation pattern: pecking-order board with per-path expected bills, path & element editor (seeds resettable), fix-arithmetic panel, charter sealing + incident judging.
- Wired into all seven shell registries (tab meta, category grouping, shared spine, both description maps, the how-it-works bullets, and the render container); a broken tab is isolated in `try/except` and can never take the studio down.
- `tests/test_fusebox.py`: 27 tests pinning the quadrature against the closed form, determinism (byte-identical probabilities and markdown), the flagship 27 % coin flip, every verdict at its documented constants (BREACH-RISK outranking all, empty paths and missing severities as blind spots never passes), fix roots satisfying the pairwise equation to display precision, the fuse floor, the no-metal-fixes-an-unknown infeasibility, seal tamper-refusal, and incident verdicts with the free datum.
- `docs/BOTTLENECKS.md` gains bottleneck **#15 — the failure order nobody chose**, the first physical-consequence audit alongside the four epistemic ones.

*(Previous build `0.25.0-phantom` below.)*

## What changed in this build (`0.25.0-phantom`)

**👻 Phantom Car — new shared-spine tab (Checks & Integration)**
- New `suspension/phantom_car.py`: the margin audit. Each consumer *discloses* the design value its sizing actually uses (a built-in FSAE-EV consumption map seeds the form at nominal on purpose); every hedge is priced in σ of that quantity's own evidence-graded, staleness-inflated band — the exact Proof Engine ledger, third consumer, zero new physics. One sha256-sealed Margin Charter percentile judges the lot: **ALIGNED / STACKED** (excess priced as releasable envelope in the quantity's own units) **/ UNDER-COVERED / NAKED** (naming the evidence grade it's naked on) **/ ANTI-HEDGED**. The **two-cars detector** flags assumed values >1σ apart on the same quantity (the Integration contradiction check, applied to *assumptions* for the first time); **β = √(Σz²)** is the FORM reliability index, stating the odds each stacked load case defends against; and the **three-cars comparison** (nominal / coherent-percentile / phantom) prices, per objective, the design envelope currently spent defending cars the deck's own σ says cannot exist — reported honestly as envelope, never as promised savings. A charter with a broken seal refuses to judge, out loud. Pure stdlib, deterministic end to end, self-tested (`python3 -m suspension.phantom_car`).
- New `ui/phantom_car.py` under the `ui/` strangulation pattern: sealed-charter panel, disclosure editor (seed / demo / hand-edit), verdict board with releasable-and-exposed pricing, the two-cars detector, β per consumer, the three-cars table per objective, honest blind-spot and unresolved-key reporting, and a pinnable Margin Docket markdown export. Shares the `proof_pedigree` session map with the Proof Planner and the Saboteur — one pedigree, three consumers, on purpose.
- Wired into all seven shell registries (tab meta, category grouping, shared spine, the two description maps, the how-it-works bullets, and the render container) following the strangulation pattern; a broken tab is isolated in `try/except` and can never take the studio down.
- `tests/test_phantom_car.py`: 22 tests pinning determinism (audit and docket byte-identical), the verdict thresholds at their documented constants (ALIGNED at the charter percentile, NAKED at nominal, STACKED with releasable envelope, ANTI-HEDGED on a favourable value), the two-cars detector (contradiction named with both consumers, quiet within 1σ), β = √(Σz²) over stacked worst cases only, the phantom as the union of adverse extremes, seal tamper-evidence (an edited charter refuses to judge and computes nothing else), and honesty (unresolved keys and unaudited consumers reported, seeds never fabricating prudence).
- `docs/BOTTLENECKS.md` gains bottleneck **#13 — the margin nobody adds up**, the conservatism mirror-image of #12, closing the triangle with the Proof Engine and the Saboteur.

*(Previous build `0.24.0-saboteur` below.)*

## What changed in this build (`0.24.0-saboteur`)

**🧨 Saboteur — new shared-spine tab (Checks & Integration)**
- New `suspension/saboteur.py`: mutation catalog (thousandfold/imperial unit slips, frame Z flip, kilo-prefix slips, dropped & double-counted roll-up terms, each with its real-world story), sabotage sweep over a shadow copy of the uncertainty ledger, silent-killer classification against the objective's own 3σ envelope, tripwire catalog with per-wire deck-consistency tolerances and real-world read instructions, greedy detectability set-cover (runs until nothing catchable remains; a caller-imposed cap charges its victims to the blind-spot list), sha256-sealed pre-flight sheets, cosine fingerprinting of tripped patterns against predicted corruption signatures, honest-blind-spot reporting, markdown export. Pure stdlib, deterministic end to end, self-tested.
- New `ui/saboteur.py` under the `ui/` strangulation pattern: kill board, coverage before/after, sheet sealing, judge-a-run panel with named suspects. Shares the `proof_pedigree` session map with the Proof Planner — one pedigree, two consumers, on purpose. Can optionally judge the sweep against an open validation contract's acceptance band, answering: *could garbage hand you a PASS?*
- `tests/test_saboteur.py`: 22 tests pinning determinism, per-class detection (z-flip caught by the CG wire, lb·ft by torque-per-power, dropped terms by rolled-up mass), honesty (blind spots reported and charged, unavailable wires never offered, verified pedigrees never shrink tripwire tolerances), seal tampering refused, fingerprint correctness (injected corruption identified at cosine > 0.99, magnitude 1.0×), and uncatalogued errors admitted rather than misattributed.
- `docs/BOTTLENECKS.md` gains bottleneck **#12 — the garbage that flatters the envelope**, closing the residual #8 left open.

*(Previous build `0.23.0-frames` below.)*

## What changed in build (`0.23.0-frames`)

**🧭 Frames & Datums — new shared-spine tab (Checks & Integration)**
- New `coordinate_frames.py`: frame registry (ISO 8855, SAE J670, ISO 4130, KinematiK internal, SolidWorks-typical, custom-from-words with derived +z guaranteeing right-handedness), exact point/vector/rotation-sense transforms via one `frame → world → frame` path, floating datums resolved live from wheelbase / weight split / CG height, datum-drift detection, CSV + SolidWorks Curve-Through-XYZ I/O, sign-convention linter (below-ground / mirror asymmetry / unit sniff / envelope), judge-ready charter markdown. Pure Python, streamlit only imported inside `render()`, exact-identity self-tests.
- Tab body wired with hard isolation (`try/except`) so the convention tool can never take the studio down; live hardpoint provider filters the session hardpoint dict to 3-vectors and maps keys to human labels.
- Declaring a charter logs a Decision (`team=integration`, tags `coordinates,standard`) so the convention and its rationale survive into the Registry and next season's handover.

**Frame tags on everything leaving the platform**
- `_generic_dxf_bytes` annotation block now stamps the declared convention onto every generic DXF (aero sections, mount plates, radiator faces, brackets, gussets); the brake-rotor DXF (which builds its own R12 file) stamps the same line.
- `project.build_handover_markdown` gained `frame_tag=""` and renders a **Coordinate convention** section before the weight budget; the app passes the long-form tag, which explicitly reads **UNDECLARED** when no charter exists — formal documents never silently omit the convention.
- Integration tab banner states the declared convention above the ledger, or nudges to declare one.

**Hardpoint editor mislabel fixed**
- The editor header claimed "SAE x-rear y-right z-up". SAE J670 is Z-**down**; the internal frame is ISO 4130-style. Header corrected and now points to Frames & Datums for conversion — the tool no longer commits the exact mislabel the tab was built to end.

*(Previous build `0.22.0-unified` — team CAD library ⇄ 3D model quick-assembly preview, mission briefing onboarding, `v_retention` two-phase identity rewrite, `v_time_to_first_result` anchor fix, visitor identity fixes, `session_start` deferral — see Git history for the full notes.)*

---
