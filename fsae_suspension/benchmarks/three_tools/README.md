# Three tools per feature

Fifty-six parts of KinematiK, each against at least three outside checks. The cases and limits were committed before the
new reference models were built or run. Forty-nine are within their limits against every reference. The underfloor model misses
all three of its, and six parts miss some of theirs (batches 4 and 5 below).

| Batch | Limits | Results | Run |
|---|---|---|---|
| 1, nine checks | `limits.json` | `results.json` | `python scripts/three_tools_benchmark.py` |
| 2, eight checks | `limits_batch2.json` | `results_batch2.json` | `python scripts/three_tools_batch2.py` |
| 3, ten checks | `limits_batch3.json` | `results_batch3.json` | `python scripts/three_tools_batch3.py` |
| 4, seven checks: the parts that came with the 2027 rules | `limits_batch4.json` | `results_batch4_round1.json`, then `results_batch4.json` | `python scripts/three_tools_batch4.py` |
| 5, 22 checks: every part that had fewer than three outside checks | `limits_batch5.json` | `results_batch5_round1.json`, then `results_batch5.json` | `python scripts/three_tools_batch5.py` |

Batch 3 also uses published numbers and measurements, not only tools. Its disclosure says which published answers had been
read, and that the brake pressures and the stopping energy had been checked by eye, before the limits were written.

## What this does and does not show

It shows the equations are solved correctly. It does not show that a real car behaves that way: every tool gets the same
inputs and the same idealisation. Some references are general programs given only the problem (CoolProp, EPANET,
CalculiX, Frame3DD, PyNite). Others are solvers given the same equations, written out again (Octave, ngspice,
python-control, and the tyre forces in the braking check), so they check the solution, not the choice of equations.

Brake bias, voltage drop and launch are checked as calculations. None of them is a measurement on a car: a real brake bias
moves with pad friction, connectors add to a wire's drop, and launch grip is an input.

## Batch 5: what the first run found

Three parts were wrong and were corrected, so their second run confirms the corrected code and is not a first test:

- **CAN response time.** It counted messages that arrive while the frame is already being sent, which can't interrupt it. In the
  published example it said a message would miss its period, and it doesn't. It now follows Davis et al. (2007), and gives the
  same times as pycpa for 1,473 messages on 300 random buses (a check made afterwards, not scored).
- **Wax hold time.** It used the heat a cell without wax keeps. That left out the heat capacity of cell and wax over the melt
  window, so the time was 14 to 28 % short, and it left out that a cell held at 45 °C gives less heat to the air than a hotter
  bare one, so it could say the wax never melts when it does. It now solves cell and wax together.
- **Pad fade fit.** Points on the floor of the fade curve pulled the line down: half the slope and an onset 79 °C too low.

Four parts keep a miss:

- **Trace heating, bare board.** KinematiK allows 31 to 46 % more current than Adam's simulations and a conduction model in
  scikit-fem. On boards with a copper plane it is within 11 %. It is calibrated on measurements from 1956, and Adam could
  reproduce those only with copper on the back. This is the unsafe side; the app's IPC-2152 warning is there for it.
- **Coolant heat.** The default share, 22 % of the fuel's energy, is above the 12.3 % (highest 16.9 %) measured on a 1.4 L
  flex-fuel engine. It is inside two other measured ranges, one of them a Formula SAE engine, and Heywood's.
- **Tire fit.** One of four aircraft tires, a cast one that peaks early, is 12.7 % of its peak off at 2 degrees.
- **Wing near the ground.** At half a chord above the road AeroSandbox reads 6.3 % less lift. The two ring-vortex tools agree
  within 2.4 %. A likely cause: AeroSandbox was set to send its wake straight back from each panel, not along the wing first.

What these do not show: ThermicPatch, SimulForge and Proof Planner are checked as equations. Their inputs (a tire's heat
numbers, an actuator's data, the uncertainty of an evidence grade) and the ledger's thresholds are still KinematiK's own.
SimulForge's reference runs take the roll motion from KinematiK. The tire fit wants 50 points, so each of Calspan's four was
entered 13 times. The tire forces, trace currents, response times and heat balances had been read before the limits were
written; `limits_batch5.json` says so, and lists the changes made to it before the runs.

Repairs to the reference side, made while the models were being built: the first InverseGenesis target asked for a static camber
the geometry can't change; the ledger reader took a warning's name wrong; one ngspice run was too short.

## Batch 4: what the first run found

The first run was made with KinematiK as it was (`results_batch4_round1.json`). Two parts were wrong and were corrected
afterwards, so their second run confirms the corrected code and is not a first test:

- **Tracks that cross on a board.** The gap between a high-voltage track and another was measured from their ends only, so two
  tracks that cross on different layers got a gap of up to 7.8 mm (28 of 200 random pairs) instead of none. The spacing check
  could miss them.
- **Tilt table angle.** It used the narrower axle, also when the weight split was known. A rigid car rolls over the line between
  its two outer tires, so the track at the center of gravity counts. It read up to 3.1 degrees low when the two tracks differ,
  which is the safe side. Without a weight split it still uses the narrower axle.

Two misses stay:

- **Event points, Formula Student UK.** 19 of 20 scores agree within 0.05 points. The slowest endurance finisher (2,229.38 s)
  got 0.40 points more than the formula gives. The cause is not known. The UK rows were read from a search engine's text of the
  official files and are only a part of them.
- **Module columns, CalculiX.** On plates held at both ends CalculiX reads up to 7 % higher. Its beams are made of solid
  elements, and a wide plate held at its ends can't narrow sideways, which column formulas leave out. With Poisson's ratio at
  zero those six agree within 0.6 % (a check made afterwards, not scored). KinematiK's strength is the lower one.

Disclosed before the run: the twelve SES cases had already been compared when the module check was written. The SES's mount
loads were added as a fourth reference afterwards.

Repairs to the reference side, made after the first attempt; KinematiK and the limits were not touched: OpenSees' column needed
a search for the buckling load instead of a straight line from a small load, which read 3.5 % off scikit-fem as well; PyNite's rigid arms were too stiff to
solve; two mounts on one line need the pack held against swinging; MuJoCo's car stood on feet that let it sink.

## The underfloor misses

This is the first floor model. These misses led to a new one ([underfloor_open](../underfloor_open/RESULTS.md)).

Downforce coefficient, KinematiK against the wind tunnel. Limit 30 %.

| Body | Measured | KinematiK |
|---|---|---|
| Southampton 2003, 5 and 10 deg ramps, six points (first run 2026-11-25) | 0.62 to 1.62 | 4.9 to 77 |
| Cranfield 2019, 17 deg ramp, h/d 0.191 (Ehirim et al.) | 1.915 | 69.4 |
| Southampton rake body, 6.2 deg, h/H 0.129 (Kekus-Kumor and Angland) | 0.360 | 1.56 |

For the Cranfield body the nose and the start of the ramp are not printed; they were taken from the 2003 body it follows.
A fourth reference was registered, two-dimensional CFD in SU2. It was stopped after about 1,900 of 6,000 iterations on two of
the four cases, still swinging between about 6 and 8, so it is not scored and gives no result either way.

## Largest differences, batches 1 and 2

- Air viscosity: 1.3 % against Cantera, which uses kinetic theory; 0.45 % against CoolProp.
- Coolant pipe: 1.1 % against Colebrook. KinematiK uses Haaland's explicit formula, quoted at about 2 %.
- Tube buckling: 0.9 % against CalculiX, whose beam has shear flexibility and Euler's formula does not.
- Throttle return time: 0.76 %, up to 0.5 ms late. The time is the end of the 0.5 ms step in which the plate closes.
- Compliance steer: 0.0027 deg against the three linear tools, inside the 3 % limit but over the 0.002 deg one (either is
  enough, as registered in `../compliance`). The nonlinear solve agrees to 4e-7 deg.
- Everything else: under 0.15 %.

The third element was corrected against OpenSees first (`../third_element_opensees`, first run missed), so its two new
tools confirm the corrected code; they are not a first test.

Repairs to the reference side, made after the first attempt; KinematiK and the limits were not touched:

- OpenSees flexure and tube: the convergence test was a residual force limit tighter than the solver can reach
  (1e-8 N, on loads of thousands of newtons), so OpenSees stopped without an answer. It now tests the displacement
  increment (1e-9 mm). No comparison had been seen for these two checks.
- MuJoCo, brakes and launch (batch 3): the first models gave the wrong friction (a disc its pads went through, and nearly
  massless spinning wheels), and read far from KinematiK. They were rebuilt, and now stop with an error unless the average
  friction is the one they were given, a check that does not involve KinematiK.
- SU2 aerofoil (batch 3): its pressure was scaled twice, so the first comparison missed by a factor of 1,100. After the
  correction the mesh was refined until the nose read Cp = 1.
- pandapipes: the fluid was created with the wrong call, so it stopped before giving an answer.
