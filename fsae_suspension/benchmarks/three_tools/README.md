# Three tools per feature

Twenty-seven parts of KinematiK, each against at least three outside checks. The cases and limits were committed before the
new reference models were built or run. Twenty-six are within their limits. The underfloor model misses all three of its.

| Batch | Limits | Results | Run |
|---|---|---|---|
| 1, nine checks | `limits.json` | `results.json` | `python scripts/three_tools_benchmark.py` |
| 2, eight checks | `limits_batch2.json` | `results_batch2.json` | `python scripts/three_tools_batch2.py` |
| 3, ten checks | `limits_batch3.json` | `results_batch3.json` | `python scripts/three_tools_batch3.py` |

Batch 3 also uses published numbers and measurements, not only tools. Its disclosure says which published answers had been
read, and that the brake pressures and the stopping energy had been checked by eye, before the limits were written.

## What this does and does not show

It shows the equations are solved correctly. It does not show that a real car behaves that way: every tool gets the same
inputs and the same idealisation. Some references are general programs given only the problem (CoolProp, EPANET,
CalculiX, Frame3DD, PyNite). Others are solvers given the same equations, written out again (Octave, ngspice,
python-control, and the tyre forces in the braking check), so they check the solution, not the choice of equations.

Brake bias, voltage drop and launch are checked as calculations. None of them is a measurement on a car: a real brake bias
moves with pad friction, connectors add to a wire's drop, and launch grip is an input.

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
