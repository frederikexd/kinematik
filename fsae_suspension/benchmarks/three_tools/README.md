# Three tools per feature

Seventeen features that had been checked against a formula, or one or two tools, now each against at least three.
The cases and limits were committed before the new reference models were built or run. All 17 are within their limits.

| Batch | Limits | Results | Run |
|---|---|---|---|
| 1, nine checks | `limits.json` | `results.json` | `python scripts/three_tools_benchmark.py` |
| 2, eight checks | `limits_batch2.json` | `results_batch2.json` | `python scripts/three_tools_batch2.py` |

## What this does and does not show

It shows the equations are solved correctly. It does not show that a real car behaves that way: every tool gets the same
inputs and the same idealisation. Some references are general programs given only the problem (CoolProp, EPANET,
CalculiX, Frame3DD, PyNite). Others are solvers given the same equations, written out again (Octave, ngspice,
python-control, and the tyre forces in the braking check), so they check the solution, not the choice of equations.

## Largest differences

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
- pandapipes: the fluid was created with the wrong call, so it stopped before giving an answer.
