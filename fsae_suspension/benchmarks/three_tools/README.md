# Three tools per feature

Features that had been checked against one tool or a formula only, each run against three independent tools. The cases
and limits in `limits.json` were committed before the reference models were built or run. Results: `results.json`.
Run it with `python scripts/three_tools_benchmark.py`.

Repairs to the reference side, made after the first attempt; KinematiK and the limits were not touched:

- OpenSees flexure and tube: the convergence test was a residual force limit tighter than the solver can reach
  (1e-8 N, on loads of thousands of newtons), so OpenSees stopped without an answer. It now tests the displacement
  increment (1e-9 mm). No comparison had been seen for these two checks.
