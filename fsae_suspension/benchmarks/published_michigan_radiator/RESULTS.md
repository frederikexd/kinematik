# Result: miss (Michigan plain-finned car radiator)

Read after the registration was pushed (2026-12-30 06:20 PST, commit efc340d). All four points are misses, so the test is
a **miss**: KinematiK predicts about half of the heat transfer the wind tunnel measured.

| Reynolds number | j measured | j predicted | Difference | |
|---|---|---|---|---|
| 500 | 0.0177 | 0.0111 | -38 % | miss |
| 1000 | 0.0117 | 0.0062 | -47 % | miss |
| 1500 | 0.0094 | 0.0048 | -49 % | miss |
| 2000 | 0.0081 | 0.0044 | -45 % | miss |

The measured values are read from the dry, plain-finned curve in Figure 5, against the figure's own axis marks (within
2 %). The paper prints a curve, not the separate test points. Its Figure 6 gives the heat transfer coefficient of the
same runs, and roughly agrees with Figure 5 at Reynolds number 1000.

**With the 1.4 factor** (reported, not scored): -28 to -13 %, also too low.

**What it shows.** On this core the model reads too low at every air speed. The registration named one possible reason
beforehand: the staggered tubes and the gaps between them stir the air, which the model leaves out. That is not tested
yet. The surface that prompted the last change to the air film had no tubes in the air's way, so agreeing with it did not
carry over to this core.

No change is made to the model against this paper alone. Until a radiator with a known rating is available, treat a heat
rating from the core geometry as rough: it can be wrong by a factor of two.
