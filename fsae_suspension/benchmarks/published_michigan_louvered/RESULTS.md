# Result: hit (louvered car radiator, from one measured point)

Read after the registration was pushed (2026-12-30 06:30 PST, commit bb07942). All three points are hits, so the test is
a **hit**. All three are also within the stricter 10 %.

KinematiK was given one measured value, U = 93.3 W/m²K at Reynolds number 1000, and predicted the others:

| Reynolds number | U measured (W/m²K) | U predicted (W/m²K) | Difference | Without the scaling |
|---|---|---|---|---|
| 500 | 71.1 | 71.2 | +0.1 % | +31 % |
| 1500 | 108.3 | 108.2 | -0.1 % | -14 % |
| 2000 | 119.7 | 119.6 | -0.1 % | -22 % |

The measured values are read from the dry curve in Figure 2, against the figure's own axis marks (within 1 %). The paper
prints a curve, not the separate test points, and states about 5 % uncertainty. So agreement to 0.1 % is partly luck: what
the test shows is that the scaling is right to within a few percent here.

**What it shows.** From one measurement of a radiator, KinematiK gives its heat transfer at half and at twice the air
flow. The last column holds the measured value constant, and would have missed at two of the three points on the 20 % limit.

**What it does not show.** That KinematiK can rate a radiator from its dimensions. On the plain-finned core in the same
paper that missed by about half ([result](../published_michigan_radiator/RESULTS.md)). This is one core in one wind
tunnel, at one water condition and Reynolds numbers 500 to 2000, and the same paper's other two cores were used for open
practice first.
