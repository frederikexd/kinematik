# Result: lift-curve slope of nine untapered wings, NACA TN 1669, blind

Scored 2026-12-20 against the registration pushed at 21:14:16 PST (commit 08dc5ac), before the results were read. The
report tested exactly the nine planforms predicted.

**7 hits, 1 partial, 1 miss** (hit within 5 %, partial 5 to 10 %, miss over 10 %, set beforehand):

| Wing | Aspect ratio | Sweep | Measured (1/deg) | KinematiK (1/deg) | Difference | Verdict |
|---|---|---|---|---|---|---|
| 1 | 1.34 | 0° | 0.0279 | 0.0331 | +18.7 % | miss |
| 2 | 1.34 | 45° | 0.0315 | 0.0317 | +0.7 % | hit |
| 3 | 1.34 | 60° | 0.0285 | 0.0290 | +1.6 % | hit |
| 4 | 2.61 | 0° | 0.0487 | 0.0519 | +6.4 % | partial |
| 5 | 2.61 | 45° | 0.0463 | 0.0458 | -1.1 % | hit |
| 6 | 2.61 | 60° | 0.0360 | 0.0375 | +4.2 % | hit |
| 7 | 5.16 | 0° | 0.0688 | 0.0710 | +3.1 % | hit |
| 8 | 5.16 | 45° | 0.0557 | 0.0572 | +2.7 % | hit |
| 9 | 5.16 | 60° | 0.0431 | 0.0440 | +2.2 % | hit |

Read from the report's Figure 5 at 300 dpi, axes calibrated on its gridlines, each marker at its centre dot (about
±0.0002 per degree). For wings 8 and 9 the centroid search stopped on the diamond's outline, so the dot was read by eye;
the centroid readings (0.0551 and 0.0426, +3.8 and +3.5 %) give the same verdicts.

**What it shows.** KinematiK's vortex lattice over-predicts at 8 of 9 wings, the direction stated beforehand for an
inviscid thin plate. It is within 4.2 % at every swept wing and at aspect ratio 5.16 unswept. The two misses from
5 % are unswept wings at low aspect ratio: 6.4 % high at 2.61 and 18.7 % at 1.34. That matches the ARC CP-916 test,
which hit at aspect ratios 4 and 2.5 and missed at 0.5: below an aspect ratio of about 2.5 an unswept wing's measured
slope near zero lift falls under linear theory (the report notes the slope of its low-aspect-ratio wings rising with
lift), so KinematiK reads high there.

For an FSAE wing: trust the lift slope within about 5 % for aspect ratios above about 3, or for a swept element; below
that, expect it to read high.
