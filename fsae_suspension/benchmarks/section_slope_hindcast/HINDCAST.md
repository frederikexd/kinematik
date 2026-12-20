# Hindcast: section lift-curve slope on the 45 wings already scored

**Not a blind test.** Every wing here was seen before `suspension/aero/section_slope.py` was written. The test that
counts is the next registration on wings it has not seen.

The correction: a real section lifts less than the thin-airfoil 2 pi per radian of the lattice, and Helmbold's
relation carries that to the wing. Default rule, fixed before this hindcast was run: section slope 0.100 per degree
for airfoil sections, no correction for sharp-edged flat plates. Run `python hindcast.py`.

| Dataset | Wings | Before | After | Median error before | After |
|---|---|---|---|---|---|
| ARC CP-916 | 5 | 2 hits, 2 partials, 1 miss | 3 hits, 1 partial, 1 miss | +5.2 % | +3.4 % |
| NACA TN 1669 | 9 | 7 hits, 1 partial, 1 miss | 6 hits, 2 partials, 1 miss | +2.7 % | -2.3 % |
| NACA TN 1671 | 3 | 1 hit, 2 partials | 3 hits | +8.3 % | +3.3 % |
| NACA TN 2445 | 28 | 6 hits, 9 partials, 13 misses | 14 hits, 12 partials, 2 misses | +9.6 % | +4.0 % |
| All | 45 | 16 hits, 14 partials, 15 misses | 26 hits, 15 partials, 4 misses | +7.6 % | +2.5 % |

What it costs: two swept TN 1669 wings that were hits now read 5 to 6 % low. The same NACA 0012 wing (60°, aspect
ratio 2.6) measured 6 % apart in TN 1669 and TN 2445, so tunnel-to-tunnel scatter of that size limits any correction.

What it does not fix: unswept thick wings of low aspect ratio (ARC CP-916 at 0.5, TN 1669 at 1.34) still read 13 to
17 % high. Helmbold puts almost none of the section loss there; the likely cause is the rounded tips, not the section.

Choosing a single factor by least squares, fitted on three datasets and tested on the fourth, moves TN 2445 from 6
hits and 13 misses to 12 hits and 2 misses, and TN 1669 from 7 hits to 3. The fixed 0.100 default was kept rather than
any fitted value.
