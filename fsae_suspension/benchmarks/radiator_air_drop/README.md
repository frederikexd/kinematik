# A radiator core's pressure drop on the air side (an open check, not a blind test)

`suspension.radiator_air` against published measurements. Every point was seen before the correction and the range were set.

| Source | Cores | Points | Measured / calculated |
|---|---|---|---|
| Dong et al. 2007, Energy Conversion and Management 48, 1506-1515, Figures 5b, 6b and 7b (`louvered.csv`) | 12 louvered | 175 | 0.87 to 1.38, median 1.11 |
| Kim and Bullard 2002, Int. J. Refrigeration 25, 390-400, Figure 4 (`louvered.csv`) | 3 louvered | 15 | 0.71 to 1.36, median 0.96 |
| Yang and Clark 1975, Int. J. Heat Mass Transfer 18, 311-317, Figure 5 | 1 plain | 3 | within 6 % on the friction factor |

**The correction of 1.3.** The friction formula of Dong et al., used as printed, read about 30 % low against the pressure drops in
their own paper and 20 % low against Kim and Bullard's. The first paper does not give its tube spacing. It is taken here as
the fin height plus 2.5 mm, as in `benchmarks/louver_measured`, and a wrong guess there would show up as exactly such an
offset. So 1.3 is a middle value, and the range, 0.7 to 1.4 times the result, is wide enough for all 190 points.

**Read with care.** Dong's points are read from vector drawings, Kim and Bullard's by eye from a small graph, to about 5 %. Air speeds
0.75 to 18 m/s, fin pitch 1.4 to 2.5 mm, core depth 16 to 65 mm. Denser fins, such as 1.3 mm, are outside what was checked. The
fins' own size must be known: with a guessed fin height or louver, expect more than this range. Only three points check plain
fins, so their range, 0.8 to 1.25, is a judgement. The most air a car's speed can push through is an upper limit from the
dynamic pressure, not a prediction for a duct, and has not been checked on a car.
