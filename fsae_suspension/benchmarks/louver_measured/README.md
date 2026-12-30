# Louvered fins from dimensions alone (open checks, not a blind test)

`radiator_geometry.j_louver` is the correlation of Chang and Wang (Int. J. Heat Mass Transfer 40, 1997, 533-544), made from
91 measured heat exchangers. It is compared here with measured Colburn j values it was not fitted to by this project:

| Source | Cores | Points | Formula against measured |
|---|---|---|---|
| Yang and Clark 1975, car radiator (`michigan_louvered.csv`) | 1 | 7 | -12 % to +2 % |
| Kim and Bullard 2002, Int. J. Refrigeration 25, 390-400, Figure 7a and 7c (`two_papers.csv`) | 6 | 30 | -24 % to +38 % |
| Dong et al. 2007, Energy Conversion and Management 48, 1506-1515, Figure 8 (`two_papers.csv`) | 11 | 181 | -18 % to +94 % |

The worst errors are all in Dong's cores, whose fins stand further apart (2.0 to 2.5 mm) than their louvers are long
(1.2 mm), at a louver Reynolds number below 600. Above 1000 the same cores are within about 30 %.
`radiator_geometry.louver_error_range` is set to hold every point above.

**Read with care.** All values are read from graphs, to within a few percent. Dong et al. do not give the louver length or
the tube pitch. The length used, 0.835 of the fin height, makes the formula 23.5 % high on average for the one core where
they state that figure themselves; the tube pitch is taken as the fin height plus 2.5 mm. Dong et al. state 9.6 %
uncertainty on their heat transfer coefficients, Kim and Bullard 12 %. The measured values were seen before the range was
set, so this is not a prediction.
