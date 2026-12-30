# Blind registration: a car radiator's heat at two air speeds, from two measured points

Registered 2026-12-30T22:15:06Z, before the scored runs' water outlet temperatures were read. Source: D. Taler, Experimental
determination of correlations for mean heat transfer coefficients in plate fin and tube heat exchangers, Archives of
Thermodynamics 33 (2012) no. 3, 3-26, Table 1, free at journals.pan.pl.

**The question.** A team measures its radiator at two air speeds. Can KinematiK give the heat at others, within the range
it reports? This is the first blind test of the two-point method (`suspension.radiator_from_point`). The core's fins and
tubes are not used, only its width and height, for the air flow.

**The data.** One car radiator (plain plate fins, two rows of oval tubes, two water passes), 57 runs at four air speeds
from 1.00 to 2.20 m/s and water flows from about 860 to 2,190 L/h. The paper states that the heat on the water and air
sides agrees within 4 % in every run.

**What was seen, stated plainly.** Seen: the setup, every run's air speed, water flow and inlet temperatures, and all
columns of six starting runs. Not seen: any outlet temperature, heat or heat transfer coefficient of the other 51 runs, or
the paper's fitted results. The table was read through a text extraction of the PDF that was asked to leave those out.
The numbers used are checked against the PDF itself when the result is scored.

**Which runs.** Fixed by rule, not by looking: the lowest, a middle and the highest water flow measured at all four air
speeds. In each, the runs at 1.00 and 1.77 m/s are the starting points, and those at 1.27 and 2.20 m/s are predicted.
Starting runs: 1 and 36, 9 and 41, 18 and 46.

**Predicted heat,** at each run's own water flow and inlet temperatures:

| Run | Air speed, m/s | Water flow, L/h | Heat, kW | Range, kW |
|---|---|---|---|---|
| 19 | 1.27 | 865.8 | 10.07 | 9.57 to 10.52 |
| 47 | 2.20 | 865.2 | 12.56 | 11.82 to 13.24 |
| 27 | 1.27 | 1478.4 | 11.13 | 10.62 to 11.56 |
| 52 | 2.20 | 1476.6 | 14.95 | 14.12 to 15.70 |
| 35 | 1.27 | 2188.8 | 11.59 | 11.09 to 12.03 |
| 57 | 2.20 | 2186.4 | 15.94 | 15.08 to 16.70 |

**Scoring:**

- Measured heat is the water side: flow times temperature drop, with the same water properties as the prediction.
- Each run: a hit if the measured heat is inside KinematiK's own range above (about 5 % either way), a partial if the
  prediction is within 10 %, otherwise a miss. **The worst of the six decides the test.** These limits are tighter than the
  20 % and 35 % of this project's other radiator tests, because two measured points are used.
- Reported next to it, not scored: the error without a model, taking the heat at 1.77 m/s as unchanged apart from the inlet
  temperatures.
- A starting or scored value that turns out to be misread is corrected from the PDF, with both versions shown. Not scorable
  if a scored run's outlet temperature is missing from the table.

**Declared limits.** One radiator in one laboratory, air speeds of 1.00 to 2.20 m/s, much slower than on a car at speed. The
predictions at 1.27 m/s lie between the starting points and those at 2.20 m/s just beyond them (2.20 m/s is 1.24 times the higher
one), so this is easier than a prediction from dimensions. A sensor error of 0.1 °C moves a prediction by up to about 4 %.
No change to the model against this result.

| File | sha256 |
|---|---|
| predictions.json | `8acf76befaf5721e986c82a99504fef6efbbcdc5e5a881611e6f786fd219b23e` |
| fsae_suspension/scripts/taler_radiator_predict.py | `aa5b370a88e8670ea1166515be0ff6911d3fb856b19ca97cfdd4a56a9c1dec2f` |
| fsae_suspension/suspension/radiator_from_point.py | `7e182d04557cb1deb142bfc5b8d4d083eb1e5d31769d1b5bd0d08279541309d6` |
| fsae_suspension/suspension/cooling.py | `d4fee5710f332957629d788027f6e4f982b94b56a4753f1d5ada30559b669f9d` |
| fsae_suspension/suspension/radiator_check.py | `1fd9087dfd6cd01627e9267f8b05323f58b370e2c21e2bd635d7a7cc228fafa0` |
