# Result: hit (a race car's motor temperature after the driver change, from the part before it)

Read after the registration was pushed (2026-12-30, commit 5353075). The motor reached **57.5 °C. Predicted: 59.0 °C, range 54.3 to
63.8 °C.** That is 1.5 °C too high, inside the 4 °C limit, and all 1,569 scored readings are inside the range, so the test is a
**hit**.

| Minute of the run | Measured, °C | Predicted, °C | Range, °C | |
|---|---|---|---|---|
| 23 | 52.7 | 37.9 | 35.6 to 40.1 | not scored |
| 25 | 46.0 | 41.4 | 39.5 to 43.3 | not scored |
| 27 | 48.6 | 46.5 | 43.8 to 49.3 | not scored |
| 29 | 52.5 | 52.8 | 48.9 to 56.7 | |
| 32 | 53.4 | 53.3 | 49.6 to 57.1 | |
| 35 | 55.1 | 56.8 | 52.5 to 61.0 | |
| 38 | 55.9 | 58.4 | 53.8 to 62.9 | |
| 41 | 55.7 | 57.1 | 52.4 to 61.8 | |

**Compared with no model, not scored.** A straight line through the first part reaches 76.8 °C, 19 °C too high. Taking the
highest temperature of the first driver, 54.5 °C, is 3.0 °C too low. That simple guess is inside 4 °C too, because the second driver's
load was only 1.4 times the first's.

**What it got wrong.** Right after the restart it was 15 °C too low: the motor stayed hot during the stop, where the method let it cool
as if it were driving. The registration left out the first 5 minutes of the 90 % rule because nothing was logged in the stop. With them,
82 % of the readings are inside the range, which would have made this a partial.

**What it shows.** From 20 minutes of a race car's log, with no motor data or cooling data, the method gave the motor's temperature for the
next driver within 4.4 °C at every scored reading.

**What it does not show.** One motor, one car, one day, and the same log as the battery test. It says nothing about a motor near its
limit, or about the windings, which can be hotter than the sensor. After a stop, do not trust the first 5 minutes.
