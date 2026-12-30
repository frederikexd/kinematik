# Result: partial (a race car's hottest battery cell after the driver change, from the part before it)

Read after the registration was pushed (2026-12-30, commit 7911623). The hottest cell reached **41 °C. Predicted: 38.6 °C, range
34.9 to 42.3 °C.** That is 2.4 °C too low, and the limit for a hit was 2 °C, so the test is a **partial**. All 2,131 readings
after the driver change are inside the range.

| Minute of the run | Measured, °C | Predicted, °C | Range, °C |
|---|---|---|---|
| 23 | 33 | 32.3 | 30.6 to 34.0 |
| 26 | 34 | 32.7 | 30.8 to 34.7 |
| 29 | 35 | 33.7 | 31.5 to 35.9 |
| 32 | 36 | 34.8 | 32.3 to 37.2 |
| 35 | 38 | 36.0 | 33.1 to 38.8 |
| 38 | 39.5 | 37.3 | 34.1 to 40.6 |
| 41 | 41 | 38.6 | 34.8 to 42.3 |

A straight line through the first part, not scored, reaches 38.1 °C, 2.9 °C too low.

**The choice that cost the hit.** The single best fit gave 40.2 °C, which would have been a hit. It was replaced by the middle of all
good fits before the registration, because the middle was better on the lab drives. The registration says so. The method
is not changed back because of this one result.

**What it shows.** From 20 minutes of a race car's log, with no cell data, layout or airflow, KinematiK's range held the hottest cell
for the next 21 minutes, at 1.8 times the heating load.

**What it does not show.** The middle was too low all the way, and hardly better than a straight line. The cause is not known.
It is one car on one day. For a design decision, use the top of the range, not the middle.
