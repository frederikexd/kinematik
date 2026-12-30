# Blind registration: a race car's battery temperature after the driver change, from the part before it

Registered 2026-12-30T23:38:24Z, before any battery temperature after the driver change was looked at. Source: the public log of a Formula
Student Korea 2023 endurance (27 August 2023), https://github.com/luftaquila/fsk-endurance, commit `3508404`. The log is not
copied into this repository.

**The question.** A team has the current and one cell temperature from the first driver. Can KinematiK give the hottest cell's
temperature for the second driver, within the range it reports? This is the first blind test of `suspension.cell_temp_log`. The
cell type, layout, cooling and air temperature are not used.

**What was seen, stated plainly.** Seen: the pack's current, voltage and charge and the motor speed for the whole run, and the
hottest and coldest cell up to the stop (hottest: 28 °C at the start, 33 °C at the stop after 19.8 minutes). About the
temperatures after the stop, only that they are whole numbers and exist. Not seen: any of their values. A script split the log
at the stop before showing temperatures. The second part was not plotted or summarized.

**What changed on the way.** The method was practiced on lab drives of another cell (`benchmarks/cell_temp_log`). That practice led
to using the middle of all good fits instead of the single best one, and a slightly wider range. This was after the first
fit of the race log's first part (which gave 40.2 °C, range 35.2 to 41.9), and before any temperature of the second part was read.

**Predicted highest temperature after the stop: 38.6 °C, range 34.9 to 42.3 °C.**

| Minute of the run | Hottest cell, °C | Range, °C |
|---|---|---|
| 23 | 32.3 | 30.6 to 34.0 |
| 26 | 32.7 | 30.8 to 34.7 |
| 29 | 33.7 | 31.6 to 35.9 |
| 32 | 34.8 | 32.3 to 37.2 |
| 35 | 36.0 | 33.1 to 38.8 |
| 38 | 37.3 | 34.1 to 40.6 |
| 41 | 38.5 | 34.8 to 42.3 |

**Scoring** (the log's temperatures come in steps of 1 °C, so 0.5 °C is added to both ends of the range):

- **Hit:** the highest reading after the stop is within 2 °C of the prediction, and at least 90 % of all readings after the stop are
  inside the range.
- **Partial:** not a hit, but the highest reading is inside the range.
- **Miss:** the highest reading is outside the range.
- Reported next to it, not scored: a straight line through the readings before the stop, which reaches 38.1 °C. It is
  close to the prediction here, so a hit shows that the method works on a real car, not that it beats a ruler.
- Not scorable if the readings after the stop are missing for more than 5 minutes or stay stuck at one value.

**Declared limits.** One car on one day. The second driver's mean squared current is about 1.8 times the first's, near the end of
the 0.5 to 2 where the range held in practice. For the 192 seconds of the stop nothing was logged, and no current is assumed. The
air is taken as the first reading, 28 °C. The range is wide, because 20 minutes with 1 °C steps hardly show how fast the cells
cool. The readings are the battery management system's sensors, not the inside of the cells. No change to the method against
this result.

| File | sha256 |
|---|---|
| predictions.json | `3154e065206462abc0758186a9c694ff478dab90e6d18711be377b6eb4551a92` |
| fsae_suspension/scripts/afa_battery_predict.py | `321159881b074cf4b4c6673ee620b70b3641b43aac61a6169c0e9340bd618c3f` |
| fsae_suspension/suspension/cell_temp_log.py | `e3d4ce55685b512f427090ed01a0a763712a28874abe2c7c6b20dad7fb4d04f8` |
