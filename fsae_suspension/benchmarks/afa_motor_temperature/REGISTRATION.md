# Blind registration: a race car's motor temperature after the driver change, from the part before it

Registered 2026-12-30T23:49:27Z, before any motor temperature after the driver change was looked at. Source: the public log of a Formula Student
Korea 2023 endurance (27 August 2023), https://github.com/luftaquila/fsk-endurance, commit `3508404`, not copied here. It is the
same log as the [battery test](../afa_battery_temperature/REGISTRATION.md).

**The question.** From the first driver's log, can the same method also predict the motor's temperature for the second driver? The
motor type, its cooling and the coolant temperature are not used. The method was made for battery cells and is used here
**unchanged**, with the motor's current (from its two measured parts, Id and Iq) instead of the pack's.

**What was seen, stated plainly.** Seen: the motor's current and speed for the whole run, the motor temperature up to the stop
(33 °C at the start, 54.5 °C at the highest), and the battery test's result: a partial, 2.4 °C too low. Not seen: any
motor temperature after the stop. Tried beforehand, inside the first part only: fitted on the first 10, 12 and 15 minutes, the
method predicted the highest temperature up to the stop within 1.1 °C, and every reading was inside its range. The rule
below, with the 5 minutes left out, was set after the prediction was made.

**Predicted highest temperature after the stop: 59.0 °C, range 54.3 to 63.8 °C.**

| Minute of the run | Motor, °C | Range, °C |
|---|---|---|
| 23 | 37.9 | 35.6 to 40.1 |
| 26 | 45.8 | 43.1 to 48.6 |
| 29 | 52.8 | 48.9 to 56.7 |
| 32 | 53.4 | 49.6 to 57.1 |
| 35 | 56.8 | 52.5 to 61.0 |
| 38 | 58.4 | 53.8 to 62.9 |
| 41 | 57.1 | 52.4 to 61.8 |

**Scoring:**

- **Hit:** the highest reading after the stop is within 4 °C of the prediction, and at least 90 % of the readings from 5 minutes
  after the restart are inside the range.
- **Partial:** not a hit, but the highest reading is inside the range.
- **Miss:** the highest reading is outside the range.
- The first 5 minutes after the restart do not count for the 90 %, only for the highest reading. Nothing was logged during the 199
  seconds of the stop, so it is not known if the pump and fan ran. 5 minutes is about two of the fitted cooling times
  (2.6 minutes each). The share with those minutes is reported too.
- Reported next to it, not scored: a straight line through the readings before the stop reaches 76.8 °C, and the highest
  reading before the stop was 54.5 °C.
- Not scorable if the readings after the stop are missing for more than 5 minutes or stay stuck at one value.

**Declared limits.** One motor, one car, one day. The second driver's mean squared motor current is about 1.4 times the first's. Losses
that depend on speed are not in the method; the average speed is 1.1 times the first driver's. The coolant is taken as
starting at the motor's first reading and staying there. The range was set on battery cells, not motors. The sensor's
place in the motor is not known, and the windings can be hotter. No change to the method against this result.

| File | sha256 |
|---|---|
| predictions.json | `cc0d931e5b9aa595e5246724c719aa1b09b60c931d785dded3860d6b57f51b75` |
| fsae_suspension/scripts/afa_motor_predict.py | `76ecde8c5e656afc79965a353d0c974162e121d6c0ba8a20c687e21a1c1ef370` |
| fsae_suspension/suspension/cell_temp_log.py | `e3d4ce55685b512f427090ed01a0a763712a28874abe2c7c6b20dad7fb4d04f8` |
