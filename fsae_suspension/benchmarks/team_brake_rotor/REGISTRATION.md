# Blind registration: brake rotor temperatures over a team's next session

Registered 2026-12-16T16:50:00Z, before the session exists: the team's new rotors are still being made and it runs
in January 2027 at the earliest.

A US Formula SAE team shared its new rotors (solid steel, slotted), the car, its pads and its IR rotor sensors. On
the session, it will log time, vehicle speed and front brake pressure, plus one front and one rear rotor IR
temperature, and note the bias dial setting, the car's mass and the ambient. It sends the speed and pressure first
and holds the temperatures back until KinematiK's prediction from this locked model has been sent to it. The
prediction is the sensor's reading for each of the two rotors through the whole session, cool-down included. The
team's inputs and the full registration (settings, assumptions and scoring) are held privately until the team agrees
in writing to publish them. This file fixes them before the comparison: anyone can later check the published files
against these checksums.

Before locking, the team confirmed in writing that the registration predicts the same thing it will compare (what,
where on the car, in which convention and at which condition), following docs/registration-checklist.md.

| File | sha256 |
|---|---|
| registration.json | `6234a69fa735b350a3a36ee877fa3a704bd361d6d47ecfef8543e480f2601ab3` |
| inputs.json (team data) | `33bb9681814eac6e4dea08fa24dd8510766a2f60f209b7022025fb4279aa5b96` |

Model: `suspension.brake_session.predict`. Solver files as they stood at registration:

- `fsae_suspension/suspension/brake_session.py`: `5a00ca8411f2ac407a578914eeb8a54330c79d95c01b31117ac2ac2d9429263d`
- `fsae_suspension/suspension/brake_thermal.py`: `e41876516b143a3d92b25106fa2eda7633a909c532a54037a8684d5b8df9134c`

Scoring, as registered, for the front and the rear rotor on their own: the predicted reading's peak and its RMS
difference over the whole log are each a hit within the larger of 15 % of the logged rise above ambient and 30 °C,
and a partial within the larger of 30 % and 60 °C (both fixed numbers sit above the sensor's stated ±24 °C). The
cool-down time constant, from 30 s after the last brake application, is a hit within 25 % and a partial within
50 %, scored only if that stretch lasts at least 120 s. Every rotor and metric is reported, misses included.

Declared uncertainties, fixed now: the rotor's surface emissivity under the sensor (scored at 0.6, with 0.4 and 0.8
reported alongside: the sensor is calibrated at 0.99, so it reads a steel rotor low), the share of braking done by
the engine (0.10 g assumed while the brakes are on), the bias dial standing for a pressure split, the car's mass
after a rebuild, and convection from a line measured on a different FSAE car. No tuning against this data: any
change is registered with its reason and scored on a new session.

## Team

Knights Racing Formula SAE, University of Central Florida. Named with the team's written approval on 2026-12-19,
after registration; nothing above has changed.
