# Blind registration: heat rejected by a team's radiator on its car

Registered 2026-12-25T04:33:47Z, before the team's test and before any measured data was received.

A Canadian student team will test its car and log the water flow and the water temperature before and after its
radiator. KinematiK predicts the heat the radiator takes out of the water, in W, from the radiator's geometry, for any
air speed, water flow and temperatures the team logs. The team asked not to be named for now. Its details, the
predictions and the full registration are held privately until it agrees in writing to publish them. This file fixes
them before the test: anyone can later check the published files against these checksums.

Before locking, the team stated in writing that it will compare the prediction with its own data and can log what the
comparison needs, following docs/registration-checklist.md.

| File | sha256 |
|---|---|
| registration.json | `ccc51aa1ae4d9cc502a87d5deb635285d76facb53cf6782d6fe6747ebcbf879f` |
| predictions.json | `2e63bc9ce332e303c0ce17175a9a3f0614d6ed5b838438a580c622c55c4240b2` |
| inputs.json (team data) | `275dd2afe6547fd3d4405bcd0ce1cb1694798beab0e9e5607f8337e93efd0380` |
| predict.py | `b4b5cbb98c42782e9c184881952768c2332d6f55ea3b1f08ed556ec5ac81c284` |

Model: KinematiK's heat transfer from the core geometry, with a factor of 1.4 on its UA. The factor comes from one
earlier radiator ([the miss it came from](../../../docs/case-studies/uon-cooling-blind-miss.md)). The script holds the
radiator's dimensions, so it stays private with the rest. Solver files as they stood at registration:

- `fsae_suspension/suspension/radiator_geometry.py`: `0bd2ab1e25ac8b63a8cd8cd37d7a69a0f171d885307cdac793a088a03f6647e8`
- `fsae_suspension/suspension/cooling.py`: `0a36d38e5423db934f3e34edaa409344565d42f456524e1102ee8db4ce0b37b3`

Scoring, as registered:

- A steady stretch is at least 60 s with the water flow within 5 %, the water inlet within 1 °C and the air speed
  within 10 %. Each one: a hit within 20 % of the measured heat, a partial within 35 %, otherwise a miss.
- The stretch with the largest water temperature drop decides the verdict. Every steady stretch is reported, misses
  included.
- The air speed is the mean at the face of the core, not the car's speed. How to get it is agreed with the team in
  writing before any measured heat is received. Without it nothing is scored.
- Not scorable without a steady stretch, with a water temperature drop under 2 °C, or if the team's own uncertainty on
  the measured heat is above 20 %.

Declared assumptions: all the air at the stated speed passes through the core; plain water; plain fins, with the 1.4 on
top. If the fins had louvres, the heat would be higher, by more as the air speed rises. No tuning against this data: any
change is registered with its reason and scored on a new test.
