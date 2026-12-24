# Blind registration: heat rejected by a team's radiator on its bench

Registered 2026-12-24T19:42:12Z, before any measured heat or outlet temperature was received.

A student motorcycle racing team tested its own radiator on a bench: water at a known flow, cooling slowly, with air
blown at it. It sent the core's size, the tube spacing, a photo, the flow, the air temperature and the inlet
temperatures to predict, and held the measured heat back. KinematiK predicts the heat the radiator takes out of the
water, in W, at four inlet temperatures. The fin spacing was measured in the team's photo. The team's notes give two
air speeds, and it asked for both to be run. The team's data, the predictions and the full registration (settings,
assumptions and scoring) are held privately until the team agrees in writing to publish them. This file fixes them
before the comparison: anyone can later check the published files against these checksums.

Before locking, the team stated in writing which conditions it wants predicted and will compare, following
docs/registration-checklist.md.

| File | sha256 |
|---|---|
| registration.json | `83ca827c3dfe754305569e176c53a0746808f3029fda0a92146ddeb5a404b4b7` |
| predictions.json | `ec5952259543103b0b352f1b1bd86507362b116cdcea25c5854fccd4e3d46778` |
| inputs.json (team data) | `8e882d0ed3736780b20e766f14b97231c7821e4e6742e547e74af39854bd11c6` |

Model: `suspension.radiator_check.check`, the heat from the core geometry with a factor of 1.4 on its UA. The factor
comes from one earlier radiator ([the miss it came from](../../../docs/case-studies/uon-cooling-blind-miss.md)); this
is its first blind test on another one. Solver files as they stood at registration:

- `fsae_suspension/suspension/radiator_check.py`: `739f8a97771d8fe9de993e44bca7062760a3fb7453c772040e3b3acf8787e7a1`
- `fsae_suspension/suspension/radiator_geometry.py`: `0bd2ab1e25ac8b63a8cd8cd37d7a69a0f171d885307cdac793a088a03f6647e8`
- `fsae_suspension/suspension/cooling.py`: `0a36d38e5423db934f3e34edaa409344565d42f456524e1102ee8db4ce0b37b3`

Scoring, as registered:

- Each inlet temperature: a hit within 20 % of the measured heat, a partial within 35 %, otherwise a miss.
- The four temperatures come from one cool-down, so they count as one test. The verdict is the one at the hottest
  inlet, where the temperature drop is largest. All four are reported, misses included.
- Only the air speed the team settles from its own notes or instrument, before it opens the predictions, is scored. If
  it settles on another speed, the same code is run at that speed before any measured heat is received. If the speed
  stays open, both are reported and nothing is scored.
- Not scorable if the team's own uncertainty on the measured heat is above 20 %.

Declared assumptions: all the air at the stated speed passes through the core; pure water; one row of flat tubes with a
0.3 mm wall; fins 0.1 mm thick and plain, with the 1.4 on top; a steady heat balance at each inlet temperature although
the water cools slowly; the measured heat is the radiator's alone, without the tank and pipes. At a low air speed the
air itself limits the heat, which makes the test easier. No tuning against this data: any change is registered with its
reason and scored on a new test.
