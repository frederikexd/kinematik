# Open-floor model: results

**Verdict as registered: 1 of 3 held-out points and 0 of 7 blind points within 30 %.** One change was made after that and is
shown separately. The app now uses the changed model. It is far closer than the first model on wind-tunnel bodies and still
not good enough to quote.

C_L is downforce on the frontal area; the car's values are newtons under the floor only.

| Test | Point | Measured | First model | As registered | After the change |
|---|---|---|---|---|---|
| Held out: Cranfield body | 17°, h/d 0.191 | 1.915 | 69.4 | 1.74 (hit) | 1.72 |
| Held out: rake body | no rake | 0.360 | 1.56 | 0.00 (miss) | 0.01 |
| | 4.8° rake | 0.573 | – | 0.80 (miss) | 0.82 |
| Blind: no side plates | 10°, h/d 0.0446 | 1.48 | 318 | -0.56 (miss) | 1.59 |
| | 15°, h/d 0.0446 | 1.66 | 704 | -0.46 (miss) | 1.69 |
| | 17°, h/d 0.0573 | 1.77 | 571 | -0.43 (miss) | 1.72 |
| Blind: small model car | 5° | 0.35 N | 0.35 N | 1.09 N (miss) | 1.09 N |
| | 10° | 0.57 N | 0.35 N | 1.68 N (miss) | 1.69 N |
| | 15° | 0.48 N | 0.35 N | 2.02 N (miss) | 2.02 N |
| | 20° | 0.32 N | 0.35 N | 2.11 N (miss) | 2.11 N |

On the 2003 body it was fitted on, the changed model is within 20 % at all nine points. That is a fit, not a test.

## What changed after the test

The registered model let air in at the sides along the diffuser and counted it as lost suction. The body without side plates
showed that is wrong: it makes about as much downforce at its best as with plates, because that air rolls into edge
vortices. The diffuser now always counts as closed, from the floor's bend to the exit. No constant changed. Those three
points can no longer test the model, because they led to the change.

## What still misses

- **The model car: 3 to 7 times high.** It is small and slow (about 0.55 m, 6 m/s), its bumper and wheels disturb the
  floor's air, and its downforce falls beyond 10° where the model's does not. The first model is closer here, because its
  spill limit holds every one of these floors to the same 0.35 N.
- **The rake body: up to 0.35 in C_L.** The balance measures the whole body, and the lift on its top was taken from the
  2003 body, which has a different nose.
- **Stall.** Past the best ride height a real floor loses downforce. The model only stops rising.

## How blind this was

The two blind papers were asked for geometry only, and the predictions were committed before their forces were read. The
registration, the predictions and the results were pushed together, so GitHub does not show that order independently, and
this test is not in BLIND_TESTS.md. The held-out values had been read beforehand and are not blind.
