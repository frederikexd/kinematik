# Result: the vented-disc model in a cross flow (Cranfield, Figure 9)

Scored 2026-12-20 against the registration pushed at 20:20:17 PST (commit 9f2d639), before Figure 9 was viewed. The
paper's text and Figure 7 had been read; the vented model's one constant was fitted on Figure 7.

**Both models miss.** A model passed with at least 80 % of the 18 scored points within 30 %:

| | Within 30 % | Pattern |
|---|---|---|
| Vented model | 9 of 18 | 48 % low at proportional rotation, 36 % at 1.5x, 26 % at 2x, 7 to 12 % at 3x |
| KinematiK today | 8 of 18 | 28 to 33 % low everywhere; half the points sit just inside the limit |

Solid hub disc, 275 °C, W/m²K (measured / vented model / KinematiK today):

| Air speed | Proportional | 1.5x | 2x | 3x |
|---|---|---|---|---|
| 25 km/h | 55.1 / 29.0 / 37.1 (not scored) | 53.9 / 36.5 / 38.3 | 58.5 / 43.4 / 39.8 | 60.9 / 56.8 / 43.3 |
| 31 km/h | 64.0 / 33.8 / 44.3 | 66.4 / 42.6 / 45.8 | 67.6 / 50.9 / 47.6 | 74.6 / 67.4 / 51.8 |
| 37.5 km/h | 75.8 / 38.3 / 51.3 | 77.0 / 48.5 / 53.0 | 80.4 / 58.4 / 55.1 | 88.5 / 77.5 / 59.9 |
| 44 km/h | 82.3 / 42.6 / 58.0 | 84.7 / 54.2 / 60.0 | 90.2 / 65.6 / 62.3 | 98.9 / 87.3 / 67.8 |
| 50 km/h | 90.7 / 46.8 / 64.5 | 93.1 / 59.8 / 66.7 | 95.8 / 72.6 / 69.4 | 109.5 / 96.8 / 75.4 (not scored) |

Readings by pixel position, about ±0.7 W/m²K, so KinematiK today's points near −30 % could fall either side.

**What it shows.** The measured coefficient rises mainly with the air speed and only a little with the spin: at 50
km/h, tripling the rotation adds about 20 %. The vented model has it the other way round. It puts the cross flow on
the outer surfaces only, as a laminar flat plate, and gives the channels only what the spin pumps, so it is close at
triple rotation and half the measurement at proportional rotation. That was a declared limit of the registration, and
it is where the model failed: air blowing across a vented disc also drives air through its channels. KinematiK today
is about 30 % low everywhere, nearer at these conditions than in still air but still below the measurement.

**What changes.** Nothing in either model against this figure. The vented model stays an option, not a default, and
its docstring now says it has failed in cross flow. A next version has to credit the cross flow through the channels,
registered and tested on data neither fit has seen (the paper's angled-flow Figure 13 has not been viewed, or a new
source opened only after registration).
