# Result: hit (a car radiator at two other air speeds, from two measured points)

Read after the registration was pushed (2026-12-30 14:34 PST, commit 663d5d6). The measured heat is inside KinematiK's own
range in all six runs, so the test is a **hit**. This is the first blind test of the two-point method.

| Run | Air speed, m/s | Water flow, L/h | Water outlet, °C | Heat measured, kW | Heat predicted, kW | Range, kW | Difference | Without a model |
|---|---|---|---|---|---|---|---|---|
| 19 | 1.27 | 866 | 56.74 | 9.61 | 10.07 | 9.57 to 10.52 | +4.8 % | +25 % |
| 47 | 2.20 | 865 | 49.58 | 12.72 | 12.56 | 11.82 to 13.24 | -1.2 % | -11 % |
| 27 | 1.27 | 1478 | 58.95 | 10.97 | 11.13 | 10.62 to 11.56 | +1.4 % | +26 % |
| 52 | 2.20 | 1477 | 52.85 | 15.04 | 14.95 | 14.12 to 15.70 | -0.6 % | -13 % |
| 35 | 1.27 | 2189 | 60.14 | 11.63 | 11.59 | 11.09 to 12.03 | -0.3 % | +26 % |
| 57 | 2.20 | 2186 | 54.56 | 16.30 | 15.94 | 15.08 to 16.70 | -2.2 % | -15 % |

"Without a model" takes the heat measured at 1.77 m/s as unchanged, apart from the inlet temperatures. It is 11 to 26 % off.

**Checked against the paper.** All twelve runs used match the printed Table 1, digit for digit. Table 2 gives the paper's own
water-side heat, 1.3 to 1.7 % below the values here because it uses water properties at each temperature. Starting from
those values instead, all six runs are still inside the range (-2.1 to +4.7 %).

**The weakest point.** Run 19 is only just inside its range: 9.61 kW against a low end of 9.57. In that run the air side
carried 8 % more heat than the water side, the largest gap of all 57 runs. The registration says the two sides agree within
4 %; that is the paper's figure against their average, so they can be up to 8 % apart. The registration scores the water
side, so that is what counts.

**An open check afterwards, not blind.** Of the other runs at 1.27 and 2.20 m/s, 15 have starting runs with a water flow
within 3 %. All 15 are inside the range, 3.1 % off at worst.

**What it shows.** With a radiator's heat measured at two air speeds, KinematiK gave it at two others within 5 %, at low,
middle and high water flow.

**What it does not show.** One radiator in one laboratory, with plain fins and air at 1.00 to 2.20 m/s, much slower than on a
car at speed. The predicted speeds lie between the measured ones or 1.24 times beyond. Each prediction uses the water flow
its own two points were measured at. It says nothing about rating a radiator from its dimensions, which missed blind
([result](../published_michigan_radiator/RESULTS.md)), or about a car on track.
