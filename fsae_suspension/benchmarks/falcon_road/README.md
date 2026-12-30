# A car's radiator while driving on a road (an open check, not a blind test)

From a radiator's heat at two air speeds, can KinematiK (`suspension.radiator_from_point`) give its heat on the car, on a road?

**The data.** E. Y. Ng, *Vehicle Engine Cooling Systems: Assessment and Improvement of Wind-Tunnel Based Evaluation Methods*, PhD
thesis, RMIT University, Melbourne, 2002, free at core.ac.uk (15618130). A Ford AU Falcon with a 605 x 430 mm radiator and
plain water, driven on a straight road in both directions. The mean air speed through the core was measured with 24 pairs of
pressure tubes. The heat is in watts for each degree between the coolant inlet and the ambient air. The points are read
from the vector drawings of Figures 7.30 and 7.32, and Figures 7.7 and 7.8 for the wind tunnel. Where a run shows two points,
their average is used. Configurations: baseline (BL), an airdam (Mod 1), part of the grille blocked (Mod 2), fans running
(Mod 3), an airdam with fans running (Mod 7).

- **Part A, road to road:** starts from the road runs with the slowest and fastest air at 1.0 L/s of coolant.
- **Part B, wind tunnel to road:** starts from the baseline's slowest and fastest wind tunnel runs, at 33 and 73 km/h.

| | Part A | Part B |
|---|---|---|
| Within 10 % | 17 of 19 | 15 of 19 |
| Worst | +11.4 % | +15.3 % |
| Within the tool's own range, about 6 % | 16 of 19 | 11 of 19 |
| Without a model: heat of the nearest starting run, within 10 % | 8 of 19, worst +35 % | 10 of 19, worst +27 % |

The limits were at least 17 of 19 within 10 % and none beyond 20 %. **Part A meets them, just. Part B does not:** all its runs are
within 20 %, but only 15 within 10 %.

| Configuration | Road speed, km/h | Air through the core, m/s | Coolant, L/s | Measured, W/K | Part A, W/K | Part B, W/K |
|---|---|---|---|---|---|---|
| BL | 42 | 1.56 | 1.00 | 322 | 310 (-3.9 %) | 318 (-1.5 %) |
| BL | 60 | 2.31 | 1.00 | 410 | 410 (-0.1 %) | 422 (+2.8 %) |
| BL | 80 | 3.09 | 1.20 | 486 | 517 (+6.4 %) | 533 (+9.7 %) |
| BL | 88 | 3.52 | 1.28 | 560 | 571 (+2.0 %) | 589 (+5.3 %) |
| BL | 100 | 3.95 | 1.36 | 583 | 623 (+6.9 %) | 643 (+10.4 %) |
| Mod 1 | 42 | 2.11 | 1.00 | 360 | 385 (+6.8 %) | 396 (+9.8 %) |
| Mod 1 | 60 | 2.91 | 1.00 | 457 | 481 (+5.2 %) | 496 (+8.4 %) |
| Mod 1 | 88 | 4.51 | 1.28 | 612 | 674 (+10.2 %) | 697 (+13.9 %) |
| Mod 1 | 100 | 5.08 | 1.36 | 662 | 737 (+11.4 %) | 763 (+15.3 %) |
| Mod 2 | 60 | 2.03 | 1.00 | 376 | 374 (-0.5 %) | 385 (+2.2 %) |
| Mod 2 | 88 | 3.00 | 1.28 | 498 | 511 (+2.5 %) | 527 (+5.7 %) |
| Mod 2 | 100 | 3.53 | 1.36 | 542 | 577 (+6.6 %) | 596 (+10.0 %) |
| Mod 3 | 42 | 3.78 | 1.00 | 574 | 573 (-0.2 %) | 592 (+3.1 %) |
| Mod 3 | 60 | 4.03 | 1.00 | 604 | 597 (-1.2 %) | 617 (+2.1 %) |
| Mod 3 | 88 | 4.49 | 1.28 | 684 | 672 (-1.8 %) | 695 (+1.5 %) |
| Mod 3 | 100 | 4.80 | 1.36 | 697 | 710 (+1.8 %) | 735 (+5.3 %) |
| Mod 7 | 42 | 3.94 | 1.00 | 582 | 588 (+1.1 %) | 608 (+4.5 %) |
| Mod 7 | 88 | 4.93 | 1.28 | 695 | 715 (+2.9 %) | 740 (+6.5 %) |
| Mod 7 | 100 | 5.49 | 1.36 | 737 | 775 (+5.1 %) | 802 (+8.8 %) |

**Why this is not a blind test.** The predictions, limits and starting points were fixed before the 19 results were read, but
they were not put on GitHub first, so nobody else can check that. The method was not changed afterwards.

**Where it is off.** Mostly too high, and most at 80 km/h and above without fans: 7 % too high on average in part A, 10 % in
part B. With fans it was 1 % and 5 %. **On a car, treat the result as possibly 10 to 15 % too high.** The tool's own range does
not include that: it is about 6 % either way and held 16 and 11 of 19.

**Why: not known.** Two suspects were checked afterwards, and neither explains it.

- *Uneven air.* Uneven air costs heat, and the method sees only the average. The thesis measured the unevenness in every run:
  the average deviation from the mean speed was 10 to 20 % with fans and 26 to 37 % without. With that taken into account
  (`with_uneven_air` in the script) no prediction moves by more than 3 points. Part A gets a little better (3.2 to 2.5 % too
  high on average, worst 10.1 %), part B a little worse (6.5 to 7.1 %, worst 16.1 %).
- *More coolant.* The runs with fans had the same coolant flow at the same speed, and were not off like this.

At nearly the same air speed and coolant flow (Mod 1 and Mod 3 at 88 km/h, 4.51 and 4.49 m/s) the measured heat differs by
11 %. The thesis puts the accuracy of its air speeds at about 10 %, worth up to about 6 % of the heat, so part of it may be there.

**What it does not show.** The air speed through the radiator was measured, not predicted. One road car, up to 100 km/h, not a
Formula Student car. Each run's coolant and air temperatures are not given in the graphs, so typical ones are assumed; changing
them by 10 and 20 °C moves a result by up to 2.5 %.
