# Template: the next blind acceleration test

For another car's measured standing starts, after the W-FS-18 test missed by 7.5 to 10.1 % with the order right
([RESULTS.md](RESULTS.md)). Fill it in and push it in its own commit before the measured times are read.

## What this test is for

The W-FS-18 miss left three shared explanations, each an assumption: the grip default, the launch rpm, and how the
runs were timed. Formula SAE stages the car 0.30 m behind the line and times from the line (Rules 2024, D.9.2.3);
`staged_m` now models that. The next test is chosen and registered so it can tell these apart.

## Choosing the source

- The source says how the runs were started and timed: staged behind a line, or timed from rest. If it does not,
  that is written into the registration before the data, with the staging the prediction uses.
- The car's mass, weight split, CG height (or the default, declared), gearing and tyre size are given, and a torque
  or power curve for a combustion car, or the motor's limits for an EV.
- Measured times are given as numbers or readable tables, for one or more setups.

## Inputs, fixed before the data

| Input | Source | Never from |
|---|---|---|
| Car, gearing, tyre | the source | |
| Torque curve | the source's dyno or the motor's limits | the measured times |
| Staging | the source's description, or the FSAE rule (0.30 m) for an FS event; stated before the data | the measured times |
| Launch rpm (combustion) | the source, or peak-torque rpm, as the W-FS-18 test | the measured times |
| Grip, aero, shift time | KinematiK defaults, or the source's own figures where it gives them | the measured times |

## Two predictions, both registered

1. **As the W-FS-18 test:** timed from rest.
2. **With the staging above.**

Both are scored. Staging helped only if the second scores better on this car.

## Scoring (as the W-FS-18 test)

Per reported time: within 3 % a hit, within 6 % a partial. The mean of several runs; the best only if only the best is
reported. With three or more setups, the order is scored too (Spearman). Every result is reported, misses included.
