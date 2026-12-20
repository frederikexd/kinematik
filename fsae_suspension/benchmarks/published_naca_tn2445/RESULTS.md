# Result: lift-curve slope of 28 wings, NACA TN 2445

**6 hits, 9 partials, 13 misses.** KinematiK reads high on 24 of the 28 wings; the median error is +9.6 %. The
predictions were registered in commit 7c8688b (`REGISTRATION.md`, checksums there) and pushed before any result of the
report was read. Nothing in `predict.py` or `predictions.json` has changed since.

## How the measured slopes were taken

The report gives no table of lift-curve slopes. Its Figure 42 plots measured against its own computed values, but
does not say which point is which wing, so it cannot be scored per wing. As registered, each wing's slope is a
least-squares line through its own measured C_L against angle of attack, psi = 0, clean configuration, every point at
nominal -4° to +6°. The points were read off the scanned charts (Figures 6 to 34) by `digitize.py`, which records
every calibration and every hand-picked marker; `measured.json` holds each point. Each grid was calibrated from its own
gridlines and checked against the axis labels; every chart's rows and columns came out within 2 % of square, as drawn.
Re-reading the same charts different ways moved single slopes by up to about 3 %, which is the reading uncertainty.

| Model | Figure | Quarter-chord sweep | Aspect ratio | Taper | Section | Measured (1/deg) | Predicted | Error | Verdict |
|---|---|---|---|---|---|---|---|---|---|
| 1 | 6 | 60° | 2.62 | 1 | NACA 0012 | 0.0339 | 0.0376 | +10.9 % | miss |
| 2 | 8 | 60° | 1.49 | 1 | NACA 0012 | 0.0316 | 0.0305 | -3.4 % | hit |
| 3 | 9 | 60° | 3 | 1 | NACA 0015 | 0.0357 | 0.0390 | +9.3 % | partial |
| 4 | 9 | 60° | 1.5 | 1 | NACA 0015 | 0.0310 | 0.0306 | -1.3 % | hit |
| 7 | 12 | 55.8° | 2.08 | 0.4082 | NACA 23012 | 0.0366 | 0.0401 | +9.5 % | partial |
| 8 | 13 | 37.5° | 3 | 0.4902 | NACA 23012 | 0.0486 | 0.0537 | +10.4 % | miss |
| 9 | 14 | 37.5° | 3 | 1.6207 | low-drag | 0.0460 | 0.0485 | +5.6 % | partial |
| 10 | 15 | 30° | 5.2 | 1 | NACA 0015 | 0.0580 | 0.0656 | +13.0 % | miss |
| 11 | 15 | 30° | 4.5 | 1 | NACA 0015 | 0.0571 | 0.0626 | +9.6 % | partial |
| 12 | 16 | 14.04° | 6 | 0.3333 | NACA 23012 | 0.0717 | 0.0765 | +6.6 % | partial |
| 13 | 17 | 6.34° | 6 | 0.2 | NACA 23012 | 0.0695 | 0.0767 | +10.4 % | miss |
| 14 | 18 | 0° | 6 | 1 | NACA 0012 | 0.0695 | 0.0748 | +7.6 % | partial |
| 15 | 19 | 0° | 6 | 1 | NACA 0015 | 0.0644 | 0.0748 | +16.1 % | miss |
| 16 | 19 | 0° | 3 | 1 | NACA 0015 | 0.0479 | 0.0559 | +16.7 % | miss |
| 17 | 21 | 0° | 3 | 1 | NACA 0012 | 0.0512 | 0.0559 | +9.3 % | partial |
| 18 | 22 | 0° | 3 | 1 | flat plate | 0.0607 | 0.0559 | -7.8 % | partial |
| 19 | 23 | 0° | 3 | 0.01 | flat plate, triangle | 0.0520 | 0.0532 | +2.3 % | hit |
| 20 | 24 | 0° | 1.27 | 1 | flat plate | 0.0320 | 0.0317 | -0.9 % | hit |
| 21 | 25 | -30° | 5.2 | 1 | NACA 0015 | 0.0567 | 0.0654 | +15.3 % | miss |
| 22 | 25 | -30° | 4.5 | 1 | NACA 0015 | 0.0518 | 0.0624 | +20.5 % | miss |
| 23 | 26 | -30° | 3.59 | 1 | NACA 0012 | 0.0512 | 0.0573 | +11.9 % | miss |
| 24 | 27 | -30° | 3.61 | 0.3509 | NACA 23012 | 0.0551 | 0.0576 | +4.6 % | hit |
| 25 | 28 | -30° | 3.55 | 0.2358 | NACA 23012 | 0.0503 | 0.0566 | +12.5 % | miss |
| 26 | 29 | -45° | 2.1 | 1 | NACA 0012 | 0.0394 | 0.0413 | +4.8 % | hit |
| 27 | 31 | -46.6° | 2.09 | 0.4049 | NACA 23012 | 0.0357 | 0.0402 | +12.7 % | miss |
| 28 | 32 | -45° | 2.1 | 0.2577 | NACA 23012 | 0.0379 | 0.0401 | +5.9 % | partial |
| 29 | 34 | -60° | 3 | 1 | NACA 0015 | 0.0343 | 0.0388 | +12.9 % | miss |
| 30 | 34 | -60° | 1.5 | 1 | NACA 0015 | 0.0276 | 0.0305 | +10.6 % | miss |

Twenty-one of the 28 errors lie within 3 points of a band edge, so a few verdicts could move with the reading
uncertainty; the overall bias could not.

**Deviations from the registration, all disclosed.** Model 2's clean wing is the "plain wing" of Figure 8 (its
spoiler configurations lie on top of it at these angles). Model 9's is the "plain airfoil" of Figure 14. Model 27 was
tested at odd angles (-3, -1, 1, 3, 5.5°), so five points fall in the window. Models 3, 4, 10, 11, 15, 16, 21, 22, 29
and 30 were tested from 0° up, so their lines use the 4 or 5 points from 0° to 6°. Models 17 to 20 come from yaw
sweeps, read at psi = 0.

## What it shows

The model is a thin flat plate. The three flat-plate wings (models 18, 19 and 20) came out -7.8 %, +2.3 % and -0.9 %.
The wings with real sections read high, the thicker ones more: NACA 0012 median +8.5 %, NACA 23012 +10.0 %, NACA 0015
+13.0 %. Model 18 (flat plate) and model 17 (NACA 0012) share a plan form; they measured 0.0607 and 0.0512, 19 %
apart, on one prediction. That is the section, not the plan form.

The report's own theory (read after registration, page 15) used a section lift-curve slope of 0.099 per degree, about
10 % below the thin-airfoil 2 pi that a flat-plate vortex lattice implies. Scaling every prediction by that ratio would
give 19 hits, 5 partials and 4 misses. That is a hindcast, after the data were seen, and does not change the score
above. It does say what to test next: a section lift-slope factor, registered before it meets a dataset it has not
seen.

Earlier blind wing tests (ARC CP-916, NACA TN 1669 and TN 1671) did not show a bias this size. Why this report differs
(tunnel, Reynolds number, model construction) is not settled here.

## Files

- `predict.py`, `predictions.json`, `REGISTRATION.md`: the registered prediction, unchanged.
- `digitize.py`: reads the charts from the public NTRS PDF (19930083063.pdf) and writes `measured.json`.
- `score.py`: compares the two and writes `results.json`.
