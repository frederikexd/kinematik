# Result: blind A/B on seven NACA 44-series wings, NACA TN 1270

**Before (the model as it was): 4 hits, 3 partials, median +3.7 %. After (section slope 0.100 per degree): 7 hits,
median -3.8 %.** The rule registered beforehand needed both more hits and a smaller median absolute error. The
corrected model has more hits but a slightly larger median error (3.84 % against 3.65 %), so **the correction is not
judged better on this test**. The registration (commit d57f1e7, pushed 2026-12-19 23:53:05 -0800) was on GitHub before
the report's results were opened; `predict.py` and `predictions.json` are unchanged.

## Measured

Table II of the report (smooth leading edge) gives an experimental lift-curve slope for every wing, so, as registered,
that value is used; one Reynolds number per wing. Read from the scanned table; the text extraction garbled two entries
(2.5-8-44,24 and 3.5-8-44,14.7), read from the page image as 0.0795 and 0.0812.

| Wing | R (million) | Measured (1/deg) | Before | Error | After | Error |
|---|---|---|---|---|---|---|
| 2.5-8-44,16 | 4.32 | 0.0820 | 0.0839 | +2.3 % hit | 0.0781 | -4.7 % hit |
| 2.5-10-44,20 | 3.49 | 0.0860 | 0.0883 | +2.7 % hit | 0.0820 | -4.7 % hit |
| 2.5-12-44,24 | 2.87 | 0.0870 | 0.0915 | +5.2 % partial | 0.0847 | -2.7 % hit |
| 2.5-8-44,24 | 4.32 | 0.0795 | 0.0839 | +5.5 % partial | 0.0781 | -1.7 % hit |
| 3.5-8-44,14.7 | 4.00 | 0.0812 | 0.0838 | +3.2 % hit | 0.0780 | -3.9 % hit |
| 3.5-10-44,18.4 | 4.00 | 0.0852 | 0.0883 | +3.7 % hit | 0.0819 | -3.8 % hit |
| 3.5-12-44,22.1 | 4.00 | 0.0870 | 0.0915 | +5.2 % partial | 0.0847 | -2.7 % hit |

## What it shows

The measurements fall between the two models on every wing: the uncorrected lattice reads 2 to 6 % high, the corrected
one 2 to 5 % low. A real section loss is there (the uncorrected model reads high on all seven), but at these Reynolds
numbers (2.9 to 4.3 million) it is about half what the 0.100 per degree default assumes. TN 2445, where the default
was chosen, ran at 0.6 to 1.25 million. The default ignores Reynolds number and thickness; this test says the section
loss depends on Reynolds number, as boundary-layer physics says it should.

Thickness: the two aspect-ratio-8 wings with the same plan form measured 0.0820 (16 % root) and 0.0795 (24 % root),
3 % apart; both models give them one prediction.

For reference, the report's own lifting-line calculation, which used measured section data at the right Reynolds
numbers, came within 0 to 4 % of the experiment. That is the accuracy a section-data input can reach.

## Next, not done here

A Reynolds-dependent default, or the section slope from section data at the right Reynolds number, written down
before it meets a new dataset. Nothing is refitted to this report.

## Files

`predict.py`, `predictions.json`, `REGISTRATION.md` (registered, unchanged); `measured.json` (Table II); `score.py` and
`results.json`.
