# Blind prediction: lift-curve slope of five rectangular wings, ARC CP-916

**Source.** G. G. Brebner and L. A. Wyatt, *Low speed wind tunnel tests on a series of rectangular wings of varying
aspect ratio and aerofoil section*, Aeronautical Research Council CP-916 (1967). Tested 1953–57 at RAE Farnborough and
Bedford, Reynolds number 1.6 and 3.2 million on a 24 in chord, with corrections applied for tunnel constraint,
blockage, streamwise pressure gradient, flow pitch and rig loads.

**What was read before predicting.** Section 2 only (models and tests): rectangular planforms of aspect ratio 4.0,
2.5, 1.4, 1.0 and 0.5; RAE 101 section, 10 % thick; series A symmetric; rounded tips; coefficients based on the
rectangle span × centre-line chord. No result section, table or figure was read before `predictions.json` was
committed.

**Prediction.** `predictions.json`, from `predict.py`: KinematiK's vortex lattice on a thin flat rectangle (the
symmetric section's mean line), free air, 40 × 10 panels, slope from C_L at ±1°, the same set-up as
`scripts/vortex_lattice_benchmark.py`. Lift-curve slope per degree:

| Aspect ratio | 4.0 | 2.5 | 1.4 | 1.0 | 0.5 |
|---|---|---|---|---|---|
| Predicted dC_L/dα (1/deg) | 0.06417 | 0.05059 | 0.03424 | 0.02608 | 0.01384 |

sha256 of `predictions.json`: `84e34fb712bc451587574a634d766ce1a64463a570cf485446faa863b5010468`

**How the measured slope will be taken, set before reading.** For each symmetric (series A) balance wing, a
least-squares straight line through every tabulated corrected point with incidence between -4° and +4°, at
Re 1.6 × 10⁶ where tabulated (3.2 × 10⁶ reported separately if both exist). If the report's own table of
experimental lift-curve slopes at zero lift covers a wing, it is reported beside this as a second reading, not in
place of it.

| Difference from measured | Verdict |
|---|---|
| ≤ 5 % | hit |
| 5–10 % | partial |
| > 10 % | miss |

**Expected direction, stated beforehand.** The solver is inviscid and models neither the 10 % thickness nor the
boundary layer, which usually lowers the real lift slope by a few per cent, so over-prediction is the expected bias.
The rounded tips are not modelled either. The result is reported as measured, whichever way it falls.

**What this tests.** KinematiK's vortex lattice against measured wings for the first time (it has been checked only
against Tuck's exact lifting-surface solution before). Low aspect ratios, as on FS wings. It does not test ground
effect, multi-element wings or stall.
