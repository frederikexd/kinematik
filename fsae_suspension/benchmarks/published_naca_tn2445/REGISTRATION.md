# Blind prediction: lift-curve slope of 28 swept and unswept wings, NACA TN 2445

Registered 2026-12-20T05:42:00Z, before any result of the report was read. Source: Purser and Spearman, "Wind-tunnel
tests at low speed of swept and yawed wings having various plan forms", NACA TN 2445, 1951, Langley 7- by 10-foot
tunnel (public domain).

**What was seen.** The summary (which says the lift-curve slopes of the swept wings can be computed with reasonable
accuracy by existing theories), the MODELS section, the figure captions and Figure 2 (plan forms and dimensions). No
result figure, table or discussion. The report's lambda is root chord over tip chord, so taper = 1/lambda.

**Excluded before predicting:** model 5 (tips cut normal to the leading edge) and model 6 (a cranked wing), which are
not straight-tapered plan forms. Model 19, a triangle, is computed with taper 0.01.

**Prediction.** `predict.py`, through the frozen tapered-wing model of `../published_naca_tn1671/predict.py`
(`slope_per_deg`, unchanged): thin flat plate, straight edges, streamwise tips, free air, 40 x 10 panels, ±1°.
Negative sweep is sweptforward.

| Model | Quarter-chord sweep | Aspect ratio | Taper | Predicted dC_L/dα (1/deg) |
|---|---|---|---|---|
| 1 | 60° | 2.62 | 1 | 0.03759 |
| 2 | 60° | 1.49 | 1 | 0.03052 |
| 3 | 60° | 3 | 1 | 0.03902 |
| 4 | 60° | 1.5 | 1 | 0.03061 |
| 7 | 55.8° | 2.08 | 0.4082 | 0.04005 |
| 8 | 37.5° | 3 | 0.4902 | 0.05371 |
| 9 | 37.5° | 3 | 1.6207 | 0.04852 |
| 10 | 30° | 5.2 | 1 | 0.06557 |
| 11 | 30° | 4.5 | 1 | 0.06256 |
| 12 | 14.04° | 6 | 0.3333 | 0.07652 |
| 13 | 6.34° | 6 | 0.2 | 0.07669 |
| 14 | 0° | 6 | 1 | 0.07476 |
| 15 | 0° | 6 | 1 | 0.07476 |
| 16 | 0° | 3 | 1 | 0.05594 |
| 17 | 0° | 3 | 1 | 0.05594 |
| 18 | 0° | 3 | 1 | 0.05594 |
| 19 | 0° | 3 | 0.01 | 0.05318 |
| 20 | 0° | 1.27 | 1 | 0.03174 |
| 21 | -30° | 5.2 | 1 | 0.06538 |
| 22 | -30° | 4.5 | 1 | 0.06238 |
| 23 | -30° | 3.59 | 1 | 0.05734 |
| 24 | -30° | 3.61 | 0.3509 | 0.05759 |
| 25 | -30° | 3.55 | 0.2358 | 0.05656 |
| 26 | -45° | 2.1 | 1 | 0.04132 |
| 27 | -46.6° | 2.09 | 0.4049 | 0.04022 |
| 28 | -45° | 2.1 | 0.2577 | 0.04015 |
| 29 | -60° | 3 | 1 | 0.03877 |
| 30 | -60° | 1.5 | 1 | 0.03053 |

**How the measured slope is taken, fixed now.** Each model in its clean configuration (no flap, spoiler, aileron or
nose device; zero yaw). Primary: a least-squares line through the model's own measured C_L against angle of attack,
using every point from -4° to +6° (at least three points). Where Figure 42 (measured against computed lift-curve slope)
identifies a model, its value is reported beside, not in place. A model with no clean-configuration data is recorded
as not scorable. Hit within 5 %, partial 5 to 10 %, miss over 10 %, per model, every model reported.

**Declared limits.** Thickness, camber (the NACA 23012 models), the boundary layer and the tunnel are not modelled, so
a few percent high is the expected bias, as in the ARC CP-916, TN 1669 and TN 1671 tests; unswept wings of low aspect
ratio read high there. Model 9's faired tips are modelled as streamwise. Models 15 and 17 share planforms with 14 and
16 (different sections), and 18 is a flat plate of model 16's plan form: same prediction, each scored.

| File | sha256 |
|---|---|
| predictions.json | `fb4437aaf27f344a7f994ce3506799e247318658c358843cf6034e08df75d86c` |
| predict.py | `3119bb34c062bf79d9670d34dce52978f6363a383e1983ee028ec1d29a231ce2` |
| ../published_naca_tn1671/predict.py | `097950b80d02af18abd79ba20ad1add43988341818c35e972d20ae8b5517a295` |
| fsae_suspension/suspension/aero/vortex_lattice.py | `cbfba1bb6ee120a0bb58649b069f96720b3ccd49b4ee7b222f1cc07cfe6bfe6f` |
