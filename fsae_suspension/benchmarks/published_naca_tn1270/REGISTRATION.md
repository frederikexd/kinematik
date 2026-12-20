# Blind A/B prediction: lift-curve slope of seven NACA 44-series wings, NACA TN 1270

Registered 2026-12-20T07:58:00Z, before any lift curve or results table of the report was read. Source: Neely,
Bollech, Westrick and Graham, "Experimental and calculated characteristics of several NACA 44-series wings with aspect
ratios of 8, 10, and 12 and taper ratios of 2.5 and 3.5", NACA TN 1270, 1947, Langley 19-foot pressure tunnel (public
domain).

**What this tests.** The section lift-slope correction added in commit 1d0ee3b after the NACA TN 2445 test, on wings it
has not seen. Two predictions per wing, both locked here: **before** (the model as it was for TN 2445) and **after**
(the same solve with the default section slope of 0.100 per degree). At aspect ratio 8 to 12 Helmbold's relation
passes nearly all of a section loss to the wing, so the two differ by 7 %: the test can tell them apart.

**What was seen.** By the repository owner, screening: the WINGS text, Table I and Figure 1 (no sweep of the
quarter-chord line, no dihedral, 15 ft span, aspect ratio, taper ratio root/tip, root sections NACA 4414.7 to 4424,
tip NACA 4412, washout listed), the Reynolds number range of 1.5 to 7.0 million at Mach 0.06 to 0.25, and that lift was
measured from -4 deg through stall. The owner also passed on one sentence of the text: that the measured smooth-wing
lift-curve slope rises with aspect ratio. No number from a results table or lift curve was seen. The registrant read
the summary only. No section data from the report were used.

**Prediction.** `predict.py`. Each wing is the frozen thin tapered plate of `../published_naca_tn1671/predict.py`:
straight edges, quarter-chord line unswept, streamwise tips, free air, 40 x 10 panels, slope from C_L at ±1 deg.

| Wing | Aspect ratio | Taper (tip/root) | Before (1/deg) | After (1/deg) |
|---|---|---|---|---|
| 2.5-8-44,16 | 8.04 | 0.4 | 0.08387 | 0.07812 |
| 2.5-10-44,20 | 10.05 | 0.4 | 0.08835 | 0.08196 |
| 2.5-12-44,24 | 12.06 | 0.4 | 0.09153 | 0.08468 |
| 2.5-8-44,24 | 8.04 | 0.4 | 0.08387 | 0.07812 |
| 3.5-8-44,14.7 | 8.03 | 0.2857 | 0.08378 | 0.07805 |
| 3.5-10-44,18.4 | 10.04 | 0.2857 | 0.08831 | 0.08193 |
| 3.5-12-44,22.1 | 12.06 | 0.2857 | 0.09153 | 0.08468 |

**How the measured slope is taken, fixed now.** Smooth wing (no roughness), as measured, not the report's calculated
values. If the report tabulates an experimental lift-curve slope per wing, that value. Otherwise a least-squares line
through the wing's measured C_L against angle of attack from -4 to +6 deg. If a wing was tested at more than one
Reynolds or Mach number, every condition is scored and reported, and the verdict count uses the lowest Mach number
(closest to the incompressible model). A wing with no smooth-wing lift data is recorded as not scorable.

**Scoring, fixed now.** Per wing and per model: hit within 5 %, partial 5 to 10 %, miss over 10 %, every wing reported.
The correction is judged better if the "after" model has more hits and a smaller median absolute error than "before";
if not, that is reported as the result.

**Expected, stated now.** "Before" a few to 10 % high, as on the airfoil-section wings of TN 2445. "After" within 5 %.

**Declared limits.** Washout shifts lift, not its slope, in linear theory, so it is not modelled. Compressibility is not
modelled: at Mach 0.25 a measured slope runs about 3 % above the incompressible value. The default section slope
ignores thickness, so wings 2.5-8-44,16 and 2.5-8-44,24 get the same prediction (their difference tests the 24 %
root). Tips are modelled streamwise whatever Figure 1 shows.

| File | sha256 |
|---|---|
| predictions.json | `1e1f8e438cf95418feb36204196866470a77ca6cf15b31e56924b82bba1b7849` |
| predict.py | `7ea906394463895805246860788606309cfcb86782ade2a11e96863559430158` |
| ../published_naca_tn1671/predict.py | `097950b80d02af18abd79ba20ad1add43988341818c35e972d20ae8b5517a295` |
| fsae_suspension/suspension/aero/vortex_lattice.py | `14447fae6c898d2b400caaf6aa4a51a42dfa8496064aa123c56eb60583d8164f` |
| fsae_suspension/suspension/aero/section_slope.py | `f614b5ca5e8cadf5e813b0262831994700e6e839e4034f2325309752861bde2a` |
