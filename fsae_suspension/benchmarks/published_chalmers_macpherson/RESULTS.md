# Result: MacPherson strut, Chalmers 2017

Compared after the registration in `REGISTRATION.md` (predictions sha256 `42c34e40…4cc04111`, pushed before the
MacPherson column of Appendix B was read). Each measured camber is compared with the prediction at the measured
wheel-centre travel on the 1:5 model.

| Case | Measured travel | Measured camber | Predicted camber | Difference | Verdict |
|---|---|---|---|---|---|
| Static | 0 mm | -0.52° | -0.90° | 0.38° | hit |
| Full jounce | +8.55 mm | -0.93° | -1.38° | 0.45° | hit |
| Full rebound | -11.75 mm | +1.34° | +0.23° | 1.11° | **miss** |

Two hits and one miss against the bands set beforehand (hit ≤ 0.5°, partial 0.5–1.0°, miss > 1.0°).

**The miss.** In rebound the model under-predicts the camber change: +1.13° from static against +1.86° measured. The
registration did not say why it might miss there, so no cause is claimed here. Candidates: the hand measurement and
the rounded travel values the thesis mentions, play in the 3D-printed joints, and the model being built at 1:5 from a
full-size design.

**Static offset.** The static prediction (-0.90°) comes from the two wheel-centre points in Appendix A.1. The built
model measured -0.52°, so it was set up 0.38° away from that design axis. Part of every difference above is that
offset.

**Secondary look, not part of the registered comparison.** Measured from each one's own static value, the camber
change agrees within 0.07° in jounce (-0.48° predicted, -0.41° measured) and differs by 0.72° in rebound (+1.13°
predicted, +1.86° measured). This was worked out after reading the results, so it is reported only as context; the
verdicts above stand.

**The template before the fix.** The old fixed-direction strut, found and replaced before the results were read
(`REGISTRATION.md`), would have given -2.91° at full jounce and +3.63° at full rebound: misses of 2.0° and 2.3°.

**What this shows.** On a physical, hand-measured scale model, KinematiK's corrected MacPherson kinematics predicted
static and jounce camber within 0.5° and missed rebound by 1.1°. It does not test loads, compliance or a full-size car.

**After the result: a rebound check (not part of the registered comparison).** Worked out after the MacPherson
column was read, so it changes no verdict. It asks whether the 1:5 model being built slightly off its drawings could
explain the miss ([`rebound_sensitivity.py`](rebound_sensitivity.py), every hardpoint moved by a random build error,
200 builds per size). It could not: the predicted rebound camber change moves by only ±0.04° at 0.5 mm per coordinate
and ±0.08° at 1.0 mm, and none of the 600 builds reaches the measured +1.86°. Matching it on the nominal curve would
need 17.5 mm of rebound instead of the reported 11.75 mm, and the thesis says the travel values were rounded up, which
points the other way. So the rebound miss is not explained by build error or rounded travel. Jounce agrees within
0.07° from static, so it is specific to full rebound. Something the rigid model leaves out, such as play or binding in
the printed joints at full extension or a top mount that doesn't swivel freely, is a candidate, not a finding.
