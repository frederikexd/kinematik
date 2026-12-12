# Result: 1:5 double wishbone, Chalmers 2017

Compared after the registration in `REGISTRATION.md` (predictions sha256 `c92b5385…982ae8`, pushed before Appendix B
was read). Each measured camber from Appendix B is compared with the prediction at the measured wheel travel.

| Case | Measured travel | Measured camber | Predicted camber | Difference | Verdict |
|---|---|---|---|---|---|
| Static | 0 mm | -0.52° | -0.49° | 0.03° | hit |
| Full jounce | +16.15 mm | -2.80° | -2.52° | 0.28° | hit |
| Full rebound | -23.60 mm | +1.03° | +1.62° | 0.59° | partial |

Two hits and one partial against the bands set beforehand (hit ≤ 0.5°, partial 0.5–1.0°, miss > 1.0°). The
prediction underestimates the camber change in jounce and overestimates it in rebound; the largest difference is in
rebound.

**Caveats, from the thesis.** The model is 3D printed and was measured by hand without precision tools, and the thesis
says the jounce and rebound travel values were rounded up with their ratio kept. A rounded travel moves the comparison
point, which matters most at rebound, where the curve is steepest in this range. These are reasons the measurement is
uncertain, not a correction: the partial stays a partial.

**What this shows.** On a physical model whose geometry the predictor did not see measured, KinematiK's rigid
kinematics predicted static and jounce camber within 0.3° and rebound camber within 0.6°. It does not test loads,
compliance or a full-size car.
