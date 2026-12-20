# Result: 1:5 double wishbone, Chalmers 2017

> **Note added 2026-12-20.** GitHub's push log shows this registration and this result first reaching GitHub in
> the same push (2026-12-12 06:46 UTC), although the registration was committed five minutes earlier. The order
> cannot be shown from outside, so this test is now listed apart in the README and [BLIND_TESTS.md](../../../BLIND_TESTS.md).
> The text below, unchanged, says the predictions were pushed before Appendix B was read; GitHub's log does not
> show that.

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

**After the result: a rebound check (not part of the registered comparison).** Worked out after Appendix B was
read, so it explains nothing officially and changes no verdict. Moving every hardpoint of the 1:5 model by a random
build error ([`rebound_sensitivity.py`](../published_chalmers_macpherson/rebound_sensitivity.py), 200 builds per
size) spreads the predicted rebound camber change by ±0.26° at 0.5 mm per coordinate and ±0.59° at 1.0 mm, against
a 0.56° difference here (+2.11° predicted, +1.55° measured, each from its own static value). The nominal curve also
matches the measured change at 16.4 mm of rebound instead of the reported 23.6 mm, and the thesis says the travel
values were rounded up. So a build error of about 1 mm, or the rounded travel, could explain this partial.
That is a possible reading, not a finding.
