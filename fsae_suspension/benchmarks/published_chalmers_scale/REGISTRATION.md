# Blind prediction: 1:5 double wishbone, Chalmers 2017

**Source.** Öhammar, Grundén, Jaleby, Arvidsson, Hellsten, Medbo, *Design and 3D Printing of Down-scaled Passenger
Vehicle Chassis*, Chalmers University of Technology, bachelor's thesis 2017:04. A 1:5 scale model, 3D printed and
assembled, then measured by hand.

**What was read before predicting.** Only Appendix A.2 (the twelve double-wishbone hardpoints, mm, 1:5). The thesis's
measured results (Appendix B) were not read before `predictions.json` was committed.

**Prediction.** `predictions.json`, made by `predict.py`: camber and toe from -40 to +40 mm of vertical wheel-centre
travel at 1:5, every 1 mm. Static camber (-0.49°) comes from the two wheel-centre points in Appendix A.2; static toe is
0. The tyre radius (63 mm) is assumed; it does not affect camber or toe over wheel-centre travel.

sha256 of `predictions.json`: `c92b5385bf9ebbe7c910d28c861cbc369d7ad7f624cf7ec0e3a7ce13c8982ae8`

**Comparison, set before reading the results.** Appendix B gives static camber, camber at full jounce and full rebound,
and the wheel travel at each. Each measured camber is compared with the prediction at the measured travel:

| Difference | Verdict |
|---|---|
| ≤ 0.5° | hit |
| 0.5–1.0° | partial |
| > 1.0° | miss |

The bands are wide because the thesis says the team had no precision measuring tools. Every result is reported,
misses included, with the measurement method as the thesis describes it.

**What this tests.** The rigid kinematics solver against a physical, hand-measured scale model. It does not test
loads, compliance or a full-size car.
